;
; MODEM_TEST.S - Full-System USRobotics Courier HST Virtual Telnet Modem Test
;
; Runs on 65C816 against Z8530 SCC Channel B ($C038/$C03A, Slot 2 Modem Port)
; wired to rtl/hayes_modem.sv + live POSIX TCP sockets (--modem-port 16503
; --modem-dir /tmp/mdm.dir) against a local Python Telnet BBS harness on
; 127.0.0.1:16502.
;
; Tests:
;   M01: 19,200 bps USR HST compound init (AT&FB0X6&A3&C1&D2&M4&H1&K1&B1&R2E0),
;        RR0 DCD=0 offline (&C1) & CTS=1
;   M02: ATI3 -> "USRobotics Courier HST Dual Standard"
;   M03: Dynamic auto-baud switch to 57,600 bps (WR14=0 direct 3.6864 MHz RTxC /64)
;        + classic digit-only asterisk IP dial (ATDT 127*000*000*001*16502)
;        -> "CONNECT 57600/ARQ" & RR0 DCD=1
;   M04: Live TCP RFC 854 Telnet IAC stripping + ZModem 0xFF binary roundtrip
;   M05: Z8530 async External/Status DCD IRQ + &D2 DTR-drop hardware hangup
;   M06: Speed-dial alias (ATDT 7 -> 007), +++ S12 guard escape, ATO resume, ATH0
;   M07: Incoming TCP call on --modem-port 16503 -> RING -> ATA -> buffered payload
;
        ORG   $2000
        TYP   $FF
        DSK   MDMTEST.SYSTEM

SCREEN    EQU $0400
SCCB_CTRL EQU $C038
SCCB_DATA EQU $C03A
SCCA_CTRL EQU $C039

RXLINE    EQU $6000

START
        SEI                    ; Test polls SCC IRQ flag directly without ROM ISR stealing RR2
        SEC
        XCE

        ; Clear screen
        LDA   #$A0
        LDX   #$00
:CLR    STA   SCREEN,X
        STA   SCREEN+$100,X
        STA   SCREEN+$200,X
        STA   SCREEN+$300,X
        INX
        BNE   :CLR

        LDX   #$00
:TTL    LDA   TITLE,X
        BEQ   :TTLDN
        STA   SCREEN,X
        INX
        BNE   :TTL
:TTLDN
        LDA   #$00
        STA   PASSCNT
        STA   FAILCNT

        ; ====================================================================
        ; M01: Init SCC Ch B @ 19,200 8N1 (DTR=1) + USR HST compound init
        ; ====================================================================
        JSR   INIT_SCC_19200

        ; Send "AT&FB0X6&A3&C1&D2&M4&H1&K1&B1&R2E0S12=2\r" (draining E1 echo full-duplex)
        LDX   #$00
:S1     LDA   STR_INIT,X
        BEQ   :S1D
        JSR   SCC_PUTC_DRAIN
        INX
        BNE   :S1
:S1D
        ; Wait for "OK" line (skipping any trailing echoed byte before CR)
:W1OK   JSR   WAIT_NONEMPTY_LINE
        BCS   :F01
        LDA   RXLINE+0
        CMP   #'O'
        BNE   :W1OK
        LDA   RXLINE+1
        CMP   #'K'
        BNE   :F01

        ; Check RR0: CTS (bit 5 = $20) == 1, DCD (bit 3 = $08) == 0 (&C1 offline!)
        LDA   SCCB_CTRL
        AND   #$28
        CMP   #$20
        BNE   :F01
        LDX   #$01
        JSR   MARK_PASS
        JMP   M02
:F01    LDX   #$01
        JSR   MARK_FAIL

        ; ====================================================================
        ; M02: ATI3 -> "USRobotics Courier HST Dual Standard" + "OK"
        ; ====================================================================
M02     LDX   #$00
:S2     LDA   STR_ATI3,X
        BEQ   :S2D
        JSR   SCC_PUTC
        INX
        BNE   :S2
:S2D    JSR   WAIT_NONEMPTY_LINE
        BCS   :F02
        LDA   RXLINE+0
        CMP   #'U'
        BNE   :F02
        LDA   RXLINE+1
        CMP   #'S'
        BNE   :F02
        LDA   RXLINE+2
        CMP   #'R'
        BNE   :F02
        LDA   RXLINE+19
        CMP   #'H'
        BNE   :F02
        LDA   RXLINE+20
        CMP   #'S'
        BNE   :F02
        LDA   RXLINE+21
        CMP   #'T'
        BNE   :F02
        ; Consume trailing "OK"
        JSR   WAIT_NONEMPTY_LINE
        BCS   :F02
        LDA   RXLINE+0
        CMP   #'O'
        BNE   :F02
        LDX   #$02
        JSR   MARK_PASS
        JMP   M03
:F02    LDX   #$02
        JSR   MARK_FAIL

        ; ====================================================================
        ; M03: Auto-baud switch to 57,600 bps (WR14=0 direct RTxC /64) +
        ;      digit-only asterisk IP dial: ATDT 127*000*000*001*16502
        ; ====================================================================
M03     JSR   SWITCH_SCC_57600

        LDX   #$00
:S3     LDA   STR_DIAL_IP,X
        BEQ   :S3D
        JSR   SCC_PUTC
        INX
        BNE   :S3
:S3D    JSR   WAIT_NONEMPTY_LINE
        BCS   :F03
        ; Expect "CONNECT 57600/ARQ"
        LDA   RXLINE+0
        CMP   #'C'
        BNE   :F03
        LDA   RXLINE+8
        CMP   #'5'
        BNE   :F03
        LDA   RXLINE+9
        CMP   #'7'
        BNE   :F03
        LDA   RXLINE+13
        CMP   #'/'
        BNE   :F03
        LDA   RXLINE+14
        CMP   #'A'
        BNE   :F03
        ; Verify RR0 DCD (bit 3) is NOW 1!
        LDA   SCCB_CTRL
        AND   #$08
        BEQ   :F03
        LDX   #$03
        JSR   MARK_PASS
        JMP   M04
:F03    LDX   #$03
        JSR   MARK_FAIL

        ; ====================================================================
        ; M04: RFC 854 Telnet IAC stripping + ZModem 0xFF binary roundtrip
        ;      Server sends Telnet IACs + "BBS:", $FF, "!"
        ;      We send "Z", $FF, "K" -> Server verifies $FF $FF and replies "OKZ\r\n"
        ; ====================================================================
M04     JSR   SCC_GETC
        BCS   :F04
        CMP   #$0A             ; skip trailing LF of "CONNECT 57600/ARQ\r\n"
        BEQ   M04
        CMP   #'B'
        BNE   :F04
        JSR   SCC_GETC
        BCS   :F04
        CMP   #'B'
        BNE   :F04
        JSR   SCC_GETC
        BCS   :F04
        CMP   #'S'
        BNE   :F04
        JSR   SCC_GETC
        BCS   :F04
        CMP   #':'
        BNE   :F04
        JSR   SCC_GETC
        BCS   :F04
        CMP   #$FF             ; unescaped single $FF!
        BNE   :F04
        JSR   SCC_GETC
        BCS   :F04
        CMP   #'!'
        BNE   :F04

        LDA   #'Z'
        JSR   SCC_PUTC
        LDA   #$FF             ; must be escaped to $FF $FF by hayes_modem.sv!
        JSR   SCC_PUTC
        LDA   #'K'
        JSR   SCC_PUTC

        JSR   WAIT_NONEMPTY_LINE
        BCS   :F04
        LDA   RXLINE+0
        CMP   #'O'
        BNE   :F04
        LDA   RXLINE+1
        CMP   #'K'
        BNE   :F04
        LDA   RXLINE+2
        CMP   #'Z'
        BNE   :F04
        LDX   #$04
        JSR   MARK_PASS
        JMP   M05
:F04    LDX   #$04
        JSR   MARK_FAIL

        ; ====================================================================
        ; M05: Z8530 async External/Status DCD IRQ + &D2 DTR-drop hangup
        ; ====================================================================
M05     ; Enable DCD Ext/Status IRQ on Ch B: WR15=$08, WR0=$10 (reset ext), WR1=$01, WR9=$0A (MIE+NV)
        LDA   #$0F
        STA   SCCB_CTRL
        LDA   #$08             ; DCD IE
        STA   SCCB_CTRL
        LDA   #$10             ; Reset Ext/Status latches
        STA   SCCB_CTRL
        LDA   #$01
        STA   SCCB_CTRL
        LDA   #$01             ; Ext Int Enable
        STA   SCCB_CTRL
        LDA   #$09
        STA   SCCB_CTRL
        LDA   #$0A             ; MIE=1, NV=1, VIS=0
        STA   SCCB_CTRL

        ; Drop HSKo/DTR on IIgs (26LS30 inverted): WR5 = $EA (bit 7 = 1!)
        LDA   #$05
        STA   SCCB_CTRL
        LDA   #$EA
        STA   SCCB_CTRL

        ; Wait for "NO CARRIER"
        JSR   WAIT_NONEMPTY_LINE
        BCS   :F05
        LDA   RXLINE+0
        CMP   #'N'
        BNE   :F05
        LDA   RXLINE+3
        CMP   #'C'
        BNE   :F05

        ; Verify Ch A RR3 (Interrupt Pending register, reg 3 on Ch A!) bit 0 = Ch B Ext/Status IP!
        ; Or check Ch B RR2 modified vector ($02 = Ch B Ext/Status when WR2=$00, SH/SL=0 -> bits[3:1]=001 -> $02)!
        LDA   #$02
        STA   SCCB_CTRL
        LDA   SCCB_CTRL
        AND   #$0E
        CMP   #$02             ; 001 << 1 = Ch B External/Status Interrupt Pending!
        BNE   :F05

        ; Verify RR0 DCD == 0 now, then restore WR15=$00, reset Ext/Status IRQ, and restore HSKo/DTR (WR5=$6A)
        LDA   #$0F
        STA   SCCB_CTRL
        LDA   #$00
        STA   SCCB_CTRL
        LDA   #$10
        STA   SCCB_CTRL
        LDA   SCCB_CTRL
        AND   #$08
        BNE   :F05
        LDA   #$01
        STA   SCCB_CTRL
        LDA   #$00
        STA   SCCB_CTRL
        LDA   #$05
        STA   SCCB_CTRL
        LDA   #$6A             ; Restore HSKo/DTR asserted
        STA   SCCB_CTRL
        LDX   #$05
        JSR   MARK_PASS
        JMP   M06
:F05    LDA   #$05
        STA   SCCB_CTRL
        LDA   #$6A
        STA   SCCB_CTRL
        LDX   #$05
        JSR   MARK_FAIL

        ; ====================================================================
        ; M06: Speed-dial alias (ATDT 7 -> 007), +++ escape, ATO resume, +++ & ATH0
        ; ====================================================================
M06     LDX   #$00
:S6     LDA   STR_DIAL_ALIAS,X
        BEQ   :S6D
        JSR   SCC_PUTC
        INX
        BNE   :S6
:S6D    JSR   WAIT_NONEMPTY_LINE
        BCS   :F06A
        LDA   RXLINE+0
        CMP   #'C'             ; CONNECT 57600/ARQ
        BNE   :F06A

        ; Drain server greeting ("HI2\r\n")
        JSR   WAIT_NONEMPTY_LINE
        BCS   :F06A
        LDA   RXLINE+0
        CMP   #'H'
        BNE   :F06A
        BRA   :M06_CONT
:F06A   JMP   :F06
:M06_CONT

        ; Guard delay (>40 ms, S12=2 set in M01 = 40 ms!), send "+++", guard delay -> expect "OK"
        JSR   DELAY_60MS
        LDA   #'+'
        JSR   SCC_PUTC
        LDA   #'+'
        JSR   SCC_PUTC
        LDA   #'+'
        JSR   SCC_PUTC
        JSR   WAIT_NONEMPTY_LINE
        BCS   :F06
        LDA   RXLINE+0
        CMP   #'O'
        BNE   :F06
        ; DCD must STILL be 1 in Online Command Mode!
        LDA   SCCB_CTRL
        AND   #$08
        BEQ   :F06

        ; Resume online with "ATO\r" -> expect "CONNECT 57600/ARQ"
        LDX   #$00
:SO6    LDA   STR_ATO,X
        BEQ   :SO6D
        JSR   SCC_PUTC
        INX
        BNE   :SO6
:SO6D   JSR   WAIT_NONEMPTY_LINE
        BCS   :F06
        LDA   RXLINE+0
        CMP   #'C'
        BNE   :F06

        ; Escape with +++ again and hangup cleanly with "ATH0\r"
        JSR   DELAY_60MS
        LDA   #'+'
        JSR   SCC_PUTC
        LDA   #'+'
        JSR   SCC_PUTC
        LDA   #'+'
        JSR   SCC_PUTC
        JSR   WAIT_NONEMPTY_LINE
        BCS   :F06
        LDX   #$00
:SH6    LDA   STR_ATH0,X
        BEQ   :SH6D
        JSR   SCC_PUTC
        INX
        BNE   :SH6
:SH6D   JSR   WAIT_NONEMPTY_LINE
        BCS   :F06
        LDA   RXLINE+0
        CMP   #'O'
        BNE   :F06
        LDA   SCCB_CTRL
        AND   #$08
        BNE   :F06
        LDX   #$06
        JSR   MARK_PASS
        JMP   M07
:F06    LDX   #$06
        JSR   MARK_FAIL

        ; ====================================================================
        ; M07: Incoming Call on --modem-port 16503 -> RING -> ATA -> buffered "INCOMING!"
        ; ====================================================================
M07     JSR   WAIT_NONEMPTY_LINE
        BCS   :F07
        LDA   RXLINE+0
        CMP   #'R'             ; RING
        BNE   :F07
        LDA   RXLINE+1
        CMP   #'I'
        BNE   :F07
        ; DCD still 0 while ringing
        LDA   SCCB_CTRL
        AND   #$08
        BNE   :F07

        ; Answer with "ATA\r"
        LDX   #$00
:SA7    LDA   STR_ATA,X
        BEQ   :SA7D
        JSR   SCC_PUTC
        INX
        BNE   :SA7
:SA7D   JSR   WAIT_NONEMPTY_LINE
        BCS   :F07
        LDA   RXLINE+0
        CMP   #'C'             ; CONNECT 57600/ARQ
        BNE   :F07

        ; Immediately read buffered line "INCOMING!" sent by caller during RING!
        JSR   WAIT_NONEMPTY_LINE
        BCS   :F07
        LDA   RXLINE+0
        CMP   #'I'
        BNE   :F07
        LDA   RXLINE+1
        CMP   #'N'
        BNE   :F07
        LDA   RXLINE+8
        CMP   #'!'
        BNE   :F07
        LDA   #'@'
        JSR   SCC_PUTC         ; reply '@' to incoming caller!
        LDX   #$07
        JSR   MARK_PASS
        JMP   SUMMARY
:F07    LDX   #$07
        JSR   MARK_FAIL

SUMMARY
        LDA   FAILCNT
        BNE   :SFAIL
        LDX   #$00
:SP     LDA   MSG_PASS,X
        BEQ   DONE
        STA   $0700,X
        INX
        BNE   :SP
:SFAIL  LDX   #$00
:SF     LDA   MSG_FAIL,X
        BEQ   DONE
        STA   $0700,X
        INX
        BNE   :SF
DONE    JMP   DONE

; ============================================================================
; SCC Helpers
; ============================================================================
INIT_SCC_19200
        LDA   #$09
        STA   SCCA_CTRL
        LDA   #$C0             ; Hardware reset
        STA   SCCA_CTRL
        LDY   #$40
:RD     DEY
        BNE   :RD

        LDA   #$04
        STA   SCCB_CTRL
        LDA   #$44             ; x16 clock, 8N1
        STA   SCCB_CTRL

        LDA   #$0B
        STA   SCCB_CTRL
        LDA   #$50             ; RxC = BRG, TxC = BRG
        STA   SCCB_CTRL

        LDA   #$0C
        STA   SCCB_CTRL
        LDA   #$04             ; WR12 = 4 -> 19,200 baud
        STA   SCCB_CTRL

        LDA   #$0D
        STA   SCCB_CTRL
        LDA   #$00
        STA   SCCB_CTRL

        LDA   #$0E
        STA   SCCB_CTRL
        LDA   #$01             ; Enable BRG
        STA   SCCB_CTRL

        LDA   #$03
        STA   SCCB_CTRL
        LDA   #$C1             ; RX 8 bits, RX enable
        STA   SCCB_CTRL

        LDA   #$05
        STA   SCCB_CTRL
        LDA   #$6A             ; HSKo/DTR asserted (WR5[7]=0 on IIgs), TX 8 bits, TX enable, RTS=1
        STA   SCCB_CTRL
        RTS

; ProTERM 3.1 high-speed direct 3.6864 MHz RTxC /64 = 57,600 bps mode!
SWITCH_SCC_57600
        LDA   #$0E
        STA   SCCB_CTRL
        LDA   #$00             ; Disable BRG
        STA   SCCB_CTRL

        LDA   #$0B
        STA   SCCB_CTRL
        LDA   #$00             ; RxC = RTxC, TxC = RTxC
        STA   SCCB_CTRL

        LDA   #$04
        STA   SCCB_CTRL
        LDA   #$C4             ; x64 clock (3.6864 MHz / 64 = 57,600), 8N1
        STA   SCCB_CTRL
        RTS

SCC_PUTC_DRAIN
        PHA
:WTXD   LDA   SCCB_CTRL
        LSR
        BCC   :NRXD
        BIT   SCCB_DATA        ; drain full-duplex command echo while transmitting
:NRXD   LDA   SCCB_CTRL
        AND   #$04
        BEQ   :WTXD
        PLA
        STA   SCCB_DATA
        RTS

SCC_PUTC
        PHA
:WTX    LDA   SCCB_CTRL
        AND   #$04             ; RR0[2] = Tx Buffer Empty
        BEQ   :WTX
        PLA
        STA   SCCB_DATA
        RTS

; Returns C=0 + byte in A, or C=1 on timeout (~1.5s)
SCC_GETC
        PHX
        PHY
        LDA   #$14
        STA   TMO_HI
        LDX   #$00
        LDY   #$00
:WRX    LDA   SCCB_CTRL
        AND   #$01             ; RR0[0] = Rx Char Available
        BNE   :GOT
        INY
        BNE   :WRX
        INX
        BNE   :WRX
        DEC   TMO_HI
        BNE   :WRX
        PLY
        PLX
        SEC
        RTS
:GOT    LDA   SCCB_DATA
        PLY
        PLX
        CLC
        RTS

; Read non-empty CR/LF-delimited line into RXLINE (NUL-terminated); C=1 on timeout
WAIT_NONEMPTY_LINE
:AGN    LDY   #$00
:LP     STY   LINE_IDX
        JSR   SCC_GETC
        BCS   :TMO
        LDY   LINE_IDX
        CMP   #$0D
        BEQ   :EOL
        CMP   #$0A
        BEQ   :EOL
        CPY   #$3E
        BCS   :LP
        STA   RXLINE,Y
        INY
        JMP   :LP
:EOL    CPY   #$00
        BEQ   :AGN
        LDA   #$00
        STA   RXLINE,Y
        CLC
        RTS
:TMO    SEC
        RTS

; ~60 ms delay (4 VBL transitions via $C019 bit 7)
DELAY_60MS
        LDX   #$05
:VL1    BIT   $C019
        BPL   :VL1
:VL2    BIT   $C019
        BMI   :VL2
        DEX
        BNE   :VL1
        RTS

MARK_PASS
        INC   PASSCNT
        LDA   #'P'+$80
        JMP   SHOW_M
MARK_FAIL
        INC   FAILCNT
        LDA   #'F'+$80
SHOW_M
        PHA
        DEX
        CPX   #$06
        BCC   :R2
        TXA
        SEC
        SBC   #$06
        ASL
        STA   TMP
        ASL
        CLC
        ADC   TMP
        TAY
        INX
        LDA   #'M'+$80
        STA   $0580+0,Y
        LDA   #$B0
        STA   $0580+1,Y
        TXA
        CLC
        ADC   #$B0
        STA   $0580+2,Y
        LDA   #':'+$80
        STA   $0580+3,Y
        PLA
        STA   $0580+4,Y
        RTS
:R2     TXA
        ASL
        STA   TMP
        ASL
        CLC
        ADC   TMP              ; * 6
        TAY
        INX
        LDA   #'M'+$80
        STA   $0500+0,Y
        LDA   #$B0
        STA   $0500+1,Y
        TXA
        CLC
        ADC   #$B0
        STA   $0500+2,Y
        LDA   #':'+$80
        STA   $0500+3,Y
        PLA
        STA   $0500+4,Y
        RTS

TITLE          ASC "USR COURIER HST TELNET MODEM TEST"
               DFB $00
MSG_PASS       ASC "ALL 7 USR HST MODEM TESTS PASSED!"
               DFB $00
MSG_FAIL       ASC "MODEM TEST FAILURE DETECTED"
               DFB $00

STR_INIT       DFB 'A','T','&','F','B','0','X','6','&','A','3','&','C','1','&','D','2','&','M','4','&','H','1','&','K','1','&','B','1','&','R','2','E','0','S','1','2','=','2',$0D,$00
STR_ATI3       DFB 'A','T','I','3',$0D,$00
STR_DIAL_IP    DFB 'A','T','D','T',' ','1','2','7','*','0','0','0','*','0','0','0','*','0','0','1','*','1','6','5','0','2',$0D,$00
STR_DIAL_ALIAS DFB 'A','T','D','T',' ','7',$0D,$00
STR_ATO        DFB 'A','T','O',$0D,$00
STR_ATH0       DFB 'A','T','H','0',$0D,$00
STR_ATA        DFB 'A','T','A',$0D,$00

PASSCNT  DFB $00
FAILCNT  DFB $00
TMP      DFB $00
TMO_HI   DFB $00
LINE_IDX DFB $00
