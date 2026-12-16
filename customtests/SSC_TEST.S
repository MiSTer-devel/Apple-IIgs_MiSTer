;
; SSC_TEST.S - Full-System Slot 2 Apple Super Serial Card + USR HST Modem Test
;
; Runs on 65C816 against Slot 2 Super Serial Card ($C0A0-$C0AF, $E0:C0A8-$C0AB,
; $C200-$C2FF) wired to rtl/hayes_modem.sv + live POSIX TCP sockets
; (--serial-port ssc-turbo --modem-port 16513) against a local Python Telnet
; BBS harness on 127.0.0.1:16512.
;
; Tests:
;   S01: Out-of-box $C0A1/$C0A2 DIP switches, $C0AF->$C0AB mirror & 24-bit
;        bank-$E0 ($E0:C0A8-$C0AB) access even with SLTROMSEL[2]=0!
;   S02: SLTROMSEL[2]=1 ($C02D) Slot 2 ROM decode, Pascal 1.1 SSC ID bytes
;        ($C205=$38,$C207=$18,$C20B=$01,$C20C=$31) & live Pascal 1.1 INIT/STATUS calls
;   S03: Real 65C816 CLI + IIgs ROM -> ProDOS MLI ALLOC_INTERRUPT ($40) ISR
;        reading $E0:C0A9/$E0:C0A8 + USR HST init @ 57.6K Turbo (4'hF)
;   S04: ProTERM 3.1 57.6K index ($C0AB=$10 -> 4'h0) + ATDT 127*000*000*001*16512
;        -> "CONNECT 57600/ARQ" via 65C816 hardware IRQs & 6551 /DCD=0
;   S05: Live TCP RFC 854 Telnet IAC stripping + ZModem 0xFF roundtrip +
;        simultaneous &R2 software RTS flow-off ($C0AA=$01) without dropping carrier
;   S06: ProTERM Open-Apple+H &D2 DTR drop ($C0AA=$08, keeping RTS=10) ->
;        "NO CARRIER" & 6551 /DCD=1
;   S07: BBS &D2 DTR=0 line busy-out rejects incoming TCP call on 16513;
;        raising DTR=1 ($C0AA=$09) accepts next RING -> ATA -> buffered payload
;
        ORG   $2000
        TYP   $FF
        DSK   SSCTEST.SYSTEM

SCREEN    EQU $0400
SSC_SW1   EQU $C0A1
SSC_SW2   EQU $C0A2
SSC_DATA  EQU $C0A8
SSC_STAT  EQU $C0A9
SSC_CMD   EQU $C0AA
SSC_CTRL  EQU $C0AB
SSC_MIRR  EQU $C0AF

RXLINE    EQU $6000
RINGBUF   EQU $6100

START
        SEI
        SEC
        XCE

        LDA   #$00
        STA   RING_R
        STA   RING_W
        STA   IRQ_HITS
        STA   PASSCNT
        STA   FAILCNT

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

        ; ====================================================================
        ; S01: Out-of-box $C0A1/$C0A2 DIP SW, mirror & $E0:C0Ax with SLTROMSEL[2]=0
        ; ====================================================================
        LDA   $C02D
        AND   #$FB             ; Force SLTROMSEL[2] = 0 (IIgs default Modem Port)
        STA   $C02D

        LDA   SSC_SW1
        CMP   #$F7
        BNE   :F01
        LDA   SSC_SW2
        CMP   #$FA
        BNE   :F01

        LDA   #$1E
        STA   SSC_MIRR         ; $C0AF mirror -> $C0AB
        LDA   >$E0C0AB         ; Read back via 24-bit bank $E0!
        CMP   #$1E
        BNE   :F01

        LDX   #$01
        JSR   MARK_PASS
        JMP   S02
:F01    LDX   #$01
        JSR   MARK_FAIL

        ; ====================================================================
        ; S02: SLTROMSEL[2]=1 -> Slot 2 Pascal 1.1 ROM ID & INIT/STATUS calls
        ; ====================================================================
S02     STA   $C006            ; INTCXROM off (slot ROMs visible)
        LDA   $C02D
        ORA   #$04             ; SLTROMSEL[2] = 1 (Slot 2 = Your Card)
        STA   $C02D

        LDA   $C205
        CMP   #$38
        BNE   :F02
        LDA   $C207
        CMP   #$18
        BNE   :F02
        LDA   $C20B
        CMP   #$01
        BNE   :F02
        LDA   $C20C
        CMP   #$31
        BNE   :F02

        ; Patch and invoke Pascal 1.1 INIT ($C200 + [$C20D]) with X=$C2, Y=$20
        LDA   $C20D
        STA   :PINIT+1
        LDA   $C20F
        STA   PWRITE_JSR+1
        LDA   $C210
        STA   :PSTAT+1

        LDX   #$C2
        LDY   #$20
:PINIT  JSR   $C200
        BCS   :F02
        CPX   #$00
        BNE   :F02
        ; INIT must have loaded $1F (19,200 8N1 from SW1) into $C0AB and $0B into $C0AA
        LDA   SSC_CTRL
        CMP   #$1F
        BNE   :F02
        LDA   SSC_CMD
        CMP   #$0B
        BNE   :F02

        ; Call Pascal 1.1 STATUS with A=0 (ready for output?) -> must return SEC (ready!)
        LDA   #$00
        LDX   #$C2
        LDY   #$20
:PSTAT  JSR   $C200
        BCC   :F02

        LDX   #$02
        JSR   MARK_PASS
        JMP   S03
:F02    LDX   #$02
        JSR   MARK_FAIL

        ; ====================================================================
        ; S03: Register ProDOS 8 ALLOC_INTERRUPT ($40) ISR + CLI + USR HST init
        ; ====================================================================
S03     JSR   $BF00
        DFB   $40              ; ProDOS MLI ALLOC_INTERRUPT
        DA    ALLOC_PARMS
        BCS   :F03

        ; Enable 6551 RX/Status IRQs + DTR=1 + RTS active low ($C0AA = $09, ProTERM mode)
        LDA   SSC_DATA
        LDA   SSC_STAT
        LDA   #$09
        STA   SSC_CMD
        CLI                    ; Enable live 65C816 hardware interrupts!

        LDX   #$00
:SI3    LDA   STR_INIT,X
        BEQ   :SI3D
        JSR   PASCAL_PUTC
        INX
        BNE   :SI3
:SI3D
:W3OK   JSR   WAIT_NONEMPTY_LINE
        BCS   :F03
        LDA   RXLINE+0
        CMP   #'O'
        BNE   :W3OK
        LDA   RXLINE+1
        CMP   #'K'
        BNE   :F03

        ; Verify real hardware IRQs actually ran our $E0:C0A9/$E0:C0A8 ISR!
        LDA   IRQ_HITS
        BEQ   :F03
        ; Verify offline &C1 -> 6551 Status[5] (/DCD) == 1 (no carrier) & Status[6] (/DSR) == 0
        LDA   SSC_STAT
        AND   #$60
        CMP   #$20
        BNE   :F03

        LDX   #$03
        JSR   MARK_PASS
        JMP   S04
:F03    LDX   #$03
        JSR   MARK_FAIL

        ; ====================================================================
        ; S04: ProTERM 3.1 57.6K setting ($C0AB = $10 -> 4'h0) + ATDT live TCP
        ; ====================================================================
S04     LDA   #$10             ; 8N1, baud nibble 4'h0 (ProTERM 57.6K index!)
        STA   SSC_CTRL

        LDX   #$00
:S4     LDA   STR_DIAL_IP,X
        BEQ   :S4D
        JSR   SSC_PUTC
        INX
        BNE   :S4
:S4D    JSR   WAIT_NONEMPTY_LINE
        BCS   :F04
        ; Expect "CONNECT 57600/ARQ"
        LDA   RXLINE+0
        CMP   #'C'
        BNE   :F04
        LDA   RXLINE+8
        CMP   #'5'
        BNE   :F04
        LDA   RXLINE+9
        CMP   #'7'
        BNE   :F04
        LDA   RXLINE+13
        CMP   #'/'
        BNE   :F04
        ; Verify online 6551 Status[5] (/DCD) is NOW 0 (carrier detected!)
        LDA   SSC_STAT
        AND   #$20
        BNE   :F04

        LDX   #$04
        JSR   MARK_PASS
        JMP   S05
:F04    LDX   #$04
        JSR   MARK_FAIL

        ; ====================================================================
        ; S05: Live TCP Telnet IAC + ZModem 0xFF + simultaneous &R2 RTS flow-off
        ; ====================================================================
S05     ; Toggle software RTS OFF ($C0AA = $01: DTR=1, RTS=00) briefly while online:
        ; must NOT drop carrier under &R2 + &D2!
        LDA   #$01
        STA   SSC_CMD
        JSR   DELAY_30MS
        LDA   SSC_STAT
        AND   #$20             ; /DCD must still be 0 (connected!)
        BNE   :F05
        ; Re-enable software RTS ($C0AA = $09: DTR=1, RTS=10)
        LDA   #$09
        STA   SSC_CMD

:G5     JSR   RING_GETC
        BCS   :F05
        CMP   #$0A
        BEQ   :G5
        CMP   #'B'
        BNE   :F05
        JSR   RING_GETC
        BCS   :F05
        CMP   #'B'
        BNE   :F05
        JSR   RING_GETC
        BCS   :F05
        CMP   #'S'
        BNE   :F05
        JSR   RING_GETC
        BCS   :F05
        CMP   #':'
        BNE   :F05
        JSR   RING_GETC
        BCS   :F05
        CMP   #$FF
        BNE   :F05
        JSR   RING_GETC
        BCS   :F05
        CMP   #'!'
        BNE   :F05

        LDA   #'Z'
        JSR   SSC_PUTC
        LDA   #$FF
        JSR   SSC_PUTC
        LDA   #'K'
        JSR   SSC_PUTC

        JSR   WAIT_NONEMPTY_LINE
        BCS   :F05
        LDA   RXLINE+0
        CMP   #'O'
        BNE   :F05
        LDA   RXLINE+1
        CMP   #'K'
        BNE   :F05
        LDA   RXLINE+2
        CMP   #'Z'
        BNE   :F05

        ; Verify zero 6551 OVRN errors
        LDA   SSC_STAT
        AND   #$04
        BNE   :F05

        LDX   #$05
        JSR   MARK_PASS
        JMP   S06
:F05    LDX   #$05
        JSR   MARK_FAIL

        ; ====================================================================
        ; S06: ProTERM Open-Apple+H &D2 DTR drop ($C0AA = $08: DTR=0, RTS=10)
        ; ====================================================================
S06     LDA   #$08             ; Drop DTR=0 while keeping RTS=10!
        STA   SSC_CMD

        ;Note: with DTR=0, 6551 disables RX IRQs, so poll $C0A9/$C0A8 or re-assert
        ; DTR after 30ms (exact ProTERM Open-Apple+H pulse!) to catch NO CARRIER via ISR!
        JSR   DELAY_30MS
        ; Verify /DCD is now 1 (carrier dropped!)
        LDA   SSC_STAT
        AND   #$20
        BEQ   :F06

        ; Drain any bytes already arrived while DTR was 0, keeping DTR=0 for S07 busy-out test!
:DRN6   LDA   SSC_STAT
        AND   #$08
        BEQ   :S6OK
        LDA   SSC_DATA
        JMP   :DRN6
:S6OK   LDX   #$06
        JSR   MARK_PASS
        JMP   S07
:F06    LDX   #$06
        JSR   MARK_FAIL

        ; ====================================================================
        ; S07: BBS &D2 DTR=0 Busy-Out -> raise DTR=1 -> RING -> ATA -> payload
        ; ====================================================================
S07     ; Keep DTR=0 ($C0AA=$08) for ~300 ms (18 VBLs) so S06's DTR hold finishes
        ; AND 1st incoming caller on 16513 is accepted + busy-out rejected!
        LDX   #18
:W7BSY  BIT   $C019
        BPL   :W7BSY
:W7BS2  BIT   $C019
        BMI   :W7BS2
        DEX
        BNE   :W7BSY

        ; Confirm no RING arrived while DTR=0!
        LDA   SSC_STAT
        AND   #$08
        BNE   :F07

        ; Now raise BBS DTR=1 ($C0AA = $09) to open the phone line for callers!
        SEI
        LDA   RING_W
        STA   RING_R
        LDA   #$09
        STA   SSC_CMD
        CLI

        ; Wait for "RING" from 2nd incoming TCP call on port 16513!
:W7RNG  JSR   WAIT_NONEMPTY_LINE
        BCS   :F07
        LDA   RXLINE+0
        CMP   #'R'
        BNE   :W7RNG
        LDA   RXLINE+1
        CMP   #'I'
        BNE   :F07

        ; Answer with "ATA\r"
        LDX   #$00
:SA7    LDA   STR_ATA,X
        BEQ   :SA7D
        JSR   SSC_PUTC
        INX
        BNE   :SA7
:SA7D   JSR   WAIT_NONEMPTY_LINE
        BCS   :F07
        LDA   RXLINE+0
        CMP   #'C'
        BNE   :F07

        ; Next line is incoming caller payload "HELLO_SSC"
        JSR   WAIT_NONEMPTY_LINE
        BCS   :F07
        LDA   RXLINE+0
        CMP   #'H'
        BNE   :F07
        LDA   RXLINE+6
        CMP   #'S'
        BNE   :F07
        LDA   RXLINE+8
        CMP   #'C'
        BNE   :F07

        LDX   #$07
        JSR   MARK_PASS
        JMP   FINISH
:F07    LDX   #$07
        JSR   MARK_FAIL

FINISH
        SEI
        LDA   FAILCNT
        BNE   :BAD
        LDX   #$00
:LP1    LDA   MSG_PASS,X
        BEQ   :HALT
        STA   $0680,X
        INX
        BNE   :LP1
:BAD    LDX   #$00
:LP2    LDA   MSG_FAIL,X
        BEQ   :HALT
        STA   $0680,X
        INX
        BNE   :LP2
:HALT   JMP   :HALT

; ============================================================================
; ProDOS 8 MLI ALLOC_INTERRUPT ($40) ISR — uses ProTERM 3.1 $E0:C0A9/$E0:C0A8!
; ============================================================================
ALLOC_PARMS
        DFB   $02
        DFB   $00
        DA    SSC_ISR

SSC_ISR
        CLD
        PHX
        LDA   >$E0C0A9
        AND   #$88
        BEQ   :NOT_OURS
        AND   #$08
        BEQ   :CLAIMED
        LDA   >$E0C0A8
        LDX   RING_W
        STA   RINGBUF,X
        INC   RING_W
        INC   IRQ_HITS
:CLAIMED
        PLX
        CLC
        RTS
:NOT_OURS
        PLX
        SEC
        RTS

; ============================================================================
; Helpers
; ============================================================================
PASCAL_PUTC
        PHX
        PHY
        LDX   #$C2
        LDY   #$20
PWRITE_JSR
        JSR   $C200
        PLY
        PLX
        RTS

SSC_PUTC
        PHA
:WTX    LDA   SSC_STAT
        AND   #$10
        BEQ   :WTX
        PLA
        STA   SSC_DATA
        RTS

RING_GETC
        PHX
        PHY
        LDA   #$20
        STA   TMO_HI
        LDY   #$00
        LDX   #$00
:LP     LDA   RING_R
        CMP   RING_W
        BNE   :GOT
        INX
        BNE   :LP
        INY
        BNE   :LP
        DEC   TMO_HI
        BNE   :LP
        PLY
        PLX
        SEC
        RTS
:GOT    TAX
        LDA   RINGBUF,X
        INC   RING_R
        PLY
        PLX
        CLC
        RTS

WAIT_NONEMPTY_LINE
:AGN    LDY   #$00
:CH     JSR   RING_GETC
        BCS   :ERR
        CMP   #$0A
        BEQ   :CH
        CMP   #$0D
        BEQ   :EOL
        CPY   #$3E
        BCS   :CH
        STA   RXLINE,Y
        INY
        JMP   :CH
:EOL    CPY   #$00
        BEQ   :AGN
        LDA   #$00
        STA   RXLINE,Y
        CLC
        RTS
:ERR    SEC
        RTS

DELAY_30MS
        PHX
        LDX   #$03
:VL1    BIT   $C019
        BPL   :VL1
:VL2    BIT   $C019
        BMI   :VL2
        DEX
        BNE   :VL1
        PLX
        RTS

MARK_PASS
        INC   PASSCNT
        LDA   #'P'+$80
        JMP   SHOW_S
MARK_FAIL
        INC   FAILCNT
        LDA   #'F'+$80
SHOW_S
        PHA
        DEX
        CPX   #$06
        BCC   :R1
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
        LDA   #'S'+$80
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
:R1     TXA
        ASL
        STA   TMP
        ASL
        CLC
        ADC   TMP
        TAY
        INX
        LDA   #'S'+$80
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

TITLE       ASC "SLOT 2 SUPER SERIAL + USR HST TEST"
            DFB $00
MSG_PASS    ASC "ALL 7 SUPER SERIAL CARD TESTS PASSED!"
            DFB $00
MSG_FAIL    ASC "SUPER SERIAL TEST FAILURE DETECTED"
            DFB $00

STR_INIT    DFB 'A','T','&','F','B','0','X','6','&','A','3','&','C','1','&','D','2','&','H','1','&','R','2','&','B','1','E','0','S','1','2','=','2',$0D,$00
STR_DIAL_IP DFB 'A','T','D','T',' ','1','2','7','*','0','0','0','*','0','0','0','*','0','0','1','*','1','6','5','1','2',$0D,$00
STR_ATA     DFB 'A','T','A',$0D,$00

PASSCNT  DFB $00
FAILCNT  DFB $00
IRQ_HITS DFB $00
RING_R   DFB $00
RING_W   DFB $00
TMP      DFB $00
TMO_HI   DFB $00
