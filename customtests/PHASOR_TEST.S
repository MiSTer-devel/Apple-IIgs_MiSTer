;
; PHASOR_TEST.S - Full-System Slot 4 Phasor 12-Voice + SSI-263 Hardware Test
;
; Runs on 65C816 against Slot 4 Applied Engineering / ReActiveMicro Phasor
; (--phasor) at both native 2.8 MHz and accelerated 14.32 MHz (--speed 4).
;
; Tests:
;   S01: Slot 4 decode ($C02D[4]=1, $C006), R6522 pull-ups ($FF), IER=$80,
;        free-running T1C/T2C & 24-bit bank $E0 ($E0:C400-$E0:C4FF) access
;   S02: PH1 GAL mode register ($C0C8 MB, $C0CD Phasor Native with $C40x float
;        + $C49x broadcast write & bitwise-OR read, $C0CF Echo+, $C0C5 OR-rule)
;   S03: All 4x GI AY-3-8913 masks (R7=$3F, R14=$0E, R15=$0F), GH#1192 Seq F
;        dual-AY bitwise-OR read ($22|$11=$33), and ORB[2]=0 dual-AY reset
;   S04: Real 65C816 CLI + ProDOS ALLOC_INTERRUPT ($40) hardware /IRQ from
;        VIA1 T1, VIA2 T2, and unmapped VIA1 T1 while in Echo+ mode ($C0CF)
;   S05: SSI-263 speech in Mockingboard mode: phoneme playback -> VIA2.CA1
;        negative-edge IFR[1] IRQ + 1 MHz STA $C440,X Willy Byte false-read
;   S06: SSI-263 speech in Phasor Native mode: $C440/$C460 bit-7 D7 readback,
;        R3(CTL=0)/R4 non-clear, DR=00 (D7=1, /IRQ=0), & live direct /IRQ ISR
;   S07: Dual SSI-263AP Socket 2 ($C420 -> VIA1.CA1 in MB mode & direct /IRQ in
;        Phasor Native mode) + $C460 dual-socket broadcast & D7 OR-readback
;   S08: Votrax SC-01A compatibility on VIA1 ORB ($C400, PCR=$B0 -> VIA1.CB1
;        live 65C816 /IRQ, DDRB=$BF pull-up & one-shot completion)
;
        ORG   $2000
        TYP   $FF
        DSK   PHASTEST.SYSTEM

SCREEN    EQU $0400

PH_MB     EQU $C0C8
PH_P5     EQU $C0C5
PH_PHASOR EQU $C0CD
PH_ECHO   EQU $C0CF

VIA1_MB   EQU $C400
VIA1_PH   EQU $C410
VIA2_BASE EQU $C480
VIA_BOTH  EQU $C490
SSI2_BASE EQU $C420
SSI_BASE  EQU $C440
SSI_MIRR  EQU $C460

START
        SEI
        SEC
        XCE

        LDA   #$00
        STA   PASSCNT
        STA   FAILCNT
        STA   IRQ_VIA1
        STA   IRQ_VIA2
        STA   IRQ_SSI
        STA   IRQ_SSI2
        STA   IRQ_MB_V1
        STA   SSI_ISR_EN
        STA   MB_V1_EN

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

        ; Enable external Slot 4 ($C400-$C4FF)
        STA   $C006            ; INTCXROM off
        LDA   $C02D
        ORA   #$10             ; SLTROMSEL[4] = 1 (Slot 4 = Your Card)
        STA   $C02D

        ; ====================================================================
        ; S01: R6522 Reset State, Pull-Ups, Free-Running T1/T2 & $E0:C4xx
        ; ====================================================================
        LDA   PH_MB            ; Ensure Mockingboard mode
        LDA   #$00
        STA   VIA1_MB+2        ; DDRB = 0
        STA   VIA1_MB+3        ; DDRA = 0
        LDA   #$7F
        STA   VIA1_MB+$E       ; Clear all IER
        STA   VIA1_MB+$D       ; Clear all IFR
        STA   VIA2_BASE+$E
        STA   VIA2_BASE+$D

        LDA   VIA1_MB+0        ; IRB pull-ups -> $FF
        CMP   #$FF
        BNE   :F01
        LDA   VIA1_MB+1        ; IRA pull-ups -> $FF
        CMP   #$FF
        BNE   :F01
        LDA   VIA1_MB+$E       ; IER -> $80
        CMP   #$80
        BNE   :F01

        ; T2C_L must decrement continuously
        LDA   VIA1_MB+8
        NOP
        NOP
        CMP   VIA1_MB+8
        BEQ   :F01

        ; 24-bit bank $E0 access to VIA2 DDRB
        LDA   #$5A
        STA   VIA2_BASE+2
        LDA   >$E0C482
        CMP   #$5A
        BNE   :F01
        LDA   #$00
        STA   VIA2_BASE+2

        LDX   #$01
        JSR   MARK_PASS
        JMP   S02
:F01    LDX   #$01
        JSR   MARK_FAIL

        ; ====================================================================
        ; S02: PH1 GAL Mode Register, $C40x Float, Broadcast Write & OR-Read
        ; ====================================================================
S02     LDA   #$55
        STA   VIA1_MB+2        ; VIA1 DDRB = $55
        LDA   #$AA
        STA   VIA2_BASE+2      ; VIA2 DDRB = $AA

        LDA   PH_PHASOR        ; Switch to Phasor Native (3'b101)
        LDA   VIA1_MB+2        ; $C402 is now unmapped floating bus (!= $55)
        CMP   #$55
        BEQ   :F02
        LDA   VIA1_PH+2        ; $C412 = VIA1 DDRB = $55
        CMP   #$55
        BNE   :F02
        LDA   VIA2_BASE+2      ; $C482 = VIA2 DDRB = $AA
        CMP   #$AA
        BNE   :F02
        LDA   VIA_BOTH+2       ; $C492 = VIA1 | VIA2 = $55 | $AA = $FF
        CMP   #$FF
        BNE   :F02

        ; Broadcast write at $C493 -> writes both VIA1 & VIA2 DDRA
        LDA   #$3C
        STA   VIA_BOTH+3
        LDA   VIA1_PH+3
        CMP   #$3C
        BNE   :F02
        LDA   VIA2_BASE+3
        CMP   #$3C
        BNE   :F02

        ; Echo+ mode ($C0CF) & $C0C5 OR-rule (111 | 101 = 111 stays Echo+!)
        LDA   PH_ECHO
        LDA   VIA1_MB+2        ; Echo+ mirrors VIA2 ($AA) at $C402!
        CMP   #$AA
        BNE   :F02
        LDA   PH_P5            ; $C0C5 keeps Echo+ because bit 1 was already 1
        LDA   VIA1_MB+2
        CMP   #$AA
        BNE   :F02
        LDA   PH_PHASOR        ; $C0CD forces 3'b101 (Phasor Native)
        LDA   VIA1_PH+2
        CMP   #$55
        BNE   :F02

        LDX   #$02
        JSR   MARK_PASS
        JMP   S03
:F02    LDX   #$02
        JSR   MARK_FAIL

        ; ====================================================================
        ; S03: 4x GI AY-3-8913 Masks (R7=$3F,R14=$0E,R15=$0F) & GH#1192 Seq F
        ; ====================================================================
S03     LDA   PH_PHASOR
        LDA   #$1F
        STA   VIA1_PH+2        ; VIA1 DDRB = $1F
        STA   VIA2_BASE+2      ; VIA2 DDRB = $1F
        LDA   #$FF
        STA   VIA1_PH+3        ; DDRA = $FF
        STA   VIA2_BASE+3
        LDA   #$00
        STA   VIA1_PH+0        ; /RESET = 0 (resets AY1 & AY2)
        STA   VIA2_BASE+0      ; /RESET = 0 (resets AY3 & AY4)
        LDA   #$04
        STA   VIA1_PH+0        ; /RESET = 1, INACTIVE
        STA   VIA2_BASE+0

        ; Write $FF to AY1 R7, R14, R15 and verify GI AY-3-8913 masks
        LDY   #$08             ; CS1 (~PB4=1, ~PB3=0)
        LDA   #$07
        LDX   #$FF
        JSR   AY1_WR
        LDA   #$07
        JSR   AY1_RD
        CMP   #$3F
        BNE   :F03

        LDY   #$08
        LDA   #$0E
        LDX   #$FF
        JSR   AY1_WR
        LDA   #$0E
        JSR   AY1_RD
        CMP   #$0E
        BNE   :F03

        LDY   #$08
        LDA   #$0F
        LDX   #$FF
        JSR   AY1_WR
        LDA   #$0F
        JSR   AY1_RD
        CMP   #$0F
        BNE   :F03

        ; GH#1192 Sequence F on VIA1: AY2[R2]=$11, AY1[R2]=$22 -> CS2 LATCH R2 -> CS1 READ = $33!
        LDY   #$10             ; CS2
        LDA   #$02
        LDX   #$11
        JSR   AY1_WR

        LDY   #$08             ; CS1 (deselects AY2)
        LDA   #$02
        LDX   #$22
        JSR   AY1_WR

        ; Latch R2 with CS2 ($10): selects BOTH AY1 & AY2 and latches R2 in BOTH!
        LDA   #$FF
        STA   VIA1_PH+3
        LDA   #$02
        STA   VIA1_PH+1
        LDA   #$17             ; CS2 + /RST=1 + LATCH(3)
        STA   VIA1_PH+0
        LDA   #$14             ; CS2 + /RST=1 + INACT(0)
        STA   VIA1_PH+0

        ; Read with CS1 ($08) -> returns AY1[R2] | AY2[R2] = $22 | $11 = $33!
        LDA   #$00
        STA   VIA1_PH+3
        LDA   #$0D             ; CS1 + /RST=1 + READ(1)
        STA   VIA1_PH+0
        LDA   VIA1_PH+1
        LDX   #$0C             ; CS1 + /RST=1 + INACT(0)
        STX   VIA1_PH+0
        CMP   #$33
        BNE   :F03

        ; Verify AY4 on VIA2 also works independently
        LDY   #$10             ; CS2 on VIA2 = AY4
        LDA   #$00
        LDX   #$A5
        JSR   AY2_WR
        LDY   #$10
        LDA   #$00
        JSR   AY2_RD
        CMP   #$A5
        BNE   :F03

        LDX   #$03
        JSR   MARK_PASS
        JMP   S04
:F03    LDX   #$03
        JSR   MARK_FAIL

        ; ====================================================================
        ; S04: ProDOS ALLOC_INTERRUPT ($40) Live 65C816 VIA1/VIA2/Echo+ IRQs
        ; ====================================================================
S04     JSR   $BF00
        DFB   $40
        DA    ALLOC_PARMS
        BCS   :F04

        LDA   PH_MB
        LDA   #$00
        STA   VIA1_MB+$B       ; ACR = one-shot
        STA   VIA2_BASE+$B
        LDA   #$C0             ; Enable T1 IRQ on VIA1
        STA   VIA1_MB+$E
        LDA   #$A0             ; Enable T2 IRQ on VIA2
        STA   VIA2_BASE+$E

        LDA   #$40
        STA   VIA1_MB+4
        LDA   #$00
        STA   VIA1_MB+5        ; Arm VIA1 T1 ($0040)

        LDA   #$60
        STA   VIA2_BASE+8
        LDA   #$00
        STA   VIA2_BASE+9      ; Arm VIA2 T2 ($0060)

        CLI
        JSR   DELAY_2FRAMES
        SEI

        LDA   IRQ_VIA1
        CMP   #$01
        BNE   :F04
        LDA   IRQ_VIA2
        CMP   #$01
        BNE   :F04

        ; Unmapped VIA1 in Echo+ mode ($C0CF) must still fire /IRQ!
        LDA   PH_PHASOR
        LDA   #$50
        STA   VIA1_PH+4
        LDA   #$00
        STA   VIA1_PH+5        ; Arm VIA1 T1
        LDA   PH_ECHO          ; Switch to Echo+ (VIA1 unmapped!)
        CLI
        JSR   DELAY_2FRAMES
        SEI
        LDA   IRQ_VIA1
        CMP   #$02
        BNE   :F04

        LDA   PH_MB
        LDA   #$7F
        STA   VIA1_MB+$E
        STA   VIA2_BASE+$E

        LDX   #$04
        JSR   MARK_PASS
        JMP   S05
:F04    SEI
        LDA   PH_MB
        LDX   #$04
        JSR   MARK_FAIL

        ; ====================================================================
        ; S05: SSI-263 Mockingboard CA1 IRQ + 1 MHz Willy Byte STA abs,X Clear
        ; ====================================================================
S05     LDA   PH_MB
        LDA   #$8F
        STA   SSI_BASE+3       ; R3: CTL=1 standby
        LDA   #$0C
        STA   VIA2_BASE+$C     ; VIA2 PCR = $0C (CA1 negative edge)
        LDA   #$7F
        STA   VIA2_BASE+$E     ; VIA2 IER = disabled (poll IFR[1])
        STA   VIA2_BASE+$D     ; Clear VIA2 IFR

        LDA   #$F0
        STA   SSI_BASE+2       ; R2: RATE=15 (fastest: 4096 PH0 ticks)
        LDA   #$C1
        STA   SSI_BASE+0       ; R0: DR=3, PHON=$01
        LDA   #$0F
        STA   SSI_BASE+3       ; R3: CTL 1->0 wake!

        JSR   DELAY_2FRAMES
        LDA   VIA2_BASE+$D
        AND   #$02             ; VIA2.IFR[1] must be latched!
        BEQ   :F05
        STA   VIA2_BASE+$D     ; Clear VIA2.IFR[1]

        ; Willy Byte 1 MHz false-read test: arm VIA1 T1, drop to 1 MHz ($C036[7]=0),
        ; wait for T1 IFR[6]=1, then execute STA $C440,X (X=4 -> $C444) which
        ; false-reads VIA1 T1C_L ($C404 mirror) and clears VIA1.IFR[6]!
        LDA   $C036
        PHA                    ; Save original CYAREG speed
        AND   #$7F
        STA   $C036            ; Force 1 MHz slow mode

        LDA   #$04
        STA   VIA1_MB+4
        LDA   #$00
        STA   VIA1_MB+5        ; Arm VIA1 T1 (6 PH0 cycles)
        LDY   #$10
:WBW    DEY
        BNE   :WBW
        LDA   VIA1_MB+$D
        AND   #$40             ; Confirm VIA1.IFR[6] == 1 before STA $C440,X
        BEQ   :F05R

        LDX   #$04
        LDA   #$E7
        STA   SSI_BASE,X       ; STA $C440,X (X=4) -> false-reads $C444 (VIA1 T1C_L)!

        PLA
        STA   $C036            ; Restore CYAREG speed

        LDA   VIA1_MB+$D
        AND   #$40             ; VIA1.IFR[6] MUST now be 0!
        BNE   :F05

        LDA   #$8F
        STA   SSI_BASE+3       ; Back to CTL=1 standby

        LDX   #$05
        JSR   MARK_PASS
        JMP   S06
:F05R   PLA
        STA   $C036
:F05    LDA   #$8F
        STA   SSI_BASE+3
        LDX   #$05
        JSR   MARK_FAIL

        ; ====================================================================
        ; S06: SSI-263 Phasor Native D7, DR=00 IRQ-Disable & Live Direct /IRQ
        ; ====================================================================
S06     LDA   PH_PHASOR
        LDA   #$8F
        STA   SSI_BASE+3       ; CTL=1 -> D7 must be 0
        LDA   SSI_BASE+0
        BPL   :S6A
        JMP   :F06             ; Bit 7 (D7) must be 0
:S6A

        ; 1. Wake with DR=3 -> sets D7=1 & asserts direct /IRQ
        LDA   #$F0
        STA   SSI_BASE+2
        LDA   #$C1
        STA   SSI_BASE+0
        LDA   #$01
        STA   SSI_ISR_EN       ; Allow ISR to service & count direct SSI-263 IRQ
        LDA   #$0F
        STA   SSI_BASE+3       ; Wake!

        CLI
        JSR   DELAY_2FRAMES
        SEI
        LDA   #$00
        STA   SSI_ISR_EN
        LDA   IRQ_SSI
        BEQ   :F06             ; Direct Phasor SSI-263 ISR must have fired!

        ; Wait for next phoneme repeat with SEI so D7=1 latches
        JSR   DELAY_2FRAMES
        LDA   SSI_BASE+0       ; $C440 bit 7 (D7) == 1
        BPL   :F06
        LDA   SSI_MIRR+5       ; $C465 mirror bit 7 (D7) == 1
        BPL   :F06

        ; R3(CTL=0) and R4 writes must NOT clear D7!
        LDA   #$0C
        STA   SSI_BASE+3
        LDA   #$E0
        STA   SSI_BASE+4
        LDA   SSI_BASE+0
        BPL   :F06

        ; 2. DR=00 (MODE_IRQ_DISABLED): D7 still sets to 1, but NO direct /IRQ fires!
        LDA   #$8F
        STA   SSI_BASE+3       ; CTL=1 clears D7
        LDA   SSI_BASE+0
        BMI   :F06
        LDA   #$01             ; DR=00, PHON=$01
        STA   SSI_BASE+0
        LDA   #$00
        STA   IRQ_SSI
        LDA   #$01
        STA   SSI_ISR_EN
        LDA   #$0F
        STA   SSI_BASE+3       ; Wake with DR=00 (enableInts=0)!
        CLI
        JSR   DELAY_2FRAMES
        SEI
        LDA   #$00
        STA   SSI_ISR_EN
        LDA   IRQ_SSI          ; Must be 0 (no IRQ in DR=00)!
        BNE   :F06
        LDA   SSI_BASE+0       ; Yet D7 MUST be 1!
        BPL   :F06

        LDA   #$8F
        STA   SSI_BASE+3       ; Silence SSI-263
        LDA   PH_MB

        LDX   #$06
        JSR   MARK_PASS
        JMP   S07
:F06    SEI
        LDA   #$00
        STA   SSI_ISR_EN
        LDA   #$8F
        STA   SSI_BASE+3
        LDA   PH_MB
        LDX   #$06
        JSR   MARK_FAIL

        ; ====================================================================
        ; S07: Dual SSI-263AP Socket 2 ($C420) & $C460 Broadcast / OR-Readback
        ; ====================================================================
S07     SEI
        LDA   PH_MB
        LDA   #$80
        STA   SSI_BASE+3
        STA   SSI2_BASE+3
        LDA   #$7F
        STA   VIA1_MB+$E
        STA   VIA1_MB+$D
        STA   VIA2_BASE+$E
        STA   VIA2_BASE+$D

        ; 1. Mockingboard mode: Socket 2 ($C420) A/!R routes to VIA1.CA1 ($C40D bit 1)
        LDA   #$0C
        STA   VIA1_MB+$C       ; VIA1 PCR = $0C (CA1 negative-edge)
        LDA   #$82
        STA   VIA1_MB+$E       ; Enable VIA1 CA1 IRQ
        LDA   #$00
        STA   IRQ_MB_V1
        LDA   #$01
        STA   MB_V1_EN
        LDA   #$F0
        STA   SSI2_BASE+2      ; Socket 2 RATE=15
        LDA   #$C1
        STA   SSI2_BASE+0      ; Socket 2 DR=3, PHON=1
        LDA   #$00
        STA   SSI2_BASE+3      ; Wake Socket 2!
        CLI
        JSR   DELAY_2FRAMES
        SEI
        LDA   #$00
        STA   MB_V1_EN
        LDA   #$7F
        STA   VIA1_MB+$E
        STA   VIA1_MB+$D
        LDA   #$80
        STA   SSI2_BASE+3
        LDA   IRQ_MB_V1
        BEQ   :F07J

        ; 2. Phasor Native mode: $C460 dual-socket broadcast & dual-select D7 OR-readback
        LDA   PH_PHASOR
        LDA   #$F0
        STA   SSI_MIRR+2       ; Broadcast RATE=15 to both sockets
        LDA   #$C1
        STA   SSI_MIRR+0       ; Broadcast DR=3, PHON=1
        LDA   #$00
        STA   SSI_MIRR+3       ; Wake both sockets simultaneously
        JSR   DELAY_2FRAMES
        LDA   SSI_BASE+0       ; Socket 1 ($C440) D7 == 1
        BPL   :F07J
        LDA   SSI2_BASE+0      ; Socket 2 ($C420) D7 == 1
        BPL   :F07J

        ; Clear ONLY Socket 2 ($C421): $C420 -> D7=0, $C440 -> D7=1, $C460 -> OR D7=1!
        LDA   #$80
        STA   SSI2_BASE+3      ; Power down Socket 2
        LDA   SSI2_BASE+0
        BMI   :F07J
        LDA   SSI_BASE+0
        BPL   :F07J
        LDA   SSI_MIRR+0       ; $C460 OR-reads D7 (1 | 0 = 1)
        BPL   :F07J

        ; Power down Socket 1 as well, then test live Socket 2 direct /IRQ
        LDA   #$80
        STA   SSI_BASE+3
        LDA   SSI_MIRR+0
        BMI   :F07J

        LDA   #$00
        STA   IRQ_SSI2
        LDA   #$01
        STA   SSI_ISR_EN
        LDA   #$0F
        STA   SSI2_BASE+3      ; Wake Socket 2 in Phasor Native mode
        CLI
        JSR   DELAY_2FRAMES
        SEI
        LDA   #$00
        STA   SSI_ISR_EN
        LDA   #$80
        STA   SSI2_BASE+3
        LDA   PH_MB
        LDA   IRQ_SSI2
        BEQ   :F07

        LDX   #$07
        JSR   MARK_PASS
        JMP   S08
:F07J   JMP   :F07
:F07    SEI
        LDA   #$00
        STA   MB_V1_EN
        STA   SSI_ISR_EN
        LDA   #$80
        STA   SSI_BASE+3
        STA   SSI2_BASE+3
        LDA   PH_MB
        LDX   #$07
        JSR   MARK_FAIL

        ; ====================================================================
        ; S08: Votrax SC-01A Compatibility on VIA1 ORB ($C400, PCR=$B0 -> CB1)
        ; ====================================================================
S08     SEI
        LDA   PH_MB
        LDA   #$7F
        STA   VIA1_MB+$E
        STA   VIA1_MB+$D
        LDA   #$B0
        STA   VIA1_MB+$C       ; PCR = $B0 (CB2 write-pulse + CB1 positive-edge)
        LDA   #$BF
        STA   VIA1_MB+2        ; DDRB = $BF (Ape Escape bit-6 pull-up test)
        LDA   #$90
        STA   VIA1_MB+$E       ; Enable VIA1 CB1 IRQ ($10)
        LDA   #$00
        STA   IRQ_MB_V1
        LDA   #$01
        STA   MB_V1_EN
        LDA   #$AC
        STA   VIA1_MB+0        ; Trigger SC-01A phoneme $2C with I2=1,I1=1
        CLI
        LDX   #$0A             ; Wait ~10 VBL frames (~166 ms > 96 ms SC-01A duration)
        JSR   DELAY_XFRAMES
        SEI
        LDA   #$00
        STA   MB_V1_EN
        LDA   IRQ_MB_V1
        CMP   #$01             ; Must be one-shot (exactly 1 CB1 IRQ)!
        BNE   :F08

        ; Restore VIA1 PCR=$00 so normal AY1 ORB writes do not strobe SC-01A
        LDA   #$00
        STA   VIA1_MB+$C
        LDA   #$7F
        STA   VIA1_MB+$E
        STA   VIA1_MB+$D

        LDX   #$08
        JSR   MARK_PASS
        JMP   FINISH
:F08    SEI
        LDA   #$00
        STA   MB_V1_EN
        STA   VIA1_MB+$C
        LDA   #$7F
        STA   VIA1_MB+$E
        STA   VIA1_MB+$D
        LDX   #$08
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
; AY-3-8913 Helpers (Y = CS bits: $08=CS1, $10=CS2; A = reg; X = val)
; ============================================================================
AY1_WR
        PHA
        LDA   #$FF
        STA   VIA1_PH+3
        PLA
        STA   VIA1_PH+1
        TYA
        ORA   #$07             ; /RST=1 + LATCH(3)
        STA   VIA1_PH+0
        TYA
        ORA   #$04             ; /RST=1 + INACT(0)
        STA   VIA1_PH+0
        STX   VIA1_PH+1
        TYA
        ORA   #$06             ; /RST=1 + WRITE(2)
        STA   VIA1_PH+0
        TYA
        ORA   #$04             ; /RST=1 + INACT(0)
        STA   VIA1_PH+0
        RTS

AY1_RD
        PHA
        LDA   #$FF
        STA   VIA1_PH+3
        PLA
        STA   VIA1_PH+1
        TYA
        ORA   #$07             ; LATCH
        STA   VIA1_PH+0
        TYA
        ORA   #$04             ; INACT
        STA   VIA1_PH+0
        LDA   #$00
        STA   VIA1_PH+3        ; DDRA = input
        TYA
        ORA   #$05             ; READ
        STA   VIA1_PH+0
        LDA   VIA1_PH+1
        PHA
        TYA
        ORA   #$04             ; INACT
        STA   VIA1_PH+0
        PLA
        RTS

AY2_WR
        PHA
        LDA   #$FF
        STA   VIA2_BASE+3
        PLA
        STA   VIA2_BASE+1
        TYA
        ORA   #$07
        STA   VIA2_BASE+0
        TYA
        ORA   #$04
        STA   VIA2_BASE+0
        STX   VIA2_BASE+1
        TYA
        ORA   #$06
        STA   VIA2_BASE+0
        TYA
        ORA   #$04
        STA   VIA2_BASE+0
        RTS

AY2_RD
        PHA
        LDA   #$FF
        STA   VIA2_BASE+3
        PLA
        STA   VIA2_BASE+1
        TYA
        ORA   #$07
        STA   VIA2_BASE+0
        TYA
        ORA   #$04
        STA   VIA2_BASE+0
        LDA   #$00
        STA   VIA2_BASE+3
        TYA
        ORA   #$05
        STA   VIA2_BASE+0
        LDA   VIA2_BASE+1
        PHA
        TYA
        ORA   #$04
        STA   VIA2_BASE+0
        PLA
        RTS

; ============================================================================
; ProDOS 8 MLI ALLOC_INTERRUPT ($40) ISR
; Handles VIA1 (even when unmapped in Echo+ by switching to Phasor & back!),
; VIA2, and Phasor direct SSI-263 /IRQ.
; ============================================================================
ALLOC_PARMS
        DFB   $02
        DFB   $00
        DA    PHASOR_ISR

PHASOR_ISR
        CLD
        ; 1. Check Phasor direct SSI-263 IRQ (Socket 1 $C440 & Socket 2 $C420) if armed
        LDA   SSI_ISR_EN
        BEQ   :CHK_MBV1
        LDA   >$E0C440
        BPL   :CHK_SSI2
        LDA   #$40
        STA   >$E0C441         ; Write Socket 1 R1 (INFLECT) to clear SSI-263 #1 IRQ!
        INC   IRQ_SSI
        CLC
        RTS
:CHK_SSI2
        LDA   >$E0C420
        BPL   :CHK_MBV1
        LDA   #$40
        STA   >$E0C421         ; Write Socket 2 R1 (INFLECT) to clear SSI-263 #2 IRQ!
        INC   IRQ_SSI2
        CLC
        RTS

:CHK_MBV1
        ; 2. Check Mockingboard-mode VIA1 at $C400 (CA1 / SC-01A CB1) without mode switch
        LDA   MB_V1_EN
        BEQ   :CHK_V2
        LDA   >$E0C40D
        BPL   :CHK_V2
        LDA   #$7F
        STA   >$E0C40D
        INC   IRQ_MB_V1
        CLC
        RTS

:CHK_V2
        ; 2. Check VIA2 at $C480 (visible in MB, Phasor, and Echo+ modes!)
        LDA   >$E0C48D
        BPL   :CHK_V1
        AND   #$20
        BEQ   :CLR_V2
        LDA   >$E0C488         ; Read T2C_L to clear T2 IRQ
:CLR_V2 LDA   #$7F
        STA   >$E0C48D
        INC   IRQ_VIA2
        CLC
        RTS

:CHK_V1
        ; 3. Check VIA1 (switch briefly to Phasor mode so $C410 is visible even from Echo+!)
        LDA   >$E0C0CD
        LDA   >$E0C41D
        BPL   :NOT_OURS
        LDA   >$E0C414         ; Read T1C_L to clear T1 IRQ
        LDA   #$7F
        STA   >$E0C41D
        INC   IRQ_VIA1
        CLC
        RTS

:NOT_OURS
        SEC
        RTS

DELAY_2FRAMES
        PHX
        LDX   #$02
        JSR   DELAY_XFRAMES_BODY
        PLX
        RTS

DELAY_XFRAMES
        PHX
        JSR   DELAY_XFRAMES_BODY
        PLX
        RTS

DELAY_XFRAMES_BODY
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
        JMP   SHOW_S
MARK_FAIL
        INC   FAILCNT
        LDA   #'F'+$80
SHOW_S
        CPX   #$07
        BCS   SHOW_S_ROW2
        PHA
        DEX
        TXA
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
SHOW_S_ROW2
        PHA
        TXA
        SEC
        SBC   #$07
        ASL
        STA   TMP
        ASL
        CLC
        ADC   TMP
        TAY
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

TITLE       ASC "SLOT 4 PHASOR + DUAL SSI/SC01 TEST"
            DFB $00
MSG_PASS    ASC "ALL 8 PHASOR + DUAL SSI/SC01 PASSED!"
            DFB $00
MSG_FAIL    ASC "PHASOR + SSI-263 TEST FAILURE"
            DFB $00

PASSCNT     DFB $00
FAILCNT     DFB $00
IRQ_VIA1    DFB $00
IRQ_VIA2    DFB $00
IRQ_SSI     DFB $00
IRQ_SSI2    DFB $00
IRQ_MB_V1   DFB $00
SSI_ISR_EN  DFB $00
MB_V1_EN    DFB $00
TMP         DFB $00
