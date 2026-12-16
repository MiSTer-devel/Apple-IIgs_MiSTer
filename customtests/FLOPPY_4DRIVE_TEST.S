;
; FLOPPY_4DRIVE_TEST.S - Simultaneous 4-Drive Floppy Enumeration & R/W Test
;
; Booted from Slot 7 HDD (--disk floppy_4drive_test.2mg) with all 4 floppy
; drives mounted simultaneously:
;   --woz  d35_1.woz   (Slot 5, Drive 1 -> ProDOS unit $50, DEVLST $5B)
;   --woz2 d35_2.woz   (Slot 5, Drive 2 -> ProDOS unit $D0, DEVLST $DB)
;   --woz  d525_1.woz  (Slot 6, Drive 1 -> ProDOS unit $60, DEVLST $60)
;   --woz2 d525_2.woz  (Slot 6, Drive 2 -> ProDOS unit $E0, DEVLST $E0)
;
; Verifies:
;   T01..T04: All 4 floppy units ($5x, $Dx, $6x, $Ex) are enumerated in
;             ProDOS DEVLST ($BF32..$BF32+DEVCNT).
;   T05..T08: ProDOS MLI WRITE_BLOCK ($81) writes a unique 512-byte pattern
;             to each drive using distinct cylinders/tracks on D1 vs D2
;             ($50 blk 8 [cyl 0], $D0 blk 26 [cyl 1], $60 blk 6 [trk 0],
;             $E0 blk 10 [trk 1]).
;   T09..T12: ProDOS MLI READ_BLOCK ($80) reads back all 4 drives in reverse
;             order ($E0, $60, $D0, $50) and verifies all 512 bytes, proving
;             independent drive select, stepper/head position, and data
;             isolation across all four floppy drives.
;
        ORG   $2000
        TYP   $FF
        DSK   FLP4TEST.SYSTEM

SCREEN    EQU $0400
MLI       EQU $BF00
DEVCNT    EQU $BF31
DEVLST    EQU $BF32

WRBUF     EQU $6000
RDBUF     EQU $6200

START
        SEC
        XCE

        LDA   #$A0
        LDX   #$00
:CLR    STA   SCREEN,X
        STA   SCREEN+$100,X
        STA   SCREEN+$200,X
        STA   SCREEN+$300,X
        INX
        BNE   :CLR

        LDX   #$00
:TIT    LDA   MSG_TITLE,X
        BEQ   :TITDN
        STA   SCREEN,X
        INX
        BNE   :TIT
:TITDN
        LDA   #$00
        STA   PASSCNT
        STA   FAILCNT
        STA   ERRCOL

        ; Print "DEVLST: xx xx ..." on line 1 ($0480)
        LDX   #$00
:DHDR   LDA   MSG_DEV,X
        BEQ   :DHDRDN
        STA   SCREEN+$80,X
        INX
        BNE   :DHDR
:DHDRDN
        LDX   #$00
        LDY   #$08
:DPRT   LDA   DEVLST,X
        PHA
        LSR
        LSR
        LSR
        LSR
        JSR   HEXNIB
        STA   SCREEN+$80,Y
        INY
        PLA
        AND   #$0F
        JSR   HEXNIB
        STA   SCREEN+$80,Y
        INY
        INY
        CPX   DEVCNT
        BEQ   :DPRTDN
        INX
        CPX   #$0E
        BCC   :DPRT
:DPRTDN

        ; --------------------------------------------------------------------
        ; Step 1 (T01..T04): Check DEVLST for $5x, $Dx, $6x, $Ex
        ; --------------------------------------------------------------------
        LDY   #$00
:DEVLP  LDA   UNITS,Y
        STA   CUR_UNIT
        JSR   CHECK_IN_DEVLST
        BCS   :DEVF
        TYA
        TAX
        JSR   MARK_PASS
        JMP   :DEVNX
:DEVF   TYA
        TAX
        JSR   MARK_FAIL
:DEVNX  INY
        CPY   #$04
        BCC   :DEVLP

        ; --------------------------------------------------------------------
        ; Step 2 (T05..T08): Write unique 512-byte pattern on all 4 drives
        ; --------------------------------------------------------------------
        LDA   #<WRBUF
        STA   MLI_BUFLO
        LDA   #>WRBUF
        STA   MLI_BUFHI

        LDY   #$00
:WRLP   LDA   UNITS,Y
        STA   MLI_UNIT
        LDA   BLKS_LO,Y
        STA   MLI_BLKLO
        LDA   SEEDS,Y
        JSR   FILL_WRBUF
        STY   SAVEY
        JSR   MLI
        DFB   $81              ; WRITE_BLOCK
        DA    MLI_PARMS
        LDY   SAVEY
        BCS   :WRF
        TYA
        CLC
        ADC   #$04
        TAX
        JSR   MARK_PASS
        JMP   :WRNX
:WRF    STA   LASTERR
        TYA
        CLC
        ADC   #$04
        TAX
        JSR   MARK_FAIL
:WRNX   INY
        CPY   #$04
        BCC   :WRLP

        ; --------------------------------------------------------------------
        ; Step 3 (T09..T12): Read back in reverse order (3..0) & verify 512B
        ; --------------------------------------------------------------------
        LDA   #<RDBUF
        STA   MLI_BUFLO
        LDA   #>RDBUF
        STA   MLI_BUFHI

        LDY   #$03
:RDLP   LDA   UNITS,Y
        STA   MLI_UNIT
        LDA   BLKS_LO,Y
        STA   MLI_BLKLO
        JSR   CLEAR_RDBUF
        STY   SAVEY
        JSR   MLI
        DFB   $80              ; READ_BLOCK
        DA    MLI_PARMS
        LDY   SAVEY
        BCS   :RDF_MLI
        LDA   SEEDS,Y
        JSR   VERIFY_RDBUF
        LDA   #$FE
        BCS   :RDF_MLI
        LDA   #$0B             ; Y=3->8 (T09), Y=2->9 (T10), Y=1->10 (T11), Y=0->11 (T12)
        SEC
        SBC   SAVEY
        TAX
        JSR   MARK_PASS
        JMP   :RDNX
:RDF_MLI STA  LASTERR
        LDA   #$0B
        SEC
        SBC   SAVEY
        TAX
        JSR   MARK_FAIL
:RDNX   DEY
        BPL   :RDLP

        ; --------------------------------------------------------------------
        ; Final verdict on line 5 ($0680)
        ; --------------------------------------------------------------------
        LDA   FAILCNT
        BNE   :ALLFAIL
        LDX   #$00
:OKLP   LDA   MSG_PASS,X
        BEQ   HALT
        STA   SCREEN+$280,X
        INX
        BNE   :OKLP
:ALLFAIL
        LDX   #$00
:FLLP   LDA   MSG_FAIL,X
        BEQ   HALT
        STA   SCREEN+$280,X
        INX
        BNE   :FLLP
HALT    JMP   HALT

HEXNIB
        CMP   #$0A
        BCC   :DIG
        CLC
        ADC   #$B7             ; 'A'+$80 - 10
        RTS
:DIG    ORA   #$B0             ; '0'+$80
        RTS

; Check if CUR_UNIT[7:4] exists in DEVLST[0..DEVCNT]. Carry clear = found.
CHECK_IN_DEVLST
        LDX   DEVCNT
:LP     LDA   DEVLST,X
        AND   #$F0
        CMP   CUR_UNIT
        BEQ   :FND
        DEX
        BPL   :LP
        SEC
        RTS
:FND    CLC
        RTS

; Fill WRBUF ($6000..$61FF) with (seed ^ offset) and ((offset + $3D) ^ seed)
FILL_WRBUF
        STA   TMPSEED
        LDX   #$00
:F1     TXA
        EOR   TMPSEED
        STA   WRBUF,X
        TXA
        CLC
        ADC   #$3D
        EOR   TMPSEED
        STA   WRBUF+$100,X
        INX
        BNE   :F1
        RTS

CLEAR_RDBUF
        LDA   #$00
        LDX   #$00
:C1     STA   RDBUF,X
        STA   RDBUF+$100,X
        INX
        BNE   :C1
        RTS

VERIFY_RDBUF
        STA   TMPSEED
        LDX   #$00
:V1     TXA
        EOR   TMPSEED
        CMP   RDBUF,X
        BNE   :VBAD
        TXA
        CLC
        ADC   #$3D
        EOR   TMPSEED
        CMP   RDBUF+$100,X
        BNE   :VBAD
        INX
        BNE   :V1
        CLC
        RTS
:VBAD   SEC
        RTS

; X = test index 0..11 -> print T01:P .. T12:P across rows 2 ($0500) & 3 ($0580)
MARK_PASS
        INC   PASSCNT
        LDA   #'P'+$80
        JMP   PUT_STATUS
MARK_FAIL
        INC   FAILCNT
        STX   TMPIDX
        STY   TMPY
        LDY   ERRCOL
        CPY   #$22
        BCS   :MFSKP
        LDA   LASTERR
        LSR
        LSR
        LSR
        LSR
        JSR   HEXNIB
        STA   SCREEN+$200,Y
        INY
        LDA   LASTERR
        AND   #$0F
        JSR   HEXNIB
        STA   SCREEN+$200,Y
        INY
        LDA   #'/'+$80
        STA   SCREEN+$200,Y
        INY
        LDA   $C031
        LSR
        LSR
        LSR
        LSR
        JSR   HEXNIB
        STA   SCREEN+$200,Y
        INY
        LDA   $C031
        AND   #$0F
        JSR   HEXNIB
        STA   SCREEN+$200,Y
        INY
        INY
        STY   ERRCOL
:MFSKP  LDX   TMPIDX
        LDY   TMPY
        LDA   #'F'+$80
PUT_STATUS
        STA   TMPCHR
        STX   TMPIDX
        STY   TMPY
        CPX   #$06
        BCS   :ROW3
        TXA
        STA   TMPCOL
        ASL
        CLC
        ADC   TMPCOL
        ASL                    ; col = X * 6
        TAX
        LDY   TMPIDX
        LDA   #'T'+$80
        STA   SCREEN+$100,X
        LDA   TENS_TBL,Y
        STA   SCREEN+$101,X
        LDA   ONES_TBL,Y
        STA   SCREEN+$102,X
        LDA   #':'+$80
        STA   SCREEN+$103,X
        LDA   TMPCHR
        STA   SCREEN+$104,X
        LDY   TMPY
        RTS
:ROW3   TXA
        SEC
        SBC   #$06
        STA   TMPCOL
        ASL
        CLC
        ADC   TMPCOL
        ASL                    ; col = (X - 6) * 6
        TAX
        LDY   TMPIDX
        LDA   #'T'+$80
        STA   SCREEN+$180,X
        LDA   TENS_TBL,Y
        STA   SCREEN+$181,X
        LDA   ONES_TBL,Y
        STA   SCREEN+$182,X
        LDA   #':'+$80
        STA   SCREEN+$183,X
        LDA   TMPCHR
        STA   SCREEN+$184,X
        LDY   TMPY
        RTS

TENS_TBL  ASC "000000000111"
ONES_TBL  ASC "123456789012"

MLI_PARMS
        DFB   $03
MLI_UNIT
        DFB   $50
MLI_BUFLO
        DFB   <WRBUF
MLI_BUFHI
        DFB   >WRBUF
MLI_BLKLO
        DFB   $08
        DFB   $00

UNITS   DFB   $50,$D0,$60,$E0
BLKS_LO DFB   $08,$1A,$06,$0A
SEEDS   DFB   $5A,$D3,$6C,$E9

MSG_TITLE ASC "4-DRIVE FLOPPY ENUM & R/W TEST"
          DFB $00
MSG_DEV   ASC "DEVLST:"
          DFB $00
MSG_PASS  ASC "ALL 12 4-DRIVE FLOPPY TESTS PASSED!"
          DFB $00
MSG_FAIL  ASC "4-DRIVE FLOPPY TEST FAILURE!"
          DFB $00

CUR_UNIT  DFB $00
TMPSEED   DFB $00
TMPCOL    DFB $00
TMPIDX    DFB $00
TMPCHR    DFB $00
TMPY      DFB $00
SAVEY     DFB $00
PASSCNT   DFB $00
FAILCNT   DFB $00
LASTERR   DFB $00
ERRCOL    DFB $00
