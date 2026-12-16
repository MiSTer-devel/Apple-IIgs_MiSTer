;
; SMARTPORT_TEST.S - Full-System Slot 7 ProDOS + SmartPort + Extended SmartPort Test
;
; Booted from Unit 1 (--disk smartport_test.2mg) with:
;   Unit 2 (--disk2): exact 32 MiB raw image (65,536 blocks = $010000)
;   Unit 3 (--disk3): 64 MiB raw image       (131,072 blocks = $020000)
;   Unit 4 (--disk4): Read-Only raw image    (chmod 444, >= 16 blocks)
;
; Verifies 12 hardware test groups across Emulation & Native 65C816 modes.
;
        ORG   $2000
        TYP   $FF
        DSK   SPTEST.SYSTEM

SCREEN  EQU   $0400
PRODOS_EP EQU $C70A
SP_EP   EQU   $C70D

WRBUF   EQU   $6000
RDBUF   EQU   $6200
STATBUF EQU   $6400

START
        SEC
        XCE

        ; Clear 40-col text screen
        LDA   #$A0
        LDX   #$00
:CLR    STA   SCREEN,X
        STA   SCREEN+$100,X
        STA   SCREEN+$200,X
        STA   SCREEN+$300,X
        INX
        BNE   :CLR

        ; Print title on row 0 ($0400)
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
        ; T01: Slot 7 SmartPort & Extended SmartPort ROM ID bytes
        ; ====================================================================
        LDA   $C701
        CMP   #$20
        BNE   :F01
        LDA   $C703
        CMP   #$00
        BNE   :F01
        LDA   $C705
        CMP   #$03
        BNE   :F01
        LDA   $C707
        CMP   #$00
        BNE   :F01
        LDA   $C7FB
        CMP   #$80
        BNE   :F01
        LDA   $C7FE
        CMP   #$BF
        BNE   :F01
        LDA   $C7FF
        CMP   #$0A
        BNE   :F01
        LDX   #$01
        JSR   MARK_PASS
        JMP   T02
:F01    LDX   #$01
        JSR   MARK_FAIL

        ; ====================================================================
        ; T02: SmartPort Controller STATUS (unit=0) + Zero-Page $42-$47 preservation
        ; ====================================================================
T02     LDA   #$A1
        STA   $42
        LDA   #$A2
        STA   $43
        LDA   #$A3
        STA   $44
        LDA   #$A4
        STA   $45
        LDA   #$A5
        STA   $46
        LDA   #$A6
        STA   $47

        LDA   #$03
        STA   PARM_STD+0
        LDA   #$00             ; unit 0
        STA   PARM_STD+1
        LDA   #<STATBUF
        STA   PARM_STD+2
        LDA   #>STATBUF
        STA   PARM_STD+3
        LDA   #$00             ; statusCode 0
        STA   PARM_STD+4

        JSR   SP_EP
        DFB   $00
        DA    PARM_STD
        BCS   :F02
        CMP   #$00
        BNE   :F02
        CPX   #$08
        BNE   :F02
        CPY   #$00
        BNE   :F02
        LDA   STATBUF+0
        CMP   #$04             ; 4 mounted units!
        BNE   :F02
        ; Verify ZP $42..$47 completely untouched
        LDA   $42
        CMP   #$A1
        BNE   :F02
        LDA   $43
        CMP   #$A2
        BNE   :F02
        LDA   $44
        CMP   #$A3
        BNE   :F02
        LDA   $45
        CMP   #$A4
        BNE   :F02
        LDA   $46
        CMP   #$A5
        BNE   :F02
        LDA   $47
        CMP   #$A6
        BNE   :F02
        LDX   #$02
        JSR   MARK_PASS
        JMP   T03
:F02    LDX   #$02
        JSR   MARK_FAIL

        ; ====================================================================
        ; T03: Exact 32 MiB (65,536 blocks) Unit 2 wrap fix (ProDOS $FFFF + SP $010000)
        ; ====================================================================
T03     LDA   #$00             ; PRODOS STATUS
        STA   $42
        LDA   #$F0             ; Slot 7 Drive 2 (Unit 2)
        STA   $43
        JSR   PRODOS_EP
        BCS   :F03
        CMP   #$00
        BNE   :F03
        CPX   #$FF             ; saturated to $FFFF (NOT wrapped to $0000!)
        BNE   :F03
        CPY   #$FF
        BNE   :F03

        LDA   #$03
        STA   PARM_STD+0
        LDA   #$02             ; SmartPort Unit 2
        STA   PARM_STD+1
        LDA   #<STATBUF
        STA   PARM_STD+2
        LDA   #>STATBUF
        STA   PARM_STD+3
        LDA   #$00
        STA   PARM_STD+4
        JSR   SP_EP
        DFB   $00
        DA    PARM_STD
        BCS   :F03
        CPX   #$04
        BNE   :F03
        LDA   STATBUF+0
        CMP   #$F8
        BNE   :F03
        LDA   STATBUF+1
        BNE   :F03
        LDA   STATBUF+2
        BNE   :F03
        LDA   STATBUF+3
        CMP   #$01             ; 0x010000 = 65536 blocks!
        BNE   :F03
        LDX   #$03
        JSR   MARK_PASS
        JMP   T04
:F03    LDX   #$03
        JSR   MARK_FAIL

        ; ====================================================================
        ; T04: >32 MB (64 MiB = 0x020000 blocks) Unit 3 Standard DIB (code=$03)
        ; ====================================================================
T04     LDA   #$03
        STA   PARM_STD+0
        LDA   #$03             ; Unit 3 (64 MiB)
        STA   PARM_STD+1
        LDA   #<STATBUF
        STA   PARM_STD+2
        LDA   #>STATBUF
        STA   PARM_STD+3
        LDA   #$03             ; DIB
        STA   PARM_STD+4
        JSR   SP_EP
        DFB   $00
        DA    PARM_STD
        BCS   :F04
        CPX   #$19             ; 25 bytes
        BNE   :F04
        CPY   #$00
        BNE   :F04
        LDA   STATBUF+0
        CMP   #$F8
        BNE   :F04
        LDA   STATBUF+1
        BNE   :F04
        LDA   STATBUF+2
        BNE   :F04
        LDA   STATBUF+3
        CMP   #$02             ; 0x020000 = 131072 blocks
        BNE   :F04
        LDA   STATBUF+4
        CMP   #$08             ; ID string len = 8
        BNE   :F04
        LDA   STATBUF+5
        CMP   #'H'
        BNE   :F04
        LDA   STATBUF+12
        CMP   #'K'
        BNE   :F04
        LDA   STATBUF+21
        CMP   #$02             ; Hard Disk type $02
        BNE   :F04
        LDA   STATBUF+22
        CMP   #$20             ; Subtype $20
        BNE   :F04
        LDX   #$04
        JSR   MARK_PASS
        JMP   T05
:F04    LDX   #$04
        JSR   MARK_FAIL

        ; ====================================================================
        ; T05: Standard SmartPort 24-bit LBA (>32 MB: block $018005) WRITE & READ
        ; ====================================================================
T05     LDX   #$00
:FL5    TXA
        EOR   #$5A
        STA   WRBUF,X
        EOR   #$CF
        STA   WRBUF+$100,X
        LDA   #$00
        STA   RDBUF,X
        STA   RDBUF+$100,X
        INX
        BNE   :FL5

        LDA   #$03
        STA   PARM_STD+0
        LDA   #$03             ; Unit 3
        STA   PARM_STD+1
        LDA   #<WRBUF
        STA   PARM_STD+2
        LDA   #>WRBUF
        STA   PARM_STD+3
        LDA   #$05
        STA   PARM_STD+4
        LDA   #$80
        STA   PARM_STD+5
        LDA   #$01             ; LBA $018005 (48 MiB offset!)
        STA   PARM_STD+6
        JSR   SP_EP
        DFB   $02              ; WRITE_BLOCK
        DA    PARM_STD
        BCS   :F05
        CPX   #$00
        BNE   :F05
        CPY   #$02
        BNE   :F05

        LDA   #<RDBUF
        STA   PARM_STD+2
        LDA   #>RDBUF
        STA   PARM_STD+3
        JSR   SP_EP
        DFB   $01              ; READ_BLOCK
        DA    PARM_STD
        BCS   :F05

        LDX   #$00
:CM5    LDA   WRBUF,X
        CMP   RDBUF,X
        BNE   :F05
        LDA   WRBUF+$100,X
        CMP   RDBUF+$100,X
        BNE   :F05
        INX
        BNE   :CM5
        LDX   #$05
        JSR   MARK_PASS
        JMP   T06
:F05    LDX   #$05
        JSR   MARK_FAIL

        ; ====================================================================
        ; T06: Native 65C816 Mode (E=0, DBR=$03, D=$0300, S=$1FFE) Extended DIB ($40)
        ; ====================================================================
T06     CLC
        XCE                    ; Native mode!
        REP   #$30
        MX    %00
        TSX
        STX   SAVED_SP         ; Save emulation stack pointer
        LDA   #$1FFE
        TCS                    ; Non-$01xx stack in Bank $00!
        LDA   #$0300
        TCD                    ; Non-zero Direct Page!
        SEP   #$30
        MX    %11

        ; Place Extended DIB parmList at 03:5000 (output at 04:6000)
        LDA   #$03
        PHA
        PLB                    ; DBR = $03!
        LDA   #$03             ; parmCount = 3
        STA   $5000
        LDA   #$03             ; Unit 3 (64 MiB = 0x00020000 blocks)
        STA   $5001
        LDA   #$00
        STA   $5002
        LDA   #$60
        STA   $5003
        LDA   #$04             ; statusList in Bank $04!
        STA   $5004
        LDA   #$00
        STA   $5005
        LDA   #$03             ; DIB
        STA   $5006

        JSR   SP_EP
        DFB   $40              ; Extended STATUS
        DFB   $00,$50,$03,$00  ; 32-bit parmListPtr = 03:5000
        BCS   :F06N
        CMP   #$00
        BNE   :F06N
        CPX   #$1A             ; 26 bytes for Extended DIB!
        BNE   :F06N
        CPY   #$00
        BNE   :F06N

        ; Verify DBR == $03, D == $0300, S == $1FFE preserved!
        PHB
        PLA
        CMP   #$03
        BNE   :F06N
        REP   #$30
        MX    %00
        TDC
        CMP   #$0300
        BNE   :F06N16
        TSX
        CPX   #$1FFE
        BNE   :F06N16
        SEP   #$30
        MX    %11

        ; Check 32-bit block count at 04:6001..6004 == 0x00020000
        LDA   >$046000
        CMP   #$F8
        BNE   :F06N
        LDA   >$046001
        BNE   :F06N
        LDA   >$046002
        BNE   :F06N
        LDA   >$046003
        CMP   #$02
        BNE   :F06N
        LDA   >$046004
        BNE   :F06N
        LDA   >$046005
        CMP   #$08
        BNE   :F06N

        JSR   RESTORE_EMU
        LDX   #$06
        JSR   MARK_PASS
        JMP   T07
:F06N16 SEP   #$30
        MX    %11
:F06N   JSR   RESTORE_EMU
        LDX   #$06
        JSR   MARK_FAIL

        ; ====================================================================
        ; T07: Native Extended WRITE_BLOCK ($42) & READ_BLOCK ($41) across Fast RAM banks $02 -> $05
        ; ====================================================================
T07     CLC
        XCE
        SEP   #$30
        MX    %11

        ; Fill 02:4000..41FF, clear 05:4200..43FF
        LDX   #$00
:FL7    TXA
        ASL
        EOR   #$C3
        STA   >$024000,X
        EOR   #$3C
        STA   >$024100,X
        LDA   #$00
        STA   >$054200,X
        STA   >$054300,X
        INX
        BNE   :FL7

        ; Ext WRITE_BLOCK ($42) from 02:4000 to Unit 3 block $0001FFFE
        LDA   #$03
        STA   >$035100         ; parmCount = 3
        LDA   #$03
        STA   >$035101         ; Unit 3
        LDA   #$00
        STA   >$035102
        LDA   #$40
        STA   >$035103
        LDA   #$02             ; Bank $02
        STA   >$035104
        LDA   #$00
        STA   >$035105
        LDA   #$FE
        STA   >$035106
        LDA   #$FF
        STA   >$035107
        LDA   #$01
        STA   >$035108
        LDA   #$00
        STA   >$035109

        JSR   SP_EP
        DFB   $42              ; Extended WRITE_BLOCK
        DFB   $00,$51,$03,$00
        BCS   :F07N

        ; Ext READ_BLOCK ($41) into 05:4200 from Unit 3 block $0001FFFE
        LDA   #$00
        STA   >$035102
        LDA   #$42
        STA   >$035103
        LDA   #$05             ; Bank $05
        STA   >$035104

        JSR   SP_EP
        DFB   $41              ; Extended READ_BLOCK
        DFB   $00,$51,$03,$00
        BCS   :F07N
        CPX   #$00
        BNE   :F07N
        CPY   #$02
        BNE   :F07N

        LDX   #$00
:CM7    LDA   >$024000,X
        CMP   >$054200,X
        BNE   :F07N
        LDA   >$024100,X
        CMP   >$054300,X
        BNE   :F07N
        INX
        BNE   :CM7

        SEC
        XCE
        LDX   #$07
        JSR   MARK_PASS
        JMP   T08
:F07N   SEC
        XCE
        LDX   #$07
        JSR   MARK_FAIL

        ; ====================================================================
        ; T08: Extended SmartPort READ_BLOCK directly into Slow RAM Bank $E1 ($E1:8000)
        ; ====================================================================
T08     CLC
        XCE
        SEP   #$30
        MX    %11

        LDA   #$00
        STA   >$E18000
        STA   >$E181FF

        LDA   #$00
        STA   >$035102
        LDA   #$80
        STA   >$035103
        LDA   #$E1             ; Slow RAM Bank $E1!
        STA   >$035104

        JSR   SP_EP
        DFB   $41
        DFB   $00,$51,$03,$00
        BCS   :F08N

        LDX   #$00
:CM8    LDA   >$024000,X
        CMP   >$E18000,X
        BNE   :F08N
        LDA   >$024100,X
        CMP   >$E18100,X
        BNE   :F08N
        INX
        BNE   :CM8

        SEC
        XCE
        LDX   #$08
        JSR   MARK_PASS
        JMP   T09
:F08N   SEC
        XCE
        LDX   #$08
        JSR   MARK_FAIL

        ; ====================================================================
        ; T09: Read-Only Unit 4 write-protect status ($FC), WRITE/FORMAT -> $2B, READ -> $00
        ; ====================================================================
T09     LDA   #$03
        STA   PARM_STD+0
        LDA   #$04             ; Unit 4 (Read-Only)
        STA   PARM_STD+1
        LDA   #<STATBUF
        STA   PARM_STD+2
        LDA   #>STATBUF
        STA   PARM_STD+3
        LDA   #$00
        STA   PARM_STD+4
        JSR   SP_EP
        DFB   $00              ; STATUS
        DA    PARM_STD
        BCS   :F09
        LDA   STATBUF+0
        CMP   #$FC             ; Online + Write-Protected!
        BNE   :F09

        ; WRITE_BLOCK on Unit 4 -> C=1, A=$2B
        LDA   #<WRBUF
        STA   PARM_STD+2
        LDA   #>WRBUF
        STA   PARM_STD+3
        LDA   #$00
        STA   PARM_STD+4
        STA   PARM_STD+5
        STA   PARM_STD+6
        JSR   SP_EP
        DFB   $02
        DA    PARM_STD
        BCC   :F09
        CMP   #$2B
        BNE   :F09

        ; FORMAT on Unit 4 -> C=1, A=$2B
        LDA   #$01
        STA   PARM_FMT+0
        LDA   #$04
        STA   PARM_FMT+1
        JSR   SP_EP
        DFB   $03
        DA    PARM_FMT
        BCC   :F09
        CMP   #$2B
        BNE   :F09

        ; READ_BLOCK on Unit 4 block 0 -> C=0, A=$00
        LDA   #<RDBUF
        STA   PARM_STD+2
        LDA   #>RDBUF
        STA   PARM_STD+3
        JSR   SP_EP
        DFB   $01
        DA    PARM_STD
        BCS   :F09
        CMP   #$00
        BNE   :F09

        LDX   #$09
        JSR   MARK_PASS
        JMP   T10
:F09    LDX   #$09
        JSR   MARK_FAIL

        ; ====================================================================
        ; T10: LBA boundary check on 64 MiB Unit 3: block $01FFFF OK, block $020000 -> $2D BADBLOCK
        ; ====================================================================
T10     LDA   #$03
        STA   PARM_STD+0
        LDA   #$03             ; Unit 3 (0x020000 blocks)
        STA   PARM_STD+1
        LDA   #<RDBUF
        STA   PARM_STD+2
        LDA   #>RDBUF
        STA   PARM_STD+3
        LDA   #$FF
        STA   PARM_STD+4
        STA   PARM_STD+5
        LDA   #$01             ; Last valid block $01FFFF
        STA   PARM_STD+6
        JSR   SP_EP
        DFB   $01
        DA    PARM_STD
        BCS   :F10

        ; Block $020000 -> out of range -> C=1, A=$2D
        LDA   #$00
        STA   PARM_STD+4
        STA   PARM_STD+5
        LDA   #$02
        STA   PARM_STD+6
        JSR   SP_EP
        DFB   $01
        DA    PARM_STD
        BCC   :F10
        CMP   #$2D
        BNE   :F10

        LDX   #$0A
        JSR   MARK_PASS
        JMP   T11
:F10    LDX   #$0A
        JSR   MARK_FAIL

        ; ====================================================================
        ; T11: Error code suite ($28 NODRIVE, $11 BADUNIT, $01 BADCMD std/ext, $04 BADPCNT, $21 BADCTL, $00 INIT)
        ; ====================================================================
T11     ; unit 5 -> $28 NODRIVE
        LDA   #$03
        STA   PARM_STD+0
        LDA   #$05
        STA   PARM_STD+1
        JSR   SP_EP
        DFB   $01
        DA    PARM_STD
        BCC   :F11
        CMP   #$28
        BNE   :F11

        ; unit 0 READ -> $11 BADUNIT
        LDA   #$00
        STA   PARM_STD+1
        JSR   SP_EP
        DFB   $01
        DA    PARM_STD
        BCC   :F11
        CMP   #$11
        BNE   :F11

        ; Std unknown cmd $07 -> $01 BADCMD (3-byte skip)
        JSR   SP_EP
        DFB   $07
        DA    PARM_STD
        BCC   :F11
        CMP   #$01
        BNE   :F11

        ; Ext unknown cmd $47 -> $01 BADCMD (5-byte skip!)
        JSR   SP_EP
        DFB   $47
        DFB   $00,$50,$03,$00
        BCC   :F11
        CMP   #$01
        BNE   :F11

        ; Bad parmCount -> $04 BADPCNT
        LDA   #$02
        STA   PARM_STD+0
        LDA   #$01
        STA   PARM_STD+1
        JSR   SP_EP
        DFB   $01
        DA    PARM_STD
        BCC   :F11
        CMP   #$04
        BNE   :F11

        ; Bad statusCode -> $21 BADCTL
        LDA   #$03
        STA   PARM_STD+0
        LDA   #$01
        STA   PARM_STD+1
        LDA   #$99
        STA   PARM_STD+4
        JSR   SP_EP
        DFB   $00
        DA    PARM_STD
        BCC   :F11
        CMP   #$21
        BNE   :F11

        ; INIT ($05) -> $00 OK
        LDA   #$01
        STA   PARM_FMT+0
        LDA   #$00
        STA   PARM_FMT+1
        JSR   SP_EP
        DFB   $05
        DA    PARM_FMT
        BCS   :F11
        CMP   #$00
        BNE   :F11

        LDX   #$0B
        JSR   MARK_PASS
        JMP   T12
:F11    LDX   #$0B
        JSR   MARK_FAIL

        ; ====================================================================
        ; T12: ProDOS 16-bit READ ($C70A) after 24/32-bit SmartPort calls (upper LBA clear!)
        ; ====================================================================
T12     LDA   #$00
        STA   RDBUF+0
        STA   RDBUF+1
        STA   RDBUF+4
        LDA   #$01             ; PRODOS READ
        STA   $42
        LDA   #$70             ; Unit 1 (boot ProDOS disk!)
        STA   $43
        LDA   #<RDBUF
        STA   $44
        LDA   #>RDBUF
        STA   $45
        LDA   #$02             ; Block 2 = ProDOS Volume Directory key block!
        STA   $46
        LDA   #$00
        STA   $47
        JSR   PRODOS_EP
        BCS   :F12
        CMP   #$00
        BNE   :F12
        ; ProDOS Volume Directory key block has prev_block == $0000 at +0..+1, storage_type $F0 at +4 high nibble!
        LDA   RDBUF+0
        BNE   :F12
        LDA   RDBUF+1
        BNE   :F12
        LDA   RDBUF+4
        AND   #$F0
        CMP   #$F0
        BNE   :F12
        LDX   #$0C
        JSR   MARK_PASS
        JMP   SUMMARY
:F12    LDX   #$0C
        JSR   MARK_FAIL

        ; ====================================================================
        ; Print summary verdict on line 6 ($0700)
        ; ====================================================================
SUMMARY
        LDA   FAILCNT
        BNE   :SUMFAIL
        LDX   #$00
:SPL    LDA   MSG_PASS,X
        BEQ   DONE_LOOP
        STA   $0700,X
        INX
        BNE   :SPL
:SUMFAIL
        LDX   #$00
:SFL    LDA   MSG_FAIL,X
        BEQ   DONE_LOOP
        STA   $0700,X
        INX
        BNE   :SFL

DONE_LOOP
        JMP   DONE_LOOP

; Restore emulation mode, DBR=$00, D=$0000, S=SAVED_SP
RESTORE_EMU
        SEP   #$30
        MX    %11
        LDA   #$00
        PHA
        PLB
        REP   #$30
        MX    %00
        PLY
        LDA   #$0000
        TCD
        LDX   SAVED_SP
        TXS
        PHY
        SEP   #$30
        MX    %11
        SEC
        XCE
        RTS

; X = test number (1..12)
MARK_PASS
        INC   PASSCNT
        LDA   #'P'+$80
        JMP   SHOW_RES
MARK_FAIL
        INC   FAILCNT
        LDA   #'F'+$80
SHOW_RES
        PHA
        DEX
        TXA
        CMP   #$06
        BCC   :ROW2
        SEC
        SBC   #$06
        ; Row 3 = $0580, 6 chars per cell ("T07:P ")
        ASL
        STA   TMP
        ASL
        CLC
        ADC   TMP
        TAY
        INX
        TXA
        JSR   PUT_TNUM_R3
        PLA
        STA   $0580+4,Y
        RTS
:ROW2   ; Row 2 = $0500, 6 chars per cell ("T01:P ")
        ASL
        STA   TMP
        ASL
        CLC
        ADC   TMP
        TAY
        INX
        TXA
        JSR   PUT_TNUM_R2
        PLA
        STA   $0500+4,Y
        RTS

PUT_TNUM_R2
        PHA
        LDA   #'T'+$80
        STA   $0500+0,Y
        PLA
        JSR   TO_DEC2
        STA   $0500+1,Y
        TXA
        STA   $0500+2,Y
        LDA   #':'+$80
        STA   $0500+3,Y
        RTS

PUT_TNUM_R3
        PHA
        LDA   #'T'+$80
        STA   $0580+0,Y
        PLA
        JSR   TO_DEC2
        STA   $0580+1,Y
        TXA
        STA   $0580+2,Y
        LDA   #':'+$80
        STA   $0580+3,Y
        RTS

; Convert A (1..12) to two high-ASCII decimal chars: A = tens, X = ones
TO_DEC2
        CMP   #10
        BCC   :LT10
        SEC
        SBC   #10
        CLC
        ADC   #$B0
        TAX
        LDA   #$B1
        RTS
:LT10   CLC
        ADC   #$B0
        TAX
        LDA   #$B0
        RTS

TITLE    ASC  "SLOT 7 EXTENDED SMARTPORT TEST"
         DFB  $00
MSG_PASS ASC  "ALL 12 SMARTPORT TESTS PASSED!"
         DFB  $00
MSG_FAIL ASC  "SMARTPORT TEST FAILURE DETECTED"
         DFB  $00

PASSCNT  DFB  $00
FAILCNT  DFB  $00
TMP      DFB  $00
SAVED_SP DW   $0000
PARM_STD DS   8
PARM_FMT DS   4
