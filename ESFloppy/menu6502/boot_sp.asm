; Bare-metal NMOS 6502 SmartPort boot block (Block 0 -> $0800, entered at $0801)
; Finds SmartPort dispatcher ($CnFF + 3), loads Blocks 1..15 into $0A00..$27FF, and enters menu.
!cpu 6502
* = $0800

zp_transport = $e0
zp_slot16    = $e1
zp_slot_hi   = $e2
zp_sp_lo     = $e3
zp_sp_hi     = $e4
zp_cur_track = $e5
zp_ptr_lo    = $e6
zp_ptr_hi    = $e7
zp_blk_rem   = $e8

        !byte $01               ; SmartPort / ProDOS boot signature byte at $0800

start:
        ; Check ProDOS boot unit at $43 (high nibble 1..7) first, then scan $C7..$C1
        lda $43
        and #$70
        beq scan_slots
        lsr
        lsr
        lsr
        lsr
        ora #$c0
        jsr check_sp_slot
        bcc found_slot

scan_slots:
        lda #$c7
scan_lp:
        jsr check_sp_slot
        bcc found_slot
        sec
        sbc #$01
        cmp #$c0
        bne scan_lp
hang:
        jmp sp_fatal            ; No SmartPort interface found

found_slot:
        ; A holds $Cn ($C1..$C7)
        sta zp_slot_hi
        and #$07
        asl
        asl
        asl
        asl
        sta zp_slot16
        lda #$01
        sta zp_transport
        lda #$00
        sta zp_cur_track

        ; Read dispatcher offset from $CnFF, compute SmartPort entry = $Cn00 + offset + 3
        sta zp_ptr_lo
        lda zp_slot_hi
        sta zp_ptr_hi
        ldy #$ff
        lda (zp_ptr_lo),y
        clc
        adc #$03
        sta zp_sp_lo
        lda zp_slot_hi
        adc #$00
        sta zp_sp_hi

        ; Patch both JSR dispatch call sites to zp_sp_lo / zp_sp_hi (boot block lives in RAM at $0800)
        lda zp_sp_lo
        sta sp_call_patch+1
        lda zp_sp_hi
        sta sp_call_patch+2

        ; Load Blocks 1..15 into $0A00..$27FF (15 blocks * 512 B = 7680 B)
        lda #$01
        sta sp_lba
        lda #$00
        sta sp_lba+1
        sta sp_lba+2
        sta sp_buf
        lda #$0a
        sta sp_buf+1
        lda #15
        sta zp_blk_rem

load_lp:
sp_call_patch:
        jsr $0000
        !byte $01               ; SmartPort READ_BLOCK
        !word sp_plist
        bcc +
        jmp hang
+

        inc sp_lba
        clc
        lda sp_buf+1
        adc #$02
        sta sp_buf+1
        dec zp_blk_rem
        bne load_lp

        jmp $0a00

; Input: A = $Cn. Returns Carry clear if $Cn matches SmartPort ROM ID bytes, Carry set otherwise
check_sp_slot:
        sta zp_ptr_hi
        lda #$00
        sta zp_ptr_lo
        ldy #$01
        lda (zp_ptr_lo),y
        cmp #$20
        bne not_sp
        ldy #$03
        lda (zp_ptr_lo),y
        bne not_sp
        ldy #$05
        lda (zp_ptr_lo),y
        cmp #$03
        bne not_sp
        ldy #$07
        lda (zp_ptr_lo),y
        bne not_sp
        lda zp_ptr_hi
        clc
        rts
not_sp:
        sec
        rts

; No SmartPort interface found, or a block read failed. Say so
; on screen and drop to the monitor, not a silent spin.
sp_fatal:
        jsr $fe93               ; SETVID
        jsr $fe89               ; SETKBD
        jsr $fb2f               ; INIT
        jsr $fc58               ; HOME
        ldy #$00
-       lda sp_fatal_msg,y
        beq +
        ora #$80
        jsr $fded               ; COUT
        iny
        bne -
+       jmp $ff69               ; monitor

sp_fatal_msg:
        !text "ESFLOPPY MENU: SMARTPORT BOOT READ ERROR", $8d
        !text "CHECK THE CABLE AND THE MENU IMAGE, THEN RESET", $8d, 0

sp_plist:
        !byte $03               ; param count
        !byte $01               ; SmartPort Unit 1
sp_buf:
        !word $0a00
sp_lba:
        !byte $01, $00, $00
