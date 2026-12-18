; Shared NMOS 6502 Disk II low-level stepper, 6-and-2 reader, and cycle-exact writer
; Expects zp_slot16 ($E1) = slot * 16, zp_cur_track ($E5) = current track, dec_tab ($2E00) built

zp_tgt_trk   = $ec
zp_retry     = $ed
zp_wr_chk    = $ee
zp_step_idx  = $ef
zp_rw_buf_lo = $f0
zp_rw_buf_hi = $f1
zp_rw_sec    = $f2
zp_rw_tmp    = $f3
zp_rw_cnt    = $f4
zp_gs_speed  = $f5      ; $C036 as found at entry (IIgs only)
zp_sync_lo   = $f6      ; D5 AA search byte counter
zp_sync_hi   = $f7

aux_buf_w    = $2800    ; 86 bytes (same page)
pri_buf_w    = $2900    ; 256 bytes (same page)
hdr_raw      = $2870    ; 8 address field nibbles + DE AA, past aux_buf_w
hdr_vol      = $287a
hdr_trk      = $287b
hdr_sec      = $287c

; IIgs only: save $C036 and clear bit 7 so the CPU runs at 1 MHz. The Disk
; II writer and every delay loop are timed for 1 MHz, and the IIgs ROM runs
; at 2.8 MHz after SmartPort or 3.5" access even with the Control Panel at
; Normal. Other machines: SEC; JSR $FE1F returns carry
; set and nothing is touched. A Disk II boot already did this in
; boot_disk2.asm, so only the SmartPort entry calls it. $FE1F can change X.
iigs_slow:
        sec
        jsr $fe1f
        bcs +
        lda $c036
        sta zp_gs_speed
        and #$7f
        sta $c036
+       rts

; IIgs only: put back the $C036 saved by iigs_slow. Call just before
; jumping to the boot slot, so the booted disk gets the user's speed.
iigs_restore:
        sec
        jsr $fe1f
        bcs +
        lda zp_gs_speed
        sta $c036
+       rts

; Track 1 could not be read: motor off, put the user's speed back, show a
; message with the monitor ROM text routines, and stop in the monitor. The
; menu code past Track 0 is not loaded, so only ROM entry points common to
; every Apple II model are used: SETVID $FE93, SETKBD $FE89, INIT $FB2F,
; HOME $FC58, COUT $FDED, MONZ $FF69.
disk2_fatal:
        ldx zp_slot16
        lda $c088,x             ; motor off
        jsr iigs_restore
        jsr $fe93
        jsr $fe89
        jsr $fb2f
        jsr $fc58
        ldy #$00
-       lda fatal_msg,y
        beq +
        ora #$80
        jsr $fded
        iny
        bne -
+       jmp $ff69

fatal_msg:
        !text "ESFLOPPY MENU: DISK II READ ERROR, TRACK 1", $8d
        !text "CHECK THE CABLE AND THE MENU DISK, THEN RESET", $8d, 0

; Seek head from zp_cur_track to track A (0..35)
disk2_seek:
        sta zp_tgt_trk
        ; The phase lines are shared by both drives, but each head sits at its
        ; own track. Start the phase walk from this drive's head (2 phases per
        ; track), not from wherever the other drive left zp_step_idx.
        lda zp_cur_track
        asl
        sta zp_step_idx
        ldx zp_slot16
seek_lp:
        lda zp_cur_track
        cmp zp_tgt_trk
        beq seek_done
        bcc seek_in

        jsr step_out
        jsr step_out
        dec zp_cur_track
        jmp seek_lp

seek_in:
        jsr step_in
        jsr step_in
        inc zp_cur_track
        jmp seek_lp

seek_done:
        lda zp_step_idx
        and #$03
        jmp phase_off

step_in:
        lda zp_step_idx
        and #$03
        jsr phase_off
        inc zp_step_idx
        lda zp_step_idx
        and #$03
        jsr phase_on
        jmp settle_4ms

step_out:
        lda zp_step_idx
        and #$03
        jsr phase_off
        dec zp_step_idx
        lda zp_step_idx
        and #$03
        jsr phase_on
        jmp settle_4ms

phase_off:
        asl
        ora zp_slot16
        tay
        lda $c080,y
        rts

phase_on:
        asl
        ora zp_slot16
        tay
        lda $c081,y
        rts

settle_4ms:
        ldy #$08
        lda #$00
-       sbc #$01
        bne -
        dey
        bne -
        rts

; Read physical sector zp_rw_sec on zp_cur_track into (zp_rw_buf_lo)
; Returns Carry clear on success, Carry set on failure
disk2_read_phys_sector:
        ldx zp_slot16
        lda #$40
        sta zp_retry
rd_hdr_retry:
        dec zp_retry
        beq rd_fail
rd_find_hdr:
        jsr rw_rd_d5aa
        bcs rd_fail
        cmp #$96
        bne rd_hdr_retry
        jsr rw_rd_hdr
        lda hdr_trk
        cmp zp_cur_track
        bne rd_hdr_retry
        lda hdr_sec
        cmp zp_rw_sec
        bne rd_hdr_retry

        lda #$20
        sta zp_rw_cnt
rd_wait_data:
        dec zp_rw_cnt
        beq rd_hdr_retry
        jsr rw_rd_d5aa
        bcs rd_fail
        cmp #$ad
        bne rd_wait_data

        ; 26-cycle/byte aux read (stored reversed 85..0)
        lda #$55
        sta zp_rw_tmp
        lda #$00
rd_aux_lp:
        ldy $c08c,x
        bpl rd_aux_lp
        eor dec_tab,y
        ldy zp_rw_tmp
        sta aux_buf_w,y
        dec zp_rw_tmp
        bpl rd_aux_lp

        ; 27-cycle/byte primary read
        ldy #$00
        sty zp_rw_tmp
rd_pri_lp:
        ldy $c08c,x
        bpl rd_pri_lp
        eor dec_tab,y
        ldy zp_rw_tmp
        sta (zp_rw_buf_lo),y
        inc zp_rw_tmp
        bne rd_pri_lp

rd_chk_lp:
        ldy $c08c,x
        bpl rd_chk_lp
        cmp dec_tab,y
        bne rd_hdr_retry

        ; Post-nibblize in place from aux_buf_w[$55..$00]
        ldy #$00
        ldx #$55
rd_post_lp:
        lda (zp_rw_buf_lo),y
        lsr aux_buf_w,x
        rol
        lsr aux_buf_w,x
        rol
        sta (zp_rw_buf_lo),y
        dex
        bpl +
        ldx #$55
+       iny
        bne rd_post_lp
        ldx zp_slot16
        clc
        rts

rd_fail:
        sec
        rts

; Find D5 AA and return the byte after it (96 or AD) in A, Carry clear.
; Gives up after $3000 bytes (about two revolutions) with A = $00
; and Carry set. The found path falls into rw_rd_byte with only a CLC
; added, so the mark byte timing is as before. The wait for each nibble
; in rw_rd_byte is still unbounded.
rdsy_tmo:
        lda #$00
        sec
        rts
rw_rd_d5aa:
        lda #$00
        sta zp_sync_lo
        lda #$d0
        sta zp_sync_hi
rdsy_lp:
        inc zp_sync_lo
        bne +
        inc zp_sync_hi
        beq rdsy_tmo
+       jsr rw_rd_byte
        cmp #$d5
        bne rdsy_lp
        jsr rw_rd_byte
        cmp #$aa
        bne rdsy_lp
        clc                     ; found: fall into rw_rd_byte for the mark byte
rw_rd_byte:
        lda $c08c,x
        bpl rw_rd_byte
        rts

; Read the 8 address field nibbles (volume, track, sector and
; checksum, each as two 4-and-4 nibbles) and the DE AA epilogue in one
; tight loop, then decode. From one nibble read to the next poll is 18
; cycles, well inside the 32 cycles a nibble lasts. The old JSR per nibble
; took 35 to 41 cycles and missed the sector nibble when the data hold is
; short. The epilogue is read here too because the decode takes
; longer than the 2 nibbles that follow the checksum.
; In: X = slot * 16. Out: hdr_vol, hdr_trk, hdr_sec, epilogue in
; hdr_raw+8 and hdr_raw+9. A and Y changed.
rw_rd_hdr:
        ldy #$00
rdh_lp:
        lda $c08c,x             ; 4
        bpl rdh_lp              ; 2 (3 when taken)
        sta hdr_raw,y           ; 5
        iny                     ; 2
        cpy #$0a                ; 2
        bne rdh_lp              ; 3
        lda hdr_raw+0
        sec
        rol
        and hdr_raw+1
        sta hdr_vol
        lda hdr_raw+2
        sec
        rol
        and hdr_raw+3
        sta hdr_trk
        lda hdr_raw+4
        sec
        rol
        and hdr_raw+5
        sta hdr_sec
        rts

; Write physical sector zp_rw_sec on zp_cur_track from (zp_rw_buf_lo)
; Pre-nibblizes and GCR-encodes before entering exact 32-cycle write section.
disk2_write_phys_sector:
        ldy #$00
pre_lp:
        cpy #$56
        bcs pre_done
        sty zp_rw_cnt

        ; bits 1:0 from byte[i] -> swap2 -> zp_rw_tmp, pri_buf_w[i] = byte[i] >> 2
        lda (zp_rw_buf_lo),y
        and #$03
        tax
        lda swap2_tab,x
        sta zp_rw_tmp
        lda (zp_rw_buf_lo),y
        lsr
        lsr
        sta pri_buf_w,y

        ; bits 3:2 from byte[i+86]
        clc
        tya
        adc #$56
        tay
        lda (zp_rw_buf_lo),y
        and #$03
        tax
        lda swap2_tab,x
        asl
        asl
        ora zp_rw_tmp
        sta zp_rw_tmp
        lda (zp_rw_buf_lo),y
        lsr
        lsr
        sta pri_buf_w,y

        ; bits 5:4 from byte[i+172] when i < 84, else byte[i-84]
        ldy zp_rw_cnt
        cpy #$54
        bcs pre_hi_wrap
        tya
        adc #$ac
        tay
        jmp pre_hi_do
pre_hi_wrap:
        tya
        sec
        sbc #$54
        tay
pre_hi_do:
        lda (zp_rw_buf_lo),y
        and #$03
        tax
        lda swap2_tab,x
        asl
        asl
        asl
        asl
        ora zp_rw_tmp
        ldy zp_rw_cnt
        sta aux_buf_w,y

        cpy #$54
        bcs pre_next_i
        tya
        clc
        adc #$ac
        tay
        lda (zp_rw_buf_lo),y
        lsr
        lsr
        sta pri_buf_w,y
        ldy zp_rw_cnt
pre_next_i:
        iny
        jmp pre_lp

pre_done:
        ; XOR-chain and GCR-encode aux_buf_w[0..85]
        lda #$00
        sta zp_wr_chk
        ldy #$00
enc_aux_lp:
        lda aux_buf_w,y
        tax
        eor zp_wr_chk
        stx zp_wr_chk
        tax
        lda enc_tab,x
        sta aux_buf_w,y
        iny
        cpy #$56
        bne enc_aux_lp

        ; Reverse aux_buf_w[0..85] so DEY; BPL from Y=$55..$00 transmits in wire order
        ldx #$00
        ldy #$55
rev_lp:
        lda aux_buf_w,x
        pha
        lda aux_buf_w,y
        sta aux_buf_w,x
        pla
        sta aux_buf_w,y
        inx
        dey
        cpy #$2b
        bcs rev_lp

        ; XOR-chain and GCR-encode pri_buf_w[0..255]
        ldy #$00
enc_pri_lp:
        lda pri_buf_w,y
        tax
        eor zp_wr_chk
        stx zp_wr_chk
        tax
        lda enc_tab,x
        sta pri_buf_w,y
        iny
        bne enc_pri_lp

        ldx zp_wr_chk
        lda enc_tab,x
        sta zp_wr_chk

        ; Hunt matching address header on disk
        ldx zp_slot16
        lda #$24
        sta zp_retry
wr_hunt_hdr:
        dec zp_retry
        beq wr_fail
        jsr rw_rd_d5aa
        bcs wr_fail
        cmp #$96
        bne wr_hunt_hdr
        jsr rw_rd_hdr
        lda hdr_trk
        cmp zp_cur_track
        bne wr_hunt_hdr
        lda hdr_sec
        cmp zp_rw_sec
        bne wr_hunt_hdr

        lda hdr_raw+8           ; epilogue read by rw_rd_hdr
        cmp #$de
        bne wr_hunt_hdr
        lda hdr_raw+9
        cmp #$aa
        bne wr_hunt_hdr

        ; The decode and checks above already took about 3 nibbles past
        ; the AA, so the EB is gone. Turn the write on in the gap now, well
        ; before the old data field mark.
        jmp write_timing_page

wr_fail:
        sec
        rts

; Timing-critical 32-cycle/byte write section aligned within one 256-byte page
        !align 255, 0
; Standard Disk II write timing. Write starts with Q6H then Q7L
; (status read, bit 7 = write protected), then STA Q7H loads the first sync
; byte with Q6 still high and turns the write on. Every byte is STA $C08D,X
; (Q6H, load) followed at once by ORA $C08C,X (Q6L, shift), back to back.
; Sync bytes are 40 cycles apart (10 bits), all others 32. Cycle counts in
; brackets are from the end of the store before.
write_timing_page:
        lda $c08d,x             ; Q6H: sense write protect
        lda $c08e,x             ; Q7L: status, bit 7 = write protected
        bpl wr_go
        jmp wr_prot
wr_go:
        lda #$ff
        ldy #$04                ; 4 more sync bytes after this one
        sta $c08f,x             ; Q7H with Q6H: load Sync 1 ($FF), write on
        ora $c08c,x             ; 4 Q6L (A stays $FF)
        bit $00                 ; 3 (7)
        nop                     ; 2 (9), same as dey + bne taken
wr_sync_lp:
        pha                     ; 3
        pla                     ; 4 (16)
        pha                     ; 3
        pla                     ; 4 (23)
        pha                     ; 3
        pla                     ; 4 (30)
        bit $00                 ; 3 (33)
        nop                     ; 2 (35)
        sta $c08d,x             ; 5 (40) Sync 2 to 5
        ora $c08c,x             ; 4 Q6L
        dey                     ; 2 (6)
        bne wr_sync_lp          ; 3 (9) taken, 2 (8) at the end

        pha                     ; 3 (11)
        pla                     ; 4 (15)
        pha                     ; 3 (18)
        pla                     ; 4 (22)
        pha                     ; 3 (25)
        pla                     ; 4 (29)
        nop                     ; 2 (31)
        nop                     ; 2 (33)
        lda #$d5                ; 2 (35)
        sta $c08d,x             ; 5 (40)
        ora $c08c,x             ; 4 Q6L
        pha                     ; 3 (7)
        pla                     ; 4 (11)
        pha                     ; 3 (14)
        pla                     ; 4 (18)
        bit $00                 ; 3 (21)
        nop                     ; 2 (23)
        nop                     ; 2 (25)
        lda #$aa                ; 2 (27)
        sta $c08d,x             ; 5 (32)
        ora $c08c,x             ; 4 Q6L
        pha                     ; 3 (7)
        pla                     ; 4 (11)
        pha                     ; 3 (14)
        pla                     ; 4 (18)
        bit $00                 ; 3 (21)
        nop                     ; 2 (23)
        nop                     ; 2 (25)
        lda #$ad                ; 2 (27)
        sta $c08d,x             ; 5 (32)
        ora $c08c,x             ; 4 Q6L
        ldy #$55                ; 2 (6)
        bit $00                 ; 3 (9), same as dey + bpl taken
write_aux_loop:
        lda aux_buf_w,y         ; 4 (13) page-aligned, no page cross
        pha                     ; 3
        pla                     ; 4 (20)
        bit $00                 ; 3 (23)
        nop                     ; 2 (25)
        nop                     ; 2 (27)
        sta $c08d,x             ; 5 (32)
        ora $c08c,x             ; 4 Q6L
        dey                     ; 2 (6)
        bpl write_aux_loop      ; 3 (9) taken, 2 (8) at the end
write_aux_end:

        lda pri_buf_w           ; 4 (12) pri_buf_w[0]
        ldy #$01                ; 2 (14)
        pha                     ; 3 (17)
        pla                     ; 4 (21)
        bit $00                 ; 3 (24)
        bit $00                 ; 3 (27)
        sta $c08d,x             ; 5 (32)
        ora $c08c,x             ; 4 Q6L
        bit $00                 ; 3 (7)
        nop                     ; 2 (9), same as iny + bne taken
write_pri_loop:
        lda pri_buf_w,y         ; 4 (13) page-aligned, no page cross
        pha                     ; 3
        pla                     ; 4 (20)
        bit $00                 ; 3 (23)
        nop                     ; 2 (25)
        nop                     ; 2 (27)
        sta $c08d,x             ; 5 (32)
        ora $c08c,x             ; 4 Q6L
        iny                     ; 2 (6)
        bne write_pri_loop      ; 3 (9) taken, 2 (8) at the end
write_pri_end:

        lda zp_wr_chk           ; 3 (11) checksum
        pha                     ; 3 (14)
        pla                     ; 4 (18)
        pha                     ; 3 (21)
        pla                     ; 4 (25)
        nop                     ; 2 (27)
        sta $c08d,x             ; 5 (32)
        ora $c08c,x             ; 4 Q6L
        pha                     ; 3 (7)
        pla                     ; 4 (11)
        pha                     ; 3 (14)
        pla                     ; 4 (18)
        bit $00                 ; 3 (21)
        nop                     ; 2 (23)
        nop                     ; 2 (25)
        lda #$de                ; 2 (27)
        sta $c08d,x             ; 5 (32) epilogue $DE
        ora $c08c,x             ; 4 Q6L
        pha                     ; 3 (7)
        pla                     ; 4 (11)
        pha                     ; 3 (14)
        pla                     ; 4 (18)
        bit $00                 ; 3 (21)
        nop                     ; 2 (23)
        nop                     ; 2 (25)
        lda #$aa                ; 2 (27)
        sta $c08d,x             ; 5 (32) epilogue $AA
        ora $c08c,x             ; 4 Q6L
        pha                     ; 3 (7)
        pla                     ; 4 (11)
        pha                     ; 3 (14)
        pla                     ; 4 (18)
        bit $00                 ; 3 (21)
        nop                     ; 2 (23)
        nop                     ; 2 (25)
        lda #$eb                ; 2 (27)
        sta $c08d,x             ; 5 (32) epilogue $EB
        ora $c08c,x             ; 4 Q6L
        pha                     ; 3 (7)
        pla                     ; 4 (11)
        pha                     ; 3 (14)
        pla                     ; 4 (18)
        bit $00                 ; 3 (21)
        nop                     ; 2 (23)
        nop                     ; 2 (25)
        lda #$ff                ; 2 (27)
        sta $c08d,x             ; 5 (32) trailing $FF
        ora $c08c,x             ; 4 Q6L
        pha                     ; 3 (7)
        pla                     ; 4 (11)
        pha                     ; 3 (14)
        pla                     ; 4 (18)
        pha                     ; 3 (21)
        pla                     ; 4 (25)
        bit $00                 ; 3 (28)
        lda $c08e,x             ; 4 (32) Q7L: write off once the $FF is out
        lda $c08c,x             ; Q6L: read mode
        clc
        rts
wr_prot:
        lda $c08c,x             ; Q6L: back to read mode
        sec
        rts
write_timing_end:

; Load Track 1 Logical Sectors 0..14 into $1900..$27FF in one track revolution
disk2_load_track1:
        lda #$01
        jsr disk2_seek
        lda #$00
        sta zp_rw_buf_lo
        lda #$0f
        sta zp_rw_cnt           ; 15 logical sectors remaining (0..14)
        lda #$00
        sta zp_retry            ; 256 address marks, about 16 revolutions
        ldx zp_slot16

trk1_sec_lp:
        dec zp_retry            ; bounded, so a bad Track 1 shows an error
        bne +
trk1_fatal:
        jmp disk2_fatal
+       jsr rw_rd_d5aa
        bcs trk1_fatal          ; no address mark in two revolutions
        cmp #$96
        bne trk1_sec_lp
        jsr rw_rd_hdr           ; inline address field read
        lda hdr_trk
        cmp #$01
        bne trk1_sec_lp
        lda hdr_sec
        cmp #$10
        bcs trk1_sec_lp
        tay
        lda trk1_phys_to_page,y
        beq trk1_sec_lp
        sta zp_rw_buf_hi
        sty zp_rw_sec

trk1_data:
        jsr rw_rd_d5aa
        bcs trk1_fatal          ; (2 cy not taken, before the data)
        cmp #$ad
        bne trk1_sec_lp         ; no data mark after the header: count a retry

        lda #$55
        sta zp_rw_tmp
        lda #$00
trk1_aux_lp:
        ldy $c08c,x
        bpl trk1_aux_lp
        eor dec_tab,y
        ldy zp_rw_tmp
        sta aux_buf_w,y
        dec zp_rw_tmp
        bpl trk1_aux_lp

        ldy #$00
        sty zp_rw_tmp
trk1_pri_lp:
        ldy $c08c,x
        bpl trk1_pri_lp
        eor dec_tab,y
        ldy zp_rw_tmp
        sta (zp_rw_buf_lo),y
        inc zp_rw_tmp
        bne trk1_pri_lp

trk1_chk_lp:
        ldy $c08c,x
        bpl trk1_chk_lp
        cmp dec_tab,y
        bne trk1_sec_lp

        ldy #$00
        ldx #$55
trk1_post_lp:
        lda (zp_rw_buf_lo),y
        lsr aux_buf_w,x
        rol
        lsr aux_buf_w,x
        rol
        sta (zp_rw_buf_lo),y
        dex
        bpl +
        ldx #$55
+       iny
        bne trk1_post_lp

        ldx zp_slot16
        ldy zp_rw_sec
        lda #$00
        sta trk1_phys_to_page,y
        dec zp_rw_cnt
        beq +
        jmp trk1_sec_lp
+       rts

; Maps Track 1 physical sector 0..15 to $18 + dosPhysToLog[phys], skipping logical sector 15 ($27)
trk1_phys_to_page:
        !byte $19, $20, $27, $1f, $26, $1e, $25, $1d
        !byte $24, $1c, $23, $1b, $22, $1a, $21, $00

swap2_tab:
        !byte $00, $02, $01, $03

; Identical to GCRLib.cpp::gcr_6to8[64]
enc_tab:
        !byte $96, $97, $9a, $9b, $9d, $9e, $9f, $a6
        !byte $a7, $ab, $ac, $ad, $ae, $af, $b2, $b3
        !byte $b4, $b5, $b6, $b7, $b9, $ba, $bb, $bc
        !byte $bd, $be, $bf, $cb, $cd, $ce, $cf, $d3
        !byte $d6, $d7, $d9, $da, $db, $dc, $dd, $de
        !byte $df, $e5, $e6, $e7, $e9, $ea, $eb, $ec
        !byte $ed, $ee, $ef, $f2, $f3, $f4, $f5, $f6
        !byte $f7, $f9, $fa, $fb, $fc, $fd, $fe, $ff
