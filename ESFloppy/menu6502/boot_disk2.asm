; Bare-metal NMOS 6502 Disk II boot sector (Track 0 Physical Sector 0 -> $0800)
; Loaded by Apple II $C600 ROM with X = slot * 16. Loads Track 0 Logical Sectors 1..15 to $0A00..$18FF.
!cpu 6502
* = $0800

zp_transport = $e0
zp_slot16    = $e1
zp_slot_hi   = $e2
zp_cur_track = $e5
zp_tmp       = $e6
zp_sec       = $e8
zp_rem       = $e9
zp_dst_lo    = $ea
zp_dst_hi    = $eb
zp_gs_speed  = $f5      ; $C036 as found, put back by iigs_restore before the boot jump

aux_buf      = $2800    ; 86 bytes
dec_tab      = $2e00    ; $2E96..$2EFF decode table (preserves $03F0..$03FF vectors)

        !byte $01       ; Apple II Disk II ROM sector count = 1

start:
        stx zp_slot16
        ; IIgs: save $C036 and clear bit 7 for 1 MHz. At 2.8 MHz the read
        ; loops below can take one nibble twice, the checksum never passes,
        ; and Track 0 is read forever with no step. Other models
        ; return carry set from $FE1F and skip this. $FE1F can change X, so
        ; X is reloaded from zp_slot16 before any Disk II access.
        sec
        jsr $fe1f
        bcs +
        lda $c036
        sta zp_gs_speed
        and #$7f
        sta $c036
+       lda #$00
        sta zp_transport
        sta zp_cur_track
        sta zp_dst_lo

        ; Build 6-and-2 inverse decode table at $2E83..$2EFF (valid nibbles land at $2E96..$2EFF)
        ldy #$00
        ldx #$03
tbl_lp:
        stx zp_tmp
        txa
        asl
        bit zp_tmp
        beq tbl_nx
        ora zp_tmp
        eor #$ff
        and #$7e
        clc
tbl_ck:
        bcs tbl_nx
        lsr
        bne tbl_ck
        tya
        sta dec_tab + $80,x
        iny
tbl_nx:
        inx
        bpl tbl_lp

        ldx zp_slot16
        lda #$0f
        sta zp_rem

sec_lp:
        jsr find_d5aa
        cmp #$96
        bne sec_lp
        jsr rd_44               ; volume (ignored)
        jsr rd_44               ; track (must be 0)
        bne sec_lp
        jsr rd_44               ; physical sector
        cmp #$10
        bcs sec_lp
        tay
        lda phys_to_page,y
        beq sec_lp
        sta zp_dst_hi
        sty zp_sec

d5_data:
        jsr find_d5aa
        cmp #$ad
        bne d5_data

        ; 26-cycle/byte aux read (stored reversed 85..0 so Y counts down without clobbering A)
        lda #$55
        sta zp_tmp
        lda #$00
aux_lp:
        ldy $c08c,x
        bpl aux_lp
        eor dec_tab,y
        ldy zp_tmp
        sta aux_buf,y
        dec zp_tmp
        bpl aux_lp

        ; 27-cycle/byte primary read (A holds running XOR nibble throughout)
        ldy #$00
        sty zp_tmp
pri_lp:
        ldy $c08c,x
        bpl pri_lp
        eor dec_tab,y
        ldy zp_tmp
        sta (zp_dst_lo),y
        inc zp_tmp
        bne pri_lp

chk_lp:
        ldy $c08c,x
        bpl chk_lp
        cmp dec_tab,y
        bne sec_lp

        ; Post-nibblize in place using aux_buf[$55..$00]
        ldy #$00
        ldx #$55
post_lp:
        lda (zp_dst_lo),y
        lsr aux_buf,x
        rol
        lsr aux_buf,x
        rol
        sta (zp_dst_lo),y
        dex
        bpl +
        ldx #$55
+       iny
        bne post_lp

        ldx zp_slot16
        ldy zp_sec
        lda #$00
        sta phys_to_page,y
        dec zp_rem
        beq boot_done
        jmp sec_lp
boot_done:
        jmp $0a00

find_d5aa:
        jsr rd_byte
        cmp #$d5
        bne find_d5aa
        jsr rd_byte
        cmp #$aa
        bne find_d5aa
rd_byte:
        lda $c08c,x
        bpl rd_byte
        rts

rd_44:
        jsr rd_byte
        sec
        rol
        sta zp_tmp
        jsr rd_byte
        and zp_tmp
        rts

; Maps physical sector 0..15 to destination page ($09 + dosPhysToLog[phys]), 0 marks skipped/done
phys_to_page:
        !byte $00, $10, $17, $0f, $16, $0e, $15, $0d
        !byte $14, $0c, $13, $0b, $12, $0a, $11, $18
