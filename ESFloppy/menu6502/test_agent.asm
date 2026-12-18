; Bare-metal NMOS 6502 ESFloppy WiFi Test Agent ($0A00..$27FF, <= 7680 B)
; Boots from virtual SmartPort Unit 1 or Disk II D1 when Test Agent is armed.
!cpu 6502
* = $0a00

zp_transport   = $e0
zp_slot16      = $e1
zp_slot_hi     = $e2
zp_sp_lo       = $e3
zp_sp_hi       = $e4
zp_cur_track   = $e5

; Agent state in user zero page ($80..$BF)
zp_seq         = $80
zp_mb_sp_lo    = $81
zp_mb_sp_hi    = $82
zp_tg_sp_lo    = $83
zp_tg_sp_hi    = $84
zp_tmp0        = $85
zp_tmp1        = $86
zp_tmp2        = $87
zp_tmp3        = $88
zp_chk_acc     = $89
zp_chk_lo      = $8a
zp_chk_hi      = $8b
zp_sec_cnt     = $8c
zp_sp_blk_cnt  = $8d
zp_row_lo      = $8e
zp_row_hi      = $8f
zp_str_lo      = $90
zp_str_hi      = $91
zp_col         = $92
zp_job_id_lo   = $93
zp_job_id_hi   = $94
zp_op          = $95
zp_unit        = $96
zp_cnt_lo      = $97
zp_cnt_hi      = $98
zp_rel_lo      = $99
zp_rel_hi      = $9a
zp_err_lo      = $9b
zp_err_hi      = $9c
zp_bad_lo      = $9d
zp_bad_hi      = $9e
zp_done_0      = $9f
zp_done_1      = $a0
zp_done_2      = $a1
zp_vbl_0       = $a2
zp_vbl_1       = $a3
zp_vbl_2       = $a4
zp_vbl_prev    = $a5
zp_crc_lo      = $a6
zp_crc_hi      = $a7
zp_det_0       = $a8
zp_det_1       = $a9
zp_det_2       = $aa
zp_det_3       = $ab
zp_status      = $ac
zp_extra_len   = $ad
zp_d2_slot16   = $ae
zp_d2_trk0     = $af
zp_d2_trk1     = $b0
zp_dec_built   = $b1
zp_lfsr0       = $b2
zp_lfsr1       = $b3
zp_lba0        = $b4
zp_lba1        = $b5
zp_lba2        = $b6
zp_speed_scale = $b7
zp_jmp_lo      = $b8
zp_jmp_hi      = $b9
zp_d2_motor    = $ba    ; 1 after the agent turned the Disk II motor on
zp_settle      = $bb
SP_SETTLE_100MS = 3     ; Disk II settle before a SmartPort call, x 100 ms

cmd_buf        = $0200
dec_tab        = $2e00
sp_blk_buf     = $2a00  ; 512-byte SmartPort mailbox write block
rsp_buf        = $3000  ; 4096-byte mailbox reply buffer
work_buf       = $4000  ; 512-byte target I/O buffer
job_rec        = $4200  ; 16-byte saved job parameters (reply[16..31])
extra_buf      = $4240  ; 224-byte staging buffer for extra CMD_TEST_RESULT bytes

CMD_BOOT        = $07
CMD_TEST_NEXT   = $40
CMD_TEST_RESULT = $41

TEST_OP_IDLE       = 0
TEST_OP_PING       = 1
TEST_OP_SCREEN     = 2
TEST_OP_SP_STATUS  = 3
TEST_OP_SP_READ    = 4
TEST_OP_SP_WRITE   = 5
TEST_OP_D525_READ  = 6
TEST_OP_D525_WRITE = 7
TEST_OP_SEEK_SWEEP = 8
TEST_OP_MIX        = 9
TEST_OP_BOOT       = 10

        jmp agent_entry

        !src "disk2_rwts.inc"

agent_entry:
        lda #$00
        sta zp_step_idx
        sta zp_seq
        sta zp_dec_built
        sta zp_d2_motor
        lda #$ff
        sta zp_d2_trk0
        sta zp_d2_trk1
        lda #$60
        sta zp_d2_slot16

        lda zp_transport
        bne ae_sp_init

        ; Booted from Disk II: finish loading Track 1, compute zp_slot_hi, mark dec_tab ready
        lda zp_slot16
        lsr
        lsr
        lsr
        lsr
        ora #$c0
        sta zp_slot_hi
        lda #$01
        sta zp_dec_built
        sta zp_d2_motor         ; the boot left the Disk II motor on
        lda #$00
        sta zp_d2_trk0
        lda zp_slot16
        sta zp_d2_slot16
        jsr disk2_load_track1
        lda zp_cur_track        ; D1 head position after the boot
        sta zp_d2_trk0
        jmp ae_banner

ae_sp_init:
        ; Disk II boots got 1 MHz in boot_disk2.asm, which also saved $C036.
        ; A SmartPort boot does it here, before any Disk II I/O.
        jsr iigs_slow
        ; Save mailbox SmartPort dispatcher address ($Cnxx) from boot_sp zero page
        lda zp_sp_lo
        sta zp_mb_sp_lo
        sta mb_sp_wr_call+1
        sta mb_sp_rd_call+1
        lda zp_sp_hi
        sta zp_mb_sp_hi
        sta mb_sp_wr_call+2
        sta mb_sp_rd_call+2

ae_banner:
        ; Detect IIgs fast speed
        lda #$01
        sta zp_speed_scale
        sec
        jsr $fe1f
        bcs +
        lda $c036
        bpl +
        lda #$03
        sta zp_speed_scale
+
        jsr clear_screen
        ldy #$00
        jsr set_row_y
        lda #<str_hdr
        ldx #>str_hdr
        jsr print_str
        ldy #$01
        jsr set_row_y
        lda #<str_wait
        ldx #>str_wait
        jsr print_str

poll_loop:
        ; Send MENU_CMD_TEST_NEXT ($40)
        jsr zero_cmd_buf
        lda #CMD_TEST_NEXT
        sta cmd_buf+6
        jsr send_mailbox_cmd
        bne poll_delay
        lda rsp_buf+18          ; op
        beq poll_delay

        ; Save rsp_buf+16..31 into job_rec
        ldx #$0f
-       lda rsp_buf+16,x
        sta job_rec,x
        dex
        bpl -

        lda job_rec+0
        sta zp_job_id_lo
        lda job_rec+1
        sta zp_job_id_hi
        lda job_rec+2
        sta zp_op
        lda job_rec+3
        sta zp_unit

        jsr init_result_vars
        jsr show_job_line
        jsr dispatch_job
        jsr send_test_result
        jmp poll_loop

poll_delay:
        jsr wait_100ms
        jmp poll_loop

; ---------------------------------------------------------------------------
; Job Dispatcher
; ---------------------------------------------------------------------------
dispatch_job:
        lda zp_op
        cmp #TEST_OP_PING
        beq dj_ping
        cmp #TEST_OP_SCREEN
        beq dj_screen
        cmp #TEST_OP_SP_STATUS
        beq dj_sp_status
        cmp #TEST_OP_SP_READ
        beq dj_sp_read
        cmp #TEST_OP_SP_WRITE
        beq dj_sp_write
        cmp #TEST_OP_D525_READ
        beq dj_d525_read
        cmp #TEST_OP_D525_WRITE
        beq dj_d525_write
        cmp #TEST_OP_SEEK_SWEEP
        beq dj_seek_sweep
        cmp #TEST_OP_MIX
        beq dj_mix
        cmp #TEST_OP_BOOT
        beq dj_boot
        lda #$08                ; MENU_ERR_BAD_ARG
        sta zp_status
        rts

dj_ping:       jmp do_op_ping
dj_screen:     jmp do_op_screen
dj_sp_status:  jmp do_op_sp_status
dj_sp_read:    jmp do_op_sp_read
dj_sp_write:   jmp do_op_sp_write
dj_d525_read:  jmp do_op_d525_read
dj_d525_write: jmp do_op_d525_write
dj_seek_sweep: jmp do_op_seek_sweep
dj_mix:        jmp do_op_mix
dj_boot:       jmp do_op_boot

init_result_vars:
        lda #$00
        sta zp_status
        sta zp_err_lo
        sta zp_err_hi
        sta zp_done_0
        sta zp_done_1
        sta zp_done_2
        sta zp_vbl_0
        sta zp_vbl_1
        sta zp_vbl_2
        sta zp_det_0
        sta zp_det_1
        sta zp_det_2
        sta zp_det_3
        sta zp_extra_len
        sta zp_rel_lo
        sta zp_rel_hi
        lda #$ff
        sta zp_bad_lo
        sta zp_bad_hi
        sta zp_crc_lo
        sta zp_crc_hi
        lda $c019
        and #$80
        sta zp_vbl_prev
        rts

; OP 1: PING -> ROM ID bytes + "TESTAGENT-2.1.6"
do_op_ping:
        lda $fbb3
        sta zp_det_0
        lda $fbc0
        sta zp_det_1
        lda $fbbf
        sta zp_det_2
        sec
        jsr $fe1f
        bcs +
        ora #$80                ; bit 7 marks IIgs present; low bits hold A
        jmp ++
+       lda #$00
++      sta zp_det_3
        ldx #$00
-       lda str_ping_id,x
        beq +
        sta extra_buf,x
        inx
        cpx #32
        bcc -
+       stx zp_extra_len
        lda #$01
        sta zp_done_0
        rts

; OP 2: SCREEN -> CRC-16 over all 960 text cells, copy slice at offset job_rec+4
do_op_screen:
        lda #$00
        sta zp_tmp2             ; row 0..23
        sta zp_tmp0             ; flat offset lo
        sta zp_tmp1             ; flat offset hi
scr_row_lp:
        ldy zp_tmp2
        lda screen_lo,y
        sta zp_row_lo
        lda screen_hi,y
        sta zp_row_hi
        ldy #$00
scr_col_lp:
        sty zp_tmp3
        lda (zp_row_lo),y
        and #$7f
        jsr crc16_byte
        ; Check if flat_idx >= startLba (job_rec+4..5) and extra_len < 200
        lda zp_tmp1
        cmp job_rec+5
        bcc scr_next_col
        bne +
        lda zp_tmp0
        cmp job_rec+4
        bcc scr_next_col
+       ldx zp_extra_len
        cpx #200
        bcs scr_next_col
        ldy zp_tmp3
        lda (zp_row_lo),y
        and #$7f
        sta extra_buf,x
        inc zp_extra_len
scr_next_col:
        inc zp_tmp0
        bne +
        inc zp_tmp1
+       ldy zp_tmp3
        iny
        cpy #40
        bcc scr_col_lp
        inc zp_tmp2
        lda zp_tmp2
        cmp #24
        bcc scr_row_lp
        lda #$c0
        sta zp_done_0
        lda #$03
        sta zp_done_1
        rts

; Resolve target SmartPort dispatcher from job_rec+14 ($C1..$C7) or zp_slot_hi or scan $C5..$C1
resolve_tg_sp:
        lda job_rec+14
        cmp #$c1
        bcc +
        cmp #$c8
        bcc rt_chk
+       lda zp_transport
        beq rt_scan
        lda zp_slot_hi
        bne rt_chk
rt_scan:
        ; Start at slot 5, the IIc and IIgs SmartPort port ESFloppy is on.
        ; From $C7 the scan took a SCSI card in slot 7 first and hung in its STATUS.
        ; TestAgentImage.h was patched by hand to match.
        lda #$c5
rt_scan_lp:
        jsr check_sp_slot
        bcc rt_use
        sec
        sbc #$01
        cmp #$c0
        bne rt_scan_lp
        sec
        rts
rt_chk:
        jsr check_sp_slot
        bcs rt_scan
rt_use:
        sta zp_tmp1
        lda #$00
        sta zp_tmp0
        ldy #$ff
        lda (zp_tmp0),y
        clc
        adc #$03
        sta zp_tg_sp_lo
        sta tg_sp_jsr+1
        lda zp_tmp1
        adc #$00
        sta zp_tg_sp_hi
        sta tg_sp_jsr+2
        clc
        rts

check_sp_slot:
        sta zp_tmp1
        lda #$00
        sta zp_tmp0
        ldy #$01
        lda (zp_tmp0),y
        cmp #$20
        bne +
        ldy #$03
        lda (zp_tmp0),y
        bne +
        ldy #$05
        lda (zp_tmp0),y
        cmp #$03
        bne +
        ldy #$07
        lda (zp_tmp0),y
        bne +
        lda zp_tmp1
        clc
        rts
+       sec
        rts

; OP 3: SP_STATUS -> SmartPort STATUS statusCode=$03 (DIB, 25 B)
do_op_sp_status:
        jsr resolve_tg_sp
        bcs +
        lda zp_unit
        sta st_unit
        lda #$03
        sta st_code
        lda #<work_buf
        sta st_buf
        lda #>work_buf
        sta st_buf+1
        lda #$00
        sta tg_sp_op
        lda #<st_plist
        sta tg_sp_pl
        lda #>st_plist
        sta tg_sp_pl+1
        jsr tg_sp_call
        bcc sps_ok
        sta zp_det_0
        lda #$07
        sta zp_status
        inc zp_err_lo
        rts
+       lda #$03
        sta zp_status
        rts
sps_ok:
        ldx #0
-       lda work_buf,x
        sta extra_buf,x
        jsr crc16_byte
        inx
        cpx #25
        bcc -
        stx zp_extra_len
        lda work_buf+1
        sta zp_det_0
        lda work_buf+2
        sta zp_det_1
        lda work_buf+3
        sta zp_det_2
        lda work_buf+21
        sta zp_det_3
        lda #$01
        sta zp_done_0
        rts

; OP 4 & OP 5: SP_READ / SP_WRITE
do_op_sp_read:
        lda #$01
        bne sp_rw_common
do_op_sp_write:
        lda #$02
sp_rw_common:
        sta zp_tmp2             ; 1 = READ_BLOCK, 2 = WRITE_BLOCK
        jsr resolve_tg_sp
        bcs +
        jmp sp_rw_go
+       lda #$03
        sta zp_status
        rts
sp_rw_go:
        lda zp_unit
        sta io_unit
        lda #<work_buf
        sta io_buf
        lda #>work_buf
        sta io_buf+1
        lda job_rec+4
        sta io_lba
        lda job_rec+5
        sta io_lba+1
        lda job_rec+6
        sta io_lba+2
        lda job_rec+8
        sta zp_cnt_lo
        lda job_rec+9
        sta zp_cnt_hi
        lda #<io_plist
        sta tg_sp_pl
        lda #>io_plist
        sta tg_sp_pl+1

sp_rw_lp:
        lda zp_cnt_lo
        ora zp_cnt_hi
        beq sp_rw_done

        lda zp_tmp2
        cmp #$02
        bne sp_do_call
        ; Fill 512 B pattern before WRITE_BLOCK
        jsr fill_work_buf_512

sp_do_call:
        jsr poll_vbl_edge
        lda zp_tmp2
        sta tg_sp_op
        jsr tg_sp_call
        bcs sp_io_err
        jsr poll_vbl_edge

        lda zp_tmp2
        cmp #$01
        bne sp_after_crc
        ; Fold 512 B work_buf into CRC-16
        jsr crc_work_buf_512

sp_after_crc:
        inc zp_done_0
        bne +
        inc zp_done_1
        bne +
        inc zp_done_2
+       jmp sp_next_blk

sp_io_err:
        ldx zp_err_lo
        bne +
        ldx zp_err_hi
        bne +
        sta zp_det_0
        lda zp_rel_lo
        sta zp_bad_lo
        lda zp_rel_hi
        sta zp_bad_hi
        lda #$07
        sta zp_status
+       inc zp_err_lo
        bne +
        inc zp_err_hi
+

sp_next_blk:
        inc io_lba
        bne +
        inc io_lba+1
        bne +
        inc io_lba+2
+       inc zp_rel_lo
        bne +
        inc zp_rel_hi
+       lda zp_cnt_lo
        bne +
        dec zp_cnt_hi
+       dec zp_cnt_lo
        jmp sp_rw_lp

sp_rw_done:
        rts

; Prepare Disk II dec_tab, slot16, motor ON, drive select, recalibrate if needed
prep_disk2_drive:
        jsr ensure_dec_tab
        lda job_rec+14          ; optional slot $C1..$C7
        cmp #$c1
        bcc +
        cmp #$c8
        bcs +
        and #$07
        asl
        asl
        asl
        asl
        jmp ++
+       lda #$60
++      sta zp_d2_slot16
        sta zp_slot16
        tax
        lda $c089,x             ; MOTOR ON
        lda #$01
        sta zp_d2_motor
        lda zp_unit
        and #$01
        beq pd_drv0
        lda $c08b,x             ; Drive 2
        lda zp_d2_trk1
        bpl pd_have_trk
        jsr recalibrate_d2
        lda #$00
        sta zp_d2_trk1
        jmp pd_have_trk
pd_drv0:
        lda $c08a,x             ; Drive 1
        lda zp_d2_trk0
        bpl pd_have_trk
        jsr recalibrate_d2
        lda #$00
        sta zp_d2_trk0
pd_have_trk:
        sta zp_cur_track
        rts

save_d2_trk:
        lda zp_unit
        and #$01
        bne +
        lda zp_cur_track
        sta zp_d2_trk0
        rts
+       lda zp_cur_track
        sta zp_d2_trk1
        rts

recalibrate_d2:
        lda #80
        sta zp_tmp3
-       jsr step_out
        jsr step_out
        dec zp_tmp3
        bne -
        lda #$00
        sta zp_cur_track
        rts

ensure_dec_tab:
        lda zp_dec_built
        bne edt_done
        ldy #$00
        ldx #$03
edt_lp:
        stx zp_rw_tmp
        txa
        asl
        bit zp_rw_tmp
        beq edt_nx
        ora zp_rw_tmp
        eor #$ff
        and #$7e
        clc
edt_ck:
        bcs edt_nx
        lsr
        bne edt_ck
        tya
        sta dec_tab + $80,x
        iny
edt_nx:
        inx
        bpl edt_lp
        lda #$01
        sta zp_dec_built
edt_done:
        rts

; OP 6 & OP 7: D525_READ / D525_WRITE on track = job_rec+4, count = job_rec+8
do_op_d525_read:
        lda #$00
        beq d525_common
do_op_d525_write:
        lda #$01
d525_common:
        sta zp_tmp2
        jsr prep_disk2_drive
        lda job_rec+4
        cmp #35
        bcc +
        lda #$08
        sta zp_status
        rts
+       jsr disk2_seek
        jsr save_d2_trk
        ; Wait about 60 ms after the seek, as DOS lets the head settle. With no
        ; wait the first sectors after a long seek failed the sync search. Counted, not by
        ; VBL frames: on a IIc $C019 need not follow the beam, and the wait never ended
        jsr wait_100ms
        jsr wait_100ms
        ; Then wait for the first nibble, 1 s or more. The board sends self-sync bytes until
        ; the track has come from the SD card, so this ends at once unless RDA is silent
        lda zp_speed_scale
        asl
        sta zp_settle
        ldx zp_slot16
        ldy #$00
        sty zp_tmp1
d525_wait_nib:
        lda $c08c,x             ; 65536 passes of 13 cycles each time zp_settle counts
        bmi d525_have_nib
        iny
        bne d525_wait_nib
        inc zp_tmp1
        bne d525_wait_nib
        dec zp_settle
        bne d525_wait_nib
        ; Nothing came. rw_rd_byte would wait for ever, so report it and stop
        inc zp_err_lo
        lda #$07
        sta zp_status
        jmp d525_off
d525_have_nib:
        lda job_rec+8
        cmp #17
        bcc +
        lda #16
+       sta zp_cnt_lo
        lda #<work_buf
        sta zp_rw_buf_lo
        lda #>work_buf
        sta zp_rw_buf_hi

d525_lp:
        lda zp_rel_lo
        cmp zp_cnt_lo
        bcs d525_flush
        tay
        lda dos_log_to_phys,y
        sta zp_rw_sec

        jsr poll_vbl_edge
        lda zp_tmp2
        bne d525_do_write
        jsr disk2_read_phys_sector
        bcs d525_err
        jsr crc_work_buf_256
        jmp d525_ok
d525_do_write:
        jsr fill_work_buf_256
        jsr disk2_write_phys_sector
        bcs d525_err
d525_ok:
        inc zp_done_0
        jmp d525_next
d525_err:
        lda zp_err_lo
        bne +
        lda zp_rel_lo
        sta zp_bad_lo
        lda #$00
        sta zp_bad_hi
        lda #$07
        sta zp_status
+       inc zp_err_lo
d525_next:
        jsr poll_vbl_edge
        inc zp_rel_lo
        jmp d525_lp

d525_flush:
        ; On D525_WRITE, seek away from target track so Disk II controller flushes dirty track to SD
        lda zp_tmp2
        beq d525_off
        lda zp_cur_track
        eor #$01
        jsr disk2_seek
        jsr save_d2_trk
d525_off:
        ldx zp_d2_slot16
        lda $c088,x             ; MOTOR OFF
        rts

; OP 8: SEEK_SWEEP across track 0..maxTrack..0 repeat count times
do_op_seek_sweep:
        jsr prep_disk2_drive
        lda job_rec+10          ; seed[0] holds maxTrack if non-zero, else 34
        bne +
        lda #34
+       sta zp_tmp2
        lda job_rec+8
        sta zp_cnt_lo
        lda job_rec+9
        sta zp_cnt_hi
sk_lp:
        lda zp_cnt_lo
        ora zp_cnt_hi
        beq sk_done
        jsr poll_vbl_edge
        lda zp_tmp2
        jsr disk2_seek
        jsr save_d2_trk
        lda #$00
        jsr disk2_seek
        jsr save_d2_trk
        inc zp_done_0
        bne +
        inc zp_done_1
+       lda zp_cnt_lo
        bne +
        dec zp_cnt_hi
+       dec zp_cnt_lo
        jmp sk_lp
sk_done:
        ldx zp_d2_slot16
        lda $c088,x
        rts

; OP 9: MIX -> seeded ops across SP unit/Disk II
do_op_mix:
        lda job_rec+10
        ora #$01
        sta zp_lfsr0
        lda job_rec+11
        sta zp_lfsr1
        lda job_rec+8
        sta zp_cnt_lo
        lda job_rec+9
        sta zp_cnt_hi
mix_lp:
        lda zp_cnt_lo
        ora zp_cnt_hi
        bne +
        jmp mix_done
+       jsr mix_next_rand
        and #$03
        bne mix_sp
        ; Disk II track 0..34 sector 0..15 read on unit (lfsr1 & 1)
        lda zp_lfsr1
        and #$01
        sta zp_unit
        jsr prep_disk2_drive
        jsr mix_next_rand
        and #$1f
        jsr disk2_seek
        jsr save_d2_trk
        lda #<work_buf
        sta zp_rw_buf_lo
        lda #>work_buf
        sta zp_rw_buf_hi
        lda zp_lfsr1
        and #$0f
        sta zp_rw_sec
        jsr disk2_read_phys_sector
        bcs mix_err
        jsr crc_work_buf_256
        ldx zp_d2_slot16
        lda $c088,x
        jmp mix_ok
mix_sp:
        ; SmartPort read on unit 1..max (unit param = active unit count >= 2 if set)
        jsr resolve_tg_sp
        bcs mix_err
        lda zp_lfsr0
        and #$03
        clc
        adc #$01
        cmp job_rec+3
        bcc +
        beq +
        lda #$02                ; fallback Unit 2 (safe non-mailbox if Unit count small)
+       sta io_unit
        lda #<work_buf
        sta io_buf
        lda #>work_buf
        sta io_buf+1
        lda zp_lfsr1
        sta io_lba
        lda #$00
        sta io_lba+1
        sta io_lba+2
        lda #$01
        sta tg_sp_op
        lda #<io_plist
        sta tg_sp_pl
        lda #>io_plist
        sta tg_sp_pl+1
        jsr tg_sp_call
        bcs mix_err
        jsr crc_work_buf_512
mix_ok:
        inc zp_done_0
        bne +
        inc zp_done_1
+       jmp mix_step
mix_err:
        inc zp_err_lo
        bne +
        inc zp_err_hi
+       lda #$07
        sta zp_status
mix_step:
        jsr poll_vbl_edge
        lda zp_cnt_lo
        bne +
        dec zp_cnt_hi
+       dec zp_cnt_lo
        jmp mix_lp
mix_done:
        rts

mix_next_rand:
        lda zp_lfsr0
        asl
        rol zp_lfsr1
        bcc +
        eor #$2d
+       sta zp_lfsr0
        rts

; OP 10: BOOT -> ack TEST_RESULT first, commit mounts via CMD_BOOT, jump slot
do_op_boot:
        lda #$01
        sta zp_done_0
        jsr send_test_result
        jsr zero_cmd_buf
        lda #CMD_BOOT
        sta cmd_buf+6
        lda zp_transport
        sta cmd_buf+7
        jsr send_mailbox_cmd
        jsr wait_100ms
        jsr wait_100ms
        jsr iigs_restore        ; the booted disk runs at the user's speed
        sei
        cld
        ldx #$ff
        txs
        lda #$00
        sta zp_jmp_lo
        lda job_rec+14
        cmp #$c1
        bcc +
        cmp #$c8
        bcc ++
+       lda zp_slot_hi
++      sta zp_jmp_hi
        jmp (zp_jmp_lo)

; ---------------------------------------------------------------------------
; Pattern, CRC-16-CCITT (poly $1021, init $FFFF), VBL, and Mailbox Helpers
; ---------------------------------------------------------------------------
fill_work_buf_256:
        lda #$00
        jmp fill_page_a

fill_work_buf_512:
        lda #$00
        jsr fill_page_a
        lda #$01
        jmp fill_page_a_hi

; Page 0 -> work_buf+$000, Page 1 -> work_buf+$100
fill_page_a:
        pha
        clc
        adc zp_rel_lo
        clc
        adc job_rec+10          ; seed0
        sta zp_tmp0
        pla
        lda #$00
        sta zp_tmp3
        ldx #$00
-       txa
        clc
        adc job_rec+11          ; seed1
        eor zp_tmp0
        eor job_rec+12          ; seed2
        sta work_buf,x
        jsr crc16_byte
        inx
        bne -
        rts

fill_page_a_hi:
        clc
        adc zp_rel_lo
        clc
        adc job_rec+10
        sta zp_tmp0
        ldx #$00
-       txa
        clc
        adc job_rec+11
        eor zp_tmp0
        eor job_rec+12
        sta work_buf+$100,x
        jsr crc16_byte
        inx
        bne -
        rts

crc_work_buf_256:
        ldx #$00
-       lda work_buf,x
        jsr crc16_byte
        inx
        bne -
        rts

crc_work_buf_512:
        jsr crc_work_buf_256
        ldx #$00
-       lda work_buf+$100,x
        jsr crc16_byte
        inx
        bne -
        rts

; Fold A into zp_crc_hi:zp_crc_lo (preserves X)
crc16_byte:
        eor zp_crc_hi
        sta zp_crc_hi
        ldy #$08
-       asl zp_crc_lo
        rol zp_crc_hi
        bcc +
        lda zp_crc_hi
        eor #$10
        sta zp_crc_hi
        lda zp_crc_lo
        eor #$21
        sta zp_crc_lo
+       dey
        bne -
        rts

poll_vbl_edge:
        lda $c019
        and #$80
        cmp zp_vbl_prev
        beq pve_done
        sta zp_vbl_prev
        beq pve_done
        inc zp_vbl_0
        bne +
        inc zp_vbl_1
        bne +
        inc zp_vbl_2
+
pve_done:
        rts

send_test_result:
        jsr zero_cmd_buf
        lda #CMD_TEST_RESULT
        sta cmd_buf+6
        lda zp_status
        sta cmd_buf+7
        lda zp_job_id_lo
        sta cmd_buf+8
        lda zp_job_id_hi
        sta cmd_buf+9
        clc
        lda #20
        adc zp_extra_len
        sta cmd_buf+10
        lda #$00
        sta cmd_buf+11
        lda zp_op
        sta cmd_buf+12
        lda zp_unit
        sta cmd_buf+13
        lda zp_err_lo
        sta cmd_buf+14
        lda zp_err_hi
        sta cmd_buf+15
        lda zp_done_0
        sta cmd_buf+16
        lda zp_done_1
        sta cmd_buf+17
        lda zp_done_2
        sta cmd_buf+18
        lda #$00
        sta cmd_buf+19
        lda zp_vbl_0
        sta cmd_buf+20
        lda zp_vbl_1
        sta cmd_buf+21
        lda zp_vbl_2
        sta cmd_buf+22
        lda #$00
        sta cmd_buf+23
        lda zp_crc_lo
        sta cmd_buf+24
        lda zp_crc_hi
        sta cmd_buf+25
        lda zp_bad_lo
        sta cmd_buf+26
        lda zp_bad_hi
        sta cmd_buf+27
        lda zp_det_0
        sta cmd_buf+28
        lda zp_det_1
        sta cmd_buf+29
        lda zp_det_2
        sta cmd_buf+30
        lda zp_det_3
        sta cmd_buf+31
        ldx #$00
-       cpx zp_extra_len
        bcs +
        lda extra_buf,x
        sta cmd_buf+32,x
        inx
        cpx #223
        bcc -
+       jmp send_mailbox_cmd

zero_cmd_buf:
        ldx #$00
        lda #$00
-       sta cmd_buf,x
        inx
        bne -
        rts

send_mailbox_cmd:
        inc zp_seq
        bne +
        inc zp_seq
+       lda #'E'
        sta cmd_buf+0
        lda #'S'
        sta cmd_buf+1
        lda #'F'
        sta cmd_buf+2
        lda #'M'
        sta cmd_buf+3
        lda #$01
        sta cmd_buf+4
        lda zp_seq
        sta cmd_buf+5
        ldx #$00
        lda #$00
-       eor cmd_buf,x
        inx
        cpx #$ff
        bne -
        sta cmd_buf+255

        lda zp_transport
        bne smc_sp

        ; Disk II mailbox channel on Drive 1
        ldx zp_slot16
        lda $c08a,x
        lda $c089,x
        lda #$01
        sta zp_d2_motor
        ; zp_cur_track may still hold the Drive 2 head after a D2
        ; job. Seek D1 from its own saved track, or the mailbox seek
        ; overshoots and the agent never finds Track 34/35 again.
        lda zp_d2_trk0
        sta zp_cur_track
        lda #34
        jsr disk2_seek
        lda #<cmd_buf
        sta zp_rw_buf_lo
        lda #>cmd_buf
        sta zp_rw_buf_hi
        lda #$00
        sta zp_rw_sec
        jsr disk2_write_phys_sector
        lda #35
        jsr disk2_seek
        lda #128
        sta zp_tmp3
smc_d2_wait:
        dec zp_tmp3
        beq smc_err
        lda #<rsp_buf
        sta zp_rw_buf_lo
        lda #>rsp_buf
        sta zp_rw_buf_hi
        lda #$00
        sta zp_rw_sec
        jsr disk2_read_phys_sector
        bcs smc_d2_wait
        jsr verify_rsp_hdr
        bcs smc_d2_wait
        lda zp_cur_track
        sta zp_d2_trk0
        lda rsp_buf+6
        rts

smc_sp:
        ldx #$00
-       lda cmd_buf,x
        sta sp_blk_buf,x
        lda #$00
        sta sp_blk_buf+$100,x
        inx
        bne -
        lda #<sp_blk_buf
        sta mb_wr_buf
        lda #>sp_blk_buf
        sta mb_wr_buf+1
        lda #$10
        sta mb_wr_lba
        lda #$01
        sta mb_wr_lba+1
        lda #$00
        sta mb_wr_lba+2
mb_sp_wr_call:
        jsr $0000
        !byte $02
        !word mb_wr_plist
        bcs smc_err
        lda #<rsp_buf
        sta mb_rd_buf
        lda #>rsp_buf
        sta mb_rd_buf+1
        lda #$18
        sta mb_rd_lba
        lda #$01
        sta mb_rd_lba+1
        lda #$00
        sta mb_rd_lba+2
mb_sp_rd_call:
        jsr $0000
        !byte $01
        !word mb_rd_plist
        bcs smc_err
        jsr verify_rsp_hdr
        bcs smc_err
        lda rsp_buf+6
        rts
smc_err:
        lda zp_transport
        bne +
        lda zp_cur_track        ; Disk II path: keep the D1 head position
        sta zp_d2_trk0
+       lda #$ff
        rts

verify_rsp_hdr:
        lda rsp_buf+0
        cmp #'E'
        bne +
        lda rsp_buf+1
        cmp #'S'
        bne +
        lda rsp_buf+2
        cmp #'F'
        bne +
        lda rsp_buf+3
        cmp #'R'
        bne +
        lda rsp_buf+5
        cmp zp_seq
        bne +
        clc
        rts
+       sec
        rts

; The IIgs (and IIc) SmartPort firmware shares the disk port with the
; Disk II. With the Disk II motor left on by the mailbox or a 5.25" job, a
; SmartPort call never reached the bus (the IIgs hung in its STATUS). Turn the
; motor off and let the drive settle first, as the menu does before it boots
; SmartPort. Only after the motor was on, so a run of SmartPort calls pays once.
sp_motor_settle:
        lda zp_d2_motor
        beq sms_done
        ldx zp_slot16
        lda $c088,x             ; MOTOR OFF
        lda #$00
        sta zp_d2_motor
        lda #SP_SETTLE_100MS
        sta zp_settle
-       jsr wait_100ms
        dec zp_settle
        bne -
sms_done:
        rts

wait_100ms:
        lda zp_speed_scale
        sta zp_tmp0
w100_s: lda #25
        sta zp_tmp1
w100_o: ldx #$00
-       dex
        bne -
        dec zp_tmp1
        bne w100_o
        dec zp_tmp0
        bne w100_s
        rts

clear_screen:
        ldx #$77
        lda #$a0
-       sta $0400,x
        sta $0480,x
        sta $0500,x
        sta $0580,x
        sta $0600,x
        sta $0680,x
        sta $0700,x
        sta $0780,x
        dex
        bpl -
        rts

set_row_y:
        lda screen_lo,y
        sta zp_row_lo
        lda screen_hi,y
        sta zp_row_hi
        lda #$00
        sta zp_col
        rts

print_str:
        sta zp_str_lo
        stx zp_str_hi
        ldy #$00
-       lda (zp_str_lo),y
        beq +
        ora #$80
        sty zp_tmp3
        ldy zp_col
        cpy #40
        bcs +
        sta (zp_row_lo),y
        inc zp_col
        ldy zp_tmp3
        iny
        bne -
+       rts

show_job_line:
        ldy #$02
        jsr set_row_y
        lda #<str_job
        ldx #>str_job
        jsr print_str
        lda zp_op
        clc
        adc #'0'
        cmp #$3a
        bcc +
        adc #$06
+       ldy zp_col
        ora #$80
        sta (zp_row_lo),y
        rts

; ---------------------------------------------------------------------------
; Data & Parameter Blocks
; ---------------------------------------------------------------------------
dos_log_to_phys:
        !byte 0, 13, 11, 9, 7, 5, 3, 1, 14, 12, 10, 8, 6, 4, 2, 15

screen_lo:
        !byte $00, $80, $00, $80, $00, $80, $00, $80
        !byte $28, $a8, $28, $a8, $28, $a8, $28, $a8
        !byte $50, $d0, $50, $d0, $50, $d0, $50, $d0
screen_hi:
        !byte $04, $04, $05, $05, $06, $06, $07, $07
        !byte $04, $04, $05, $05, $06, $06, $07, $07
        !byte $04, $04, $05, $05, $06, $06, $07, $07

tg_sp_call:
        jsr sp_motor_settle
tg_sp_jsr:
        jsr $0000
tg_sp_op:
        !byte $00
tg_sp_pl:
        !word io_plist
        rts

st_plist:
        !byte $03
st_unit:
        !byte $01
st_buf:
        !word work_buf
st_code:
        !byte $03

io_plist:
        !byte $03
io_unit:
        !byte $01
io_buf:
        !word work_buf
io_lba:
        !byte $00, $00, $00

mb_wr_plist:
        !byte $03, $01
mb_wr_buf:
        !word sp_blk_buf
mb_wr_lba:
        !byte $10, $01, $00

mb_rd_plist:
        !byte $03, $01
mb_rd_buf:
        !word rsp_buf
mb_rd_lba:
        !byte $18, $01, $00

str_hdr:     !text "ESFLOPPY WIFI TEST AGENT", 0
str_wait:    !text "WAITING FOR JOB...", 0
str_job:     !text "RUNNING OP:", 0
str_ping_id: !text "TESTAGENT-2.1.6", 0
