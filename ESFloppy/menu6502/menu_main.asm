; Full bare-metal NMOS 6502 ESFloppy Boot Menu ($0A00..$27FF, <= 7680 B)
; Compatible with bone-stock Apple II / II+ / IIe (48 KB RAM, 40-col screen, Disk II or SmartPort).
!cpu 6502
* = $0a00

zp_transport   = $e0
zp_slot16      = $e1
zp_slot_hi     = $e2
zp_sp_lo       = $e3
zp_sp_hi       = $e4
zp_cur_track   = $e5

; Menu state in user zero page ($80..$AE)
zp_seq         = $80
zp_page_lo     = $81
zp_page_hi     = $82
zp_cursor      = $83
zp_total_lo    = $84
zp_total_hi    = $85
zp_page_cnt    = $86
zp_active_slot = $87
zp_auto_sec    = $88
zp_boot_mask   = $89
zp_slot_mask   = $8a
zp_wp_mask     = $8b
zp_flags_lo    = $8c
zp_speed_scale = $8d
zp_row_lo      = $8e
zp_row_hi      = $8f
zp_rec_lo      = $90
zp_rec_hi      = $91
zp_col         = $92
zp_inv_mask    = $93
zp_or_mask     = $94
zp_tmp0        = $95
zp_tmp1        = $96
zp_tmp2        = $97
zp_tmp3        = $98
zp_jmp_lo      = $99
zp_jmp_hi      = $9a
zp_sec_cnt     = $9b
zp_chk_acc     = $9c
zp_chk_lo      = $9d
zp_chk_hi      = $9e
zp_sp_blk_cnt  = $9f
zp_str_lo      = $a0
zp_str_hi      = $a1
zp_cd_sec      = $a2
zp_slot_cnt    = $a3
zp_page_size   = $a4
zp_slot_idx    = $a5
zp_boot_hi     = $a6    ; $Cn page the boot jump goes to
zp_row_slot    = $a7    ; slot index shown on the slot row being drawn
zp_upper       = $a8    ; bit 7 set = show lower case as capitals

cmd_buf        = $0200
dec_tab        = $2e00
sp_blk_buf     = $2a00  ; 512-byte SmartPort write block scratch
msg_buf        = $2d00  ; feedback message, up to 36 chars (ASCII, NUL-terminated)
rsp_buf        = $3000  ; 4096-byte mailbox reply buffer
status_buf     = $4000  ; 512-byte cached CMD_STATUS reply ($4000..$41FF, outside RWTS $2800..$29FF)

MENU_STATUS_REM_MASK = 112  ; CMD_STATUS byte, REM bit per slot index
MENU_ERR_BAD_FORMAT  = 6
MENU_ERR_OPEN_FAILED = 7
MENU_FLAG_UPPER      = $10  ; status flags byte 12: Web UI "Uppercase only"

CMD_STATUS     = $01
CMD_CHDIR      = $02
CMD_LIST_PAGE  = $03
CMD_MOUNT      = $04
CMD_EJECT      = $05
CMD_TOGGLE_WP  = $06
CMD_BOOT       = $07
CMD_SAVE_PREFS = $08

        jmp menu_entry

        ; Stage 1 Disk II RWTS + Track 1 loader stays below $1900
        !src "disk2_rwts.inc"

menu_entry:
        lda #$00
        sta zp_step_idx
        sta zp_seq
        sta msg_buf
        sta zp_page_lo
        sta zp_page_hi
        sta zp_cursor
        lda #$80
        sta zp_upper            ; capitals until the first status reply
        lda #$06
        sta zp_slot_cnt
        lda #$0c
        sta zp_page_size
        lda zp_transport
        bne init_sp_entry

        ; Compute zp_slot_hi from zp_slot16 ($60 -> $C6) and load Track 1 into $1900..$27FF
        lda zp_slot16
        lsr
        lsr
        lsr
        lsr
        ora #$c0
        sta zp_slot_hi
        jsr disk2_load_track1
        jmp menu_start

init_sp_entry:
        ; Disk II boots got 1 MHz in boot_disk2.asm, which also saved $C036.
        ; A SmartPort boot does it here, before any Disk II mailbox I/O.
        jsr iigs_slow
        ; Patch SmartPort dispatch targets in RAM
        lda zp_sp_lo
        sta sp_wr_call+1
        sta sp_rd_call+1
        lda zp_sp_hi
        sta sp_wr_call+2
        sta sp_rd_call+2

menu_start:
        ; Detect Apple IIgs fast speed (2.8 MHz): SEC, JSR $FE1F -> CLC if IIgs, bit 7 of $C036 = fast
        lda #$01
        sta zp_speed_scale
        sec
        jsr $fe1f
        bcs not_fast_iigs
        lda $c036
        bpl not_fast_iigs
        lda #$03
        sta zp_speed_scale
not_fast_iigs:

        ; Default active slot matches boot transport (0 = D1, 2 = SP1)
        lda zp_transport
        beq +
        lda #$02
+       sta zp_active_slot

        ; Clear keyboard strobe cleanly
        bit $c010

        jsr clear_screen
        jsr fetch_status
        beq +
        jsr set_msg_err
        jsr render_screen
        jmp ui_loop
+       jsr fetch_list_page
        jsr render_screen

        ; Check auto-boot eligibility: holdButton == 0 && timeout > 0 && remembered boot drive matches transport
        lda status_buf+25       ; holdButtonFlag
        bne ui_loop
        lda zp_auto_sec
        beq ui_loop
        lda zp_transport
        beq chk_d1_boot
        lda zp_boot_mask
        and #$0c                ; SP1 (bit 2) or S5D1 (bit 3) bootable
        bne start_autoboot
        beq ui_loop
chk_d1_boot:
        lda zp_boot_mask
        and #$01                ; D1 bootable
        beq ui_loop

start_autoboot:
        lda zp_auto_sec
        sta zp_cd_sec
autoboot_tick:
        jsr draw_autoboot_row
        jsr wait_1s_poll_key
        bcs autoboot_canceled
        dec zp_cd_sec
        bne autoboot_tick
        jmp do_boot

autoboot_canceled:
        lda $c000
        and #$7f
        bit $c010
        jsr draw_legend_row

ui_loop:
        lda $c000
        bpl ui_loop
        and #$7f
        bit $c010
        jsr handle_key
        jmp ui_loop

; ---------------------------------------------------------------------------
; Mailbox commands
; ---------------------------------------------------------------------------
zero_cmd_buf:
        ldx #$00
        lda #$00
-       sta cmd_buf,x
        inx
        bne -
        rts

; Sends populated cmd_buf, stores reply at rsp_buf ($3000..), returns status in A (Z=1 if OK)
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
        bne sm_smartport

        ; Disk II transport: turn motor on, seek Track 34, write Phys 0, seek Track 35, read reply
        ldx zp_slot16
        lda $c089,x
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

        lda #200
        sta zp_tmp3
sm_d2_wait:
        dec zp_tmp3
        beq sm_comm_err
        lda #<rsp_buf
        sta zp_rw_buf_lo
        lda #>rsp_buf
        sta zp_rw_buf_hi
        lda #$00
        sta zp_rw_sec
        jsr disk2_read_phys_sector
        bcs sm_d2_wait
        jsr verify_rsp_hdr
        bcs sm_d2_wait

        ; Read remaining sectors 1..sectorCount-1 into $3100..
        lda rsp_buf+7
        cmp #17                 ; bound the count before use
        bcs sm_d2_wait
        sta zp_sec_cnt
        cmp #$02
        bcc sm_chk_payload
        lda #$01
        sta zp_tmp2
sm_d2_more:
        lda zp_tmp2
        sta zp_rw_sec
        clc
        adc #>rsp_buf
        sta zp_rw_buf_hi
        lda #$00
        sta zp_rw_buf_lo
        jsr disk2_read_phys_sector
        bcs sm_d2_wait
        inc zp_tmp2
        lda zp_tmp2
        cmp zp_sec_cnt
        bcc sm_d2_more

sm_chk_payload:
        jsr verify_rsp_payload
        bcs sm_retry_dispatch
        lda rsp_buf+6
        rts

sm_retry_dispatch:
        lda zp_transport
        beq sm_d2_wait
sm_comm_err:
        lda #$ff
        rts

sm_smartport:
        ; Copy cmd_buf into $2A00..$2AFF and zero $2B00..$2BFF
        ldx #$00
-       lda cmd_buf,x
        sta sp_blk_buf,x
        lda #$00
        sta sp_blk_buf+$100,x
        inx
        bne -

        lda #<sp_blk_buf
        sta sp_wr_buf
        lda #>sp_blk_buf
        sta sp_wr_buf+1
        lda #$10                ; LBA 272 = $0110
        sta sp_wr_lba
        lda #$01
        sta sp_wr_lba+1
        lda #$00
        sta sp_wr_lba+2
sp_wr_call:
        jsr $0000
        !byte $02               ; WRITE_BLOCK
        !word sp_wr_plist
        bcs sm_comm_err

        ; Read Block 280 ($0118) into $3000..$31FF (first 2 sectors = 512 B)
        lda #<rsp_buf
        sta sp_rd_buf
        lda #>rsp_buf
        sta sp_rd_buf+1
        lda #$18
        sta sp_rd_lba
        lda #$01
        sta sp_rd_lba+1
        lda #$00
        sta sp_rd_lba+2
        jsr sp_read_block
        bcs sm_sp_fail

        jsr verify_rsp_hdr
        bcs sm_sp_fail
        lda rsp_buf+7
        cmp #17                 ; bound the count before use
        bcs sm_sp_fail
        sta zp_sec_cnt
        ; If sectorCount > 2, read additional blocks
        cmp #$03
        bcc sm_sp_chk
        clc
        adc #$01
        lsr                     ; block count
        sta zp_sp_blk_cnt
        dec zp_sp_blk_cnt
        inc sp_rd_lba
        lda sp_rd_buf+1
        clc
        adc #$02
        sta sp_rd_buf+1
sm_sp_more:
        jsr sp_read_block
        bcs sm_sp_fail
        inc sp_rd_lba
        lda sp_rd_buf+1
        clc
        adc #$02
        sta sp_rd_buf+1
        dec zp_sp_blk_cnt
        bne sm_sp_more

sm_sp_chk:
        jsr verify_rsp_payload
        bcs sm_sp_fail
        lda rsp_buf+6
        rts
sm_sp_fail:
        jmp sm_comm_err

sp_read_block:
sp_rd_call:
        jsr $0000
        !byte $01               ; READ_BLOCK
        !word sp_rd_plist
        rts

verify_rsp_hdr:
        lda rsp_buf+0
        cmp #'E'
        bne vrh_bad
        lda rsp_buf+1
        cmp #'S'
        bne vrh_bad
        lda rsp_buf+2
        cmp #'F'
        bne vrh_bad
        lda rsp_buf+3
        cmp #'R'
        bne vrh_bad
        lda rsp_buf+4
        cmp #$01
        bne vrh_bad
        lda rsp_buf+5
        cmp zp_seq
        bne vrh_bad
        ldx #$00
        lda #$00
-       eor rsp_buf,x
        inx
        cpx #15
        bne -
        cmp rsp_buf+15
        bne vrh_bad
        clc
        rts
vrh_bad:
        sec
        rts

verify_rsp_payload:
        lda #$00
        sta zp_chk_acc
        sta zp_chk_lo
        lda #>rsp_buf
        sta zp_chk_hi
        lda rsp_buf+7
        beq vrp_bad
        cmp #17
        bcs vrp_bad
        sta zp_tmp1
        ldy #16                 ; start at byte 16 of page $30
vrp_page_lp:
        dec zp_tmp1
        beq vrp_last_page
vrp_mid_lp:
        lda (zp_chk_lo),y
        eor zp_chk_acc
        sta zp_chk_acc
        iny
        bne vrp_mid_lp
        inc zp_chk_hi
        jmp vrp_page_lp
vrp_last_page:
        cpy #$ff
        beq vrp_done_chk
        lda (zp_chk_lo),y
        eor zp_chk_acc
        sta zp_chk_acc
        iny
        jmp vrp_last_page
vrp_done_chk:
        lda (zp_chk_lo),y
        cmp zp_chk_acc
        bne vrp_bad
        clc
        rts
vrp_bad:
        sec
        rts

fetch_status:
        jsr zero_cmd_buf
        lda #CMD_STATUS
        sta cmd_buf+6
        jsr send_mailbox_cmd
        bne fst_fail
        ldx #$00
-       lda rsp_buf,x
        sta status_buf,x
        lda rsp_buf+$100,x
        sta status_buf+$100,x
        inx
        bne -
        lda status_buf+8
        sta zp_total_lo
        lda status_buf+9
        sta zp_total_hi
        lda status_buf+12
        sta zp_flags_lo
        ; Mixed case turns on the alternate character set for
        ; inverse lower case (IIc, enhanced IIe, IIgs). Uppercase only (II,
        ; II Plus) never writes $C00F.
        and #MENU_FLAG_UPPER
        beq +
        lda #$80
        sta zp_upper
        bne ++
+       sta zp_upper            ; A = 0
        sta $c00f               ; ALTCHARSET on
++      lda status_buf+24
        sta zp_auto_sec
        lda status_buf+26
        sta zp_boot_mask
        lda status_buf+27
        sta zp_slot_mask
        lda status_buf+28
        sta zp_wp_mask
        ; Clamp slotCount (6..8) and compute pageSize = 18 - slotCount (12 or 10)
        lda status_buf+29
        cmp #6
        bcs +
        lda #6
+       cmp #9
        bcc +
        lda #8
+       sta zp_slot_cnt
        sec
        lda #18
        sbc zp_slot_cnt
        sta zp_page_size
        lda zp_active_slot
        cmp zp_slot_cnt
        bcc +
        lda #$00
        sta zp_active_slot
+       lda #$00
fst_fail:
        rts

fetch_list_page:
        jsr zero_cmd_buf
        lda #CMD_LIST_PAGE
        sta cmd_buf+6
        lda zp_page_lo
        sta cmd_buf+8
        lda zp_page_hi
        sta cmd_buf+9
        jsr send_mailbox_cmd
        bne flp_fail
        lda rsp_buf+8
        sta zp_total_lo
        lda rsp_buf+9
        sta zp_total_hi
        lda rsp_buf+10
        sta zp_page_cnt
        ; Clamp cursor if past end of page
        lda zp_page_cnt
        bne +
        sta zp_cursor
        jmp flp_ok
+       lda zp_cursor
        cmp zp_page_cnt
        bcc flp_ok
        ldx zp_page_cnt
        dex
        stx zp_cursor
flp_ok:
        lda #$00
flp_fail:
        rts

refresh_all:
        jsr fetch_status
        jsr fetch_list_page
        jmp render_screen

; ---------------------------------------------------------------------------
; Key handlers
; ---------------------------------------------------------------------------
handle_key:
        ; Normalize 'a'..'z' to uppercase 'A'..'Z'
        cmp #'a'
        bcc +
        cmp #'z'+1
        bcs +
        and #$df
+
        cmp #$0b                ; Up arrow
        beq key_up_jmp
        cmp #'I'
        beq key_up_jmp
        cmp #$0a                ; Down arrow
        beq key_down_jmp
        cmp #'K'
        beq key_down_jmp
        cmp #'M'
        beq key_down_jmp
        cmp #$08                ; Left arrow
        beq key_prev_page_jmp
        cmp #'J'
        beq key_prev_page_jmp
        cmp #$15                ; Right arrow
        beq key_next_page_jmp
        cmp #'L'
        beq key_next_page_jmp
        cmp #$0d                ; Return
        beq key_return_jmp
        cmp #$1b                ; ESC
        beq key_esc_jmp
        cmp #'W'
        beq key_wp_jmp
        cmp #'E'
        beq key_eject_jmp
        cmp #'T'
        beq key_timer_jmp
        cmp #'B'
        beq key_boot_jmp
        cmp #'H'
        beq key_help_jmp
        ; Check '1'..'1'+zp_slot_cnt-1
        cmp #'1'
        bcc hk_done
        sta zp_tmp0
        clc
        lda #'1'
        adc zp_slot_cnt
        cmp zp_tmp0
        beq hk_done
        bcc hk_done
        lda zp_tmp0
        sec
        sbc #'1'
        jsr pos_to_slot         ; the digit is the row position
        sta zp_active_slot      ; a digit only moves the slot arrow
        jmp render_screen
hk_done:
        rts

key_up_jmp:
        jmp key_up
key_down_jmp:
        jmp key_down
key_prev_page_jmp:
        jmp key_prev_page
key_next_page_jmp:
        jmp key_next_page
key_return_jmp:
        jmp key_return
key_esc_jmp:
        jmp key_esc
key_wp_jmp:
        jmp key_wp
key_eject_jmp:
        jmp key_eject
key_timer_jmp:
        jmp key_timer
key_boot_jmp:
        jmp do_boot_sel
key_help_jmp:
        jmp show_help

key_up:
        lda zp_page_cnt
        beq hk_done
        lda zp_cursor
        beq ku_prev_page
        dec zp_cursor
        jmp render_screen
ku_prev_page:
        lda zp_page_lo
        ora zp_page_hi
        beq ku_done
        sec
        lda zp_page_lo
        sbc zp_page_size
        sta zp_page_lo
        lda zp_page_hi
        sbc #0
        sta zp_page_hi
        ldx zp_page_size
        dex
        stx zp_cursor
        jmp refresh_all
ku_done:
        rts

key_down:
        lda zp_page_cnt
        beq ku_done
        lda zp_cursor
        clc
        adc #$01
        cmp zp_page_cnt
        bcc kd_move
        ; Try advancing to next page if page_start + zp_page_size < total
        jmp key_next_page_from_down
kd_move:
        sta zp_cursor
        jmp render_screen

key_prev_page:
        lda zp_page_lo
        ora zp_page_hi
        beq ku_done
        sec
        lda zp_page_lo
        sbc zp_page_size
        sta zp_page_lo
        lda zp_page_hi
        sbc #0
        sta zp_page_hi
        lda #0
        sta zp_cursor
        jmp refresh_all

key_next_page:
        clc
        lda zp_page_lo
        adc zp_page_size
        sta zp_tmp0
        lda zp_page_hi
        adc #0
        sta zp_tmp1
        ; Compare (page+page_size) < total
        lda zp_tmp1
        cmp zp_total_hi
        bcc knp_go
        bne ku_done
        lda zp_tmp0
        cmp zp_total_lo
        bcs ku_done
knp_go:
        lda zp_tmp0
        sta zp_page_lo
        lda zp_tmp1
        sta zp_page_hi
        lda #0
        sta zp_cursor
        jmp refresh_all

key_next_page_from_down:
        clc
        lda zp_page_lo
        adc zp_page_size
        sta zp_tmp0
        lda zp_page_hi
        adc #0
        sta zp_tmp1
        lda zp_tmp1
        cmp zp_total_hi
        bcc knp_go
        bne ku_done
        lda zp_tmp0
        cmp zp_total_lo
        bcs ku_done
        jmp knp_go

key_esc:
        jsr zero_cmd_buf
        lda #CMD_CHDIR
        sta cmd_buf+6
        lda #$02
        sta cmd_buf+10
        lda #'.'
        sta cmd_buf+12
        sta cmd_buf+13
        jsr send_mailbox_cmd
        beq +
        jmp kw_err
+       lda #$00
        sta zp_page_lo
        sta zp_page_hi
        sta zp_cursor
        jsr set_msg_parent
        jmp refresh_all

key_return:
        lda zp_page_cnt
        bne +
        rts
+       jsr get_cur_rec_ptr
        ldy #$00
        lda (zp_rec_lo),y
        and #$01                ; Directory bit?
        beq kr_file
        jsr zero_cmd_buf
        lda #CMD_CHDIR
        sta cmd_buf+6
        jsr set_cur_idx_arg1
        jsr send_mailbox_cmd
        bne kr_err
        lda #$00
        sta zp_page_lo
        sta zp_page_hi
        sta zp_cursor
        jsr set_msg_clr
        jmp refresh_all
kr_file:
        ; Return mounts the file into the selected slot and never
        ; boots. B boots. The board refuses a file that does not fit the slot.
        lda zp_active_slot
        jsr mount_cur_into_slot
        jmp refresh_all
kr_err:
        jsr set_msg_err
        jmp refresh_all

mount_cur_into_slot:
        sta zp_tmp2
        jsr zero_cmd_buf
        lda #CMD_MOUNT
        sta cmd_buf+6
        lda zp_tmp2
        sta cmd_buf+7
        jsr set_cur_idx_arg1
        jsr send_mailbox_cmd
        bne mcs_bad
        jsr set_msg_mounted
        lda #$00
        rts
mcs_bad:
        jsr set_msg_err         ; A = status: wrong format, cannot open, no answer
        lda #$01
        rts

key_wp:
        jsr zero_cmd_buf
        lda #CMD_TOGGLE_WP
        sta cmd_buf+6
        lda zp_active_slot
        sta cmd_buf+7
        jsr send_mailbox_cmd
        bne kw_err
        lda rsp_buf+16          ; the board's new WP state
        beq +
        jsr set_msg_wp_on
        jmp refresh_all
+       jsr set_msg_wp_off
        jmp refresh_all
kw_err:
        jsr set_msg_err         ; A = mailbox status
        jmp refresh_all

key_eject:
        jsr zero_cmd_buf
        lda #CMD_EJECT
        sta cmd_buf+6
        lda zp_active_slot
        sta cmd_buf+7
        jsr send_mailbox_cmd
        bne kw_err
        jsr set_msg_ejected
        jmp refresh_all

key_timer:
        ; Cycle 0 -> 3 -> 5 -> 10 -> 0
        lda zp_auto_sec
        beq kt_3
        cmp #3
        beq kt_5
        cmp #5
        beq kt_10
        lda #0
        jmp kt_send
kt_3:   lda #3
        jmp kt_send
kt_5:   lda #5
        jmp kt_send
kt_10:  lda #10
kt_send:
        sta zp_tmp2
        jsr zero_cmd_buf
        lda #CMD_SAVE_PREFS
        sta cmd_buf+6
        lda zp_tmp2
        sta cmd_buf+7
        jsr send_mailbox_cmd
        bne kw_err
        lda rsp_buf+16          ; the countdown the board saved
        sta zp_auto_sec
        jsr fetch_status        ; on success sets zp_auto_sec to the same value
        jsr set_msg_timer
        jsr fetch_list_page
        jmp render_screen

; B boots the slot the arrow is on. S6 rows boot $C6,
; SmartPort and S5 rows boot $C5. When the row's kind matches the device
; the menu came from, boot that device's own slot instead.
do_boot_sel:
        lda zp_active_slot
        cmp #2
        bcs dbs_c5
        lda zp_transport        ; S6D1 or S6D2
        bne dbs_c6
        beq do_boot             ; menu came from Disk II: its own card slot
dbs_c6:
        lda #$c6
        bne do_boot_at
dbs_c5:
        lda zp_transport        ; SP1 to SP4, S5D1, S5D2
        bne do_boot             ; menu came from SmartPort: its own card slot
        lda #$c5
        bne do_boot_at

do_boot:
        lda zp_slot_hi          ; boot the transport's own slot
do_boot_at:
        sta zp_boot_hi          ; A = $Cn of the device to boot
        jsr zero_cmd_buf
        lda #CMD_BOOT
        sta cmd_buf+6
        lda zp_transport
        sta cmd_buf+7
        jsr send_mailbox_cmd
        bne db_fail

        lda zp_transport
        bne +
        ldx zp_slot16
        lda $c088,x
+       jsr wait_200ms
        ; Booting a device other than the transport (Disk II boot of
        ; a SmartPort image) gets no early commit from its first read, so wait
        ; out the firmware's 1500 ms Disk II settle before jumping.
        lda zp_boot_hi
        cmp zp_slot_hi
        beq db_jump
        lda #9
        sta zp_tmp3
-       jsr wait_200ms
        dec zp_tmp3
        bne -

db_jump:
        jsr clear_screen
        ldy #0
        jsr set_row_y
        lda #<str_booting
        ldx #>str_booting
        jsr print_str
        jsr iigs_restore        ; the booted disk runs at the user's speed
        sta $c00e               ; ALTCHARSET off, the booted program gets the normal set
        sei
        cld
        ldx #$ff
        txs
        lda #$00
        sta zp_jmp_lo
        lda zp_boot_hi
        sta zp_jmp_hi
        jmp (zp_jmp_lo)

db_fail:
        jsr set_msg_err
        jmp refresh_all

set_cur_idx_arg1:
        clc
        lda zp_page_lo
        adc zp_cursor
        sta cmd_buf+8
        lda zp_page_hi
        adc #$00
        sta cmd_buf+9
        rts

get_cur_rec_ptr:
        lda #$00
        sta zp_rec_hi
        ; rsp_buf + 16 + zp_cursor * 40 (* 5 first, then * 8 via 16-bit shifts)
        lda zp_cursor
        asl
        asl
        clc
        adc zp_cursor
        sta zp_rec_lo
        asl zp_rec_lo
        rol zp_rec_hi
        asl zp_rec_lo
        rol zp_rec_hi
        asl zp_rec_lo
        rol zp_rec_hi
        clc
        lda zp_rec_lo
        adc #<(rsp_buf+16)
        sta zp_rec_lo
        lda zp_rec_hi
        adc #>(rsp_buf+16)
        sta zp_rec_hi
        rts

; ---------------------------------------------------------------------------
; Delay / Poll Helpers
; ---------------------------------------------------------------------------
; Waits 1 second (scaled for 2.8 MHz IIgs when detected), polling $C000
; Returns Carry set on keypress, Carry clear on full timeout
wait_1s_poll_key:
        lda zp_speed_scale
        sta zp_tmp0
w1s_scale:
        lda #111
        sta zp_tmp1
w1s_outer:
        ldx #$00
w1s_inner:
        lda $c000               ; 4
        bmi w1s_key             ; 2
        pha                     ; 3
        pla                     ; 4
        pha                     ; 3
        pla                     ; 4
        pha                     ; 3
        pla                     ; 4
        nop                     ; 2
        nop                     ; 2
        dex                     ; 2
        bne w1s_inner           ; 3 -> 36 cy * 256 = 9216 cy; 111 * 9216 = 1,022,976 cy
        dec zp_tmp1
        bne w1s_outer
        dec zp_tmp0
        bne w1s_scale
        clc
        rts
w1s_key:
        sec
        rts

wait_200ms:
        lda zp_speed_scale
        sta zp_tmp0
w200_scale:
        lda #46
        sta zp_tmp1
w200_outer:
        ldx #$00
w200_inner:
        pha
        pla
        pha
        pla
        pha
        pla
        dex
        bne w200_inner
        dec zp_tmp1
        bne w200_outer
        dec zp_tmp0
        bne w200_scale
        rts

; ---------------------------------------------------------------------------
; 40-Column Text Screen Renderer ($0400..$07FF)
; ---------------------------------------------------------------------------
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
        lda #$ff
        sta zp_inv_mask
        lda #$80
        sta zp_or_mask
        rts

set_row_y:
        lda screen_lo,y
        sta zp_row_lo
        lda screen_hi,y
        sta zp_row_hi
        lda #$00
        sta zp_col
        rts

set_normal_video:
        lda #$ff
        sta zp_inv_mask
        lda #$80
        sta zp_or_mask
        rts

set_inverse_video:
        lda #$3f
        sta zp_inv_mask
        lda #$00
        sta zp_or_mask
        rts

; A = ASCII char. Keeps X. lower case is shown as capitals when
; zp_upper bit 7 is set. Else normal lower case is $E1..$FA, and inverse
; lower case is $61..$7A, which needs the alternate character set.
putc:
        ldy zp_col
        cpy #40
        bcs pc_done
        cmp #'a'
        bcc pc_put
        cmp #'z'+1
        bcs pc_put
        bit zp_upper
        bpl +
        and #$df                ; capital
        bne pc_put
+       ldy zp_or_mask
        bne pc_put              ; normal video: $E1..$FA
        ldy zp_col
        sta (zp_row_lo),y       ; inverse lower case: $61..$7A
        inc zp_col
        rts
pc_put:
        ldy zp_col
        and zp_inv_mask
        ora zp_or_mask
        sta (zp_row_lo),y
        inc zp_col
pc_done:
        rts

print_str:
        sta zp_str_lo
        stx zp_str_hi
        ldy #$00
ps_lp:
        lda (zp_str_lo),y
        beq ps_done
        sty zp_tmp3
        jsr putc
        ldy zp_tmp3
        iny
        bne ps_lp
ps_done:
        rts

pad_row_to_40:
        lda #' '
        ldy zp_col
        cpy #40
        bcs +
        jsr putc
        jmp pad_row_to_40
+       rts

; Spaces up to column X (putc keeps X)
pad_to_x:
        cpx zp_col
        beq +
        bcc +
        lda #' '
        jsr putc
        jmp pad_to_x
+       rts

print_dec2:
        ldx #$00
-       cmp #10
        bcc +
        sec
        sbc #10
        inx
        jmp -
+       pha
        txa
        beq +
        ora #'0'
        jsr putc
+       pla
        ora #'0'
        jmp putc

render_screen:
        jsr set_normal_video

        ; Row 0: "ESFLOPPY " + version + IP
        ldy #0
        jsr set_row_y
        lda #<str_banner
        ldx #>str_banner
        jsr print_str
        lda #<(status_buf+16)
        ldx #>(status_buf+16)
        jsr print_str
        lda #21
        sta zp_col
        lda status_buf+30
        beq rs_no_ip
        lda #<str_ip
        ldx #>str_ip
        jsr print_str
        lda #<(status_buf+30)
        ldx #>(status_buf+30)
        jsr print_str
        jmp rs_r0_pad
rs_no_ip:
        lda #<str_nowifi
        ldx #>str_nowifi
        jsr print_str
rs_r0_pad:
        jsr pad_row_to_40

        ; Row 1: "DIR:" + currentDir (truncated cleanly to 36 chars)
        ldy #1
        jsr set_row_y
        lda #<str_dir
        ldx #>str_dir
        jsr print_str
        lda #<(status_buf+46)
        ldx #>(status_buf+46)
        jsr print_str
        jsr pad_row_to_40

        ; Row 2: separator
        ldy #2
        jsr draw_sep_row

        ; Rows 3..(3+zp_page_size-1): browser entries
        lda #$00
        sta zp_tmp2             ; row index i = 0..(zp_page_size-1)
rs_list_lp:
        lda zp_tmp2
        clc
        adc #$03
        tay
        jsr set_row_y
        lda zp_tmp2
        cmp zp_page_cnt
        bcs rs_blank_item

        cmp zp_cursor
        bne +
        jsr set_inverse_video
        lda #'>'
        jsr putc
        jmp rs_badge
+       jsr set_normal_video
        lda #' '
        jsr putc
rs_badge:
        lda #' '
        jsr putc

        ; Point zp_rec to rsp_buf + 16 + i*40
        lda zp_cursor
        pha
        lda zp_tmp2
        sta zp_cursor
        jsr get_cur_rec_ptr
        pla
        sta zp_cursor

        ldy #$00
        lda (zp_rec_lo),y
        and #$01
        beq rs_chk_d2
        lda #<str_tag_dir
        ldx #>str_tag_dir
        jsr print_str
        jmp rs_name
rs_chk_d2:
        lda (zp_rec_lo),y
        and #$02                ; Disk II: no prefix tag so full 38 chars fit
        bne rs_name
        lda zp_slot_cnt
        cmp #8
        bcc rs_tag_hd
        lda (zp_rec_lo),y
        and #$08                ; Sony 3.5" in Apple IIgs Unified mode
        beq rs_tag_hd
        lda #<str_tag_35
        ldx #>str_tag_35
        jsr print_str
        jmp rs_name
rs_tag_hd:
        lda #<str_tag_hd
        ldx #>str_tag_hd
        jsr print_str
rs_name:
        ldy #$01
        lda (zp_rec_lo),y
        sta zp_tmp1             ; nameLen
        ldy #$02
rs_nm_lp:
        lda zp_tmp1
        beq rs_item_pad
        lda (zp_rec_lo),y
        beq rs_item_pad
        sty zp_tmp3
        jsr putc
        ldy zp_tmp3
        iny
        dec zp_tmp1
        jmp rs_nm_lp

rs_blank_item:
        jsr set_normal_video
rs_item_pad:
        jsr pad_row_to_40
        jsr set_normal_video
        inc zp_tmp2
        lda zp_tmp2
        cmp zp_page_size
        bcs +
        jmp rs_list_lp
+

        ; Separator row after browser list (3 + zp_page_size), carries the message
        lda zp_page_size
        clc
        adc #$03
        tay
        jsr draw_msg_row

        ; Active slot rows (s = 0..zp_slot_cnt-1) starting at 4 + zp_page_size .. 21
        lda #$00
        sta zp_slot_idx
rs_slot_lp:
        lda zp_page_size
        clc
        adc #$04
        adc zp_slot_idx
        tay
        jsr set_row_y
        lda zp_slot_idx         ; row position
        jsr pos_to_slot
        sta zp_row_slot         ; slot index shown on this row
        cmp zp_active_slot
        bne +
        jsr set_inverse_video
        lda #'>'
        jsr putc
        jsr set_normal_video
        jmp rs_slot_num
+       lda #' '
        jsr putc
rs_slot_num:
        lda zp_slot_idx
        clc
        adc #'1'
        jsr putc
        lda #' '
        jsr putc

        ; 5-char fixed label (S6D1:, S6D2:, SP1: , ..., S5D2:)
        lda zp_row_slot
        asl
        asl
        clc
        adc zp_row_slot
        tay
        ldx #5
rs_lbl_lp:
        lda slot_label_tab,y
        sty zp_tmp3
        stx zp_tmp1
        jsr putc
        ldy zp_tmp3
        ldx zp_tmp1
        iny
        dex
        bne rs_lbl_lp

        ; Name in columns 9 to 32, WP in 34 and 35, REM in 37 to 39
        ; Every cell is painted, so a cleared WP or a shorter name leaves nothing.
        ldx #9
        jsr pad_to_x
        lda zp_row_slot
        jsr print_slot_name
        ldx #34
        jsr pad_to_x
        ldx zp_row_slot
        lda zp_wp_mask
        and slot_bit_tab,x
        beq rs_no_wp
        lda zp_slot_mask
        and slot_bit_tab,x
        beq rs_no_wp
        lda #'W'
        jsr putc
        lda #'P'
        jsr putc
rs_no_wp:
        ldx #37
        jsr pad_to_x
        ldx zp_row_slot
        lda status_buf+MENU_STATUS_REM_MASK
        and slot_bit_tab,x
        beq +
        lda #<str_rem
        ldx #>str_rem
        jsr print_str
+       jsr pad_row_to_40
        inc zp_slot_idx
        lda zp_slot_idx
        cmp zp_slot_cnt
        bcs +
        jmp rs_slot_lp
+
        ; Rows 22 and 23: legend in words. The auto-boot countdown
        ; replaces row 23 while it runs.
draw_legend_row:
        jsr set_normal_video
        ldy #22
        jsr set_row_y
        jsr print_digit_range
        lda #<str_legend1
        ldx #>str_legend1
        jsr print_str
        jsr pad_row_to_40
        ldy #23
        jsr set_row_y
        lda #<str_legend2
        ldx #>str_legend2
        jsr print_str
        jmp pad_row_to_40

; Prints "1-6" (or "1-8") for the slot digits
print_digit_range:
        lda #'1'
        jsr putc
        lda #'-'
        jsr putc
        lda zp_slot_cnt
        clc
        adc #'0'
        jmp putc

; Y = row. Dashes, or "-- <message> " then dashes when msg_buf holds one.
draw_msg_row:
        jsr set_row_y
        lda msg_buf
        beq dmr_fill
        lda #'-'
        jsr putc
        lda #'-'
        jsr putc
        lda #' '
        jsr putc
        lda #<msg_buf
        ldx #>msg_buf
        jsr print_str
        lda #' '
        jsr putc
dmr_fill:
        lda #'-'
        ldy zp_col
        cpy #40
        bcs +
        jsr putc
        jmp dmr_fill
+       rts

draw_autoboot_row:
        jsr set_inverse_video
        ldy #23
        jsr set_row_y
        lda #<str_autoboot_pre
        ldx #>str_autoboot_pre
        jsr print_str
        lda zp_cd_sec
        jsr print_dec2
        lda #<str_autoboot_post
        ldx #>str_autoboot_post
        jsr print_str
        jsr pad_row_to_40
        jmp set_normal_video

draw_sep_row:
        jsr set_row_y
        ldx #40
        lda #'-'
-       stx zp_tmp3
        jsr putc
        ldx zp_tmp3
        dex
        bne -
        rts

; Prints slot A basename from status_buf + 128 + A*40 (up to 24 chars)
; Rows list S6, then S5, then SmartPort in 8-slot mode (Mode 11),
; the same as the Web UI. Slot indexes on the wire do not change.
; pos_to_slot: A = row position -> A = slot index. Keeps X and Y.
pos_to_slot:
        sta zp_tmp0
        lda zp_slot_cnt
        cmp #8
        bne +
        stx zp_tmp1
        ldx zp_tmp0
        lda pos_slot_tab8,x
        ldx zp_tmp1
        rts
+       lda zp_tmp0
        rts

; slot_to_pos: A = slot index -> A = row position. Keeps X and Y.
slot_to_pos:
        sta zp_tmp0
        lda zp_slot_cnt
        cmp #8
        bne +
        stx zp_tmp1
        ldx zp_tmp0
        lda slot_pos_tab8,x
        ldx zp_tmp1
        rts
+       lda zp_tmp0
        rts

print_slot_name:
        sta zp_tmp0
        lda #$00
        sta zp_rec_hi
        lda zp_tmp0
        asl
        asl
        clc
        adc zp_tmp0
        sta zp_rec_lo
        asl zp_rec_lo
        rol zp_rec_hi
        asl zp_rec_lo
        rol zp_rec_hi
        asl zp_rec_lo
        rol zp_rec_hi
        clc
        lda zp_rec_lo
        adc #<(status_buf+128)
        sta zp_rec_lo
        lda zp_rec_hi
        adc #>(status_buf+128)
        sta zp_rec_hi
        ldy #$00
        lda (zp_rec_lo),y
        beq psn_empty
        ldx #24                 ; columns 9 to 32, the WP and REM columns follow
psn_lp:
        lda (zp_rec_lo),y
        beq psn_done
        sty zp_tmp3
        stx zp_tmp1
        jsr putc
        ldy zp_tmp3
        ldx zp_tmp1
        iny
        dex
        bne psn_lp
psn_done:
        rts
psn_empty:
        lda #<str_empty
        ldx #>str_empty
        jmp print_str

; H: help page. Lines from help_lines on rows 0 to 20, the
; countdown on row 21, then waits for any key and redraws the main screen.
show_help:
        jsr clear_screen
        lda #<help_lines
        sta zp_tmp0
        lda #>help_lines
        sta zp_tmp1
        lda #$00
        sta zp_tmp2
sh_line:
        ldy #$00
        lda (zp_tmp0),y
        cmp #$ff
        beq sh_tail
        ldy zp_tmp2
        jsr set_row_y
        lda zp_tmp0
        ldx zp_tmp1
        jsr print_str           ; Y = index of the NUL
        iny
        tya
        clc
        adc zp_tmp0
        sta zp_tmp0
        bcc +
        inc zp_tmp1
+       inc zp_tmp2
        jmp sh_line
sh_tail:
        ldy #21
        jsr set_row_y
        lda #<str_h_now
        ldx #>str_h_now
        jsr print_str
        lda zp_auto_sec
        bne +
        lda #<str_off
        ldx #>str_off
        jsr print_str
        jmp ++
+       jsr print_dec2
        lda #<str_sec
        ldx #>str_sec
        jsr print_str
++      ldy #23
        jsr set_row_y
        lda #<str_h_back
        ldx #>str_h_back
        jsr print_str
-       lda $c000
        bpl -
        bit $c010
        jsr clear_screen        ; render_screen does not paint every cell
        jmp render_screen

; Feedback string setters
set_msg_clr:
        lda #$00
        sta msg_buf
        rts
set_msg_mounted:
        lda #<str_m_mnt
        ldx #>str_m_mnt
        jmp copy_msg
set_msg_wp_on:
        lda #<str_m_wp_on
        ldx #>str_m_wp_on
        jmp copy_msg
set_msg_wp_off:
        lda #<str_m_wp_off
        ldx #>str_m_wp_off
        jmp copy_msg
set_msg_ejected:
        lda #<str_m_ej
        ldx #>str_m_ej
        jmp copy_msg
set_msg_parent:
        lda #<str_m_up
        ldx #>str_m_up
        jmp copy_msg

; "AUTO-BOOT COUNTDOWN OFF" or "AUTO-BOOT COUNTDOWN 5 S" from zp_auto_sec
set_msg_timer:
        lda #<str_m_tmr
        ldx #>str_m_tmr
        jsr copy_msg            ; Y = length
        lda zp_auto_sec
        bne +
        lda #<str_off
        ldx #>str_off
        jmp append_msg
+       ldx #$00
-       cmp #10                 ; tens digit in X
        bcc +
        sbc #10
        inx
        bne -
+       pha
        txa
        beq +
        ora #'0'
        sta msg_buf,y
        iny
+       pla
        ora #'0'
        sta msg_buf,y
        iny
        lda #<str_sec
        ldx #>str_sec
        jmp append_msg

; A = mailbox status: $FF no answer, 6 wrong format, 7 cannot open, else code n
set_msg_err:
        cmp #$ff
        bne +
        lda #<str_m_noans
        ldx #>str_m_noans
        jmp copy_msg
+       cmp #MENU_ERR_BAD_FORMAT
        bne +
        lda #<str_m_fmt
        ldx #>str_m_fmt
        jmp copy_msg
+       cmp #MENU_ERR_OPEN_FAILED
        bne +
        lda #<str_m_open
        ldx #>str_m_open
        jmp copy_msg
+       pha
        lda #<str_m_refused
        ldx #>str_m_refused
        jsr copy_msg            ; Y = length
        pla
        ldx #$00
-       cmp #10
        bcc +
        sbc #10
        inx
        bne -
+       pha
        txa
        beq +
        ora #'0'
        sta msg_buf,y
        iny
+       pla
        ora #'0'
        sta msg_buf,y
        iny
        lda #$00
        sta msg_buf,y
        rts

; Copies the string at A/X into msg_buf, returns Y = length (NUL at msg_buf,Y)
copy_msg:
        ldy #$00
; Appends the string at A/X at msg_buf,Y (up to 36 chars in all)
append_msg:
        sta zp_str_lo
        stx zp_str_hi
        sty zp_tmp1
        ldx #$00
-       txa
        tay
        lda (zp_str_lo),y
        ldy zp_tmp1
        sta msg_buf,y
        cmp #$00                ; ldy set the flags, test the char
        beq +
        inc zp_tmp1
        inx
        ldy zp_tmp1
        cpy #36
        bcc -
        lda #$00
        sta msg_buf,y
+       ldy zp_tmp1
        rts

; ---------------------------------------------------------------------------
; Constants and Tables
; ---------------------------------------------------------------------------
screen_lo:
        !byte $00, $80, $00, $80, $00, $80, $00, $80
        !byte $28, $a8, $28, $a8, $28, $a8, $28, $a8
        !byte $50, $d0, $50, $d0, $50, $d0, $50, $d0
screen_hi:
        !byte $04, $04, $05, $05, $06, $06, $07, $07
        !byte $04, $04, $05, $05, $06, $06, $07, $07
        !byte $04, $04, $05, $05, $06, $06, $07, $07

slot_bit_tab:
        !byte $01, $02, $04, $08, $10, $20, $40, $80

; 8-slot (Mode 11) display order: S6D1, S6D2, S5D1, S5D2, SP1 to SP4
pos_slot_tab8:
        !byte 0, 1, 6, 7, 2, 3, 4, 5
slot_pos_tab8:
        !byte 0, 1, 4, 5, 6, 7, 2, 3

slot_label_tab:
        !text "S6D1:"
        !text "S6D2:"
        !text "SP1: "
        !text "SP2: "
        !text "SP3: "
        !text "SP4: "
        !text "S5D1:"
        !text "S5D2:"

sp_wr_plist:
        !byte $03, $01
sp_wr_buf:
        !word sp_blk_buf
sp_wr_lba:
        !byte $10, $01, $00

sp_rd_plist:
        !byte $03, $01
sp_rd_buf:
        !word rsp_buf
sp_rd_lba:
        !byte $18, $01, $00

; Mixed case. With "Uppercase only" putc shows each one as the
; The old capitals, so keep every string equal to them when folded.
str_banner:        !text "ESFloppy ", 0
str_ip:            !text "IP:", 0
str_nowifi:        !text "WiFi:off", 0
str_dir:           !text "Dir:", 0
str_tag_dir:       !text "[DIR] ", 0
str_tag_35:        !text "[3.5] ", 0
str_tag_hd:        !text "[HD]  ", 0
str_empty:         !text "(empty)", 0
str_off:           !text "off", 0
str_sec:           !text " s", 0
str_rem:           !text "REM", 0
str_legend1:       !text "=Pick slot  Return=Mount/open folder", 0
str_legend2:       !text "E=Eject  B=Boot  Esc=Up folder  H=Help", 0
str_autoboot_pre:  !text " Auto-boot in ", 0
str_autoboot_post: !text "s (any key for menu)", 0
str_booting:       !text "Booting...", 0
str_m_mnt:         !text "Disk mounted", 0
str_m_fmt:         !text "File does not fit this slot", 0
str_m_open:        !text "Cannot open the file", 0
str_m_noans:       !text "Board did not answer", 0
str_m_refused:     !text "Board refused, code ", 0
str_m_wp_on:       !text "Write protect on", 0
str_m_wp_off:      !text "Write protect off", 0
str_m_ej:          !text "Disk ejected", 0
str_m_tmr:         !text "Auto-boot countdown ", 0
str_m_up:          !text "Up one folder", 0
str_h_now:         !text "Auto-boot countdown now: ", 0
str_h_back:        !text "Press any key to go back", 0

; Help page: one NUL-terminated line per row from row 0, $FF ends
help_lines:
        !text "ESFloppy boot menu help", 0
        !text "Digits      Pick the slot row (arrow >)", 0
        !text "Up/Down     Move in the files (I, K, M)", 0
        !text "Left/Right  Page back/next (J, L)", 0
        !text "Return      Mount file in the slot, or", 0
        !text "            open the folder", 0
        !text "Esc         Up one folder", 0
        !text "E           Eject the disk in the slot", 0
        !text "B           Save mounts, boot the slot", 0
        !text "W           Write protect on/off", 0
        !text "T           Countdown: off/3/5/10 sec", 0
        !text "H           This help", 0
        !text "S6D1/S6D2   Slot 6 drive 1/2, 5.25 inch", 0
        !text "S5D1/S5D2   Slot 5 drive 1/2, 3.5 (IIgs)", 0
        !text "SP1-SP4     SmartPort units 1 to 4", 0
        !text "[DIR] Folder   [HD] Hard disk image", 0
        !text "[3.5] 3.5 inch disk image", 0
        !text "WP   The disk is write protected", 0
        !text "REM  Removable SmartPort unit: an image", 0
        !text "     of 1.44 MB or less. Empty units are", 0
        !text "     removable, bigger ones hard drives", 0
        !byte $ff
