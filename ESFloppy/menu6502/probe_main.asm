; Minimal Phase 4 Disk II mailbox probe ($0A00)
; Sends CMD_STATUS (seq=1) via Track 34 Phys 0, seeks Track 35, reads Phys 0 into $3000,
; and displays "ESFLOPPY MENU <version>" on Apple II 40-column Text Page 1 Row 0.
!cpu 6502
* = $0a00

zp_transport = $e0
zp_slot16    = $e1
zp_slot_hi   = $e2
zp_cur_track = $e5

cmd_buf      = $0200
dec_tab      = $2e00
screen_row0  = $0400
rsp_buf      = $3000

CMD_STATUS   = $01

        jmp probe_start

        !src "disk2_rwts.inc"

probe_start:
        lda #$00
        sta zp_step_idx

        ; Zero $0200..$02FF
        tax
        lda #$00
clr_cmd:
        sta cmd_buf,x
        inx
        bne clr_cmd

        ; Build CMD_STATUS ("ESFM", ver=1, seq=1, opcode=CMD_STATUS, arg0=0, arg1=0, len=0)
        lda #'E'
        sta cmd_buf+0
        lda #'S'
        sta cmd_buf+1
        lda #'F'
        sta cmd_buf+2
        lda #'M'
        sta cmd_buf+3
        lda #$01
        sta cmd_buf+4           ; version 1
        sta cmd_buf+5           ; seq 1
        lda #CMD_STATUS
        sta cmd_buf+6

        ; Byte 255 = XOR of bytes 0..254
        ldx #$00
        lda #$00
xor_cmd:
        eor cmd_buf,x
        inx
        cpx #$ff
        bne xor_cmd
        sta cmd_buf+255

        ; Seek Track 34 and write cmd_buf to physical sector 0
        lda #34
        jsr disk2_seek
        lda #<cmd_buf
        sta zp_rw_buf_lo
        lda #>cmd_buf
        sta zp_rw_buf_hi
        lda #$00
        sta zp_rw_sec
        jsr disk2_write_phys_sector

        ; Seek Track 35 (triggers Core 1 WRITE_READ_TRACK 34 -> 35 flush)
        lda #35
        jsr disk2_seek

wait_rsp:
        lda #<rsp_buf
        sta zp_rw_buf_lo
        lda #>rsp_buf
        sta zp_rw_buf_hi
        lda #$00
        sta zp_rw_sec
        jsr disk2_read_phys_sector
        bcs wait_rsp

        ; Verify ESFR header, version 1, seq 1, status 0, and header XOR checksum
        lda rsp_buf+0
        cmp #'E'
        bne wait_rsp
        lda rsp_buf+1
        cmp #'S'
        bne wait_rsp
        lda rsp_buf+2
        cmp #'F'
        bne wait_rsp
        lda rsp_buf+3
        cmp #'R'
        bne wait_rsp
        lda rsp_buf+4
        cmp #$01
        bne wait_rsp
        lda rsp_buf+5
        cmp #$01
        bne wait_rsp
        lda rsp_buf+6
        bne err_halt

        ldx #$00
        lda #$00
xor_hdr:
        eor rsp_buf,x
        inx
        cpx #15
        bne xor_hdr
        cmp rsp_buf+15
        bne wait_rsp

        ; Clear 40-column screen ($0400..$07FF) with Apple II normal space $A0
        ldx #$00
        lda #$a0
clr_scr:
        sta $0400,x
        sta $0500,x
        sta $0600,x
        sta $0700,x
        inx
        bne clr_scr

        ; Print "ESFLOPPY MENU " followed by firmware version string at rsp_buf+16
        ldy #$00
pr_hdr:
        lda hdr_text,y
        beq pr_ver
        ora #$80
        sta screen_row0,y
        iny
        jmp pr_hdr

pr_ver:
        ldx #$00
pr_ver_lp:
        lda rsp_buf+16,x
        beq ok_halt
        ora #$80
        sta screen_row0,y
        iny
        inx
        cpx #$08
        bne pr_ver_lp

ok_halt:
        ; Turn drive motor off before halting cleanly
        ldx zp_slot16
        lda $c088,x
halt_ok:
        jmp halt_ok

err_halt:
        ldx zp_slot16
        lda $c088,x
        ldy #$00
-       lda err_text,y
        beq halt_ok
        ora #$80
        sta screen_row0,y
        iny
        jmp -

hdr_text:
        !text "ESFLOPPY MENU ", 0
err_text:
        !text "MAILBOX ERR", 0
