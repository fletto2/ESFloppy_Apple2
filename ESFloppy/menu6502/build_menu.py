#!/usr/bin/env python3
"""Assemble 6502 boot menu binaries with ACME and pack ESFloppy/MenuImage.h."""

import argparse
import os
import subprocess
import sys
import tempfile

# ACME path: env ACME, else /usr/bin/acme. Scratch files: env TMPDIR or the OS temp folder.
ACME_BIN = os.environ.get("ACME", "/usr/bin/acme")
TMP = tempfile.gettempdir()
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
FW_DIR = os.path.dirname(SCRIPT_DIR)

# Same DOS 3.3 physical-to-logical sector table as diskLib.cpp / MenuMailbox.cpp
DOS_PHYS_TO_LOG = [0, 7, 14, 6, 13, 5, 12, 4, 11, 3, 10, 2, 9, 1, 8, 15]


def assemble(src_name, out_bin, lbl_file=None):
    cmd = [ACME_BIN, "--cpu", "6502", "--format", "plain", "-o", out_bin]
    if lbl_file:
        cmd += ["--vicelabels", lbl_file]
    cmd.append(src_name)
    res = subprocess.run(cmd, cwd=SCRIPT_DIR, capture_output=True, text=True)
    if res.returncode != 0:
        sys.stderr.write(res.stdout + res.stderr)
        raise RuntimeError(f"ACME failed on {src_name}")
    with open(out_bin, "rb") as f:
        return f.read()


def parse_vice_labels(lbl_file):
    labels = {}
    with open(lbl_file, "r", encoding="utf-8") as f:
        for line in f:
            parts = line.strip().split()
            if len(parts) >= 3 and parts[0] == "al":
                addr_str = parts[1].split(":")[-1]
                addr = int(addr_str, 16)
                name = parts[2].lstrip(".")
                labels[name] = addr
    return labels


def check_same_page(labels, start_name, end_name):
    if start_name not in labels or end_name not in labels:
        raise RuntimeError(f"Missing required labels {start_name}/{end_name}")
    a = labels[start_name]
    b = labels[end_name]
    if (a >> 8) != ((b - 1) >> 8):
        raise RuntimeError(
            f"Timing loop {start_name}..{end_name} crosses page: "
            f"${a:04X}..${b:04X}"
        )


def format_c_array(name, data, cols=16):
    lines = [f"static const uint8_t {name}[{len(data)}] = {{"]
    for off in range(0, len(data), cols):
        chunk = ", ".join(f"0x{b:02X}" for b in data[off : off + cols])
        lines.append(f"    {chunk},")
    lines.append("};")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="Build 6502 menu artifacts")
    parser.add_argument(
        "--mode",
        choices=["probe", "menu", "test-agent"],
        default="menu",
        help="Payload target to build",
    )
    parser.add_argument(
        "--out-dsk",
        default=None,
        help="Output .dsk path",
    )
    parser.add_argument(
        "--out-header",
        default=None,
        help="Output C header path",
    )
    args = parser.parse_args()

    if args.out_dsk is None:
        args.out_dsk = (
            os.path.join(TMP, "esfloppy_test_agent.dsk")
            if args.mode == "test-agent"
            else os.path.join(TMP, "esfloppy_menu.dsk")
        )
    if args.out_header is None:
        args.out_header = os.path.join(
            FW_DIR,
            "TestAgentImage.h" if args.mode == "test-agent" else "MenuImage.h",
        )

    boot_disk2_bin = os.path.join(TMP, "esf_boot_disk2.bin")
    boot_disk2 = assemble("boot_disk2.asm", boot_disk2_bin)
    if len(boot_disk2) > 256:
        raise RuntimeError(f"boot_disk2.bin too large: {len(boot_disk2)} > 256")

    if args.mode == "probe":
        payload_src = "probe_main.asm"
    elif args.mode == "test-agent":
        payload_src = "test_agent.asm"
    else:
        payload_src = "menu_main.asm"
    payload_tag = args.mode.replace("-", "_")
    payload_bin_path = os.path.join(TMP, f"esf_{payload_tag}.bin")
    payload_lbl_path = os.path.join(TMP, f"esf_{payload_tag}.lbl")
    payload = assemble(payload_src, payload_bin_path, payload_lbl_path)
    if len(payload) > 7680:
        raise RuntimeError(f"{payload_src} too large: {len(payload)} > 7680")

    labels = parse_vice_labels(payload_lbl_path)
    check_same_page(labels, "write_timing_page", "write_timing_end")
    check_same_page(labels, "write_aux_loop", "write_aux_end")
    check_same_page(labels, "write_pri_loop", "write_pri_end")

    sp_boot_path = os.path.join(SCRIPT_DIR, "boot_sp.asm")
    if args.mode in ("menu", "test-agent") and os.path.exists(sp_boot_path):
        boot_sp_bin = os.path.join(TMP, "esf_boot_sp.bin")
        boot_sp = assemble("boot_sp.asm", boot_sp_bin)
        if len(boot_sp) > 512:
            raise RuntimeError(f"boot_sp.bin too large: {len(boot_sp)} > 512")
        boot_sp = boot_sp + b"\x00" * (512 - len(boot_sp))
    else:
        boot_sp = b"\x00" * 512

    # Pack 4 tracks (16384 B) in DOS 3.3 logical order:
    # Track 0 Log Sec 0 = boot_disk2, Track 0 Log Sec 1..15 + Track 1 Log Sec 0..14 = payload
    dsk_head = bytearray(4 * 4096)
    dsk_head[0 : len(boot_disk2)] = boot_disk2
    padded_payload = payload + b"\x00" * (7680 - len(payload))
    # Log sec 1..15 of Track 0 -> offsets 256..4095; Log sec 0..14 of Track 1 -> 4096..7935
    dsk_head[256 : 256 + 7680] = padded_payload

    full_dsk = bytearray(35 * 4096)
    full_dsk[0 : len(dsk_head)] = dsk_head
    with open(args.out_dsk, "wb") as f:
        f.write(full_dsk)

    sp_payload = padded_payload
    prefix = "TEST_AGENT" if args.mode == "test-agent" else "MENU"
    hdr_lines = [
        "#pragma once",
        "#include <stdint.h>",
        "",
        f"// Generated by menu6502/build_menu.py (--mode {args.mode})",
        f"#define {prefix}_DISK2_TRACKS 4",
        f"#define {prefix}_SP_PAYLOAD_BLOCKS 15",
        "",
        "// Disk II tracks 0 to 3 are this sector, then the payload, then zeros (menuServeDiskIITrack)",
        format_c_array(f"{prefix}_DISK2_BOOT_SECTOR", bytes(dsk_head[:256])),
        "",
        format_c_array(f"{prefix}_SP_BOOT_BLOCK", boot_sp),
        "",
        format_c_array(f"{prefix}_SP_PAYLOAD", sp_payload),
        "",
    ]
    with open(args.out_header, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(hdr_lines))

    print(
        f"Built --mode {args.mode}: boot_disk2={len(boot_disk2)}/256 B, "
        f"{payload_src}={len(payload)}/7680 B, boot_sp={sum(1 for b in boot_sp if b)}/512 B"
    )


if __name__ == "__main__":
    main()
