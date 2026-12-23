#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Inspect Xiaomi 13 (Tutu / fuxi) SM8550 ACDB v2 voice subgraphs and module IIDs."""

from __future__ import annotations

import argparse
from pathlib import Path
import struct
import sys

VOICE_MODULES = {
    0x07001007: "TDM_SINK",
    0x07001008: "VOC_ENC",
    0x07001009: "VOC_DEC",
    0x07001015: "MFC_OR_MIX",
    0x07001024: "CODEC_DMA_SOURCE",
    0x07001062: "VOICE_PROC_TX",
    0x07001063: "VOICE_PROC_RX",
}

EXPECTED_TUTU_VOICE = {
    0xB0000039: (0x07001024, 0x43AF),
    0xB000003F: (0x07001008, 0x41AE),
    0xB0000040: (0x07001009, 0x41B3),
    0xB0000045: (0x07001015, 0x465B),
    0xB0000081: (0x07001007, 0x4293),
}


def parse_acdb_chunks(data: bytes) -> dict[str, bytes]:
    if len(data) < 12 or data[:4] != b"ACDB":
        raise RuntimeError("not an ACDB v2 file")
    chunks: dict[str, bytes] = {}
    off = 12
    while off + 8 <= len(data):
        tag = data[off : off + 4]
        if not all(32 <= b < 127 for b in tag):
            break
        sz = struct.unpack_from("<I", data, off + 4)[0]
        chunks[tag.decode("ascii")] = data[off + 8 : off + 8 + sz]
        off += 8 + sz
    return chunks


def parse_sgit(sgit: bytes) -> dict[int, list[tuple[int, int, int]]]:
    num_sgs = struct.unpack_from("<I", sgit, 0)[0]
    p = 4
    sgs: dict[int, list[tuple[int, int, int]]] = {}
    for _ in range(num_sgs):
        sg_id, ndom, dsz = struct.unpack_from("<III", sgit, p)
        p += 12
        end = p + dsz
        mods: list[tuple[int, int, int]] = []
        for _ in range(ndom):
            dom_id, nmods = struct.unpack_from("<II", sgit, p)
            p += 8
            for _ in range(nmods):
                mid, iid = struct.unpack_from("<II", sgit, p)
                p += 8
                mods.append((dom_id, mid, iid))
        if p != end:
            raise RuntimeError(f"SG {sg_id:#x} size mismatch: {p} != {end}")
        sgs[sg_id] = mods
    return sgs


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("acdb", type=Path, help="Path to Tutu_acdb_cal.acdb")
    ap.add_argument("--verify-tutu", action="store_true", help="Verify expected fuxi/Tutu voice SG/IID constants")
    args = ap.parse_args()

    chunks = parse_acdb_chunks(args.acdb.read_bytes())
    if "SGIT" not in chunks:
        raise RuntimeError("ACDB missing SGIT chunk")
    sgs = parse_sgit(chunks["SGIT"])
    print(f"ACDB {args.acdb.name}: {len(chunks)} chunks, {len(sgs)} subgraphs")

    for sg_id in sorted(EXPECTED_TUTU_VOICE):
        mods = sgs.get(sg_id, [])
        summary = ", ".join(
            f"{VOICE_MODULES.get(m, f'{m:#x}')}:{i:#x}" for _, m, i in mods[:8]
        )
        print(f"  SG {sg_id:#010x} ({len(mods)} mods): {summary}")
        if args.verify_tutu:
            exp_mid, exp_iid = EXPECTED_TUTU_VOICE[sg_id]
            if not any(m == exp_mid and i == exp_iid for _, m, i in mods):
                raise RuntimeError(f"SG {sg_id:#x} missing expected ({exp_mid:#x}, {exp_iid:#x})")

    if args.verify_tutu:
        print("extract_acdb_voice: verified all 5 Tutu SM8550 voice SG/IID anchors")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except RuntimeError as exc:
        print(f"extract_acdb_voice: ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
