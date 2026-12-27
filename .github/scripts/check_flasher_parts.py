#!/usr/bin/env python3
"""Web-flasher layout check: do the manifests write the right bytes to the right place?

The install page writes four separate parts per board (bootloader, partition
table, OTA slot pointer, app) so that the stored settings (NVS) are left alone
unless the user ticks "erase". The part addresses in docs/manifests/*.json are
written by hand and the bootloader address depends on the chip; a wrong one
gives a board that does not start. For every manifest this script checks that:
  1. it lists exactly the four parts of its board, they exist, and no two of
     them share a 4 KB flash sector;
  2. the parts, placed at their addresses with 0xFF between them, are byte for
     byte the merged image that ESP-IDF built for the same board;
  3. no part touches the sectors of the NVS partition named in the partition
     table being flashed.
It also checks that every merged image has a manifest.

Usage: check_flasher_parts.py <manifest dir> <dir with all release .bin files>
Exit:  0 = all boards OK, 1 = at least one problem (printed), 2 = usage.
"""
import json
import pathlib
import struct
import sys

SECTOR = 0x1000
PT_OFFSET = 0x8000
PARTS = ("bootloader", "partition-table", "ota_data_initial", "geiger_v2")


def sectors(start, size):
    return set(range(start // SECTOR, (start + size - 1) // SECTOR + 1))


def data_partition(table, subtype):
    """(offset, size) of the first data partition of that subtype in a binary partition table, or None."""
    for i in range(0, len(table) - 31, 32):
        magic, ptype, sub, off, size = struct.unpack("<HBBII", table[i:i + 12])
        if magic == 0x50AA and (ptype, sub) == (1, subtype):
            return off, size
    return None


def check(manifest, bins):
    board = manifest.stem
    builds = json.loads(manifest.read_text(encoding="utf-8"))["builds"]
    if len(builds) != 1:
        return [f"{len(builds)} builds, expected exactly 1"]
    # ota_data_initial is all 0xFF, so the comparison below cannot miss it; but
    # without it a node that was updated over the air keeps booting its OLD slot.
    names = sorted(p["path"] for p in builds[0]["parts"])
    if names != sorted(f"../firmware/{n}_{board}.bin" for n in PARTS):
        return [f"parts are not exactly {', '.join(PARTS)} of this board: {names}"]
    parts = []
    for p in builds[0]["parts"]:
        f = bins / p["path"].rsplit("/", 1)[-1]
        if not f.is_file():
            return [f"missing firmware {f.name}"]
        parts.append((p["offset"], f.read_bytes(), f.name))
    merged_file = bins / f"geiger_v2_merged_{board}.bin"
    if not merged_file.is_file():
        return [f"missing {merged_file.name} to compare with"]

    errors, used = [], set()
    image = bytearray(b"\xff" * max(off + len(data) for off, data, _ in parts))
    for off, data, name in parts:
        s = sectors(off, len(data))
        if off % SECTOR or s & used:
            errors.append(f"{name} at {off:#x} is not sector-aligned or overlaps another part")
        used |= s
        image[off:off + len(data)] = data
    # merge-bin starts its file at address 0, so both sides cover the same range.
    if bytes(image).rstrip(b"\xff") != merged_file.read_bytes().rstrip(b"\xff"):
        errors.append("parts at their addresses differ from the merged image")
    table = next((data for off, data, _ in parts if off == PT_OFFSET), b"")
    nvs, otadata = data_partition(table, 2), data_partition(table, 0)
    if nvs is None or otadata is None:
        return errors + [f"no partition table with NVS and otadata entries at {PT_OFFSET:#x}"]
    if sectors(*nvs) & used:
        errors.append(f"a part overwrites the stored settings (NVS at {nvs[0]:#x})")
    if otadata not in [(off, len(data)) for off, data, name in parts if name.startswith("ota_data_initial_")]:
        errors.append(f"ota_data_initial does not cover the otadata partition at {otadata[0]:#x}")
    return errors


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    manifests, bins = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
    files = sorted(manifests.glob("*.json"))
    problems = [(m.stem, e) for m in files for e in check(m, bins)]
    boards = {m.stem for m in files}
    for f in bins.glob("geiger_v2_merged_*.bin"):
        b = f.stem.removeprefix("geiger_v2_merged_")
        if b not in boards:
            problems.append((b, "released board without a manifest"))
    if not files:
        problems.append(("-", f"no manifests in {manifests}"))
    for board, e in problems:
        print(f"::error::web flasher {board}: {e}")
    if not problems:
        print(f"web flasher parts OK: {len(files)} boards match their merged image, settings untouched")
    sys.exit(1 if problems else 0)


if __name__ == "__main__":
    main()
