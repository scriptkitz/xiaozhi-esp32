"""Compile the V27 TOMX 3.1 extension offline. No programming interface."""
import argparse
import hashlib
import os
import shutil
import struct
import subprocess
import tempfile
import zlib
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
GCC = "arm-none-eabi-gcc"
OBJCOPY = "arm-none-eabi-objcopy"
READELF = "arm-none-eabi-readelf"


def find_zig():
    cand = os.environ.get("ZIG") or shutil.which("zig")
    if cand:
        return cand
    for p in (r"D://Zig//zig.exe", r"C://Zig//zig.exe"):
        if Path(p).is_file():
            return p
    return None
SLOT_SHA256 = "bc59fa000ebb5218902f9fa729b307778ed2b1cb5b2b61d4c62a84a179aa6a15"

SLOT_HDR_BASE     = 0x80000
REGION0_FILE_BASE = 0x81000
REGION1_FILE_BASE = 0x91000
REGION1_CPU_BASE  = 0x10000000
EXT_CPU_BASE      = 0x10023000
EXT_FILE_BASE     = REGION1_FILE_BASE + (EXT_CPU_BASE - REGION1_CPU_BASE)  # 0xB4000
EXT_MAX_SIZE      = 0x3000  # 12 KB (0xB4000..0xB6FFF)
NEW_REGION1_SIZE  = (EXT_CPU_BASE - REGION1_CPU_BASE) + EXT_MAX_SIZE       # 0x26000


def sonix_crc32(buf: bytes) -> int:
    total = 0
    off = 0
    n = len(buf)
    while off < n:
        chunk = buf[off:off + 0x10000]
        total = (total + (zlib.crc32(chunk) & 0xFFFFFFFF)) & 0xFFFFFFFF
        off += len(chunk)
    return total


def encode_thumb_bl(src_pc: int, dst_addr: int) -> bytes:
    offset = dst_addr - (src_pc + 4)
    assert -0x1000000 <= offset <= 0xFFFFFE and (offset & 1) == 0, f"BL out of range: {hex(offset)}"
    S = (offset >> 24) & 1
    I1 = (offset >> 23) & 1
    I2 = (offset >> 22) & 1
    J1 = (~(I1 ^ S)) & 1
    J2 = (~(I2 ^ S)) & 1
    imm10 = (offset >> 12) & 0x3FF
    imm11 = (offset >> 1) & 0x7FF
    hw1 = 0xF000 | (S << 10) | imm10
    hw2 = 0xD000 | (J1 << 13) | (1 << 12) | (J2 << 11) | imm11
    return struct.pack("<HH", hw1, hw2)


def encode_thumb_b_n(src_pc: int, dst_addr: int) -> bytes:
    offset = dst_addr - (src_pc + 4)
    assert -2048 <= offset <= 2046 and (offset & 1) == 0, f"B.N out of range: {hex(offset)}"
    imm11 = (offset >> 1) & 0x7FF
    return struct.pack("<H", 0xE000 | imm11)


def cpu_to_file(cpu_addr: int) -> int:
    assert REGION1_CPU_BASE <= cpu_addr < REGION1_CPU_BASE + 0x2F000
    return REGION1_FILE_BASE + (cpu_addr - REGION1_CPU_BASE)


def compile_extension(work):
    elf = work / "tom_ext_v3.elf"
    bin_path = work / "tom_ext_v3.bin"
    needed = (
        "tom_ext_set_brightness",
        "tom_ext_spi_hook",
        "tom_ext_tick_10ms",
        "tom_ext_video_hook",
    )
    arm_gcc = shutil.which(GCC)
    zig = find_zig() if not arm_gcc else None
    if not arm_gcc and not zig:
        raise RuntimeError("Neither arm-none-eabi-gcc nor zig found in PATH (set ZIG env var).")

    if arm_gcc:
        cmd = [
            GCC,
            "-mcpu=cortex-m3", "-mthumb", "-Os",
            "-Wall", "-Wextra", "-Werror",
            "-ffreestanding", "-nostdlib",
            "-fno-builtin", "-fno-common",
            "-T", str(BASE_DIR / "tom_ext.ld"),
            str(BASE_DIR / "tom_ext_v3.c"),
            "-o", str(elf),
        ]
        print("Compiling tom_ext_v3.c (TOMX v3.1) with arm-none-eabi-gcc ...")
        subprocess.run(cmd, check=True)
        sec = subprocess.check_output([READELF, "-S", str(elf)], text=True)
        for bad in (" .data ", " .bss "):
            if bad in sec:
                raise RuntimeError(f"Unexpected writable section {bad.strip()} in tom_ext_v3.elf!\n{sec}")
        syms = subprocess.check_output([READELF, "-sW", str(elf)], text=True)
        sym_map = {}
        for line in syms.splitlines():
            parts = line.split()
            if len(parts) >= 8 and parts[7] in needed:
                sym_map[parts[7]] = int(parts[1], 16) & ~1
        subprocess.run([OBJCOPY, "-O", "binary", str(elf), str(bin_path)], check=True)
    else:
        print(f"Compiling tom_ext_v3.c (TOMX v3.1) with zig ({zig}) ...")
        obj = work / "tom_ext_v3.o"
        subprocess.run([
            zig, "cc", "-target", "thumb-freestanding-eabi", "-mcpu=cortex_m3", "-Os",
            "-Wall", "-Wextra", "-Werror", "-ffreestanding", "-nostdlib",
            "-fno-builtin", "-fno-common", "-c",
            str(BASE_DIR / "tom_ext_v3.c"), "-o", str(obj),
        ], check=True)
        subprocess.run([zig, "ld.lld", "-T", str(BASE_DIR / "tom_ext.ld"), "-m", "armelf",
                        str(obj), "-o", str(elf)], check=True)
        try:
            from elftools.elf.elffile import ELFFile
        except ImportError as e:
            raise RuntimeError("pyelftools is required for zig builds (pip install pyelftools)") from e
        with open(elf, "rb") as f:
            ef = ELFFile(f)
            for s in ef.iter_sections():
                if s.name in (".data", ".bss") and s["sh_size"] > 0:
                    raise RuntimeError(f"Unexpected writable section {s.name} in tom_ext_v3.elf!")
            symtab = ef.get_section_by_name(".symtab")
            if symtab is None:
                raise RuntimeError("No .symtab in tom_ext_v3.elf (unexpected stripped ELF)")
            sym_map = {s.name: int(s["st_value"]) & ~1 for s in symtab.iter_symbols()
                       if s.name in needed}
        subprocess.run([zig, "objcopy", "-O", "binary", str(elf), str(bin_path)], check=True)

    for k in needed:
        assert k in sym_map, f"Missing symbol {k}: {sym_map}"
    print("  Entry symbols:", {k: hex(v) for k, v in sym_map.items()})
    raw = bin_path.read_bytes()
    print(f"  tom_ext_v3.bin size: {len(raw)} bytes (limit {EXT_MAX_SIZE} bytes)")
    assert 0 < len(raw) <= EXT_MAX_SIZE
    return raw, sym_map


def combine(factory, ext_bytes, syms):
    """Build using a local, exact-match copy of the supported original slot."""
    if len(factory) != 0x200000 or hashlib.sha256(factory[0x80000:0xc0000]).hexdigest() != SLOT_SHA256:
        raise ValueError("Unrecognized V27 base. Expected an unmodified 2 MiB backup with the supported slot.")
    r0_size, r0_crc = struct.unpack_from("<II", factory, SLOT_HDR_BASE + 0x28)
    r1_size, r1_crc = struct.unpack_from("<II", factory, SLOT_HDR_BASE + 0x38)
    assert r0_size == 0x5AC8 and sonix_crc32(factory[REGION0_FILE_BASE:REGION0_FILE_BASE + r0_size]) == r0_crc
    assert r1_size == 0x22444 and sonix_crc32(factory[REGION1_FILE_BASE:REGION1_FILE_BASE + r1_size]) == r1_crc
    assert all(b == 0xFF for b in factory[EXT_FILE_BASE:EXT_FILE_BASE + EXT_MAX_SIZE]), "Extension space not 0xFF!"

    img = bytearray(factory)
    print("[3/4] Applying 7 TOMX v3.1 patches to Primary Slot 2 (0x80000)...")

    # Patch 1: setBrigthness @ CPU 0x1000383c
    p1_cpu = 0x1000383C
    p1_fo  = cpu_to_file(p1_cpu)
    patch1 = (
        struct.pack("<H", 0x4620)
        + encode_thumb_bl(p1_cpu + 2, syms["tom_ext_set_brightness"])
        + encode_thumb_b_n(p1_cpu + 6, 0x10003856)
        + (struct.pack("<H", 0xBF00) * 9)
    )
    assert len(patch1) == 26
    img[p1_fo:p1_fo + len(patch1)] = patch1

    # Patch 2: spi_dispatch entry @ CPU 0x100045c4
    p2_cpu = 0x100045C4
    p2_fo  = cpu_to_file(p2_cpu)
    img[p2_fo:p2_fo + 4] = encode_thumb_bl(p2_cpu, syms["tom_ext_spi_hook"])

    # Patch 3: 10ms periodic tick
    p3_cpu = 0x1000D980
    p3_fo  = cpu_to_file(p3_cpu)
    img[p3_fo:p3_fo + 4] = encode_thumb_bl(p3_cpu, syms["tom_ext_tick_10ms"])

    # Patch 4: Dedicated video display task
    p4_cpu = 0x1001F4B2
    p4_fo  = cpu_to_file(p4_cpu)
    img[p4_fo:p4_fo + 4] = encode_thumb_bl(p4_cpu, syms["tom_ext_video_hook"])

    # Patches 5, 6, 7: .mot compiler uxtb -> uxth
    for mot_cpu in (0x10009D4C, 0x10009DC0, 0x10009DE6):
        fo = cpu_to_file(mot_cpu)
        img[fo:fo + 2] = bytes.fromhex("85b2")

    # Inject TOMX v3.1 C extension at 0xB4000 (CPU 0x10023000)
    img[EXT_FILE_BASE:EXT_FILE_BASE + len(ext_bytes)] = ext_bytes

    # Update Primary Slot 2 SN_FWIN Region 1 SIZE & CRC32
    new_r1_crc = sonix_crc32(bytes(img[REGION1_FILE_BASE:REGION1_FILE_BASE + NEW_REGION1_SIZE]))
    struct.pack_into("<II", img, SLOT_HDR_BASE + 0x38, NEW_REGION1_SIZE, new_r1_crc)
    print(f"  Updated Primary Slot 2 Region 1: SIZE=0x{NEW_REGION1_SIZE:08x}, CRC=0x{new_r1_crc:08x}")

    print("[4/4] Verifying output layout and checksums...")
    out_bytes = bytes(img)
    assert out_bytes[0x00000:0x80000] == factory[0x00000:0x80000]
    assert out_bytes[0x81000:0x91000] == factory[0x81000:0x91000]
    assert out_bytes[0xC0000:0x200000] == factory[0xC0000:0x200000]
    assert sonix_crc32(out_bytes[REGION0_FILE_BASE:REGION0_FILE_BASE + r0_size]) == r0_crc
    assert sonix_crc32(out_bytes[REGION1_FILE_BASE:REGION1_FILE_BASE + NEW_REGION1_SIZE]) == new_r1_crc
    assert out_bytes[REGION1_FILE_BASE:REGION1_FILE_BASE + 4] == factory[REGION1_FILE_BASE:REGION1_FILE_BASE + 4]

    return out_bytes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, help="Optional original 2 MiB backup, read only.")
    parser.add_argument("--out", type=Path, help="New output file. Existing files are never replaced.")
    args = parser.parse_args()
    if not __debug__:
        parser.error("Use normal Python mode, without -O or PYTHONOPTIMIZE.")
    out = args.out or BASE_DIR.parent / "out" / ("tomx-v3.1-local.bin" if args.base else "tomx-ext.bin")
    if out.exists():
        parser.error("Output exists. Specify a new file with --out.")
    if args.base and (not args.base.is_file() or args.base.stat().st_size != 0x200000):
        parser.error("A 2 MiB local backup file is required.")
    with tempfile.TemporaryDirectory() as work:
        raw, symbols = compile_extension(Path(work))
    result = raw
    if args.base:
        print("[2/4] Checking the local base image...")
        result = combine(args.base.read_bytes(), raw, symbols)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("xb") as output:
        output.write(result)
    print(f"SHA-256  {hashlib.sha256(result).hexdigest()}  {out.name}")
    print("Local image only." if args.base else "Extension only. This is not a complete image.")


if __name__ == "__main__":
    main()
