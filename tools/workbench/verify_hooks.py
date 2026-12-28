"""Check Locomotion's Steam 1.16.244 hook bindings against an unmodified game image."""

import argparse
from pathlib import Path
import re
import struct
import sys

import pefile


ROOT = Path(__file__).resolve().parents[2]
VERSION = (1, 16, 244, 0)

# Clean targets only. A live site can already belong to another plugin.
# (caller ID, call offset) -> callee RVA
CALLS = {
    (102905, 0x334): 0x1A338B0, (102908, 0x025): 0x1A338B0, (102708, 0x020): 0x1A338B0,
    (113343, 0x86F): 0x1A338B0, (102724, 0x253): 0x1A338B0,
    (102724, 0x837): 0xF0A450, (102724, 0x85B): 0xF0A450,
    (82091, 0x899): 0x12AFAF0,
    (1016717, 0x79D): 0x23AD990, (1016717, 0xB2E): 0x23AD990, (57401, 0x9DA): 0x23AD990,
    (101218, 0x1C5): 0xF0C480, (82233, 0x81): 0xF0C480,
    (96532, 0x113): 0xF0C480, (96558, 0x14C): 0xF0C480, (96563, 0x22E): 0x4A7F90,
    (126402, 0x14B): 0x2B5F30, (101218, 0x49D): 0x1A2ED80,
}

# (RTTI class, receiver offset, slot) -> implementation RVA
VIRTUALS = {
    ("PlayerCharacter", 0x50, 1): 0x18F1490,
    ("UI", 0x10, 1): 0x2541B10,
    ("PlayerCharacter", 0, 382): 0x1A338B0,
    ("ThirdPersonState", 0, 11): 0x1E951B0,
    ("PlayerCharacter", 0x38, 1): 0x12B0170,
    ("MovementPostUpdateArbiter", 0x20, 1): 0x270E380,
    ("bhkCharProxyController", 0x20, 73): 0x23B9800,
    ("PlayerCharacter", 0x6A0, 2): 0x1A650D0,
    ("PlayerCharacter", 0x6A0, 1): 0x1A64700,
    ("BGSModelNode", 0, 2): 0x64E750,
}

# Verified Address Library IDs and lengths of whole, position-independent instructions.
ENTRIES = {
    "kNotifyAnimationGraph": (73218, 5),          # mov [rsp+10h], rbx
    "kIsUsingScreenSpaceMovement": (100943, 6),  # push rbx / sub rsp, 20h
    "kThirdPersonUpdate": (113492, 7),           # mov rax, rsp / mov [rax+10h], rbx
}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def bindings():
    """Read the actual hook arguments and resolve the consumer's vtable array indices."""
    source = "\n".join(path.read_text(encoding="utf-8") for path in sorted((ROOT / "src").rglob("*")) if path.suffix in (".h", ".cpp"))
    ids = {name: int(value) for name, value in re.findall(r"constexpr REL::ID\s+(\w+)\{\s*(\d+)", source)}
    header = (ROOT / "lib/commonlibsf/include/RE/IDs_VTABLE.h").read_text(encoding="utf-8")
    tables = {}
    for alias, name, index in re.findall(r"constexpr auto\s+(\w+) = RE::VTABLE::(\w+)\[(\d+)\]", source):
        row = re.search(rf"\b{name}\s*\{{([^}}]+)\}}", header)
        require(row, f"Missing vtable for {name}")
        tables[alias] = name, int(re.findall(r"REL::ID\((\d+)\)", row[1])[int(index)])
    hooks = re.findall(r'static (REL::THook(?:VFT)?(?:<[^>]+>)?|Hook)\s+hook\{\s*"([^"]+)",\s*(\w+),\s*([^,]+),', source)
    entry_header = (ROOT / "src/State/EntryPoints.h").read_text(encoding="utf-8")
    entries = re.findall(r"REL::EntryPoint<[^>]+,\s*(\d+)>\s+(\w+)\s*\{\s*REL::ID\{\s*(\d+)\s*\},"
                         r"\s*SFSE::RUNTIME_SF_1_16_244,\s*\{([^}]+)\}", entry_header)
    used = re.findall(r"REL::TEntryHook\s+Original\{\s*Entry::(\w+),\s*Modified\s*\}", source)
    require(sorted(used) == sorted(ENTRIES), f"Unexpected entry hooks: {used}")
    returns = {name: int(value, 0) for name, value in re.findall(r"constexpr std::ptrdiff_t (k\w+Return) = (\w+);", source)}
    return ids, tables, hooks, entries, returns


def verify(exe, library):
    db = library.read_bytes()
    fmt, *version, name, width, encoding, count = struct.unpack_from("<5I64s3I", db)
    require(fmt == 5 and tuple(version) == VERSION and name.rstrip(b"\0").lower() == b"starfield.exe"
            and width == 8 and encoding == 0 and len(db) >= 96 + count * 4, "Wrong versionlib or format")

    def rva(ident):
        require(0 < ident < count, f"Invalid Address Library ID {ident}")
        offset = struct.unpack_from("<I", db, 96 + ident * 4)[0]
        require(offset, f"Missing Address Library ID {ident}")
        return offset

    ids, tables, hooks, entries, returns = bindings()
    with pefile.PE(str(exe), fast_load=True) as pe:
        pe.parse_data_directories(directories=[pefile.DIRECTORY_ENTRY["IMAGE_DIRECTORY_ENTRY_RESOURCE"]])
        require(getattr(pe, "VS_FIXEDFILEINFO", None), "Missing game file version")
        version = pe.VS_FIXEDFILEINFO[0]
        require((version.FileVersionMS >> 16, version.FileVersionMS & 65535,
                 version.FileVersionLS >> 16, version.FileVersionLS & 65535) == VERSION, "Wrong game version")
        base = pe.OPTIONAL_HEADER.ImageBase

        def ptr(offset):
            address = pe.get_qword_at_rva(offset)
            require(address and base <= address < base + pe.OPTIONAL_HEADER.SizeOfImage, f"Bad pointer at {offset:#x}")
            return address - base

        calls, virtuals, prefixes = CALLS.copy(), VIRTUALS.copy(), ENTRIES.copy()
        for kind, label, alias, arg in hooks:
            if kind.startswith("REL::THookVFT"):
                name, ident = tables[alias]
                table = rva(ident)
                locator = ptr(table - 8)
                subobject = pe.get_dword_at_rva(locator + 4)
                descriptor = pe.get_dword_at_rva(locator + 12)
                require(pe.get_string_at_rva(descriptor + 16) == f".?AV{name}@@".encode(), f"{label} RTTI")
                slot = int(arg, 0)
                target = ptr(table + slot * 8)
                expected = virtuals.pop((name, subobject, slot), None)
            else:
                ident = ids[alias]
                delta = int(arg, 0)
                site = rva(ident) + delta
                op, disp = struct.unpack("<Bi", pe.get_data(site, 5))
                require(op == 0xE8, f"{label} is not a clean CALL5")
                target = site + 5 + disp
                expected = calls.pop((ident, delta), None)
            require(target == expected, f"{label} unexpected site or target at {ident} + {arg}, got {target:#x}")
        for size, alias, ident, values in entries:
            ids[alias] = int(ident)
            require((ids[alias], int(size)) == prefixes.pop(alias, None), f"{alias} ID or length changed")
            displaced = bytes(int(value, 0) for value in values.split(",") if value.strip())
            require(pe.get_data(rva(ids[alias]), int(size)) == displaced, f"{alias} entry changed")
        require(not (calls or virtuals or prefixes), f"Unchecked hooks: {list(calls)} {list(virtuals)} {list(prefixes)}")

        # Tactical Cover checks the pointer in slot 12. Locomotion must hook its implementation.
        camera = rva(tables["kThirdPersonStateVtbl"][1])
        require(ptr(camera + 12 * 8) == rva(ids["kThirdPersonUpdate"]) == 0x1E954A0,
                "Camera entry is not the clean ThirdPersonState::Update target")

        # Two virtuals discriminate callers by their return address.
        for caller, after, slot in (("kApplyMovementId", "kApplyMoveShouldTurnReturn", 382),
                                    ("kActorSyncId", "kActorSyncReturn", 73)):
            site = rva(ids[caller]) + returns[after] - 6
            require(pe.get_data(site, 6) == struct.pack("<2BI", 0xFF, 0x90, 8 * slot),
                    f"Unexpected virtual call before {after}")

        # IsUsingScreenSpaceMovement reads the bool at Setting + 8.
        site = rva(ids["kIsUsingScreenSpaceMovement"]) + 0x4E
        op, disp, value = struct.unpack("<2siB", pe.get_data(site, 7))
        require(op == b"\x80\x3d" and value == 0 and site + 7 + disp == rva(ids["kScreenSpaceSettingId"]) + 8,
                "Unexpected screen-space setting reference")
        require(rva(ids["kEquippedWeapon"]) == 0x1FC7000, "Equipped weapon wrapper moved")

        # The engine's own seat getter, ActorState vtable[0x34], names the field and mask to read.
        getter = rva(100594)
        load, test, mask = pe.get_data(getter + 6, 3), *struct.unpack("<2sI", pe.get_data(getter + 0x12, 6))
        require(load == b"\x8b\x51\x0c" and test == b"\xf7\xc2", "Unexpected seat state getter")
        header = (ROOT / "src/State/ActorState.h").read_text(encoding="utf-8")
        seat = re.search(r"GetFurnitureStage\([^}]*?\(\(state\.(\w+) >> (\d+)\) & (\w+?)u\)", header)
        require(seat and seat[1] == "actorState2" and int(seat[3], 0) << int(seat[2]) == mask,
                f"Seat state must read actorState2 & {mask:#x}")
        print(f"Verified {len(CALLS)} calls, {len(VIRTUALS)} vtable slots, {len(ENTRIES)} entries, 2 callers and the seat state.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("exe", type=Path)
    parser.add_argument("library", type=Path)
    args = parser.parse_args()
    try:
        verify(args.exe, args.library)
    except (OSError, ValueError, KeyError, IndexError, struct.error, pefile.PEFormatError) as error:
        sys.exit(f"Hook verification failed: {error}")
