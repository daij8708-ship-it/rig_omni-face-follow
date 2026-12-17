"""Audit a built Arm application, including both linked convolution ABIs."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import re
import struct
import subprocess


ROOT = Path(__file__).absolute().parents[1]
FW = ROOT / "build"


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


PKGS = {
    "esp-dl": ("3.3.0", "261b89ac09fff61af576b72f5e471e9cc038478e3aa121b8647666fb9e287850"),
    "human_face_detect": ("0.5.0", "efa26284e60c2cd102ea9faa1be7c591872c3bcb2c6ba9fd0ac9c9b1aeb604db"),
}
MODEL = "c4b87339dc26a3d4f1fc6f2c21850e47ca6bcef019d4a4929572001c46b5dde1"
TABLE = "4811619cacae08ef2e0e71b7220c6033a346ca5da7ca179082408c963ef530b5"



def run(exe, *args):
    result = subprocess.run([str(exe), *map(str, args)], capture_output=True, timeout=60)
    require(result.returncode == 0, "binutils failed: " + exe.name)
    return result.stdout.decode("utf8", "replace").splitlines()


def components(nm):
    lock = (FW.parent / "dependencies.arm.lock").read_text("utf8")
    require(lock == (ROOT / "dependencies.arm.lock").read_text("utf8"), "Arm component lock changed")
    commands = json.loads((FW / "compile_commands.json").read_bytes())
    packages = {}
    for name, (version, digest) in PKGS.items():
        key = "espressif__" + name
        block = re.search(r"(?ms)^  espressif/" + name + r":\n(.*?)(?=^  \S|^\S|\Z)", lock)
        require(block and "    version: " + version in block[1].splitlines(), "dependency " + name)
        root = FW.parent / "managed_components" / key
        listing = (root / "CHECKSUMS.json").read_bytes()
        require(sha256(listing).hexdigest() == digest, name + " manifest")
        files = json.loads(listing)["files"]
        for item in files:
            blob = (root / item["path"]).read_bytes()
            require(len(blob) == item["size"] and sha256(blob).hexdigest() == item["hash"],
                    "modified upstream file " + item["path"])
        units = [e["command"] for e in commands if key + "/" in e["file"].replace("\\", "/")
                 and e["file"].endswith((".cc", ".cpp"))]
        for cmd in units:
            opt = [x for x in cmd.split() if x.startswith("-O")]
            require(opt and opt[-1] == "-Os" and "dl_allocator.h" in cmd, name + " compile options")
        require(units, "missing compilation units")
        binary = FW / "esp-idf" / key / ("lib" + key + ".a")
        undefined = {line.split()[-1] for line in run(nm, "-u", binary) if " U " in line}
        # Check the actual archive in addition to the requested compile options.
        bypass = {x for x in undefined if x in ("malloc", "calloc", "realloc", "aligned_alloc")
                  or x.startswith(("heap_caps_malloc", "heap_caps_aligned_", "heap_caps_calloc",
                                   "heap_caps_realloc"))
                  or (x.startswith(("_Znwj", "_Znaj")) and x not in ("_Znwj", "_Znaj"))}
        require(not bypass, name + " unexpected allocator " + str(sorted(bypass)))
        aliases = sorted(x for x in undefined if x.startswith("arm_face_") and "dl_tie728_" not in x)
        if name == "esp-dl":
            require(set(aliases) == {"arm_face_aligned", "arm_face_aligned_zero", "arm_face_caps_malloc",
                                     "arm_face_calloc", "arm_face_malloc"}, "allocation aliases")
        packages[name] = dict(version=version, checked_files=len(files), manifest_sha256=digest,
                              compiled_cpp=len(units), optimization="-Os", allocation_aliases=aliases)
    # The prebuilt FlatBuffers object bypasses component compile flags. On
    # the pinned S3 build it allocates via the scalar C++ ABI only.
    fbs = FW.parent / "managed_components/espressif__esp-dl/fbs_loader/lib/esp32s3/libfbs_model.a"
    alloc = {line.split()[-1] for line in run(nm, "-u", fbs) if " U " in line and
             re.search(r" (?:_Zn[a-z]|heap_caps_(?:aligned|malloc|calloc|realloc)|malloc|calloc|realloc)", line)}
    require(alloc == {"_Znwj"}, "uncovered allocator in prebuilt S3 model loader")
    packages["esp-dl"]["flatbuffers_allocators"] = sorted(alloc)
    for name, version in {"espressif/esp-sr": "2.3.1", "espressif/esp32-camera": "2.2.0",
                          "espressif/esp_sccb_intf": "1.0.0"}.items():
        block = re.search(r"(?ms)^  " + name + r":\n(.*?)(?=^  \S|^\S|\Z)", lock)
        require(block and "    version: " + version in block[1].splitlines(), "dependency " + name)
    return packages


def flash(record):
    raw = (FW / "partition_table/partition-table.bin").read_bytes()
    require(sha256(raw).hexdigest() == TABLE, "partition table changed")
    slots = {}
    for offset in range(0, len(raw)-31, 32):
        magic, kind, subtype, base, size, name, flags = struct.unpack_from("<HBBII16sI", raw, offset)
        if magic != 0x50aa:
            break
        if kind == 0:
            label = name.rstrip(b"\0").decode("ascii")
            require(size == 0x3f0000 and size > record["size"], "OTA fit")
            slots[label] = dict(address=hex(base), bytes=size, available=size-record["size"])
    require(set(slots) == {"ota_0", "ota_1"}, "OTA slots")
    model = (FW / "espdl_models/human_face_detect.espdl").read_bytes()
    require(len(model) == 191248 and sha256(model).hexdigest() == MODEL and
            (FW / "rig-arm.bin").read_bytes().count(model) == 1, "MSR/MNP packing")
    return dict(partition_table_sha256=TABLE, partitions=slots, model_bytes=len(model), model_sha256=MODEL)


def check_s8_abi(nm):
    """Check actual providers, callers and distinct S8 bias instructions."""
    mapping = (FW / "rig-arm.map").read_text("utf8", "replace").split("Cross Reference Table")[-1]
    rows, key = {}, None
    for line in mapping.splitlines():
        if not line:
            continue
        if not line[0].isspace():
            parts = line.split()
            key = parts[0] if len(parts) == 2 and "dl_tie728_s8_" in parts[0] else None
            if key:
                rows[key] = [parts[1].replace("\\", "/").split("/")[-1]]
        elif key and line.strip():
            rows[key].append(line.strip().replace("\\", "/").split("/")[-1])
    addresses = {fields[-1]: int(fields[0], 16) for line in run(nm, "--defined-only", FW / "rig-arm.elf")
                 if "dl_tie728_s8_" in line and len(fields := line.split()) == 3}
    expected = ["dl_tie728_s8_" + k for size in ("11cn", "33cn", "hwcn")
                for k in (f"conv2d_{size}", f"conv2d_{size}_prelu",
                          f"conv2d_{size}_relu", f"unaligned_conv2d_{size}")]
    bindings = {}
    for name in expected:
        vision = "arm_face_" + name
        voice = rows[name]
        face = rows[vision]
        require(voice[0].startswith("libdl_lib.a(") and
                all("libdl_lib.a(" in item for item in voice), "S8 voice binding " + name)
        require(face[0].startswith("libespressif__esp-dl.a(") and
                "libespressif__esp-dl.a(dl_base_conv2d.cpp.obj)" in face[1:] and
                all("libespressif__esp-dl.a(" in item for item in face), "S8 vision binding " + name)
        require(addresses[name] != addresses[vision], "S8 code alias")
        bindings[name] = dict(speech=hex(addresses[name]), vision=hex(addresses[vision]))
    # Verify the code bytes actually packaged in the application. Signatures
    # are little-endian instruction bytes from this pinned Xtensa toolchain.
    key = "dl_tie728_s8_conv2d_11cn"
    require("libdl_lib.a(dl_nn_conv2d.c.obj)" in rows[key], "speech caller")
    blob = (FW / "rig-arm.bin").read_bytes()
    def segment(address):
        offset = 24
        for _ in range(blob[1]):
            addr, size = struct.unpack_from("<II", blob, offset)
            offset += 8
            pos = offset + address - addr
            if addr <= address and address + 200 <= addr + size:
                return blob[pos:pos+200]
            offset += size
        raise ValueError("linked convolution missing from application")
    qacc = bytes.fromhex("b40100 b40416 b40106 b4041e")   # ee.ld.qacc x 4
    post = bytes.fromhex("b48183 84088e")                # ee.vld + ee.vadds.s8
    speaker = segment(addresses[key])
    detector = segment(addresses["arm_face_" + key])
    require(qacc in detector and post not in detector and post in speaker and qacc not in speaker,
            "incorrect S8 bias ABI in flash")
    print(f"PASS {len(bindings)} isolated visual/speech S8 kernels, map callers and app bias instructions")
    return dict(aliases=bindings, checked_code=key, esp_dl_bias="QACC20", esp_sr_bias="postshift_s8")



def services(blob):
    # Hash the original 25 active Arm registrations, excluding commented
    # examples. The only additional board-local tool should be face_follow.
    code = (ROOT / "main/boards/arm/arm_board.cc").read_text("utf8")
    names = re.findall(r'(?m)^\s*(?:mcp_server\.AddTool|addMotionTool)\(\s*"(self\.[a-zA-Z_.]+)"', code)
    for tool in names:
        require(tool.encode() + b"\0" in blob, "missing Arm registration " + tool)
    names.remove("self.arm.face_follow")
    expected = "85c271d2b5ebb1a8e535c5935ba45f996b8371de391024964fb88fad8c4e6871"
    require(len(names) == 25 and sha256("\n".join(sorted(names)).encode()).hexdigest() == expected,
            "original board tools changed")
    print("PASS all 25 native board MCP registrations plus face follow")


def delivered():
    """Revalidate the packaged files without an SDK or a private build tree."""
    audit_record = json.loads((FW / "audit.json").read_bytes())
    record = audit_record["build"]
    blob = (FW / "rig-arm.bin").read_bytes()
    require(len(blob) == record["size"] and sha256(blob).hexdigest() == record["sha256"], "app mismatch")
    require(blob[0] == 0xe9 and blob[23] == 1 and struct.unpack_from("<H", blob, 12)[0] == 9 and
            sha256(blob[:-32]).digest() == blob[-32:], "S3 image checksum mismatch")
    version = (ROOT / "main/boards/arm/version.txt").read_text("utf8").strip()
    require(blob[48:80].split(b"\0")[0].decode() == version == record["version"], "board version")
    require(blob[176:208].hex() == record["elf_sha256"], "ELF digest mismatch")
    require(record["idf"].startswith("v5.5.3") and blob[144:176].split(b"\0")[0].decode() == record["idf"],
            "IDF mismatch")
    layout = audit_record["layout"]
    require(layout["partition_table_sha256"] == TABLE and layout["model_sha256"] == MODEL, "asset mismatch")
    for label, base in (("ota_0", 0x20000), ("ota_1", 0x410000)):
        slot = layout["partitions"][label]
        require(int(slot["address"], 0) == base and slot["bytes"] == 0x3f0000 and
                slot["available"] == 0x3f0000 - len(blob) > 0, "partition mismatch")
    require(len(audit_record["s8_link"]["aliases"]) == 12, "kernel audit incomplete")
    services(blob)
    print("PASS app and saved audit agree", version, len(blob), "bytes")
    print("SHA-256", record["sha256"])


def image():
    blob = (FW / "rig-arm.bin").read_bytes()
    elf = sha256((FW / "rig-arm.elf").read_bytes()).digest()
    require(blob[0] == 0xe9 and struct.unpack_from("<H", blob, 12)[0] == 9, "not ESP32-S3")
    require(blob[23] == 1 and sha256(blob[:-32]).digest() == blob[-32:], "image checksum")
    require(struct.unpack_from("<I", blob, 32)[0] == 0xabcd5432, "app description")
    require(blob[176:208] == elf, "ELF digest mismatch")
    version = blob[48:80].split(b"\0")[0].decode("ascii")
    require(version == (ROOT / "main/boards/arm/version.txt").read_text("utf8").strip(), "board version")
    require(blob[80:112].split(b"\0")[0] == b"rig-arm", "wrong application")
    idf = blob[144:176].split(b"\0")[0].decode("ascii")
    require(idf.startswith("v5.5.3"), "ESP-IDF version")
    for required in (b"self.arm.face_follow", b"self.arm.teach_start", b"self.dog.calibrate",
                     b"self.ble.remote_control", b"self.arm.idle_motion", b"self.camera.take_photo",
                     b"self.upgrade_firmware", b"self.timer.set_reminder", b"self.arm.bow",
                     b"self.arm.teach_play", b"self.arm.teach_cancel", b"blufi"):
        require(required in blob, "missing service " + required.decode())
    services(blob)
    config = set((FW / "sdkconfig.arm").read_text("utf8").splitlines())
    for flag in ("BOARD_TYPE_ARM", "BT_NIMBLE_ENABLED", "BT_NIMBLE_BLUFI_ENABLE",
                 "USE_ESP_BLUFI_WIFI_PROVISIONING", "SPIRAM", "FREERTOS_TASK_CREATE_ALLOW_EXT_MEM",
                 "HUMAN_FACE_DETECT_MODEL_IN_FLASH_RODATA", "FLASH_HUMAN_FACE_DETECT_MSRMNP_S8_V1",
                 "USE_AFE_WAKE_WORD", "SR_WN_WN9_HEYKIRA_TTS3", "COMPILER_CXX_EXCEPTIONS",
                 "COMPILER_HIDE_PATHS_MACROS"):
        require("CONFIG_" + flag + "=y" in config, "missing config " + flag)
    return dict(version=version, idf=idf, target="esp32s3", size=len(blob),
                sha256=sha256(blob).hexdigest(), elf_sha256=elf.hex())


def audit():
    record = image()
    cache = (FW / "CMakeCache.txt").read_text("utf8")
    setting = re.search(r"(?m)^CMAKE_NM:FILEPATH=(.+)$", cache)
    require(setting, "toolchain binutils")
    nm = Path(setting[1])
    require(nm.stem == "xtensa-esp32s3-elf-nm", "ESP32-S3 toolchain")
    size = nm.with_name("xtensa-esp32s3-elf-size" + nm.suffix)
    packages = components(nm)
    layout = flash(record)
    elf = FW / "rig-arm.elf"
    symbols = {line.split()[-1] for line in run(nm, "--defined-only", elf) if line.strip()}
    require({"__wrap__Znwj", "__wrap__Znaj", "arm_face_aligned_zero", "arm_face_aligned"} <= symbols,
            "PSRAM hooks missing from ELF")
    for binding in ("_ZN8arm_face7networkEb", "_ZN8arm_face7controlEb",
                    "_ZN8arm_face10cameraTaskEPv", "scs_try_sync_write"):
        require(binding in symbols, "missing lifecycle or motor adapter " + binding)
    sections = {line.split()[0]: int(line.split()[1]) for line in run(size, "-A", elf)
                if line.startswith((".dram0.", ".iram0."))}
    static = sum(sections[k] for k in (".dram0.data", ".dram0.bss"))
    result = dict(build=record, layout=layout, packages=packages, sections=sections,
                  static_dram=static, s8_link=check_s8_abi(nm))
    dest = ROOT / "build" / "audit.json"
    dest.parent.mkdir(exist_ok=True)
    dest.write_text(json.dumps(result, indent=2) + "\n", encoding="utf8")
    print("PASS two unmodified components, PSRAM hooks, int8 model and original 16 MiB table")
    print("PASS", record["version"], record["idf"], record["size"], "bytes,",
          layout["partitions"]["ota_0"]["available"], "bytes free, static DRAM", static)
    print("SHA-256", record["sha256"])
    print("ELF SHA-256", record["elf_sha256"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, default=FW)
    parser.add_argument("--image-only", action="store_true",
                        help="compare the app against the saved audit, without rebuilding")
    options = parser.parse_args()
    FW = options.build.absolute()
    if options.image_only:
        delivered()
    else:
        audit()
