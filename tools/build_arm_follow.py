"""Configure and build the Arm app only. Run in an exported ESP-IDF shell."""
import argparse
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).absolute().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--configure", action="store_true", help="configure only")
    args = parser.parse_args()
    if not os.environ.get("IDF_PATH"):
        raise SystemExit("Activate the ESP-IDF 5.5.3 environment first")
    if os.name == "nt" and not str(ROOT).isascii():
        raise SystemExit("Use a free drive letter with subst for a non-ASCII checkout")
    build = ROOT / "build"
    build.mkdir(exist_ok=True)
    config = build / "sdkconfig.arm"
    if not config.exists():
        config.write_bytes((ROOT / "sdkconfig.arm-face").read_bytes())
    if "CONFIG_BOARD_TYPE_ARM=y" not in config.read_text("utf8").splitlines():
        raise SystemExit("This build directory already contains another board configuration")
    lock = ROOT / "dependencies.arm.lock"
    pinned = lock.read_bytes()
    # Keep subst drive letters intact. Some idf.py versions canonicalize the
    # source path before configuring, and Windows objdump then loses Unicode.
    subprocess.run(["cmake", "-G", "Ninja", "-S", ROOT.as_posix(), "-B", build.as_posix(),
                    "-DIDF_TARGET=esp32s3", "-DSDKCONFIG=" + config.as_posix(),
                    "-DPYTHON=" + Path(sys.executable).as_posix()], cwd=ROOT, check=True)
    if lock.read_bytes() != pinned:
        raise SystemExit("The Arm dependency graph changed. Inspect the lock before building.")
    # The component manager may canonicalize archive paths on a mapped
    # Windows drive. Limit the correction to generated linker directives.
    real = ROOT.resolve()
    if os.name == "nt" and ROOT.drive != real.drive:
        ninja = build / "build.ninja"
        lines = ninja.read_bytes().splitlines(keepends=True)
        for i, line in enumerate(lines):
            if line.lstrip().startswith((b"LINK_LIBRARIES =", b"LINK_PATH =", b"LINK_FLAGS =")):
                for path in (str(real), real.as_posix()):
                    line = line.replace(path.encode(), ROOT.as_posix().rstrip("/").encode())
                lines[i] = line
        ninja.write_bytes(b"".join(lines))
    if not args.configure:
        subprocess.run(["cmake", "--build", "build", "--target", "app", "--parallel",
                        os.environ.get("CMAKE_BUILD_PARALLEL_LEVEL", "8")], cwd=ROOT, check=True)


if __name__ == "__main__":
    main()
