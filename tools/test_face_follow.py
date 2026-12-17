"""Offline checks in a host C++17 environment, with the model cache from the Arm build."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build" / "host"
ARM = ROOT / "main" / "boards" / "arm"


def compile_test(name, *sources):
    compiler = os.environ.get("CXX") or next(
        (item for item in ("cl", "c++", "g++", "clang++") if shutil.which(item)), None
    )
    if not compiler:
        raise SystemExit("Set CXX to a host C++17 compiler, or open a VS developer shell")
    binary = OUT / (name + (".exe" if os.name == "nt" else ""))
    if Path(compiler).stem.lower() in ("cl", "clang-cl"):
        cmd = [compiler, "/nologo", "/utf-8", "/std:c++17", "/O2", "/EHsc",
               "/I" + str(ARM), "/Fe:" + str(binary), *("/Tp" + str(p) for p in sources)]
    else:
        cmd = [compiler, "-std=c++17", "-O2", "-I", str(ARM), *map(str, sources), "-o", str(binary)]
    # MSVC embeds the checkout path in its intermediate obj files.
    # Keep only the runnable tests and machine-independent evidence.
    with tempfile.TemporaryDirectory(dir=OUT, prefix="compile-") as work:
        subprocess.run(cmd, cwd=work, check=True)
    return binary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--components", type=Path, default=ROOT / "managed_components")
    parser.add_argument("--only", choices=("vision", "motion"))
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    summaries = []
    if args.only != "vision":
        binary = compile_test("motion", ROOT / "tests" / "motion.cpp", ARM / "ik.cc")
        summaries.append([str(binary)])
    if args.only != "motion":
        compile_test("pixels", ROOT / "tests" / "pixels.cpp")
        summaries.append([sys.executable, str(ROOT / "tests" / "vision.py"),
                          "--components", str(args.components.absolute())])
    log = ""
    for cmd in summaries:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
        print(result.stdout, end="")
        if result.stderr:
            print(result.stderr, end="", file=sys.stderr)
        result.check_returncode()
        log += result.stdout
    if not args.only:
        (OUT / "tests.log").write_text(log, encoding="utf8")


if __name__ == "__main__":
    main()
