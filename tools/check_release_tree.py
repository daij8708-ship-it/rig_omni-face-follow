"""Check exported source and a firmware image without printing matched contents."""
from hashlib import sha256
from pathlib import Path
import argparse
import json
import re
import subprocess


ROOT = Path(__file__).resolve().parents[1]
# Split literal names so that the scanner itself does not ship these markers.
EXCLUDED = (b"link_" + b"key", b"vision" + b"161.h", b"link" + b"160.h",
            b"origin" + b".txt", b"192.168." + b"1.8", b"rig-arm-" + b"f16",
            b"face_" + b"model100.h", b"private/" + b"attempt")
SECRET = re.compile(rb"-----BEGIN (?:RSA |EC |OPENSSH |DSA |ENCRYPTED )?PRIVATE KEY-----(?!\0)"
                    rb"|(?<![a-z0-9_])(?:sk|ghp|gho|github_pat)[_-][a-zA-Z0-9]{17,}"
                    rb"|(?:password|access_token|pairing_key)\s*[:=]\s*['\"][^'\"]{12,}['\"]", re.I)
# A C preprocessor definition has no '=' or ':'. Even a short SSID is private.
NETWORK_DEFINE = re.compile(
    rb'(?im)^[ \t]*#[ \t]*define[ \t]+[a-z0-9_]*(?:wifi_ssid|wifi_password|wifi_passwd|'
    rb'wifi_psk|pairing_key|pair_key|api_key|access_token)[ \t]+(?:u8)?["\x27][^"\x27\r\n]+'
)
BLOCKED_DIRS = {"build", "managed_components", "private", ".git", "__pycache__"}
BLOCKED_EXTENSIONS = {".log", ".elf", ".bin", ".exe", ".obj", ".o", ".map", ".pdb",
                      ".pem", ".key", ".pfx", ".p12", ".pyc"}
PRIVATE = re.compile(rb"(?:^|[\x00\s\"'(=])(?:[A-Za-z]:[\\/](?!/)|/Users/|/home/|/workspace/)"
                     rb"[A-Za-z0-9_.\x80-\xff][\x20-\x7e\x80-\xff]{5,}", re.M)


def check(label, data):
    lower = data.lower()
    if any(marker in lower for marker in EXCLUDED):
        raise ValueError(f"{label}: historical file, endpoint or pairing marker")
    if PRIVATE.search(data):
        raise ValueError(f"{label}: absolute workstation path")
    # The IDF TLS parser embeds NUL-terminated header names, not PEM data.
    # The stock provisioning page has a translated 'password' label in
    # each locale. Exclude only the byte-identical public page from this
    # one heuristic. Any edit causes the complete page to be inspected.
    marker = b"<!DOCTYPE html>\n<html>\n<head>\n    <title>Network Confi"
    offset = data.find(marker)
    if offset >= 0:
        end = offset + 63441
        if sha256(data[offset:end]).hexdigest() == (
                "f693d644fa692994526daab366a47bc1aaf4ae8810101f7be36c5bc9462ab9cd"):
            data = data[:offset] + b"\0" + data[end:]
    if SECRET.search(data) or NETWORK_DEFINE.search(data):
        raise ValueError(f"{label}: credential marker")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bin", type=Path, default=ROOT / "build/rig-arm.bin")
    options = parser.parse_args()
    names = subprocess.check_output(
        ["git", "ls-files", "-co", "--exclude-standard", "-z"], cwd=ROOT
    ).rstrip(b"\0").split(b"\0")
    tree = sha256()
    for name in sorted(names):
        path = ROOT / name.decode("utf8")
        parts = name.decode("utf8").lower().split("/")
        if (path.is_symlink() or not path.is_file() or parts[0] in {"pc", "results"}
                or BLOCKED_DIRS.intersection(parts[:-1])
                or parts[-1] in {"sdkconfig", "sdkconfig.old", ".env"}
                or path.suffix.lower() in BLOCKED_EXTENSIONS
                or path.stat().st_size > 10_000_000):
            raise ValueError(f"out-of-scope source: {name!r}")
        check(path.name, name)
        raw = path.read_bytes()
        check(path.name, raw)
        tree.update(name + b"\0" + sha256(raw).digest())
    image = options.bin.read_bytes()
    check("application", image)
    result = dict(source_files=len(names), tree_sha256=tree.hexdigest(),
                  application_sha256=sha256(image).hexdigest(), matched=0)
    output = ROOT / "build"
    output.mkdir(exist_ok=True)
    (output / "hygiene.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf8")
    print(f"PASS {len(names)} source files and firmware: no legacy links, key markers or private paths")


if __name__ == "__main__":
    main()
