"""Offline S3 MSR/MNP reference for the two checksum-pinned ESP-DL graphs.

This is an integer NumPy interpreter for this exact pair of packed graphs,
not an Xtensa emulator or a board benchmark. The production C++ converter
and inverse mapper run in a host process. No images are read from a camera,
downloaded or persisted. The only photograph comes with scikit-image.
"""
import argparse
import hashlib
import os
import json
import math
import subprocess
from pathlib import Path
from struct import unpack_from

import cv2
import numpy as np
import skimage
from flatbuffers.table import Table

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build" / "host"
TOOL = OUT / ("pixels.exe" if os.name == "nt" else "pixels")
MODELS = ROOT / "managed_components"
PINS = dict(msr="ab705d4b831eeae9ff21fabfe4471affae1006a4a2c273de022bac26db4df973",
            mnp="e981fe2107281f25e8c54f5f091c1037c8343a9e23f4c51fcc22bd37728c0157")


class Item(Table):
    """Small read-only subset of the pinned espdl.fbs schema."""
    def offset(self, i):
        return self.Offset(4 + i * 2)

    def string(self, i):
        pos = self.offset(i)
        return self.String(self.Pos + pos).decode() if pos else ""

    def vector(self, i, dtype="<i8"):
        pos = self.offset(i)
        if not pos:
            return np.array([], dtype=dtype)
        return np.frombuffer(self.Bytes, dtype=dtype, count=self.VectorLen(pos),
                             offset=self.Vector(pos))

    def table(self, i):
        return Item(self.Bytes, self.Indirect(self.Pos + self.offset(i)))

    def items(self, i, strings=False):
        pos = self.offset(i)
        if not pos:
            return []
        v = self.Vector(pos)
        return [self.String(v + k*4).decode() if strings else
                Item(self.Bytes, self.Indirect(v + k*4)) for k in range(self.VectorLen(pos))]

    def val(self, i, fmt="<i"):
        pos = self.offset(i)
        return unpack_from(fmt, self.Bytes, self.Pos + pos)[0] if pos else 0

    def attribute(self):
        kind = self.val(3)
        if kind == 2:
            return self.val(5, "<q")
        if kind == 7:
            return self.vector(11).tolist()
        if kind == 3:
            return self.vector(6, "u1").tobytes().decode()
        if kind == 1:
            return self.val(4, "<f")
        raise ValueError(f"unsupported attribute {kind}")

    def shape(self):
        return tuple(x.table(0).val(1, "<q") for x in self.table(1).table(1).table(1).items(0))


def read(name):
    blob = (MODELS / f"human_face_detect_{name}_s8_v1.espdl").read_bytes()
    assert hashlib.sha256(blob).hexdigest() == PINS[name] and blob[:4] == b"EDL2"
    b = blob[16:]
    return Item(b, unpack_from("<I", b)[0]).table(7)


def unpack(t, depthwise):
    # ESP32-S3 coefficients are blocked in groups of sixteen output channels.
    # The remainder for depthwise filters is interleaved by spatial position.
    dims = tuple(t.vector(0))
    raw = np.frombuffer(t.Bytes, dtype="i1" if t.val(1) == 3 else "<i4",
                        count=int(np.prod(dims)), offset=t.Vector(t.offset(8))).astype(np.int32)
    if len(dims) != 4:
        return raw
    h, w, c, n = dims
    if depthwise:
        c, n = 1, c
    aligned = n // 16 * 16
    m = h * w * c
    chunks = raw[:aligned*m].reshape(-1, m, 16).transpose(1, 0, 2).reshape(m, aligned)
    tail = raw[aligned*m:].reshape(n-aligned, m).T
    if depthwise:
        tail = raw[aligned*m:].reshape(m, n-aligned)
    return np.concatenate((chunks, tail), axis=-1).reshape(h, w, c, n)


def shift(z, s):
    return (z + (1 << (s-1))) >> s if s > 0 else z << (-s)


class S3:
    def __init__(self, kind):
        graph = read(kind)
        self.io = {x.string(0): (x.shape()[1:], int(x.vector(3)[0]))
                   for x in graph.items(6) + graph.items(4) + graph.items(5)}
        tensors = {x.string(6): x for x in graph.items(2)}
        self.syms = {k: int(t.vector(13)[0]) for k, t in tensors.items()}
        self.syms.update({k: v[1] for k, v in self.io.items()})
        self.nodes = []
        for node in graph.items(0):
            keys = node.items(0, True)
            y = node.items(1, True)[0]
            opts = {a.string(0): a.attribute() for a in node.items(5)}
            weights = [unpack(tensors[z], opts.get("group", 1) > 1) for z in keys if z in tensors]
            self.nodes.append((node.string(3), keys, y, opts, weights))

    def run(self, rgb):
        # rgb_swap=true in the official MSR/MNP preprocessors. No mean removal.
        assert self.io["input"] == (rgb.shape, 1)
        t = {"input": np.minimum(127, shift(rgb[:, :, ::-1].astype(np.int32), 1))}
        for op, keys, y, o, weights in self.nodes:
            x = t[keys[0]]
            s = self.syms
            if op == "Concat":
                assert all(s[k] == s[y] for k in keys)
                z = np.concatenate([t[k] for k in keys], axis=2)
            elif op == "PRelu":
                z = np.where(x < 0, shift(x*weights[0], s[y]-s[keys[0]]-s[keys[1]]),
                             shift(x, s[y]-s[keys[0]]))
            else:
                assert op == "Conv" and o["dilations"] == [1, 1]
                w = weights[0]
                kh, kw, c, n = w.shape
                a, b, d, e = o["pads"]
                sy, sx = o["strides"]
                if a or b or d or e:
                    x = np.pad(x, ((a, d), (b, e), (0, 0)))
                z = np.lib.stride_tricks.sliding_window_view(x, (kh, kw), axis=(0, 1))
                z = z[::sy, ::sx].transpose(0, 1, 3, 4, 2)
                if o["group"] == 1:
                    z = z.reshape(*z.shape[:2], -1) @ w.reshape(-1, n)
                else:
                    z = np.sum(z*w[:, :, 0, :], axis=(2, 3), dtype=np.int32)
                if len(weights) > 1:
                    assert s[keys[2]] == s[keys[0]] + s[keys[1]]
                    z += weights[1]
                z = shift(z, s[y]-s[keys[0]]-s[keys[1]])
                if o["activation"] == "Relu":
                    z = z.clip(0)
            assert z.shape == self.io[y][0], (y, z.shape, self.io[y][0])
            t[y] = z.clip(-128, 127)
        return t


def pipe(raw, *args):
    return subprocess.run([str(TOOL), *map(str, args)], input=raw,
                          check=True, capture_output=True, timeout=8).stdout


def canvas(picture):
    rgb = cv2.resize(picture, (240, 240), interpolation=cv2.INTER_AREA).astype(np.uint16)
    codes = rgb >> np.array([3, 2, 3], dtype=np.uint16)
    r, g, b = codes.transpose(2, 0, 1)
    wire = ((r << 11) | (g << 5) | b).astype(">u2").tobytes()
    converted = np.frombuffer(pipe(wire), np.uint8).reshape(120, 160, 3)
    sums = codes.reshape(120, 2, 120, 2, 3).sum(axis=(1, 3))
    expected = (sums*255 + [62, 126, 62]) // [124, 252, 124]
    np.testing.assert_array_equal(converted, np.pad(expected, ((0, 0), (20, 20), (0, 0))))
    return converted, wire


def iou(a, b):
    overlap = max(0, min(a[2], b[2])-max(a[0], b[0])+1)*max(0, min(a[3], b[3])-max(a[1], b[1])+1)
    def area(x):
        return (x[2]-x[0]+1)*(x[3]-x[1]+1)
    return overlap / (area(a) + area(b) - overlap)


def limit(box):
    return np.clip(np.asarray(box).astype(int), 0, [159, 119, 159, 119]).tolist()


def proposals(msr, img):
    out = msr.run(img)
    all_boxes = []
    peaks = []
    for i, step in enumerate((8, 16)):
        score, offsets = out[f"score{i}"], out[f"box{i}"]
        assert msr.syms[f"score{i}"] == -4 and msr.syms[f"box{i}"] == -8
        peaks.append(int(score.max()))
        threshold = round(math.log(.35/.65)*16)
        for y, x, anchor in np.argwhere(score > threshold):
            side = ((16, 32), (64, 128))[i][anchor]
            cx, cy = x*step+9, y*step+9
            base = [cx-side//2, cy-side//2, cx+side//2, cy+side//2]
            box = np.asarray(base) + side*offsets[y, x, 4*anchor:4*anchor+4]/256
            all_boxes.append((int(score[y, x, anchor]), box.astype(int).tolist()))
    keep = []
    for rank, box in sorted(all_boxes, key=lambda row: -row[0]):
        if not any(iou(box, b) > .5 for _, b in keep):
            keep.append((rank, box))
        if len(keep) == 10:
            break
    return max(peaks), [(rank, limit(box)) for rank, box in keep]


def detect(msr, mnp, img):
    peak, rois = proposals(msr, img)
    accepted, seen = [], []
    assert mnp.io["score"] == ((1, 1, 2), -4) and mnp.syms["box"] == -8
    for logit, (l, t, r, b) in rois:
        if l >= r or t >= b or r <= 20 or l >= 140:
            continue
        if len(seen) == 3:
            break
        side = max(r-l, b-t)
        x, y = (l+r)//2 - side//2, (t+b)//2 - side//2
        x, y, x2, y2 = limit([x, y, x+side, y+side])
        w, h = x2-x, y2-y
        xs = x + (np.arange(48, dtype=np.float32) * np.float32(w/48)).astype(int)
        ys = y + (np.arange(48, dtype=np.float32) * np.float32(h/48)).astype(int)
        run = mnp.run(img[ys[:, None], xs])
        bg, face = map(int, run["score"].ravel())
        confidence = 1/(1 + math.exp((bg-face)/16))
        seen.append({"msr_logit_q4": logit, "mnp_bg_face": [bg, face], "p_face": round(confidence, 6)})
        if face <= bg:
            continue
        bbox = limit([x, y, x2, y2] + run["box"].ravel()*[w, h, w, h]/256)
        mapped = list(map(int, pipe(b"", *bbox, confidence).split()))
        if mapped[2]:
            accepted.append(mapped)
    return {"peak_q4": peak, "msr_count": len(rois), "mnp": seen, "faces_xywh": accepted}


def main():
    if not __debug__:
        raise RuntimeError("Assertions must be enabled for the S3 model checks")
    global MODELS
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--components", type=Path, default=MODELS)
    args = parser.parse_args()
    MODELS = args.components / "espressif__human_face_detect/models/s3"
    # Read an installed, checksum-pinned asset. Do not invoke a dataset
    # downloader when running on an offline workstation.
    png = Path(skimage.__file__).parent / "data/astronaut.png"
    photograph = png.read_bytes()
    file_hash = hashlib.sha256(photograph).hexdigest()
    assert file_hash == "88431cd9653ccd539741b555fb0a46b61558b301d4110412b5bc28b5e3ea6cb5"
    from PIL import Image
    with Image.open(png) as picture:
        a = np.asarray(picture.convert("RGB"))
    assert a.shape == (512, 512, 3)
    small = np.full((240, 240, 3), 120, np.uint8)
    small[37:202, 37:202] = cv2.resize(a, (165, 165), interpolation=cv2.INTER_AREA)
    scenes = {"full": (a, (105, 54)), "portrait": (a[:240, 100:340], (125, 114)),
              "medium": (a[:320, 65:385], (120, 86)), "small": (small, (109, 74))}
    msr, mnp = S3("msr"), S3("mnp")
    runs = {}
    for name, (scene, expected) in scenes.items():
        image, wire = canvas(scene)
        report = detect(msr, mnp, image)
        assert len(report["faces_xywh"]) == 1, (name, report)
        x, y, w, h = report["faces_xywh"][0]
        assert abs(x-expected[0]) < 8 and abs(y-expected[1]) < 8
        assert 14 <= w <= (32 if name == "small" else 140) and h > w
        assert report["mnp"][0]["p_face"] >= .70
        runs[name] = report
        print(f"PASS {name}: center=({x},{y}) box={w}x{h} P(face)={report['mnp'][0]['p_face']:.4f}")
    full, wire = canvas(a)
    swapped = np.frombuffer(pipe(np.frombuffer(wire, ">u2").byteswap().tobytes()),
                            np.uint8).reshape(120, 160, 3)
    controls = {"bytes_reversed": swapped, "rotated_180": full[::-1, ::-1],
                "red_blue_reversed": full[:, :, ::-1], "vertical_flip": full[::-1],
                "background": canvas(a[150:285, 0:135])[0]}
    for level in (0, 127, 255):
        controls[f"flat_{level}"] = canvas(np.full_like(a, level))[0]
    for name, scene in controls.items():
        runs[name] = detect(msr, mnp, scene)
        assert not runs[name]["faces_xywh"], (name, runs[name])
    # Independent controls on the pinned class ordering. Max softmax alone
    # is close to one for BOTH confident background and confident faces.
    pair = {}
    for name, crop in (("face", a[60:175, 165:280]), ("blank", np.full_like(a, 127)),
                       ("background", a[150:285, 0:135])):
        pair[name] = mnp.run(cv2.resize(crop, (48, 48)))["score"].ravel().tolist()
        bg, fg = pair[name]
        assert (fg > bg) == (name == "face") and abs(fg-bg) > 14
    record = dict(offline=True, sample="skimage.data.astronaut", photo_sha256=file_hash,
                  model_sha256=PINS, firmware_canvas="RGB565BE -> RGB888 2x2 + 20px each side",
                  method="Production C++ pixel path and bbox inverse with pinned S3 graphs in NumPy.",
                  msr_cutoff_q4=-10,
                  direct_mnp_logits=pair, cases=runs)
    (OUT / "vision-reference.json").write_text(json.dumps(record, indent=2) + "\n", "utf8")
    print(f"PASS {len(scenes)} views of one photo, {len(controls)} negative/format controls, "
          "two original S3 weight files, C++ RGB values and coordinate mapping")


if __name__ == "__main__":
    main()
