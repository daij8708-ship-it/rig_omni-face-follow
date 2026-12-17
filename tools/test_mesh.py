"""Check quantized C++ poses and neck-frame gravity against the Arm MJCF."""
import argparse
import itertools
from pathlib import Path
import subprocess
import tempfile

from test_face_follow import ARM, ROOT, OUT, compile_test


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("xml", type=Path, help="rig_arm.xml with its assets directory")
    xml = ap.parse_args().xml
    import mujoco as mj
    import numpy as np

    assets = {p.name: p.read_bytes() for p in (xml.parent / "assets").glob("*.stl")}
    model = mj.MjModel.from_xml_string(xml.read_text("utf8"), assets=assets)
    data = mj.MjData(model)
    if [model.joint(i).name for i in range(1, 6)] != [f"joint{k}" for k in range(1, 6)]:
        raise ValueError("joint order")
    OUT.mkdir(parents=True, exist_ok=True)
    exe = compile_test("motion", ROOT / "tests/motion.cpp", ARM / "ik.cc")
    with tempfile.TemporaryDirectory(dir=OUT) as work:
        subprocess.run([str(exe), "--dump-poses"], cwd=work, check=True, stdout=subprocess.DEVNULL)
        poses = np.fromfile(Path(work) / "poses.dat", "<f4").reshape(-1, 8)
    if len(poses) != 47799 + 33:
        raise ValueError("missing quantized poses")
    geoms = [i for i in range(model.ngeom) if model.geom(i).name.endswith("_collision")]
    excluded = set(map(int, model.exclude_signature))
    pairs = [(i, j) for i, j in itertools.combinations(geoms, 2)
             if (int(model.geom_bodyid[i]) << 16 | int(model.geom_bodyid[j])) not in excluded]
    if len(pairs) != 14:
        raise ValueError(f"unexpected collision exclusions {pairs}")
    unique = np.unique(poses, axis=0)
    worst, nearest = 0., (.002, -1, -1)
    # Test actual contact first, then ask for proximity contacts up to 2 mm
    # so we can reject violations of the minimum 1 mm clearance.
    for margin in (0., .002):
        model.geom_margin[:] = margin
        for item in unique:
            data.qpos[7:] = item[:5]
            mj.mj_forward(model, data)
            diff = np.max(np.abs(-data.sensor("imu_up").data - item[5:]))
            if not diff < 1.e-6:
                raise AssertionError((item, diff))
            worst = max(worst, diff)
            if not margin and data.ncon:
                raise AssertionError((item, "self contact", data.contact.geom))
            for contact in data.contact:
                i, j = map(int, contact.geom)
                if not contact.dist > .001:
                    raise AssertionError((item, model.geom(i).name, model.geom(j).name, contact.dist))
                nearest = min(nearest, (contact.dist, i, j))
    distance, i, j = nearest
    if i < 0:
        raise AssertionError("Missing proximity witnesses, verify model and collision masks")
    print(f"PASS MuJoCo {mj.__version__}: {len(poses)} samples, {len(unique)} unique poses, "
          f"max gravity error {worst:.3g}, {len(pairs)} body pairs, minimum {distance*1000:.3f} mm "
          f"({model.geom(i).name}, {model.geom(j).name})")


if __name__ == "__main__":
    main()
