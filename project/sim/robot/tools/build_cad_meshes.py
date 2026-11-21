"""Builds the robot's visual meshes (project/sim/robot/meshes/*.stl) from the Onshape CAD.

Claude-written, 2026-11-21.

Input: a "parts pack" exported from the Onshape assembly "Robot Car - Full Build"
(document 3ca46e645e00e9fb20be2a57, element 7483ab7ec7e1f56dd106bee1): one binary STL per
unique part, in its Part Studio frame (metres), plus the assembly's occurrence transforms.
Layout: uint32 manifest length, manifest JSON {parts: [{key, name, offset, length}],
occ: [{name, key, T (row-major 4x4, part studio -> assembly), hidden, suppressed}]}, then
the STL bytes. The pack was made in the browser from the Onshape REST API (part-studio STL
translations + the assembly definition); see project/sim/README.md, "CAD meshes".

Output, all in base_link (axle centre, x forward, y left, z up), except the wheels and the
pen carriage, which are in their own link frames:
    plates.stl, standoffs.stl, electronics.stl, boards.stl, battery.stl, motors.stl,
    lidar.stl, printed.stl (3D-printed parts), metal.stl (rods, lead screw),
    wheel_left.stl, wheel_right.stl (wheel link frames, centred on the calibrated joints),
    carriage_printed.stl, carriage_sensor.stl, sharpie.stl (pen_carriage frame: origin at
    the Sharpie tip, so the URDF's prismatic joint places the tip exactly)

The pen carriage is what the CAD's Slider mate (Stage Frame - Slider Block) moves: the
Slider Block and everything fastened to it (Marker Holder, sharpie, "Part 1 <1>", and the Ks0009 photo interrupter,
whose beam the fixed limiter "Part 2" breaks at the pen-up and pen-down switching points).

The meshes are visuals only. Collisions stay the simple shapes of linemarker.urdf.xacro, so
contacts, the footprint and the test results do not depend on them.

    python3 build_cad_meshes.py robot_car_parts_pack.bin --out ../meshes
"""
import argparse
import json
import struct
from pathlib import Path

import numpy as np

# Assembly frame -> base_link (project/sim/README.md, "CAD table"): assembly X = robot left,
# -Y = forward, Z = up; the axle centre is at (0, 26.0, -11.25) mm.
AXLE_Y = 0.026
AXLE_Z = -0.01125

# Which visual group each part goes to (by the start of its instance name).
GROUPS = {
    "plates": ["Emo Chassis Plate", "Upper Deck Plate"],
    "standoffs": ["Round Aluminum Standoff"],
    "boards": ["Half Breadboard"],
    "electronics": ["ESP32 CAM"],
    "battery": ["Battery Box"],
    "motors": ["TTMotor", "Stepper Motor"],
    "lidar": ["RPLIDAR C1"],
    "printed": ["Marker Holder", "Part 1", "Part 2", "Marker Plate Bracket", "Stage Frame",
                  "Slider Block", "Line Marker Lead Screw", "ESP32-CAM Tray", "ESP32-CAM Snap Clip"],
    "metal": ["Guide Rod", "Lead Screw M3", "Motor Bracket"],
    "wheel": ["Differential Drive Wheel"],
}
# The pen carriage, by exact instance name (checked before GROUPS: "Part 1 <2>" is a
# different part that stays on the deck).
CARRIAGE = {"Slider Block <1>": "carriage_printed", "Marker Holder <1>": "carriage_printed",
            "Part 1 <1>": "carriage_printed", "Ks0009 <1>": "carriage_sensor",
            "sharpie <1>": "sharpie"}
# Vertex-clustering grid (m) for the parts with very fine meshes; others are kept as exported.
SIMPLIFY = {"lidar": 0.0012, "boards": 0.0015, "electronics": 0.0008, "plates": 0.0006}
LIDAR = (0.0731, 0.0, 0.094)      # spin axis x, y and scan plane z (cad_offsets.yaml)
LIDAR_NEAR_M = 0.05               # gpu_lidar <min>: geometry closer than this is not seen


def read_pack(path: Path):
    raw = path.read_bytes()
    n = struct.unpack("<I", raw[:4])[0]
    manifest = json.loads(raw[4:4 + n])
    return manifest, raw[4 + n:]


def read_stl(buf: bytes) -> np.ndarray:
    count = struct.unpack("<I", buf[80:84])[0]
    if 84 + 50 * count != len(buf):
        raise ValueError("not a binary STL")
    rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return np.frombuffer(buf[84:], dtype=rec, count=count)["v"].astype(float)


def write_stl(path: Path, tris: np.ndarray) -> None:
    e1, e2 = tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    nrm = np.cross(e1, e2)
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tris), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["n"], rec["v"] = nrm, tris
    with open(path, "wb") as fh:
        fh.write(b"linemarker visual mesh from Onshape CAD".ljust(80, b" "))
        fh.write(struct.pack("<I", len(tris)))
        fh.write(rec.tobytes())


def to_base(v: np.ndarray) -> np.ndarray:
    out = np.empty_like(v)
    out[..., 0] = AXLE_Y - v[..., 1]
    out[..., 1] = v[..., 0]
    out[..., 2] = v[..., 2] - AXLE_Z
    return out


def simplify(tris: np.ndarray, grid: float) -> np.ndarray:
    """Vertex clustering: snap vertices to a grid and drop triangles that collapse."""
    q = np.round(tris / grid).astype(np.int64)
    keep = ~((q[:, 0] == q[:, 1]).all(1) | (q[:, 1] == q[:, 2]).all(1) | (q[:, 0] == q[:, 2]).all(1))
    q = q[keep]
    _, vid = np.unique(q.reshape(-1, 3), axis=0, return_inverse=True)   # one id per grid vertex
    tri_ids = np.sort(vid.reshape(-1, 3), axis=1)
    _, first = np.unique(tri_ids, axis=0, return_index=True)          # drop duplicate triangles
    return q[np.sort(first)].astype(float) * grid


def drop_lidar_self_hits(tris: np.ndarray) -> np.ndarray:
    """Remove lidar-mesh triangles that cross the scan plane beyond the near limit (the cable
    and connector): Gazebo's gpu_lidar would see them and shadow the scan behind the robot."""
    x, y, z = LIDAR
    crosses = (tris[..., 2].min(1) <= z + 0.004) & (tris[..., 2].max(1) >= z - 0.004)
    far = np.hypot(tris[..., 0] - x, tris[..., 1] - y).max(1) > LIDAR_NEAR_M - 0.005
    return tris[~(crosses & far)]


def group_of(name: str) -> str | None:
    for group, prefixes in GROUPS.items():
        if any(name.startswith(p) for p in prefixes):
            return group
    return None


def build(pack: Path, out: Path) -> dict:
    manifest, data = read_pack(pack)
    parts = {p["key"]: p for p in manifest["parts"]}
    groups: dict[str, list] = {g: [] for g in GROUPS}
    wheels = []
    carriage: dict[str, list] = {}
    unused = []
    for occ in manifest["occ"]:
        if occ["hidden"] or occ["suppressed"]:
            continue
        p = parts[occ["key"]]
        tris = read_stl(data[p["offset"]:p["offset"] + p["length"]])
        T = np.array(occ["T"], dtype=float).reshape(4, 4)
        tris = to_base(tris @ T[:3, :3].T + T[:3, 3])
        group = CARRIAGE.get(occ["name"]) or group_of(occ["name"])
        if group is None:
            unused.append(occ["name"])
        elif group in CARRIAGE.values():
            carriage.setdefault(group, []).append(tris)
        elif group == "wheel":
            wheels.append(tris)
        else:
            groups[group].append(tris)
    out.mkdir(parents=True, exist_ok=True)
    report = {}
    for group, chunks in groups.items():
        if not chunks:
            continue
        tris = np.concatenate(chunks)
        if group == "lidar":
            tris = drop_lidar_self_hits(tris)
        if group in SIMPLIFY:
            tris = simplify(tris, SIMPLIFY[group])
        write_stl(out / f"{group}.stl", tris)
        report[group] = len(tris)
    # Each wheel in its wheel link frame, centred on its own hub (the URDF puts the link on the
    # calibrated joint, 3.9 mm outboard of the CAD hub). Both joints have rpy = (-pi/2, 0, 0),
    # so p_link = Rx(+pi/2) p_base = (x, -z, y).
    for w in wheels:
        centre = (w.reshape(-1, 3).min(0) + w.reshape(-1, 3).max(0)) / 2
        side = "left" if centre[1] > 0 else "right"
        w = w - centre
        link = simplify(np.stack([w[..., 0], -w[..., 2], w[..., 1]], axis=-1), 0.0008)
        write_stl(out / f"wheel_{side}.stl", link)
        report[f"wheel_{side}"] = len(link)
    # The pen carriage in its own frame, origin at the Sharpie tip (lowest point on the pen's
    # axis), so the URDF joint decides where the tip is, whatever pose the CAD was saved in.
    pen = np.concatenate(carriage["sharpie"]).reshape(-1, 3)
    tip = np.array([(pen[:, 0].min() + pen[:, 0].max()) / 2, (pen[:, 1].min() + pen[:, 1].max()) / 2,
                    pen[:, 2].min()])
    for group, chunks in carriage.items():
        tris = np.concatenate(chunks) - tip
        write_stl(out / f"{group}.stl", tris)
        report[group] = len(tris)
    report["cad_pen_tip_base_link"] = [round(float(v), 4) for v in tip]
    report["pen_length_m"] = round(float(pen[:, 2].max() - pen[:, 2].min()), 4)
    report["unused"] = unused
    return report


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("pack", type=Path)
    ap.add_argument("--out", type=Path, default=Path(__file__).resolve().parents[1] / "meshes")
    args = ap.parse_args()
    print(json.dumps(build(args.pack, args.out), indent=1))


if __name__ == "__main__":
    main()
