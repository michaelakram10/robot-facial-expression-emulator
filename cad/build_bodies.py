"""Merge the per-part STLs (cad/parts) into one STL per visual of each moving body.

    py -3.12 cad/build_bodies.py

Output: cad/bodies/<visual>.stl and cad/bodies/bodies.json (read by build_face_model.m).
Coordinates stay in the assembly frame of fully-assembled-head.step (mm, face toward -Y,
+Z up, robot's right = -X). Screws are left out (hidden inside the shell).

Part indices refer to cad/parts/parts.json written by step_to_parts.py.
"""
import json
import os
import struct

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PARTS = os.path.join(HERE, "parts")
OUT = os.path.join(HERE, "bodies")

SKIN = [0.95, 0.93, 0.90]
FRAME = [0.20, 0.20, 0.22]
DARK = [0.10, 0.10, 0.11]
EYE = [0.97, 0.97, 0.97]
PUPIL = [0.04, 0.04, 0.06]
TEETH = [0.93, 0.92, 0.88]
CORNER = [0.78, 0.59, 0.34]
STAND = [0.28, 0.29, 0.33]

# visual name: (body, colour, [part indices])
VISUALS = {
    "stand":          ("stand",      STAND,  [76]),
    "neck_mid":       ("neck_mid",   STAND,  [74]),
    "head_frame":     ("head",       FRAME,  [75, 77, 3, 80, 81, 82, 83, 91, 92, 93, 94, 95, 97, 98,
                                              100, 101, 102, 115, 122, 123, 124, 125, 126, 127, 128]),
    "head_skin":      ("head",       SKIN,   [129, 130, 132, 134, 135, 136, 137]),
    "upper_teeth":    ("head",       TEETH,  [8]),
    "jaw_skin":       ("jaw",        SKIN,   [131, 133]),
    "lower_teeth":    ("jaw",        TEETH,  [9]),
    "eye_r":          ("eye_r",      EYE,    [87]),
    "pupil_r":        ("eye_r",      PUPIL,  [86]),
    "eye_l":          ("eye_l",      EYE,    [85]),
    "pupil_l":        ("eye_l",      PUPIL,  [84]),
    "lid_r":          ("lid_r",      SKIN,   [96]),
    "lid_l":          ("lid_l",      SKIN,   [99]),
    "brow_r":         ("brow_r",     DARK,   [118]),
    "brow_r_upper":   ("brow_r_crank", FRAME, [116]),
    "brow_r_lower":   ("brow_r_lower", FRAME, [117]),
    "brow_l":         ("brow_l",     DARK,   [121]),
    "brow_l_upper":   ("brow_l_crank", FRAME, [120]),
    "brow_l_lower":   ("brow_l_lower", FRAME, [119]),
    "smile_r_gear":   ("smile_r_gear", DARK,  [0]),
    "smile_r_arm":    ("smile_r_arm",  DARK,  [4]),
    "smile_r_corner": ("smile_r",    CORNER, [1]),
    "smile_l_gear":   ("smile_l_gear", DARK,  [2]),
    "smile_l_arm":    ("smile_l_arm",  DARK,  [5]),
    "smile_l_corner": ("smile_l",    CORNER, [6]),
}


def read_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    n = struct.unpack_from("<I", data, 80)[0]
    if 84 + 50 * n == len(data):
        rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)),
                                                  ("a", "<u2")]), count=n, offset=84)
        return rec["v"].copy()
    tris, cur = [], []                         # ASCII fallback
    for line in data.decode("ascii", "ignore").splitlines():
        t = line.split()
        if t[:1] == ["vertex"]:
            cur.append([float(x) for x in t[1:4]])
            if len(cur) == 3:
                tris.append(cur)
                cur = []
    return np.array(tris, dtype=np.float32)


def write_stl(path, tris):
    tris = np.asarray(tris, dtype=np.float32)
    nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.linalg.norm(nrm, axis=1, keepdims=True)
    nrm = np.where(ln > 0, nrm / np.maximum(ln, 1e-12), 0).astype(np.float32)
    rec = np.zeros(len(tris), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)),
                                              ("a", "<u2")]))
    rec["n"], rec["v"] = nrm, tris
    with open(path, "wb") as f:
        f.write(b"robot head body".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        f.write(rec.tobytes())


def main():
    parts = {p["index"]: p for p in json.load(open(os.path.join(PARTS, "parts.json")))}
    os.makedirs(OUT, exist_ok=True)
    meta = []
    for name, (body, col, idx) in VISUALS.items():
        tris = np.concatenate([read_stl(os.path.join(PARTS, parts[i]["file"])) for i in idx])
        write_stl(os.path.join(OUT, name + ".stl"), tris)
        lo, hi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
        meta.append(dict(visual=name, body=body, color=col, file=name + ".stl",
                         parts=[parts[i]["path"][-1] for i in idx], triangles=len(tris),
                         bbox_mm=[float(v) for v in np.r_[lo, hi]]))
        print("%-15s %-13s %7d tris" % (name, body, len(tris)))
    json.dump(meta, open(os.path.join(OUT, "bodies.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
