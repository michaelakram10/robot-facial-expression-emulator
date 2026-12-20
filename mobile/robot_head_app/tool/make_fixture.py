"""Writes test/fixture.json: vision_tracker.py results the Dart port must reproduce.
Run from the RP folder:  py -3.12 mobile/robot_head_app/tool/make_fixture.py"""
import json, sys, os, types
import numpy as np
sys.path.insert(0, os.getcwd())
import vision_tracker as vt

rng = np.random.default_rng(7)
NAMES = ["browInnerUp", "browOuterUpLeft", "browOuterUpRight", "browDownLeft", "browDownRight",
         "jawOpen", "mouthSmileLeft", "mouthSmileRight", "mouthFrownLeft", "mouthFrownRight",
         "mouthShrugLower", "mouthPressLeft", "mouthPressRight", "noseSneerLeft", "noseSneerRight",
         "eyeSquintLeft", "eyeSquintRight", "eyeWideLeft", "eyeWideRight", "eyeBlinkLeft",
         "eyeBlinkRight", "eyeLookOutLeft", "eyeLookOutRight", "eyeLookInLeft", "eyeLookInRight",
         "eyeLookUpLeft", "eyeLookUpRight", "eyeLookDownLeft", "eyeLookDownRight"]
IDX = [33, 263, 61, 291, 13]

def rot(yaw, pitch):
    a, b = np.radians(yaw), np.radians(pitch)
    Ry = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    Rx = np.array([[1, 0, 0], [0, np.cos(b), -np.sin(b)], [0, np.sin(b), np.cos(b)]])
    M = np.eye(4); M[:3, :3] = Ry @ Rx * 1.3; M[:3, 3] = [1.0, -2.0, -45.0]
    return M

def case(neutral_face):
    bs = {n: float(rng.uniform(0, 0.15 if neutral_face else 0.9)) for n in NAMES}
    M = rot(*(rng.uniform(-3, 3, 2) if neutral_face else rng.uniform(-40, 40, 2)))
    pts = {i: rng.uniform(0.3, 0.7, 3) * [1, 1, 0.1] for i in IDX}
    w, h = 480, 640
    lms = [types.SimpleNamespace(x=0.0, y=0.0, z=0.0) for _ in range(478)]
    for i, p in pts.items():
        lms[i] = types.SimpleNamespace(x=p[0], y=p[1], z=p[2])
    res = types.SimpleNamespace(
        face_landmarks=[lms],
        face_blendshapes=[[types.SimpleNamespace(category_name=k, score=v) for k, v in bs.items()]],
        facial_transformation_matrixes=[M])
    s, head, _ = vt.extract(res, w, h)
    ev = {"face": True, "bs": bs, "m": [float(v) for v in M.T.flatten()],   # column-major like Android
          "lm": [float(v) for i in IDX for v in pts[i]], "w": w, "h": h}
    return ev, s, head

cases = []
for _ in range(25):
    bev, bsig, bhead = case(True)
    ev, s, head = case(False)
    base = {"sig": bsig, "head": bhead}
    angles, d = vt.features_to_angles(s, base, head, vt.RANGE, {"gaze": np.zeros(2)})
    v = vt.expression_vector(d, vt.RANGE)
    cases.append({"base_ev": bev, "ev": ev, "sig": s, "yaw": head[0], "pitch": head[1],
                  "angles": [float(a) for a in angles],
                  "scores": {str(k): float(x) for k, x in vt.rule_scores(v).items()}})
json.dump(cases, open("mobile/robot_head_app/test/fixture.json", "w"), indent=0)
print("wrote", len(cases), "cases")
