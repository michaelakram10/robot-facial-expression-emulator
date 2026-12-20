#!/usr/bin/env python3
"""
vision_tracker.py - STAGE 1: webcam / photo -> 10 servo angles -> UDP (MATLAB).
Never talks to the Arduino.

Packet: seq,t_epoch_s,a0..a9,emotion_code\n
Channels: 0 R-brow, 1 L-brow, 2 jaw, 3 eye-pan, 4 eye-tilt, 5 R-lid, 6 L-lid,
          7 lip, 8 neck-pan, 9 neck-tilt   (ch0-8: 180 neutral, ch9: 90 neutral)

Keys: 0-4 presets | l live (also cancels training) | c recalibrate neutral
      t train your expressions | e expression-lock mode (Round 1) | q / ESC quit
      p photo/live toggle | o open another photo | r reload the photo
      d webcam tracks: auto / face / drawing

LINE-ART FACE FORMAT (the black-and-white drawing this script is tuned for)
    upper two strokes ........ eyebrows  -> R-Brow / L-Brow
    two lines + black dot .... eye       -> pupil position = eye-pan / eye-tilt,
                                            gap between the lines = R-Lid / L-Lid
    lower two lines (mouth) .. jaw       -> gap between them = Jaw
    The drawing you give as the NORMAL state defines the neutral pose (180/90).
    Any other drawing is measured against it.

Photo mode : python vision_tracker.py --photo face.png
Analyse    : python vision_tracker.py --analyze face.png   (prints angles, saves *_debug.png,
                                                            no camera, no UDP)
Neutral    : python vision_tracker.py --photo smile.png --neutral-photo face.png
             (default neutral = the built-in values measured from the normal-state drawing)

Drawings on the webcam: hold a printed drawing, or one on a phone screen, up to the
camera, upright, with its whole sheet visible. Key d switches AUTO / FACE / DRAWING.

The MediaPipe model face_landmarker.task is downloaded once (only if a real face is used).
"""
import argparse
import json
import os
import socket
import threading
import time
import urllib.request

import cv2
import mediapipe as mp
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/face_landmarker/"
             "face_landmarker/float16/latest/face_landmarker.task")

CAM_W, CAM_H = 640, 480
CAL_FRAMES = 45
CAL_SKIP = 10                 # ignore the first frames while exposure settles
FACE_LOST_TIMEOUT = 2.0
MAX_YAW, MAX_PITCH = 35.0, 30.0   # beyond this, expressions are held (unreliable)

CH_NAMES = ["R-Brow", "L-Brow", "Jaw", "EyePan", "EyeTilt",
            "R-Lid", "L-Lid", "Lip", "NeckPan", "NeckTilt"]
EMO_NAMES = ["NEUTRAL", "HAPPY", "SURPRISED", "ANGRY", "SAD"]
NEUTRAL = np.array([180.0] * 9 + [90.0])
CH_MAX = np.array([360.0] * 9 + [180.0])

PRESETS = {
    0: [180, 180, 180, 180, 180, 180, 180, 180, 180, 90],
    1: [190, 190, 195, 180, 180, 190, 190, 220, 180, 90],
    2: [230, 230, 240, 180, 180, 150, 150, 180, 180, 90],
    3: [130, 130, 190, 180, 180, 190, 190, 165, 180, 90],
    4: [160, 160, 188, 180, 165, 205, 205, 150, 180, 90],
}
EXPR_CH = [0, 1, 2, 4, 5, 6, 7]     # replaced by the preset in expression-lock mode

# How much a signal must change from YOUR neutral to mean "full expression".
# Training (key t) replaces the important ones with your own values.
RANGE = dict(brow_up=0.45, brow_down=0.40, jaw=0.55, gaze=0.45, smile=0.60,
             frown=0.20, corner=0.06, inner=0.50, outer=0.45, down=0.45,
             shrug=0.40, wide=0.30, squint=0.45, press=0.30, sneer=0.30)
YAW_GAIN, PITCH_GAIN = 1.2, 1.5     # servo degrees per degree of head movement

LID_IGNORE = 0.30          # closing below this fraction is ignored (squint, glare)
WINK_DIFF = 0.35           # eyes move together unless they differ by more than this

# Emotion decision
EMO_ON = 0.45              # score needed to enter an emotion
EMO_OFF = 0.28             # score below which it is dropped (hysteresis)
EMO_MARGIN = 0.12          # a rival must beat the current emotion by this
EMO_CONFIRM = 0.25         # s the new result must persist
EMO_MIN_HOLD = 0.60        # s before it may change again

# Smoothing (One Euro filter), per channel. Tuned for responsiveness: a fast
# move reaches the servos ~80 ms after it ends (was ~280 ms); the deadband keeps a
# still face rock steady (rest jitter 0.05 deg with 2 deg of landmark noise).
#           Rbr  Lbr  Jaw  Pan  Tlt  RLd  LLd  Lip  NPan NTlt
MINCUT = np.array([1.2, 1.2, 1.5, 1.5, 1.5, 3.0, 3.0, 1.2, 1.0, 1.0])
BETA = np.array([.08, .08, .08, .06, .06, .15, .15, .08, .06, .06])
DCUTOFF = 1.5                # Hz, speed estimate used to open the filter
DEADBAND = np.array([2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 1.2, 1.0])

# ---------------------------------------------------------------- PHOTO MODE
PHOTO_FPS = 30               # default packet rate in photo mode
PHOTO_MAX_SIDE = 640         # larger images are shrunk before analysis
VIEW_W, VIEW_H = 970, 480    # photo HUD: panels left and right, photo in the middle

# A photo has no calibration step, so these stand for "a neutral face"
# (blendshape units). Every signal not listed is 0.
PHOTO_NEUTRAL = dict(blink_r=0.10, blink_l=0.10)

# Image is "flat art" if this share of pixels has one of its 8 commonest colours.
FLAT_ART_SHARE = 0.90

# ------------------------------------------------- LINE-ART FACE (this drawing style)
# All sizes are relative to the head outline height (FH), so scale does not matter.
LA_BROW_FULL = 0.045   # brow-to-eye distance change (x FH) for a full raise / lower
LA_TILT_FULL = 18.0    # brow tilt change (degrees) for a full "angry" / "sad" tilt
LA_GAZE_X = 0.25       # pupil shift / eye width  that means full eye-pan
LA_GAZE_Y = 0.10       # pupil shift / eye width  that means full eye-tilt
LA_JAW_FULL = 0.12     # extra mouth-line gap (x FH) that means jaw fully open
LA_WIDE_FULL = 0.50    # eye gap growth (+50 %) that means fully wide eyes
LA_BLINK_BASE = 0.10   # must equal PHOTO_NEUTRAL blink (neutral eye = no closure)
# Measured on the NORMAL-state drawing (per eye: [image-left = subject's R, image-right = L]).
# brow_h = (eye centre - brow centre)/FH   tilt = degrees, + = inner end lower (angry)
# open = gap between the two eye lines/FH gx,gy = pupil offset/eye width   jaw = mouth line gap/FH
LINEART_NEUTRAL = dict(brow_h=[0.1368, 0.1368], tilt=[-5.83, -5.82], open=[0.0591, 0.0591],
                       gx=-0.005, gy=-0.010, jaw=0.0180)

# CV fallback for other stylised faces (round eyes, curved mouth). Sizes relative to the
# face box or to the eye distance (IOD).
CV_CONTRAST = 50             # grey-level difference that counts as a drawn line
FACE_MIN_FRAC = 0.25         # smaller outline than this = no face frame, use whole image
FRAME_MARGIN = 0.06          # strip cut off the face edge to remove its outline
MIN_PART_AREA = 0.0004       # smaller blobs (share of face box) are noise
PUPIL_MIN_RADIUS = 0.24      # thinner than this x eye radius is the ring, not a pupil
PUPIL_MIN_AREA = 0.03        # smallest separate pupil, as a share of the eye
PUPIL_FULL = 0.50            # pupil offset / eye radius that means full gaze
EYE_WIDE_FROM, EYE_WIDE_FULL = 0.27, 0.35      # eye radius / IOD
BROW_NEUTRAL = 0.58          # brow-to-eye height / IOD of a relaxed brow
BROW_FULL = 0.20             # change in that height for full raise / lower
BROW_TILT_DEAD, BROW_TILT_FULL = 4.0, 22.0     # degrees
MOUTH_CURVE_FULL = 0.25      # (middle - corners) / width for a full smile
MOUTH_FROWN_FULL = 0.20      # the same, upward, for a full frown
MOUTH_OPEN_MIN, MOUTH_OPEN_FULL = 0.08, 0.55   # opening height / width
MOUTH_MIN_WIDTH = 0.60       # mouth width / IOD below which a smile is weakened

# DRAWING HELD UP TO THE WEBCAM
CARD_MIN_AREA = 0.04         # drawing/sheet/screen must cover this share of the frame
CARD_TWO_TONE = 0.80         # share of clearly dark or light pixels (rejects real scenes)
CARD_CONFIRM = 5             # frames in a row before a drawing takes over
CARD_HOLD = 0.6              # s the last drawing is kept after it is lost
CARD_MEDIAN = 7              # frames of median filtering against camera noise
DRAW_SCOUT = 4               # with a real face in view, look for a drawing every 4th frame
SOURCES = ["auto", "face", "drawing"]

DRAW_IDS = [33, 133, 362, 263, 105, 334, 159, 386, 145, 374, 13, 14, 61, 291,
            2, 10, 152, 468, 473]


class OneEuro:
    """Steady when the signal is still, responsive when it moves."""
    def __init__(self):
        self.x = None

    def reset(self):
        self.x = None

    def __call__(self, raw, t):
        if self.x is None:
            self.x, self.prev, self.out, self.t = raw.copy(), raw.copy(), raw.copy(), t
            self.dx = np.zeros_like(raw)
            return self.out.copy()
        dt = min(max(t - self.t, 1e-3), 0.2)
        alpha = lambda fc: 1.0 / (1.0 + 1.0 / (2 * np.pi * fc * dt))
        self.dx += alpha(DCUTOFF) * ((raw - self.prev) / dt - self.dx)
        self.x += alpha(MINCUT + BETA * np.abs(self.dx)) * (raw - self.x)
        self.out = np.clip(self.out, self.x - DEADBAND, self.x + DEADBAND)
        self.prev, self.t = raw.copy(), t
        return self.out.copy()


class Camera:
    """Reads in a background thread so we always process the newest frame."""
    def __init__(self, index):
        self.cap = (cv2.VideoCapture(index, cv2.CAP_DSHOW) if os.name == "nt"
                    else cv2.VideoCapture(index))
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAM_W)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM_H)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError("Cannot open camera %d" % index)
        self.cond = threading.Condition()
        self.frame, self.count, self.alive = None, 0, True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.alive:
            ok, frame = self.cap.read()
            with self.cond:
                if ok:
                    self.frame, self.count = frame, self.count + 1
                else:
                    self.alive = False
                self.cond.notify_all()

    def next(self, last):
        with self.cond:
            self.cond.wait_for(lambda: self.count != last or not self.alive, timeout=2.0)
            return (self.frame if self.count != last else None), self.count

    def close(self):
        self.alive = False
        self.thread.join(timeout=1.0)
        self.cap.release()


def load_landmarker(path, image_mode=False):
    if not os.path.exists(path):
        print("Downloading face model (one time) ...")
        urllib.request.urlretrieve(MODEL_URL, path + ".part")
        os.replace(path + ".part", path)
    with open(path, "rb") as f:         # a buffer avoids Windows non-ASCII path problems
        model = f.read()
    vision = mp.tasks.vision
    return vision.FaceLandmarker.create_from_options(vision.FaceLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_buffer=model),
        running_mode=vision.RunningMode.IMAGE if image_mode else vision.RunningMode.VIDEO,
        num_faces=1,
        min_face_detection_confidence=0.3,
        min_face_presence_confidence=0.3,
        min_tracking_confidence=0.4,
        output_face_blendshapes=True,
        output_facial_transformation_matrixes=True))


def extract(result, w, h):
    """Returns (signals, head_yaw_pitch_deg, landmark_pixels) or None.

    Left/right blendshape names refer to the subject, so the frame fed to
    MediaPipe must NOT be mirrored.
    """
    if not (result.face_landmarks and result.face_blendshapes
            and result.facial_transformation_matrixes):
        return None
    b = {c.category_name: c.score for c in result.face_blendshapes[0]}
    lm = np.array([[q.x * w, q.y * h, q.z * w] for q in result.face_landmarks[0]])

    R = np.array(result.facial_transformation_matrixes[0], float)[:3, :3]
    R = R / np.linalg.norm(R, axis=0)
    fx, fy, fz = R[:, 2]                                   # where the nose points
    yaw = float(np.degrees(np.arctan2(fx, fz)))            # + = subject's left
    pitch = float(np.degrees(np.arcsin(np.clip(-fy, -1, 1))))   # + = nod down

    # Mouth-corner height in a head-fixed frame, so turning/tilting cancels out
    local = (lm * [1.0, -1.0, -1.0]) @ R
    iod = np.linalg.norm(lm[263] - lm[33]) + 1e-9
    corner = (0.5 * (local[61, 1] + local[291, 1]) - local[13, 1]) / iod

    both = lambda n: 0.5 * (b[n + "Left"] + b[n + "Right"])
    s = dict(
        brow_r=0.5 * (b["browInnerUp"] + b["browOuterUpRight"]) - b["browDownRight"],
        brow_l=0.5 * (b["browInnerUp"] + b["browOuterUpLeft"]) - b["browDownLeft"],
        inner=b["browInnerUp"], outer=both("browOuterUp"), down=both("browDown"),
        jaw=b["jawOpen"], smile=both("mouthSmile"), frown=both("mouthFrown"),
        corner=float(corner), shrug=b["mouthShrugLower"], press=both("mouthPress"),
        sneer=both("noseSneer"), squint=both("eyeSquint"), wide=both("eyeWide"),
        wide_r=b["eyeWideRight"], wide_l=b["eyeWideLeft"],
        blink_r=b["eyeBlinkRight"], blink_l=b["eyeBlinkLeft"],
        # + = looking to the subject's left / up
        gx=0.5 * (b["eyeLookOutLeft"] + b["eyeLookInRight"]
                  - b["eyeLookInLeft"] - b["eyeLookOutRight"]),
        gy=both("eyeLookUp") - both("eyeLookDown"),
    )
    return s, np.array([yaw, pitch]), lm[:, :2]


def expression_vector(d, ranges):
    """d: signal changes from neutral. Returns normalised emotion features."""
    n = lambda k, sign=1.0: float(np.clip(sign * d[k] / ranges[k], 0.0, 1.5))
    jaw = n("jaw")
    return dict(
        inner=n("inner"), outer=n("outer"), down=n("down"), jaw=jaw, smile=n("smile"),
        sad_mouth=max(n("frown"), n("corner", -1.0) * max(0.0, 1.0 - jaw)),
        shrug=n("shrug"), wide=n("wide"), squint=n("squint"),
        press=n("press"), sneer=n("sneer"))


def rule_scores(v):
    c = {k: min(x, 1.0) for k, x in v.items()}
    calm = 1.0 - c["smile"]
    return {
        1: c["smile"],
        2: float(np.sqrt(max(c["inner"], c["outer"]) * max(c["jaw"], c["wide"]))),
        3: (0.85 * c["down"] + 0.15 * max(c["press"], c["sneer"], c["squint"])) * calm,
        4: max(c["sad_mouth"], 0.5 * (c["inner"] + c["shrug"])) * calm
           * (1.0 - c["jaw"]) * (1.0 - c["outer"]),
    }


def emotion_scores(d, templates):
    """Trained emotions are matched to your own face; the rest use rules."""
    v = expression_vector(d, RANGE)
    scores = rule_scores(v)
    x = np.array(list(v.values()))
    for code, tpl in templates.items():
        t = np.array(list(expression_vector(tpl, RANGE).values()))
        nx, nt = np.linalg.norm(x), np.linalg.norm(t)
        if nt < 1e-6:
            continue
        if nx < 1e-6:
            scores[code] = 0.0
            continue
        similarity = float(x @ t) / (nx * nt)
        strength = min(float(x @ t) / (nt * nt), 1.0)
        scores[code] = similarity ** 2 * strength       # shape match x intensity
    return scores


class EmotionFilter:
    """Smoothing + hysteresis, so a held expression does not flicker."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.s = {i: 0.0 for i in range(1, 5)}
        self.current, self.cand, self.cand_t, self.changed, self.t = 0, 0, 0.0, -1e9, None

    def __call__(self, scores, t):
        dt = 0.033 if self.t is None else min(max(t - self.t, 1e-3), 0.2)
        self.t = t
        a = 1.0 - np.exp(-dt / 0.12)
        for i in self.s:
            self.s[i] += a * (scores[i] - self.s[i])
        best = max(self.s, key=self.s.get)
        cur, want = self.current, self.current
        if cur == 0:
            want = best if self.s[best] >= EMO_ON else 0
        elif best != cur and self.s[best] >= EMO_ON and self.s[best] > self.s[cur] + EMO_MARGIN:
            want = best
        elif self.s[cur] < EMO_OFF:
            want = 0
        if want != self.cand:
            self.cand, self.cand_t = want, t
        if (want != cur and t - self.cand_t >= EMO_CONFIRM
                and t - self.changed >= EMO_MIN_HOLD):
            self.current, self.changed = want, t
        return self.current


def personal_ranges(templates):
    """Scale the servos so YOUR strongest expression reaches full travel."""
    r = dict(RANGE)

    def use(code, key, value, floor):
        if code in templates:
            r[key] = max(floor, 0.9 * value(templates[code]))

    use(2, "brow_up", lambda d: 0.5 * (d["brow_r"] + d["brow_l"]), 0.20)
    use(3, "brow_down", lambda d: -0.5 * (d["brow_r"] + d["brow_l"]), 0.15)
    use(2, "jaw", lambda d: d["jaw"], 0.25)
    use(1, "smile", lambda d: d["smile"], 0.25)
    return r


def features_to_angles(s, base, head, ranges, state):
    d = {k: s[k] - base["sig"][k] for k in s}
    off = np.zeros(10)
    for i, k in enumerate(("brow_r", "brow_l")):
        off[i] = 50 * np.clip(d[k] / ranges["brow_up" if d[k] > 0 else "brow_down"], -1, 1)
    off[2] = 60 * np.clip((d["jaw"] / ranges["jaw"] - 0.05) / 0.95, 0, 1)
    off[3] = 30 * np.clip(d["gx"] / ranges["gaze"], -1, 1)
    off[4] = 25 * np.clip(d["gy"] / ranges["gaze"], -1, 1)

    closed = np.array([np.clip(d[k] / max(0.55 - base["sig"][k], 0.15), 0, 1.05)
                       for k in ("blink_r", "blink_l")])
    if abs(closed[0] - closed[1]) < WINK_DIFF:
        closed[:] = closed.min()                  # trust the eye that looks more open
    closed = np.maximum(closed - LID_IGNORE, 0) / (1 - LID_IGNORE)
    wide = np.array([np.clip(d[k] / ranges["wide"], 0, 1) for k in ("wide_r", "wide_l")])
    off[5:7] = 60 * closed - 30 * wide * (closed == 0)

    v = expression_vector(d, ranges)
    smile = min(v["smile"], 1.0)
    off[7] = 40 * smile - 30 * min(v["sad_mouth"], 1.0) * (1 - smile)

    off[8] = np.clip(YAW_GAIN * (head[0] - base["head"][0]), -45, 45)
    off[9] = np.clip(PITCH_GAIN * (head[1] - base["head"][1]), -40, 40)

    if closed.max() > 0.5:                        # gaze is unreliable while blinking
        off[3:5] = state["gaze"]
    else:
        state["gaze"] = off[3:5].copy()
    return np.clip(NEUTRAL + off, 0.0, CH_MAX), d


def median_of(dicts):
    return {k: float(np.median([d[k] for d in dicts])) for k in dicts[0]}


def load_templates(path):
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        return {EMO_NAMES.index(k): v for k, v in data.items()}
    except FileNotFoundError:
        return {}
    except Exception as e:
        print("Ignoring unreadable profile %s (%s)" % (path, e))
        return {}


def save_templates(path, templates):
    with open(path, "w", encoding="utf-8") as f:
        json.dump({EMO_NAMES[k]: v for k, v in templates.items()}, f, indent=1)


class Trainer:
    """Walks through HAPPY..SAD: 2.5 s to get ready, then records 30 frames."""
    def __init__(self):
        self.code, self.start, self.data = 1, None, []

    def step(self, d, t):
        """Returns (hud_text, finished_template_or_None)."""
        if self.start is None:
            self.start = t
        name = EMO_NAMES[self.code]
        if t - self.start < 2.5:
            return "GET READY: make %s" % name, None
        if d is not None:
            self.data.append(d)
        if len(self.data) < 30:
            return "HOLD %s  %d%%" % (name, 100 * len(self.data) // 30), None
        return "%s recorded" % name, median_of(self.data)

    def advance(self):
        self.code, self.start, self.data = self.code + 1, None, []
        return self.code <= 4


# ------------------------------------------------------------------ PHOTO MODE
def read_image(path):
    """Returns a BGR image or None. Works with non-ASCII Windows paths."""
    try:
        img = cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_UNCHANGED)
    except (OSError, cv2.error):
        return None
    if img is None:
        return None
    if img.dtype != np.uint8:
        img = (img / 257).astype(np.uint8)
    if img.ndim == 2:
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    elif img.shape[2] == 4:                       # put transparency on a contrasting colour
        alpha = img[:, :, 3:] / 255.0
        ink = img[:, :, :3][img[:, :, 3] > 128]
        bg = 255.0 if ink.size and ink.mean() < 128 else 0.0
        img = (img[:, :, :3] * alpha + bg * (1 - alpha)).astype(np.uint8)
    scale = PHOTO_MAX_SIDE / max(img.shape[:2])
    if scale < 1:
        img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    return img


def is_flat_art(img):
    q = (img >> 5).astype(np.int32)
    counts = np.bincount((q[..., 0] * 64 + q[..., 1] * 8 + q[..., 2]).ravel())
    return np.sort(counts)[-8:].sum() / float(q.shape[0] * q.shape[1]) >= FLAT_ART_SHARE


# ------------------------------------------------ LINE-ART FACE (eyebrows / eyes / mouth)
def _odd(n):
    n = int(round(n))
    return n if n % 2 else n + 1


def lineart_metrics(img):
    """Measures the black-line face. Returns a dict of raw measurements or None.

    Layout it expects (see the docstring): head outline, 2 eyebrow strokes, per eye
    two horizontal lines with a filled round pupil between them, 2 mouth lines.
    Pupils are found first (a filled blob survives a morphological opening that
    erases thin lines), then taken out of the picture so a pupil touching an
    eyelid can never merge with it. Left/right are the SUBJECT's: index 0 = R =
    left side of the picture.
    """
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (3, 3), 0)
    thr = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[0]
    ink = (blur < np.clip(thr, 60, 200)).astype(np.uint8)
    H, W = ink.shape
    n, lab, st, _ = cv2.connectedComponentsWithStats(ink, 8)
    # head outline = biggest shape that does not touch the picture border
    heads = [i for i in range(1, n)
             if st[i, 2] > 0.2 * W and st[i, 3] > 0.3 * H
             and st[i, 0] > 0 and st[i, 1] > 0
             and st[i, 0] + st[i, 2] < W and st[i, 1] + st[i, 3] < H]
    if not heads:
        return None
    hid = max(heads, key=lambda i: st[i, 2] * st[i, 3])
    hx, hy, fw, fh = map(int, st[hid, :4])
    inner = ((lab != hid) & (ink > 0)).astype(np.uint8)
    box = np.zeros_like(inner)
    box[hy + 3:hy + fh - 3, hx + 3:hx + fw - 3] = 1
    inner &= box

    # --- pupils
    k = max(5, _odd(0.036 * fw))
    opened = cv2.morphologyEx(inner, cv2.MORPH_OPEN,
                              cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    n2, lab2, st2, ct2 = cv2.connectedComponentsWithStats(opened, 8)
    pup, zone = [None, None], np.zeros_like(inner)
    for i in range(1, n2):
        cx, cy = ct2[i]
        u, v = (cx - hx) / fw, (cy - hy) / fh
        if not 0.2 < v < 0.65 or abs(u - 0.5) < 0.06 or st2[i, 4] < 0.4 * 0.785 * k * k:
            continue
        side = 0 if u < 0.5 else 1
        if pup[side] is None or st2[i, 4] > pup[side]["area"]:
            pup[side] = dict(cx=float(cx), cy=float(cy), area=float(st2[i, 4]), id=i,
                             r=float(np.sqrt(st2[i, 4] / np.pi)))
    for p in pup:
        if p:
            zone |= (lab2 == p["id"]).astype(np.uint8)
    lines = inner & (1 - cv2.dilate(zone, np.ones((5, 5), np.uint8)))
    for p in pup:                       # rejoin an eyelid line the pupil was sitting on
        if p:
            r = p["r"]
            x0, y0 = max(int(p["cx"] - r - 14), 0), max(int(p["cy"] - r - 4), 0)
            x1, y1 = int(p["cx"] + r + 15), int(p["cy"] + r + 5)
            lines[y0:y1, x0:x1] = cv2.morphologyEx(
                lines[y0:y1, x0:x1], cv2.MORPH_CLOSE,
                np.ones((1, _odd(2 * (r + 3) + 3)), np.uint8))

    # --- horizontal-ish strokes: brows, eye lines, mouth lines (nose is vertical)
    n3, lab3, st3, ct3 = cv2.connectedComponentsWithStats(lines, 8)
    strokes = []
    for i in range(1, n3):
        x, y, w, h, a = map(int, st3[i])
        if w < 0.09 * fw or w < 1.6 * h or h > 0.12 * fh:
            continue
        cx, cy = ct3[i]
        strokes.append(dict(x=x, y=y, w=w, h=h, area=a, cx=float(cx), cy=float(cy),
                            u=(cx - hx) / fw, v=(cy - hy) / fh, id=i))
    if not strokes:
        return None
    thick = float(np.median([s["area"] / s["w"] for s in strokes]))

    sides = []
    for side in (0, 1):
        ss = sorted([s for s in strokes if (s["u"] < 0.5) == (side == 0)
                     and abs(s["u"] - 0.5) > 0.05 and 0.08 < s["v"] < 0.58],
                    key=lambda s: s["cy"])
        p = pup[side] or pup[1 - side]
        if p is not None:               # eye lines = the strokes around the pupil
            eyes = [s for s in ss if abs(s["cy"] - p["cy"]) < 0.075 * fh
                    and s["x"] - 6 <= p["cx"] <= s["x"] + s["w"] + 6]
            brows = [s for s in ss if s["cy"] < p["cy"] - 0.075 * fh]
        else:                           # no pupil seen: brow, then the eye lines below it
            brows, eyes = ss[:1], ss[1:3]
        if not eyes or not brows:
            return None
        sides.append((max(brows, key=lambda s: s["w"]), eyes, pup[side]))

    # --- mouth: the two lower lines
    ms = [s for s in strokes if s["v"] > 0.58 and abs(s["u"] - 0.5) < 0.30]
    if not ms:
        return None
    ms = sorted(sorted(ms, key=lambda s: -s["w"])[:2], key=lambda s: s["cy"])
    gap = ms[1]["cy"] - ms[0]["cy"] if len(ms) == 2 else max(0.0, ms[0]["h"] - thick)

    M = dict(brow_h=[], tilt=[], open=[], overlay=[], jaw=gap / fh)
    gx, gy = [], []
    for side, (brow, eyes, p) in enumerate(sides):
        top, bot = min(eyes, key=lambda s: s["cy"]), max(eyes, key=lambda s: s["cy"])
        ecy = 0.5 * (top["cy"] + bot["cy"])
        x0, x1 = min(s["x"] for s in eyes), max(s["x"] + s["w"] for s in eyes)
        M["open"].append((bot["cy"] - top["cy"]) / fh)      # 0 when the lines merge
        M["brow_h"].append((ecy - brow["cy"]) / fh)
        ys, xs = np.nonzero(lab3 == brow["id"])
        vx, vy = cv2.fitLine(np.column_stack([xs, ys]).astype(np.float32),
                             cv2.DIST_L2, 0, 0.01, 0.01).ravel()[:2]
        ang = (np.degrees(np.arctan2(vy, vx)) + 90) % 180 - 90   # image y points down
        M["tilt"].append(float(ang if side == 0 else -ang))      # + = inner end lower
        if p is not None:
            gx.append((p["cx"] - 0.5 * (x0 + x1)) / (x1 - x0))
            gy.append((p["cy"] - ecy) / (x1 - x0))
            r = p["r"]
            pupil_box = dict(x=int(p["cx"] - r), y=int(p["cy"] - r), w=int(2 * r), h=int(2 * r))
        M["overlay"].append((brow, "brow " + "RL"[side]))
        M["overlay"] += [(e, "eye line") for e in eyes]
        if p is not None:
            M["overlay"].append((pupil_box, "pupil"))
    M["overlay"] += [(s, "mouth") for s in ms]
    M["gx"] = float(np.mean(gx)) if gx else LINEART_NEUTRAL["gx"]
    M["gy"] = float(np.mean(gy)) if gy else LINEART_NEUTRAL["gy"]
    return M


def lineart_signals(img):
    """Black-line face -> the same signal dict as MediaPipe. Returns (signals, overlay) or None.

      upper stroke height + tilt -> brow_r/l, inner, outer, down -> R/L-Brow
      pupil position             -> gx, gy                       -> EyePan / EyeTilt
      eye-line gap               -> blink / wide                 -> R/L-Lid
      mouth-line gap             -> jaw                          -> Jaw
    Everything is measured against LINEART_NEUTRAL (the normal-state drawing).
    """
    M = lineart_metrics(img)
    if M is None:
        return None
    N, clip = LINEART_NEUTRAL, np.clip
    brow, inner, outer, down, blink, wide = [], [], [], [], [], []
    for i in (0, 1):
        h = float(clip((M["brow_h"][i] - N["brow_h"][i]) / LA_BROW_FULL, -1, 1))
        tilt = float(clip((M["tilt"][i] - N["tilt"][i]) / LA_TILT_FULL, -1, 1))
        up, lower, sad = max(h, 0.0), max(-h, tilt, 0.0), max(-tilt, 0.0)
        brow.append(max(up, 0.5 * sad) * RANGE["brow_up"] - lower * RANGE["brow_down"])
        inner.append(max(up, sad))
        outer.append(up)
        down.append(lower)
        ratio = M["open"][i] / max(N["open"][i], 1e-6)
        blink.append(LA_BLINK_BASE + (0.55 if ratio < 1.0 else 0.0) * float(clip(1 - ratio, 0, 1)))
        wide.append(float(clip((ratio - 1.0) / LA_WIDE_FULL, 0, 1)) * RANGE["wide"])
    gx = float(clip((M["gx"] - N["gx"]) / LA_GAZE_X, -1, 1)) * RANGE["gaze"]
    gy = float(clip(-(M["gy"] - N["gy"]) / LA_GAZE_Y, -1, 1)) * RANGE["gaze"]
    jaw = float(clip((M["jaw"] - N["jaw"]) / LA_JAW_FULL, 0, 1)) * RANGE["jaw"]
    signals = dict(
        brow_r=brow[0], brow_l=brow[1], inner=float(np.mean(inner)) * RANGE["inner"],
        outer=float(np.mean(outer)) * RANGE["outer"], down=float(np.mean(down)) * RANGE["down"],
        jaw=jaw, smile=0.0, frown=0.0, corner=0.0, shrug=0.0, press=0.0, sneer=0.0,
        squint=0.0, wide=float(np.mean(wide)), wide_r=wide[0], wide_l=wide[1],
        blink_r=blink[0], blink_l=blink[1], gx=gx, gy=gy)
    return signals, M["overlay"]


def set_lineart_neutral(img):
    """Use this drawing as the neutral (normal-state) reference. False if unreadable."""
    M = lineart_metrics(img)
    if M is None:
        return False
    LINEART_NEUTRAL.update(brow_h=list(M["brow_h"]), tilt=list(M["tilt"]),
                           open=list(M["open"]), gx=M["gx"], gy=M["gy"], jaw=M["jaw"])
    return True


# ------------------------------------------- CV FALLBACK (round eyes, curved mouth ...)
def find_ink(img):
    """Returns (mask of drawn features inside the face, face box x,y,w,h)."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.int16)
    H, W = gray.shape
    border = np.concatenate([gray[0], gray[-1], gray[:, 0], gray[:, -1]])
    outline = (np.abs(gray - np.median(border)) > CV_CONTRAST).astype(np.uint8)
    outline = cv2.morphologyEx(outline, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    cnts = cv2.findContours(outline, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    face = np.zeros((H, W), np.uint8)
    box = (0, 0, W, H)
    if cnts:
        big = max(cnts, key=lambda c: cv2.contourArea(cv2.convexHull(c)))
        hull = cv2.convexHull(big)
        if cv2.contourArea(hull) >= FACE_MIN_FRAC * W * H:
            cv2.fillConvexPoly(face, hull, 1)
            box = cv2.boundingRect(hull)
    if not face.any():
        face[:] = 1
    k = 2 * max(2, int(FRAME_MARGIN * box[2])) + 1
    face = cv2.erode(face, np.ones((k, k), np.uint8), borderType=cv2.BORDER_CONSTANT,
                     borderValue=0)
    if not face.any():
        return face, box
    fill = np.median(gray[face > 0])              # skin / background colour of the face
    ink = ((np.abs(gray - fill) > CV_CONTRAST) & (face > 0)).astype(np.uint8)
    return ink, box


def find_parts(ink, box):
    n, labels, stats, cents = cv2.connectedComponentsWithStats(ink, 8)
    parts = []
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if area < MIN_PART_AREA * box[2] * box[3] or w > 0.75 * box[2] or h > 0.6 * box[3]:
            continue
        parts.append(dict(x=x, y=y, w=w, h=h, cx=x + w / 2.0, cy=y + h / 2.0,
                          mask=(labels[y:y + h, x:x + w] == i).astype(np.uint8),
                          u=(x + w / 2.0 - box[0]) / box[2],
                          v=(y + h / 2.0 - box[1]) / box[3]))
    return parts


def find_eyes_and_brows(parts):
    """Returns ((eye_r, brow_r), (eye_l, brow_l)) or None. Brows may be None.
    "r" is the subject's right, which is on the LEFT of the picture."""
    sides = []
    for on_side in (lambda p: p["u"] < 0.5, lambda p: p["u"] >= 0.5):
        upper = [p for p in parts if on_side(p) and 0.08 < p["v"] < 0.65
                 and 0.06 < abs(p["u"] - 0.5) < 0.42]
        if not upper:
            return None
        round_ = [p for p in upper if 0.55 < p["w"] / p["h"] < 1.8 and p["v"] > 0.25]
        if round_:
            eye = max(round_, key=lambda p: p["w"] * p["h"])
        else:                                      # closed eye: a flat stroke
            eye = max(upper, key=lambda p: p["cy"])
            if eye["v"] < 0.34:
                return None
        above = [p for p in upper if p is not eye and p["cy"] < eye["cy"]
                 and p["w"] > 1.4 * p["h"] and abs(p["cx"] - eye["cx"]) < eye["w"]]
        brow = max(above, key=lambda p: p["w"]) if above else None
        sides.append((eye, brow))
    a, b = sides[0][0], sides[1][0]
    iod = b["cx"] - a["cx"]
    if iod <= 0 or abs(a["cy"] - b["cy"]) > 0.3 * iod or not 0.5 < a["w"] / b["w"] < 2:
        return None
    return sides


def pupil_in_filled_eye(eye, gray):
    """Solid (e.g. white) eyeball with a darker pupil, even a grey one."""
    r = 0.25 * (eye["w"] + eye["h"])
    x, y, w, h = eye["x"], eye["y"], eye["w"], eye["h"]
    cnts = cv2.findContours(eye["mask"], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    disk = np.zeros_like(eye["mask"])
    cv2.drawContours(disk, [cv2.convexHull(max(cnts, key=cv2.contourArea))], -1, 1, -1)
    if eye["mask"].sum() < 0.80 * disk.sum():      # only a ring: handled by pupil_offset
        return None
    crop = gray[y:y + h, x:x + w].astype(np.int16)
    other = np.abs(crop - np.median(crop[disk > 0])) > CV_CONTRAST
    # A pupil near the rim can run into the dark surroundings: skip a wider rim if so
    for rim in (0.15, 0.25, 0.35):
        k = max(3, int(rim * r)) | 1
        inner = cv2.erode(np.pad(disk, k), np.ones((k, k), np.uint8))[k:-k, k:-k]
        cnts = cv2.findContours((other & (inner > 0)).astype(np.uint8), cv2.RETR_EXTERNAL,
                                cv2.CHAIN_APPROX_SIMPLE)[0]
        for c in sorted(cnts, key=cv2.contourArea, reverse=True):
            area = cv2.contourArea(c)          # outer outline: a highlight is included
            if not PUPIL_MIN_AREA * disk.sum() <= area <= 0.6 * disk.sum():
                continue
            if area < 0.6 * np.pi * cv2.minEnclosingCircle(c)[1] ** 2:
                continue                       # not round enough to be a pupil
            m = cv2.moments(c)
            pupil = np.array([m["m10"] / m["m00"], m["m01"] / m["m00"]])
            return (pupil + 0.5 - [w / 2.0, h / 2.0]) / r
    return None


def pupil_offset(eye, ink):
    """Pupil position relative to the eye centre, in eye radii, or None."""
    r = 0.25 * (eye["w"] + eye["h"])
    cnts = cv2.findContours(eye["mask"], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    outer = max(cnts, key=cv2.contourArea)
    disk = np.zeros_like(eye["mask"])
    cv2.drawContours(disk, [outer], -1, 1, -1)
    if eye["mask"].sum() > 0.92 * disk.sum():      # solid dot: there is no separate pupil
        return None
    # everything drawn inside the eye: the pupil is often NOT connected to the ring
    x, y, w, h = eye["x"], eye["y"], eye["w"], eye["h"]
    inside = ink[y:y + h, x:x + w] & disk
    loose = inside & (1 - cv2.dilate(eye["mask"], np.ones((3, 3), np.uint8)))
    n, labels, stats, cents = cv2.connectedComponentsWithStats(loose, 8)
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA])) if n > 1 else 0
    if i and stats[i, cv2.CC_STAT_AREA] >= PUPIL_MIN_AREA * disk.sum():
        pupil = cents[i]                           # a separate dot inside the ring
    else:                                          # touching the ring: find the thick part
        thick = cv2.distanceTransform(np.pad(inside, 1), cv2.DIST_L2, 5)[1:-1, 1:-1]
        if thick.max() < PUPIL_MIN_RADIUS * r:     # only the thin ring: no pupil
            return None
        ys, xs = np.nonzero(thick > 0.7 * thick.max())
        pupil = np.array([xs.mean(), ys.mean()])
    off = (pupil + 0.5 - [w / 2.0, h / 2.0]) / r
    return off if np.linalg.norm(off) < 1.0 else None


def column_profile(part):
    """For each column of a stroke: (x, mean-of-extent y, vertical extent)."""
    cols = []
    for x in range(part["w"]):
        ys = np.flatnonzero(part["mask"][:, x])
        if ys.size:
            cols.append((x, 0.5 * (ys[0] + ys[-1]), ys[-1] - ys[0] + 1))
    return np.array(cols, float)


def brow_shape(eye, brow, inner_is_right, iod):
    """Returns (raise -1..1, anger tilt -1..1; negative tilt = inner end raised)."""
    if brow is None:
        return 0.0, 0.0
    cols = column_profile(brow)
    slope, mid = np.polyfit(cols[:, 0], cols[:, 1], 1)
    mean_y = brow["y"] + slope * cols[:, 0].mean() + mid
    height = np.clip(((eye["cy"] - mean_y) / iod - BROW_NEUTRAL) / BROW_FULL, -1, 1)
    # image y grows downward: positive = the inner end is LOWER = frowning
    deg = np.degrees(np.arctan(slope)) * (1 if inner_is_right else -1)
    tilt = np.sign(deg) * np.clip((abs(deg) - BROW_TILT_DEAD)
                                  / (BROW_TILT_FULL - BROW_TILT_DEAD), 0, 1)
    return float(height), float(tilt)


def find_mouth(parts, sides, box):
    low = max(e["cy"] for e, _ in sides)
    iod = sides[1][0]["cx"] - sides[0][0]["cx"]
    cand = [p for p in parts if p["cy"] > low + 0.45 * iod and p["w"] > 0.25 * iod
            and abs(p["u"] - 0.5) < 0.2]
    return max(cand, key=lambda p: p["w"]) if cand else None


def mouth_shape(mouth, stroke):
    """Returns (curve: + smile / - frown, opening), both relative to mouth width."""
    cols = column_profile(mouth)
    x = cols[:, 0] / max(mouth["w"] - 1, 1)
    ends, middle = (x < 0.08) | (x > 0.92), (x > 0.4) & (x < 0.6)
    curve = (np.median(cols[middle, 1]) - np.median(cols[ends, 1])) / mouth["w"]
    opening = max(np.median(cols[middle, 2]) - stroke, 0) / mouth["w"]
    return float(curve), float(opening)


def cv_signals(img):
    """Generic stylised-face tracker (round eyes, curved mouth).
    Returns (signals, overlay) or None. Same signal names/units as MediaPipe."""
    ink, box = find_ink(img)
    parts = find_parts(ink, box)
    sides = find_eyes_and_brows(parts)
    if sides is None:
        return None
    mouth = find_mouth(parts, sides, box)
    if mouth is None:
        return None
    iod = sides[1][0]["cx"] - sides[0][0]["cx"]
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

    blink, wide, pupils, brows = [], [], [], []
    for i, (eye, brow) in enumerate(sides):
        aspect = eye["h"] / float(eye["w"])
        blink.append(float(np.clip((0.8 - aspect) / 0.5, 0, 1)))
        size = 0.25 * (eye["w"] + eye["h"]) / iod
        wide.append(float(np.clip((size - EYE_WIDE_FROM) / (EYE_WIDE_FULL - EYE_WIDE_FROM),
                                  0, 1)) if blink[-1] == 0 else 0.0)
        off = None
        if blink[-1] < 0.5:
            off = pupil_in_filled_eye(eye, gray)
            if off is None:
                off = pupil_offset(eye, ink)
        if off is not None:
            pupils.append(off)
        brows.append(brow_shape(eye, brow, inner_is_right=(i == 0), iod=iod))

    gaze = np.mean(pupils, axis=0) if pupils else np.zeros(2)
    gx, gy = np.clip(gaze * [1, -1] / PUPIL_FULL, -1, 1) * RANGE["gaze"]

    brow_sig, inner, outer, down = [], [], [], []
    for height, tilt in brows:
        up = max(height, 0.0)
        lower = max(-height, tilt, 0.0)
        sad = max(-tilt, 0.0)
        brow_sig.append(max(up, 0.5 * sad) * RANGE["brow_up"] - lower * RANGE["brow_down"])
        inner.append(max(up, sad))
        outer.append(up)
        down.append(lower)

    stroke = [b["mask"].sum() / float(b["w"]) for _, b in sides if b is not None]
    stroke = float(np.mean(stroke)) if stroke else 0.06 * iod
    curve, opening = mouth_shape(mouth, stroke)
    size = min(1.0, mouth["w"] / iod / MOUTH_MIN_WIDTH)
    smile = float(np.clip(curve / MOUTH_CURVE_FULL, 0, 1)) * size
    frown = float(np.clip(-curve / MOUTH_FROWN_FULL, 0, 1))
    jaw = float(np.clip((opening - MOUTH_OPEN_MIN) / (MOUTH_OPEN_FULL - MOUTH_OPEN_MIN), 0, 1))

    s = dict(brow_r=brow_sig[0], brow_l=brow_sig[1],
             inner=np.mean(inner) * RANGE["inner"], outer=np.mean(outer) * RANGE["outer"],
             down=np.mean(down) * RANGE["down"],
             jaw=jaw * RANGE["jaw"], smile=smile * RANGE["smile"],
             frown=frown * RANGE["frown"], corner=0.0, shrug=0.0, press=0.0, sneer=0.0,
             squint=0.0, wide=np.mean(wide) * RANGE["wide"],
             wide_r=wide[0] * RANGE["wide"], wide_l=wide[1] * RANGE["wide"],
             blink_r=blink[0], blink_l=blink[1], gx=float(gx), gy=float(gy))
    overlay = [(p, name) for side, tag in zip(sides, "RL")
               for p, name in zip(side, ("eye " + tag, "brow " + tag)) if p is not None]
    overlay.append((mouth, "mouth"))
    return s, overlay


def read_drawing(img):
    """Line-art detector first (the project's drawing), generic CV tracker second."""
    try:
        return lineart_signals(img) or cv_signals(img)
    except (cv2.error, ValueError, IndexError, np.linalg.LinAlgError) as e:
        print("Drawing tracker failed:", e)
        return None


class PhotoTracker:
    """Analyses one still image; vision_tracker streams the result repeatedly."""
    def __init__(self, model_path, detector="auto"):
        self.model_path, self.detector = model_path, detector
        self.landmarker = None
        self.path = self.image = None
        self.mtime, self.checked = 0.0, 0.0
        self.label, self.angles, self.signals, self.view = "no photo", None, None, None

    def load(self, path):
        """Returns False (and keeps the previous photo) if the file is unreadable."""
        img = read_image(path)
        if img is None:
            print("Cannot read image:", path)
            return False
        self.path, self.image, self.mtime = path, img, os.path.getmtime(path)
        self._analyse()
        print("%s -> %s" % (os.path.basename(path), self.label))
        return True

    def poll(self):
        """Reload automatically when the file is overwritten."""
        if self.path and time.time() - self.checked > 0.5:
            self.checked = time.time()
            try:
                if os.path.getmtime(self.path) != self.mtime:
                    self.load(self.path)
            except OSError:
                pass

    def _mediapipe(self, img):
        try:
            if self.landmarker is None:
                self.landmarker = load_landmarker(self.model_path, image_mode=True)
            rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            result = self.landmarker.detect(mp.Image(image_format=mp.ImageFormat.SRGB,
                                                     data=np.ascontiguousarray(rgb)))
            return extract(result, img.shape[1], img.shape[0])
        except Exception as e:                    # the drawing tracker can still run
            print("MediaPipe failed on this photo:", e)
            return None

    def _analyse(self):
        img = self.image
        flat = is_flat_art(img)
        drawn = real = None
        if self.detector == "cv" or (self.detector == "auto" and flat):
            drawn = read_drawing(img)             # flat black-and-white art: no MediaPipe
        if drawn is None and self.detector != "cv":
            real = self._mediapipe(img)
        if drawn is None and real is None and self.detector == "auto" and not flat:
            drawn = read_drawing(img)

        # fit the photo into the middle of the HUD canvas
        h, w = img.shape[:2]
        scale = min(420.0 / w, 460.0 / h)
        small = cv2.resize(img, (max(1, int(w * scale)), max(1, int(h * scale))))
        x0, y0 = 315 + (420 - small.shape[1]) // 2, (VIEW_H - small.shape[0]) // 2
        self.view = np.zeros((VIEW_H, VIEW_W, 3), np.uint8)
        self.view[y0:y0 + small.shape[0], x0:x0 + small.shape[1]] = small

        head, sig = np.zeros(2), None
        if drawn is not None:
            self.label = "PHOTO (line-art / CV)"
            sig, overlay = drawn
            for part, name in overlay:
                a = (int(x0 + part["x"] * scale), int(y0 + part["y"] * scale))
                b = (int(a[0] + part["w"] * scale), int(a[1] + part["h"] * scale))
                cv2.rectangle(self.view, a, b, (0, 200, 255), 1)
                cv2.putText(self.view, name, (a[0], a[1] - 3), cv2.FONT_HERSHEY_SIMPLEX,
                            0.35, (0, 200, 255), 1)
        elif real is not None:
            self.label = "PHOTO (MediaPipe)"
            sig, head, pts = real                 # head pose is absolute: 0 = facing camera
            for i in DRAW_IDS:
                if i < len(pts):
                    cv2.circle(self.view, (int(x0 + pts[i, 0] * scale),
                                           int(y0 + pts[i, 1] * scale)), 2, (0, 255, 255), -1)
        else:
            self.label = "PHOTO (no face found - neutral)"

        self.signals, self.angles = None, NEUTRAL.copy()
        if sig is not None:
            base = {"sig": {k: PHOTO_NEUTRAL.get(k, 0.0) for k in sig},
                    "head": np.zeros(2)}
            if drawn is None:
                base["sig"]["corner"] = sig["corner"]     # face-shape dependent: ignore
            self.angles, self.signals = features_to_angles(
                sig, base, head, RANGE, {"gaze": np.zeros(2)})

    def close(self):
        if self.landmarker is not None:
            self.landmarker.close()


# ------------------------------------------------------- DRAWINGS ON THE WEBCAM
def find_cards(frame):
    """Four-cornered shapes (frame of a drawing, sheet, phone screen), largest first.

    Searched at half resolution (a card covers at least CARD_MIN_AREA of the frame),
    corners are returned in full-frame pixels."""
    small = cv2.resize(frame, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
    gray = cv2.GaussianBlur(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), (3, 3), 0)
    edges = cv2.dilate(cv2.Canny(gray, 40, 120), np.ones((3, 3), np.uint8))
    otsu = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[1]
    min_area = CARD_MIN_AREA * gray.size
    quads = []
    for mask in (edges, otsu, 255 - otsu):
        for c in cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)[0]:
            area = cv2.contourArea(c)
            if not min_area <= area <= 0.95 * gray.size:
                continue
            q = cv2.approxPolyDP(c, 0.03 * cv2.arcLength(c, True), True)
            if len(q) != 4 or not cv2.isContourConvex(q):
                continue
            q = q.reshape(4, 2).astype(np.float32)
            # order: top-left, top-right, bottom-right, bottom-left
            total, diff = q.sum(axis=1), q[:, 1] - q[:, 0]
            q = q[[total.argmin(), diff.argmin(), total.argmax(), diff.argmax()]]
            if len(np.unique(q, axis=0)) == 4:
                quads.append((area, q * 2.0))
    quads.sort(key=lambda a: -a[0])
    kept = []
    for _, q in quads:                             # drop near-duplicates
        if all(np.abs(q - k).max() > 12 for k in kept):
            kept.append(q)
    return kept[:8]


def flatten_card(frame, quad):
    """Removes perspective and evens out the contrast. Returns (image, matrix) or None."""
    tl, tr, br, bl = quad
    w = 0.5 * (np.linalg.norm(tr - tl) + np.linalg.norm(br - bl))
    h = 0.5 * (np.linalg.norm(bl - tl) + np.linalg.norm(br - tr))
    if not 0.4 < w / max(h, 1) < 2.5:
        return None
    W, H = 480, int(480 * h / w)
    M = cv2.getPerspectiveTransform(quad, np.float32([[0, 0], [W, 0], [W, H], [0, H]]))
    gray = cv2.cvtColor(cv2.warpPerspective(frame, M, (W, H), flags=cv2.INTER_CUBIC),
                        cv2.COLOR_BGR2GRAY).astype(np.float32)
    lo, hi = np.percentile(gray, (2, 98))
    if hi - lo < 60:                               # blank surface
        return None
    gray = np.clip((gray - lo) * 255.0 / (hi - lo), 0, 255).astype(np.uint8)
    if np.mean((gray < 90) | (gray > 165)) < CARD_TWO_TONE:
        return None
    return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR), M


class DrawingDetector:
    """Looks for a drawn face in the live frame and keeps the result steady."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.history, self.hits, self.seen, self.outline = [], 0, -1e9, []
        self.tick = 0

    def _search(self, frame):
        for quad in find_cards(frame):
            flat = flatten_card(frame, quad)
            if flat is None:
                continue
            found = read_drawing(flat[0])
            # two brows are required, so posters and windows are not taken for faces
            if found is None or sum(n.startswith("brow") for _, n in found[1]) < 2:
                continue
            back = np.linalg.inv(flat[1])
            outline = [quad]
            for part, _ in found[1]:
                x, y, w, h = part["x"], part["y"], part["w"], part["h"]
                box = np.float32([[x, y], [x + w, y], [x + w, y + h], [x, y + h]])
                outline.append(cv2.perspectiveTransform(box[None], back)[0])
            return found[0], outline
        return None

    def __call__(self, frame, t, face=False):
        """Returns median-filtered signals while a drawing is in view, else None.

        While a real face is tracked and no drawing is in sight, the (costly) card
        search only scouts every DRAW_SCOUT-th frame, so the camera keeps 30 fps."""
        self.tick += 1
        idle = face and self.hits == 0 and not self.history
        if idle and self.tick % DRAW_SCOUT:
            return None
        found = self._search(frame)
        if found:
            self.history = (self.history + [found[0]])[-CARD_MEDIAN:]
            self.hits, self.outline = self.hits + 1, found[1]
            if self.hits >= CARD_CONFIRM:
                self.seen = t
        else:
            self.hits, self.outline = 0, []
            if t - self.seen > CARD_HOLD:
                self.history = []
        if self.history and t - self.seen <= CARD_HOLD:
            return median_of(self.history)
        return None


def drawing_to_angles(sig, state):
    base = {"sig": {k: PHOTO_NEUTRAL.get(k, 0.0) for k in sig}, "head": np.zeros(2)}
    return features_to_angles(sig, base, np.zeros(2), RANGE, state)


def choose_file():
    try:
        import tkinter
        from tkinter import filedialog
        root = tkinter.Tk()
        root.withdraw()
        root.attributes("-topmost", True)
        path = filedialog.askopenfilename(
            title="Choose a face image",
            filetypes=[("Images", "*.png *.jpg *.jpeg *.bmp *.webp"), ("All files", "*.*")])
        root.destroy()
        return path or None
    except Exception as e:
        print("File dialog unavailable (%s); start with --photo PATH" % e)
        return None


def send_packet(sock, addr, seq, angles, emo):
    msg = "%d,%.3f,%s,%d\n" % (seq, time.time(), ",".join("%.1f" % a for a in angles), emo)
    for a in addr:                      # MATLAB and the serial bridge
        sock.sendto(msg.encode("ascii"), a)


def draw_hud(frame, pts, angles, lines, scores, mirror=True):
    if pts is not None:
        for i in DRAW_IDS:
            cv2.circle(frame, (int(pts[i, 0]), int(pts[i, 1])), 2, (0, 255, 255), -1)
    if mirror:
        frame = cv2.flip(frame, 1)      # mirror for DISPLAY only, after processing
    h, w = frame.shape[:2]
    for x0, x1, y0, y1 in ((0, 310, 0, 10 + 20 * len(lines)), (w - 235, w, 0, 194), (0, 230, h - 90, h)):
        frame[y0:y1, x0:x1] //= 3
    font = cv2.FONT_HERSHEY_SIMPLEX
    for i, text in enumerate(lines):
        cv2.putText(frame, text, (8, 20 + i * 20), font, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    for i, (name, a) in enumerate(zip(CH_NAMES, angles)):
        y = 18 + i * 18
        cv2.putText(frame, "%d %s" % (i, name), (w - 230, y), font, 0.42, (255, 255, 255), 1)
        cv2.rectangle(frame, (w - 140, y - 9), (w - 140 + int(a / CH_MAX[i] * 90), y - 1),
                      (0, 200, 255), -1)
        cv2.putText(frame, "%5.1f" % a, (w - 46, y), font, 0.4, (0, 255, 0), 1)
    for i in range(1, 5):               # live emotion confidence
        y = h - 90 + i * 20
        cv2.putText(frame, EMO_NAMES[i], (8, y), font, 0.42, (255, 255, 255), 1)
        cv2.rectangle(frame, (100, y - 9), (100 + int(120 * scores[i]), y - 1),
                      (0, 255, 0) if scores[i] >= EMO_ON else (130, 130, 130), -1)
    return frame


def analyze(args):
    """--analyze: measure one drawing, print the 10 angles, save an annotated image."""
    tracker = PhotoTracker(args.model, args.detector if args.detector != "auto" else "cv")
    if not tracker.load(args.analyze):
        raise SystemExit("cannot read %s" % args.analyze)
    print("%-8s %s" % ("channel", "angle"))
    for i, (name, a) in enumerate(zip(CH_NAMES, tracker.angles)):
        print("%d %-8s %6.1f   (neutral %.0f)" % (i, name, a, NEUTRAL[i]))
    if tracker.signals is not None:
        sc = rule_scores(expression_vector(tracker.signals, RANGE))
        print("emotion scores:", {EMO_NAMES[k]: round(float(v), 2) for k, v in sc.items()})
    out = os.path.splitext(args.analyze)[0] + "_debug.png"
    ok, buf = cv2.imencode(".png", tracker.view)
    if ok:
        buf.tofile(out)
        print("annotated image:", out)
    tracker.close()


def main():
    ap = argparse.ArgumentParser(description="Robotic face - Stage 1 vision tracker")
    ap.add_argument("--ip", default="127.0.0.1")
    ap.add_argument("--port", type=int, nargs="+", default=[5005])
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--model", default=os.path.join(HERE, "face_landmarker.task"))
    ap.add_argument("--profile", default=os.path.join(HERE, "face_profile.json"))
    ap.add_argument("--live-source", choices=SOURCES, default="auto",
                    help="what the webcam tracks")
    ap.add_argument("--photo", help="start in photo mode with this image")
    ap.add_argument("--photo-fps", type=float, default=PHOTO_FPS)
    ap.add_argument("--detector", choices=["auto", "mediapipe", "cv"], default="auto",
                    help="detector used for photos (cv = line-art + generic drawing tracker)")
    ap.add_argument("--neutral-photo",
                    help="line-art drawing of the NORMAL state (default: built-in measurement)")
    ap.add_argument("--analyze", help="measure this drawing, print angles, save *_debug.png, exit")
    ap.add_argument("--headless", action="store_true",
                    help="no window (tests); keys are not available")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="stop after this many seconds (0 = run until q)")
    args = ap.parse_args()

    if args.neutral_photo:
        img = read_image(args.neutral_photo)
        if img is None or not set_lineart_neutral(img):
            ap.error("cannot measure a neutral face in %s" % args.neutral_photo)
        print("Neutral reference taken from", args.neutral_photo)
    if args.analyze:
        analyze(args)
        return

    photo = PhotoTracker(args.model, args.detector)
    if args.photo and not photo.load(args.photo):
        ap.error("cannot read --photo %s" % args.photo)
    photo_mode = bool(args.photo)
    detector = cam = None                  # the webcam opens only when it is needed
    source, drawings = args.live_source, DrawingDetector()
    drawing_state, was_drawing = {"gaze": np.zeros(2)}, False

    def open_live():
        nonlocal detector, cam
        if detector is None:
            detector = load_landmarker(args.model)
        if cam is None:
            cam = Camera(args.camera)

    if not photo_mode:
        open_live()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    addr = [(args.ip, p) for p in args.port]

    smoother, emotions = OneEuro(), EmotionFilter()
    templates = load_templates(args.profile)
    ranges = personal_ranges(templates)
    base, cal, skip, preset, trainer, lock = None, [], CAL_SKIP, None, None, False
    state = {"gaze": np.zeros(2)}
    angles, last_face = NEUTRAL.copy(), time.time()
    seq, count, fps, t_prev = 0, 0, 0.0, time.time()
    t0, last_ms = time.monotonic(), -1

    print("Streaming UDP to %s | look at the camera with a neutral face" % addr)
    stats = dict(frames=0, faces=0, packets=0, detect=0.0, drawing=0.0, loop=0.0)
    t_start = time.time()
    if templates:
        print("Loaded trained expressions:", [EMO_NAMES[i] for i in sorted(templates)])
    try:
        while True:
            if args.duration and time.time() - t_start > args.duration:
                break
            if photo_mode:
                loop_start = t = time.time()
                photo.poll()
                frame = photo.view.copy()
                found, sig, head, pts = None, None, None, None
            else:
                frame, count = cam.next(count)
                if frame is None:
                    print("Camera read failed")
                    break
                t = time.time()
                h, w = frame.shape[:2]
                ms = max(int((time.monotonic() - t0) * 1000), last_ms + 1)
                last_ms = ms
                image = mp.Image(image_format=mp.ImageFormat.SRGB,
                                 data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
                t_det = time.perf_counter()
                found = extract(detector.detect_for_video(image, ms), w, h)
                stats["detect"] += time.perf_counter() - t_det
                stats["frames"] += 1
                stats["faces"] += bool(found)
                sig, head, pts = found if found else (None, None, None)
                if found:
                    last_face = t

            drawn = None
            if (not photo_mode and source != "face" and preset is None
                    and trainer is None):
                t_dr = time.perf_counter()
                drawn = drawings(frame, t, face=bool(found))
                stats["drawing"] += time.perf_counter() - t_dr
            else:
                drawings.reset()
            if (drawn is not None) != was_drawing:
                emotions.reset()           # the smoother is kept, so the robot glides
                was_drawing = drawn is not None

            emo, mode, d = 0, "LIVE", None
            scores = {i: 0.0 for i in range(1, 5)}
            if preset is not None:
                angles, emo, mode = np.array(PRESETS[preset], float), preset, "PRESET"
                smoother.reset()
                emotions.reset()
            elif photo_mode:
                mode = photo.label
                target = photo.angles.copy()
                if photo.signals is not None:
                    # no training templates: they describe YOUR face, not the photo's
                    emo = emotions(emotion_scores(photo.signals, {}), t)
                    scores = dict(emotions.s)
                else:
                    emotions.reset()
                if lock:
                    target[EXPR_CH] = np.array(PRESETS[emo], float)[EXPR_CH]
                    mode += " + LOCK"
                angles = np.clip(smoother(target, t), 0.0, CH_MAX)
            elif drawn is not None:
                mode = "LIVE DRAWING"
                target, _ = drawing_to_angles(drawn, drawing_state)
                emo = emotions(emotion_scores(drawn, {}), t)
                scores = dict(emotions.s)
                if lock:
                    target[EXPR_CH] = np.array(PRESETS[emo], float)[EXPR_CH]
                    mode += " + LOCK"
                angles = np.clip(smoother(target, t), 0.0, CH_MAX)
                last_face = t
            elif source == "drawing" and not photo_mode and trainer is None:
                mode = "SHOW A DRAWING to the camera"
                angles = np.clip(smoother(NEUTRAL.copy(), t), 0.0, CH_MAX)
                emotions.reset()
            elif base is None:
                angles = NEUTRAL.copy()
                if found:
                    if skip > 0:
                        skip -= 1
                    elif abs(head[0]) < 15 and max(sig["blink_r"], sig["blink_l"]) < 0.5:
                        cal.append((sig, head))
                mode = "CALIBRATING %d%% - neutral face, look ahead" % (
                    100 * len(cal) // CAL_FRAMES)
                if len(cal) >= CAL_FRAMES:
                    base = {"sig": median_of([c[0] for c in cal]),
                            "head": np.median([c[1] for c in cal], axis=0)}
                    smoother.reset()
                    emotions.reset()
                    print("Calibration done.")
            elif found:
                target, d = features_to_angles(sig, base, head, ranges, state)
                turned = (abs(head[0] - base["head"][0]) > MAX_YAW
                          or abs(head[1] - base["head"][1]) > MAX_PITCH)
                if turned:
                    target[:8] = angles[:8]        # hold the face, keep moving the neck
                    mode, emo = "HEAD TURNED - expression held", emotions.current
                    scores = dict(emotions.s)
                    d = None
                else:
                    emo = emotions(emotion_scores(d, templates), t)
                    scores = dict(emotions.s)
                if lock and trainer is None:
                    target[EXPR_CH] = np.array(PRESETS[emo], float)[EXPR_CH]
                    mode = "EXPRESSION LOCK"
                angles = np.clip(smoother(target, t), 0.0, CH_MAX)
            else:
                mode = "FACE LOST"
                emo = emotions.current
                if t - last_face > FACE_LOST_TIMEOUT:
                    angles = angles + 0.15 * (NEUTRAL - angles)    # ease back, no snap
                    smoother.reset()
                    emotions.reset()
                    emo = 0

            if trainer is not None and base is not None and not photo_mode:
                mode, tpl = trainer.step(d, t)
                # the robot demonstrates the expression you should copy
                emo = trainer.code
                angles = np.array(PRESETS[emo], float)
                smoother.reset()
                if tpl is not None:
                    strength = np.linalg.norm(list(expression_vector(tpl, RANGE).values()))
                    if strength < 0.35:
                        print("%s too weak - try again, exaggerate it" % EMO_NAMES[emo])
                        trainer.start, trainer.data = None, []
                    else:
                        templates[trainer.code] = tpl
                        if not trainer.advance():
                            save_templates(args.profile, templates)
                            ranges = personal_ranges(templates)
                            trainer = None
                            emotions.reset()
                            print("Training saved to", args.profile)

            send_packet(sock, addr, seq, angles, emo)        # one packet per new frame
            seq += 1

            for poly in drawings.outline:
                cv2.polylines(frame, [poly.astype(np.int32)], True, (0, 200, 255), 2)
            if drawn is not None:
                pts = None                 # hide the face dots while a drawing is used

            now = time.time()
            fps = 0.9 * fps + 0.1 / max(now - t_prev, 1e-3)
            t_prev = now
            stats["packets"] += 1
            stats["loop"] += now - t
            if args.headless:
                if photo_mode:             # keep the photo packet rate
                    time.sleep(max(0.0, 1.0 / max(args.photo_fps, 1.0) - (time.time() - loop_start)))
                continue
            view = draw_hud(frame, pts, angles, [
                "FPS %.1f   proc %.0f ms" % (fps, (now - t) * 1000),
                mode,
                "EMOTION: %s   (%s)" % (EMO_NAMES[emo],
                                        "trained" if templates else "not trained: press t"),
                "0-4 preset | l live | c calib",
                "t train | e lock %s | q quit" % ("ON" if lock else "OFF"),
                "p photo/live | o open | r reload",
                "d webcam tracks: %s" % source.upper()], scores, mirror=not photo_mode)
            cv2.imshow("Stage 1 - Vision Tracker", view)

            wait_ms = 1
            if photo_mode:                 # steady packet rate, window stays responsive
                wait_ms = max(1, int(1000 * (1.0 / max(args.photo_fps, 1.0)
                                             - (time.time() - loop_start))))
            k = cv2.waitKey(wait_ms) & 0xFF
            want_photo = photo_mode
            if k in (ord('q'), 27):
                break
            elif ord('0') <= k <= ord('4'):
                preset, trainer = k - ord('0'), None
            elif k == ord('l'):
                preset, trainer, want_photo = None, None, False
            elif k == ord('e'):
                lock = not lock
            elif k == ord('t') and base is not None and not photo_mode:
                preset, trainer = None, Trainer()
            elif k == ord('c'):            # calibration needs the webcam
                base, cal, skip, preset, trainer = None, [], CAL_SKIP, None, None
                want_photo = False
            elif k == ord('p'):
                want_photo = not photo_mode or preset is not None
                preset, trainer = None, None
                if want_photo and photo.path is None:
                    path = choose_file()
                    want_photo = bool(path) and photo.load(path)
            elif k == ord('o'):
                path = choose_file()
                if path and photo.load(path):
                    preset, trainer, want_photo = None, None, True
            elif k == ord('d'):
                source = SOURCES[(SOURCES.index(source) + 1) % len(SOURCES)]
                drawings.reset()
                emotions.reset()
            elif k == ord('r') and photo.path:
                photo.load(photo.path)

            if want_photo != photo_mode:
                if not want_photo:
                    try:
                        open_live()
                    except Exception as err:
                        print("Cannot start the webcam:", err)
                        continue
                    last_face = time.time()
                photo_mode, trainer = want_photo, None
                emotions.reset()           # the smoother is kept, so the robot glides
    finally:
        el = max(time.time() - t_start, 1e-6)
        nf = max(stats["frames"], 1)
        print("TRACKER STATS: %.1f s | %d packets (%.1f/s) | camera frames %d, face in %d | "
              "detect %.1f ms | drawing check %.1f ms | loop %.1f ms per packet" % (
                  el, stats["packets"], stats["packets"] / el, stats["frames"], stats["faces"],
                  1000 * stats["detect"] / nf, 1000 * stats["drawing"] / nf,
                  1000 * stats["loop"] / max(stats["packets"], 1)))
        for _ in range(5):
            send_packet(sock, addr, seq, NEUTRAL, 0)
            seq += 1
            time.sleep(0.03)
        if cam is not None:
            cam.close()
        cv2.destroyAllWindows()
        if detector is not None:
            detector.close()
        photo.close()
        sock.close()


if __name__ == "__main__":
    main()