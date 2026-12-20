// Face -> 10 logical servo channels. A line-by-line port of vision_tracker.py
// (extract, features_to_angles, emotion rules, One-Euro filter) so the phone moves the
// head exactly like the tuned laptop tracker. Keep both in step when tuning.

import 'dart:math' as math;

import 'protocol.dart';

// ------------------------------------------------------------------ tuning (vision_tracker.py)
const int calFrames = 45;
const double faceLostTimeout = 2.0; // s, then glide to neutral
const double maxYaw = 35.0, maxPitch = 30.0; // beyond: hold the expression, move the neck
const Map<String, double> range = {
  'brow_up': 0.45, 'brow_down': 0.40, 'jaw': 0.55, 'gaze': 0.45, 'smile': 0.60,
  'frown': 0.20, 'corner': 0.06, 'inner': 0.50, 'outer': 0.45, 'down': 0.45,
  'shrug': 0.40, 'wide': 0.30, 'squint': 0.45, 'press': 0.30, 'sneer': 0.30,
};
const double yawGain = 1.2, pitchGain = 1.5;
const double lidIgnore = 0.30, winkDiff = 0.35;
const double emoOn = 0.45, emoOff = 0.28, emoMargin = 0.12, emoConfirm = 0.25, emoMinHold = 0.60;

const List<double> minCut = [1.2, 1.2, 1.5, 1.5, 1.5, 3.0, 3.0, 1.2, 1.0, 1.0];
const List<double> beta = [.08, .08, .08, .06, .06, .15, .15, .08, .06, .06];
const double dCutoff = 1.5;
const List<double> deadband = [2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 1.2, 1.0];
const List<double> chMax = [360, 360, 360, 360, 360, 360, 360, 360, 360, 180];

double _clip(double v, double lo, double hi) => v < lo ? lo : (v > hi ? hi : v);
double _deg(double r) => r * 180 / math.pi;

/// One frame of face signals (blendshape units) + head yaw/pitch (deg).
class FaceSample {
  final Map<String, double> sig;
  final double yaw, pitch; // + = subject's left / nod down
  FaceSample(this.sig, this.yaw, this.pitch);
}

/// Port of vision_tracker.extract(). [ev] is the native FaceTracker event.
/// [swapSides] mirrors left/right if the camera image arrives mirrored.
FaceSample? extractSample(Map ev, {bool swapSides = false}) {
  if (ev['face'] != true) return null;
  final b = <String, double>{};
  (ev['bs'] as Map).forEach((k, v) => b[k as String] = (v as num).toDouble());
  final m = (ev['m'] as List).map((v) => (v as num).toDouble()).toList();
  final lm = (ev['lm'] as List).map((v) => (v as num).toDouble()).toList();
  final w = (ev['w'] as num).toDouble(), h = (ev['h'] as num).toDouble();
  double g(String k) => b[k] ?? 0.0;

  // pose matrix: translation z is large; that tells row- from column-major order
  final colMajor = m[14].abs() >= m[11].abs();
  double r(int row, int col) => colMajor ? m[col * 4 + row] : m[row * 4 + col];
  final rot = List.generate(3, (i) => List.generate(3, (j) => r(i, j)));
  for (var j = 0; j < 3; j++) {
    final n = math.sqrt(rot[0][j] * rot[0][j] + rot[1][j] * rot[1][j] + rot[2][j] * rot[2][j]) + 1e-12;
    for (var i = 0; i < 3; i++) {
      rot[i][j] /= n;
    }
  }
  final fx = rot[0][2], fy = rot[1][2], fz = rot[2][2];
  var yaw = _deg(math.atan2(fx, fz));
  final pitch = _deg(math.asin(_clip(-fy, -1, 1)));

  // landmarks 33, 263, 61, 291, 13 in pixels; mouth-corner height in a head-fixed frame
  List<double> p(int k) => [lm[3 * k] * w, lm[3 * k + 1] * h, lm[3 * k + 2] * w];
  double localY(List<double> q) => q[0] * rot[0][1] - q[1] * rot[1][1] - q[2] * rot[2][1];
  final e0 = p(0), e1 = p(1);
  final iod = math.sqrt(math.pow(e1[0] - e0[0], 2) + math.pow(e1[1] - e0[1], 2) +
          math.pow(e1[2] - e0[2], 2)) + 1e-9;
  final corner = (0.5 * (localY(p(2)) + localY(p(3))) - localY(p(4))) / iod;

  var L = 'Left', R = 'Right';
  if (swapSides) {
    L = 'Right';
    R = 'Left';
    yaw = -yaw;
  }
  double both(String n) => 0.5 * (g('$n$L') + g('$n$R'));
  var gx = 0.5 * (g('eyeLookOut$L') + g('eyeLookIn$R') - g('eyeLookIn$L') - g('eyeLookOut$R'));
  final s = <String, double>{
    'brow_r': 0.5 * (g('browInnerUp') + g('browOuterUp$R')) - g('browDown$R'),
    'brow_l': 0.5 * (g('browInnerUp') + g('browOuterUp$L')) - g('browDown$L'),
    'inner': g('browInnerUp'), 'outer': both('browOuterUp'), 'down': both('browDown'),
    'jaw': g('jawOpen'), 'smile': both('mouthSmile'), 'frown': both('mouthFrown'),
    'corner': corner, 'shrug': g('mouthShrugLower'), 'press': both('mouthPress'),
    'sneer': both('noseSneer'), 'squint': both('eyeSquint'), 'wide': both('eyeWide'),
    'wide_r': g('eyeWide$R'), 'wide_l': g('eyeWide$L'),
    'blink_r': g('eyeBlink$R'), 'blink_l': g('eyeBlink$L'),
    'gx': gx,
    'gy': both('eyeLookUp') - both('eyeLookDown'),
  };
  return FaceSample(s, yaw, pitch);
}

// ------------------------------------------------------------------ expression + emotion
Map<String, double> expressionVector(Map<String, double> d) {
  double n(String k, [double sign = 1]) => _clip(sign * d[k]! / range[k]!, 0, 1.5);
  final jaw = n('jaw');
  return {
    'inner': n('inner'), 'outer': n('outer'), 'down': n('down'), 'jaw': jaw,
    'smile': n('smile'),
    'sad_mouth': math.max(n('frown'), n('corner', -1) * math.max(0, 1 - jaw)),
    'shrug': n('shrug'), 'wide': n('wide'), 'squint': n('squint'),
    'press': n('press'), 'sneer': n('sneer'),
  };
}

Map<int, double> ruleScores(Map<String, double> v) {
  final c = v.map((k, x) => MapEntry(k, math.min(x, 1.0)));
  final calm = 1 - c['smile']!;
  return {
    1: c['smile']!,
    2: math.sqrt(math.max(c['inner']!, c['outer']!) * math.max(c['jaw']!, c['wide']!)),
    3: (0.85 * c['down']! +
            0.15 * [c['press']!, c['sneer']!, c['squint']!].reduce(math.max)) * calm,
    4: math.max(c['sad_mouth']!, 0.5 * (c['inner']! + c['shrug']!)) *
        calm * (1 - c['jaw']!) * (1 - c['outer']!),
  };
}

/// Smoothing + hysteresis so a held expression does not flicker.
class EmotionFilter {
  final Map<int, double> s = {1: 0, 2: 0, 3: 0, 4: 0};
  int current = 0, _cand = 0;
  double _candT = 0, _changed = -1e9;
  double? _t;

  void reset() {
    s.updateAll((k, v) => 0);
    current = 0;
    _cand = 0;
    _candT = 0;
    _changed = -1e9;
    _t = null;
  }

  int call(Map<int, double> scores, double t) {
    final dt = _t == null ? 0.033 : _clip(t - _t!, 1e-3, 0.2);
    _t = t;
    final a = 1 - math.exp(-dt / 0.12);
    for (final i in s.keys.toList()) {
      s[i] = s[i]! + a * (scores[i]! - s[i]!);
    }
    final best = s.keys.reduce((x, y) => s[x]! >= s[y]! ? x : y);
    var want = current;
    if (current == 0) {
      want = s[best]! >= emoOn ? best : 0;
    } else if (best != current && s[best]! >= emoOn && s[best]! > s[current]! + emoMargin) {
      want = best;
    } else if (s[current]! < emoOff) {
      want = 0;
    }
    if (want != _cand) {
      _cand = want;
      _candT = t;
    }
    if (want != current && t - _candT >= emoConfirm && t - _changed >= emoMinHold) {
      current = want;
      _changed = t;
    }
    return current;
  }
}

/// Steady when the signal is still, responsive when it moves.
class OneEuro {
  List<double>? _x, _prev, _out, _dx;
  double _t = 0;

  void reset() => _x = null;

  List<double> call(List<double> raw, double t) {
    if (_x == null) {
      _x = List.of(raw);
      _prev = List.of(raw);
      _out = List.of(raw);
      _dx = List.filled(raw.length, 0);
      _t = t;
      return List.of(raw);
    }
    final dt = _clip(t - _t, 1e-3, 0.2);
    double alpha(double fc) => 1 / (1 + 1 / (2 * math.pi * fc * dt));
    for (var i = 0; i < raw.length; i++) {
      _dx![i] += alpha(dCutoff) * ((raw[i] - _prev![i]) / dt - _dx![i]);
      _x![i] += alpha(minCut[i] + beta[i] * _dx![i].abs()) * (raw[i] - _x![i]);
      _out![i] = _clip(_out![i], _x![i] - deadband[i], _x![i] + deadband[i]);
    }
    _prev = List.of(raw);
    _t = t;
    return List.of(_out!);
  }
}

// ------------------------------------------------------------------ the tracker
enum TrackState { calibrating, tracking, headTurned, noFace }

class Baseline {
  final Map<String, double> sig;
  final double yaw, pitch;
  Baseline(this.sig, this.yaw, this.pitch);
}

double _median(List<double> v) {
  final s = List.of(v)..sort();
  final n = s.length;
  return n.isOdd ? s[n ~/ 2] : 0.5 * (s[n ~/ 2 - 1] + s[n ~/ 2]);
}

/// Feeds on FaceSamples, produces logical angles + emotion code.
class FaceMapper {
  final OneEuro _smoother = OneEuro();
  final EmotionFilter emotions = EmotionFilter();
  final List<FaceSample> _cal = [];
  Baseline? base;
  List<double> angles = List.of(neutral);
  List<double> _gaze = [0, 0];
  int emo = 0;
  double _lastFace = -1e9;
  TrackState state = TrackState.calibrating;

  double get calibrationProgress => _cal.length / calFrames;

  /// Hold a neutral face for ~1.5 s from now.
  void recalibrate() {
    base = null;
    _cal.clear();
    emotions.reset();
    state = TrackState.calibrating;
  }

  /// One camera frame. [sample] is null when no face was found. [t] in seconds.
  List<double> update(FaceSample? sample, double t) {
    if (sample != null) _lastFace = t;
    if (base == null) {
      angles = List.of(neutral);
      if (sample != null) {
        _cal.add(sample);
        if (_cal.length >= calFrames) {
          final keys = _cal.first.sig.keys;
          base = Baseline(
            {for (final k in keys) k: _median(_cal.map((c) => c.sig[k]!).toList())},
            _median(_cal.map((c) => c.yaw).toList()),
            _median(_cal.map((c) => c.pitch).toList()),
          );
          _cal.clear();
          emotions.reset();
        }
      }
      state = TrackState.calibrating;
      return angles;
    }
    if (sample == null) {
      if (t - _lastFace > faceLostTimeout) {
        angles = _limit(_smoother(List.of(neutral), t));
        emotions.reset();
        emo = 0;
      }
      state = TrackState.noFace;
      return angles;
    }
    final (target, d) = featuresToAngles(sample);
    final turned = (sample.yaw - base!.yaw).abs() > maxYaw ||
        (sample.pitch - base!.pitch).abs() > maxPitch;
    if (turned) {
      for (var i = 0; i < 8; i++) {
        target[i] = angles[i]; // hold the face, keep moving the neck
      }
      state = TrackState.headTurned;
    } else {
      final v = expressionVector(d);
      emo = emotions(ruleScores(v), t);
      state = TrackState.tracking;
    }
    angles = _limit(_smoother(target, t));
    return angles;
  }

  List<double> _limit(List<double> a) => List.generate(10, (i) => _clip(a[i], 0, chMax[i]));

  /// Port of features_to_angles() with the default (untrained) ranges.
  (List<double>, Map<String, double>) featuresToAngles(FaceSample s) {
    final b = base!;
    final d = {for (final k in s.sig.keys) k: s.sig[k]! - b.sig[k]!};
    final off = List<double>.filled(10, 0);
    const brows = ['brow_r', 'brow_l'];
    for (var i = 0; i < 2; i++) {
      final v = d[brows[i]]!;
      off[i] = 50 * _clip(v / range[v > 0 ? 'brow_up' : 'brow_down']!, -1, 1);
    }
    off[2] = 60 * _clip((d['jaw']! / range['jaw']! - 0.05) / 0.95, 0, 1);
    off[3] = 30 * _clip(d['gx']! / range['gaze']!, -1, 1);
    off[4] = 25 * _clip(d['gy']! / range['gaze']!, -1, 1);

    final closed = [
      for (final k in ['blink_r', 'blink_l'])
        _clip(d[k]! / math.max(0.55 - b.sig[k]!, 0.15), 0, 1.05)
    ];
    if ((closed[0] - closed[1]).abs() < winkDiff) {
      final m = math.min(closed[0], closed[1]); // trust the eye that looks more open
      closed[0] = m;
      closed[1] = m;
    }
    for (var i = 0; i < 2; i++) {
      closed[i] = math.max(closed[i] - lidIgnore, 0) / (1 - lidIgnore);
    }
    final wide = [
      for (final k in ['wide_r', 'wide_l']) _clip(d[k]! / range['wide']!, 0, 1)
    ];
    for (var i = 0; i < 2; i++) {
      off[5 + i] = 60 * closed[i] - (closed[i] == 0 ? 30 * wide[i] : 0);
    }

    final v = expressionVector(d);
    final smile = math.min(v['smile']!, 1.0);
    off[7] = 40 * smile - 30 * math.min(v['sad_mouth']!, 1.0) * (1 - smile);

    off[8] = _clip(yawGain * (s.yaw - b.yaw), -45, 45);
    off[9] = _clip(pitchGain * (s.pitch - b.pitch), -40, 40);

    if (math.max(closed[0], closed[1]) > 0.5) {
      off[3] = _gaze[0]; // gaze is unreliable while blinking
      off[4] = _gaze[1];
    } else {
      _gaze = [off[3], off[4]];
    }
    return (List.generate(10, (i) => _clip(neutral[i] + off[i], 0, chMax[i])), d);
  }
}
