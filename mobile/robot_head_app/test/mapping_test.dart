// The Dart port must move the head exactly like vision_tracker.py.
// test/fixture.json comes from tool/make_fixture.py (runs the real Python functions).

import 'dart:convert';
import 'dart:io';
import 'dart:typed_data';

import 'package:flutter_test/flutter_test.dart';
import 'package:robot_head_app/face_mapping.dart';
import 'package:robot_head_app/protocol.dart';

void main() {
  final cases = jsonDecode(File('test/fixture.json').readAsStringSync()) as List;

  test('extractSample matches vision_tracker.extract', () {
    for (final c in cases) {
      final s = extractSample(c['ev'] as Map)!;
      final want = (c['sig'] as Map).cast<String, num>();
      for (final k in want.keys) {
        expect(s.sig[k], closeTo(want[k]!.toDouble(), 1e-9), reason: k);
      }
      expect(s.yaw, closeTo((c['yaw'] as num).toDouble(), 1e-9));
      expect(s.pitch, closeTo((c['pitch'] as num).toDouble(), 1e-9));
    }
  });

  test('featuresToAngles and emotion rules match vision_tracker.py', () {
    for (final c in cases) {
      final m = FaceMapper();
      final b = extractSample(c['base_ev'] as Map)!;
      m.base = Baseline(b.sig, b.yaw, b.pitch);
      final s = extractSample(c['ev'] as Map)!;
      final (angles, d) = m.featuresToAngles(s);
      final want = (c['angles'] as List).cast<num>();
      for (var i = 0; i < 10; i++) {
        expect(angles[i], closeTo(want[i].toDouble(), 1e-9), reason: 'ch $i');
      }
      final scores = ruleScores(expressionVector(d));
      (c['scores'] as Map).forEach((k, v) {
        expect(scores[int.parse(k as String)], closeTo((v as num).toDouble(), 1e-9));
      });
    }
  });

  test('row-major pose matrix gives the same head angles', () {
    final ev = Map.of(cases.first['ev'] as Map);
    final m = (ev['m'] as List).cast<num>();
    ev['m'] = [for (var r = 0; r < 4; r++) for (var c = 0; c < 4; c++) m[c * 4 + r]];
    final s = extractSample(ev)!;
    expect(s.yaw, closeTo((cases.first['yaw'] as num).toDouble(), 1e-9));
  });

  test('calibration then a neutral face gives neutral angles', () {
    final m = FaceMapper();
    final ev = cases.first['base_ev'] as Map;
    var t = 0.0;
    for (var i = 0; i < calFrames; i++) {
      m.update(extractSample(ev), t += 0.033);
    }
    expect(m.base, isNotNull);
    final a = m.update(extractSample(ev), t += 0.033);
    for (var i = 0; i < 10; i++) {
      expect(a[i], closeTo(neutral[i], 1e-6));
    }
    // face lost for longer than the timeout: glide back to neutral
    expect(m.update(null, t + 3).length, 10);
    expect(m.state, TrackState.noFace);
  });

  test('safe ranges match MAX_DEG through the ESP32 mapping', () {
    // jaw: MAX_DEG 75 / (|SIGN| 1 * POS_SCALE 2.5) = 30 logical deg
    expect(safeMax[2], closeTo(210, 1e-9));
    // eyelids: closing gain 0.5 -> 80 / (1*2*0.5) = 80; opening gain 1.6 -> 25
    expect(safeMax[5], closeTo(260, 1e-9));
    expect(safeMin[5], closeTo(155, 1e-9));
    expect(clampSafe(List.filled(10, 999.0))[9], closeTo(90 + 45 / 0.7, 1e-9));
  });

  test('control packet has the tracker format', () {
    final p = encodeControl(7, presets[2], 2, now: DateTime.fromMillisecondsSinceEpoch(1000));
    final f = p.trim().split(',');
    expect(f.length, 13);
    expect(f[0], '7');
    expect(f[1], '1.000');
    expect(f.last, '2');
    expect(p.endsWith('\n'), isTrue);
    expect(double.parse(f[2 + 2]), closeTo(safeMax[2], 0.05)); // surprised jaw 240 -> clamped
  });

  test('audio packets round-trip', () {
    final s = Int16List.fromList(List.generate(audioFrame, (i) => i * 100 - 16000));
    final (seq, out) = decodeAudio(encodeAudio(70000, s))!;
    expect(seq, 70000 & 0xFFFF);
    expect(out, s);
  });
}
