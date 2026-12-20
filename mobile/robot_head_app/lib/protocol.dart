// Wire protocol shared with esp32_bridge.ino, vision_tracker.py and the Simulink twin.
//
// Control (UDP 5005, text): "seq,t_epoch_s,a0,...,a9,emo\n"
//   a0..a9 are LOGICAL channels: neutral 180 (ch 0-8) / 90 (ch 9).
//   The same packet drives the ESP32 (-> Uno -> servos) and FaceDigitalTwin.slx.
// Commands + telemetry (UDP 5006): see esp32_bridge.ino.
// Audio (UDP 5010 phone->robot, 5011 robot->phone): 4-byte header (uint16 seq LE,
//   uint16 0) + 320 samples PCM16 LE, 16 kHz mono (20 ms).

import 'dart:math' as math;
import 'dart:typed_data';

const int portControl = 5005;
const int portCommand = 5006;
const int portBeacon = 5007;
const int portSpeaker = 5010;
const int portMic = 5011;
const String defaultRobotIp = '192.168.4.1'; // ESP32 access point

const int audioRate = 16000;
const int audioFrame = 320; // samples per packet (20 ms)

const List<String> channelNames = [
  'R brow', 'L brow', 'Jaw', 'Eye pan', 'Eye tilt',
  'R lid', 'L lid', 'Lip', 'Neck pan', 'Neck tilt',
];

const List<double> neutral = [180, 180, 180, 180, 180, 180, 180, 180, 180, 90];

// face_config.m HW mapping: the logical offset at which each servo reaches MAX_DEG.
// Beyond these the ESP32 would clamp anyway, so the app never asks for more.
const List<double> _sign = [1.5, 1.5, 1, 1, 1, 1, 1, 1.6, 1, 1]; // |SIGN|
const List<double> _scale = [1, 1, 2.5, 1.2, 1.2, 2, 2, 2.0, 0.7, 0.7];
const List<double> _maxDeg = [45, 45, 75, 45, 45, 80, 80, 65, 45, 45];
const double _lidNeg = 1.6, _lidPos = 0.5;

/// Lowest / highest logical value per channel that still moves the servo.
final List<double> safeMin = List.generate(10, (i) {
  final gain = (i == 5 || i == 6) ? _lidNeg : 1.0;
  return neutral[i] - _maxDeg[i] / (_sign[i] * _scale[i] * gain);
});
final List<double> safeMax = List.generate(10, (i) {
  final gain = (i == 5 || i == 6) ? _lidPos : 1.0;
  return neutral[i] + _maxDeg[i] / (_sign[i] * _scale[i] * gain);
});

const List<String> emotionNames = ['Neutral', 'Happy', 'Surprised', 'Angry', 'Sad'];

/// Same poses as face_config.m PRESETS / vision_tracker.py keys 0-4.
const List<List<double>> presets = [
  [180, 180, 180, 180, 180, 180, 180, 180, 180, 90],
  [190, 190, 195, 180, 180, 190, 190, 220, 180, 90],
  [230, 230, 240, 180, 180, 150, 150, 180, 180, 90],
  [130, 130, 190, 180, 180, 190, 190, 165, 180, 90],
  [160, 160, 188, 180, 165, 205, 205, 150, 180, 90],
];

/// Clamp to the range the servos can reach (first of three safety limits:
/// the ESP32 clamps to MAX_DEG, the Uno to its calibrated lo/hi pulses).
List<double> clampSafe(List<double> a) =>
    List.generate(10, (i) => a[i].clamp(safeMin[i], safeMax[i]).toDouble());

String encodeControl(int seq, List<double> angles, int emo, {DateTime? now}) {
  final t = (now ?? DateTime.now()).microsecondsSinceEpoch / 1e6;
  final a = clampSafe(angles).map((v) => v.toStringAsFixed(1)).join(',');
  return '$seq,${t.toStringAsFixed(3)},$a,$emo\n';
}

Uint8List encodeAudio(int seq, Int16List samples) {
  final b = ByteData(4 + samples.length * 2);
  b.setUint16(0, seq & 0xFFFF, Endian.little);
  b.setUint16(2, 0, Endian.little);
  for (var i = 0; i < samples.length; i++) {
    b.setInt16(4 + 2 * i, samples[i], Endian.little);
  }
  return b.buffer.asUint8List();
}

/// Returns (seq, samples) or null if the packet is malformed.
(int, Int16List)? decodeAudio(Uint8List data) {
  if (data.length < 6) return null;
  final b = ByteData.sublistView(data);
  final n = (data.length - 4) ~/ 2;
  final s = Int16List(n);
  for (var i = 0; i < n; i++) {
    s[i] = b.getInt16(4 + 2 * i, Endian.little);
  }
  return (b.getUint16(0, Endian.little), s);
}

/// Telemetry from the ESP32 (JSON on UDP 5006).
class Telemetry {
  final int unoAgeS; // seconds since the Uno last answered, -1 = never
  final double packetRate; // control packets/s the ESP32 receives
  final int packetAgeMs;
  final bool estop, mic;
  final int volume, speakerBufferMs;
  final int rttMs;
  final DateTime at;

  Telemetry({
    required this.unoAgeS,
    required this.packetRate,
    required this.packetAgeMs,
    required this.estop,
    required this.mic,
    required this.volume,
    required this.speakerBufferMs,
    required this.rttMs,
    required this.at,
  });

  bool get unoOk => unoAgeS >= 0 && unoAgeS < 90;

  static Telemetry fromJson(Map<String, dynamic> j, int nowMs) {
    int i(String k, [int d = 0]) => (j[k] as num?)?.toInt() ?? d;
    final echo = i('echo', -1);
    return Telemetry(
      unoAgeS: i('uno', -1),
      packetRate: (j['rx'] as num?)?.toDouble() ?? 0,
      packetAgeMs: i('age', -1),
      estop: i('estop') == 1,
      mic: i('mic') == 1,
      volume: i('vol', 80),
      speakerBufferMs: i('spk'),
      rttMs: echo > 0 ? math.max(0, (nowMs & 0x7FFFFFFF) - echo) : -1,
      at: DateTime.now(),
    );
  }
}
