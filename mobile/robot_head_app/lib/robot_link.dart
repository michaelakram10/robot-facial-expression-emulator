// UDP link to the ESP32 bridge (and, optionally, to the Simulink twin on a laptop).

import 'dart:async';
import 'dart:convert';
import 'dart:io';

import 'package:flutter/foundation.dart';

import 'protocol.dart';

enum LinkState { searching, connected, lost }

class RobotLink extends ChangeNotifier {
  String robotIp = defaultRobotIp;
  String twinIp = ''; // laptop running FaceDigitalTwin.slx; empty = off

  RawDatagramSocket? _out, _cmd, _beacon;
  Timer? _hello;
  int _seq = 0;
  int _helloMs = 0;
  int _rttMs = -1;
  int _sentWindow = 0, _windowStart = 0;
  double sendRate = 0; // control packets/s we send
  Telemetry? telemetry;
  bool estop = false;

  LinkState get state {
    final t = telemetry;
    if (t == null) return LinkState.searching;
    return DateTime.now().difference(t.at).inMilliseconds < 2000 ? LinkState.connected : LinkState.lost;
  }

  int get rttMs => _rttMs;

  Future<void> start() async {
    _out = await RawDatagramSocket.bind(InternetAddress.anyIPv4, 0);
    _cmd = await RawDatagramSocket.bind(InternetAddress.anyIPv4, portCommand, reuseAddress: true);
    _cmd!.listen((e) {
      if (e != RawSocketEvent.read) return;
      final d = _cmd!.receive();
      if (d == null) return;
      try {
        final j = jsonDecode(utf8.decode(d.data)) as Map<String, dynamic>;
        final now = DateTime.now().millisecondsSinceEpoch;
        final t = Telemetry.fromJson(j, now);
        if ((j['echo'] as num?)?.toInt() == _helloMs && _helloMs != 0) {
          _rttMs = t.rttMs; // only the reply to our latest HELLO measures the round trip
          _helloMs = 0;
        }
        telemetry = t;
        notifyListeners();
      } catch (_) {/* not telemetry */}
    });
    try {
      _beacon = await RawDatagramSocket.bind(InternetAddress.anyIPv4, portBeacon, reuseAddress: true);
      _beacon!.listen((e) {
        if (e != RawSocketEvent.read) return;
        final d = _beacon!.receive();
        if (d == null) return;
        final msg = ascii.decode(d.data, allowInvalid: true).trim();
        if (msg.startsWith('ROBOTHEAD ') && state != LinkState.connected) {
          robotIp = msg.substring(10).trim(); // found the head on this network
          notifyListeners();
        }
      });
    } catch (_) {/* beacon is optional */}
    _hello = Timer.periodic(const Duration(milliseconds: 500), (_) => _sendHello());
    _sendHello();
  }

  void _sendHello() {
    _helloMs = DateTime.now().millisecondsSinceEpoch & 0x7FFFFFFF;
    command('HELLO $_helloMs');
    if (estop) command('ESTOP 1'); // keep the latch asserted
    notifyListeners(); // state may have changed to "lost"
  }

  void command(String text) {
    final ip = InternetAddress.tryParse(robotIp);
    if (ip == null || _cmd == null) return;
    _cmd!.send(ascii.encode(text), ip, portCommand);
  }

  /// Logical angles (already clamped to the safe range by encodeControl).
  void sendAngles(List<double> angles, int emo) {
    final msg = utf8.encode(encodeControl(_seq++, angles, emo));
    final ip = InternetAddress.tryParse(robotIp);
    if (ip != null) _out?.send(msg, ip, portControl);
    final twin = InternetAddress.tryParse(twinIp);
    if (twin != null) _out?.send(msg, twin, portControl);
    _sentWindow++;
    final now = DateTime.now().millisecondsSinceEpoch;
    if (now - _windowStart >= 1000) {
      sendRate = _sentWindow * 1000 / (now - _windowStart);
      _sentWindow = 0;
      _windowStart = now;
    }
  }

  void setEstop(bool on) {
    estop = on;
    command('ESTOP ${on ? 1 : 0}');
    notifyListeners();
  }

  void setMic(bool on) => command('MIC ${on ? 1 : 0}');
  void setVolume(int v) => command('VOL $v');
  void setMicGain(int g) => command('GAIN $g');

  @override
  void dispose() {
    _hello?.cancel();
    _out?.close();
    _cmd?.close();
    _beacon?.close();
    super.dispose();
  }
}
