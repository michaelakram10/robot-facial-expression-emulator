// Two-way audio with the robot head, raw PCM16 16 kHz mono over UDP (20 ms packets).
//   talk:   phone mic -> UDP 5010 -> ESP32 -> MAX98357A -> robot speaker
//   listen: robot INMP441 -> ESP32 -> UDP 5011 -> phone speaker
// While talking, the robot microphone is not played (no feedback loop).

import 'dart:async';
import 'dart:collection';
import 'dart:io';
import 'dart:typed_data';

import 'package:flutter/foundation.dart';
import 'package:flutter_pcm_sound/flutter_pcm_sound.dart';
import 'package:record/record.dart';

import 'protocol.dart';
import 'robot_link.dart';

class AudioLink extends ChangeNotifier {
  AudioLink(this.link);

  final RobotLink link;
  bool talking = false, listening = false;
  double level = 0; // last robot-mic level 0..1 (for the UI meter)

  final AudioRecorder _rec = AudioRecorder();
  StreamSubscription<Uint8List>? _recSub;
  RawDatagramSocket? _tx, _rx;
  final BytesBuilder _pending = BytesBuilder(copy: false);
  int _txSeq = 0;
  int _lastRxSeq = -1;
  final Queue<Int16List> _play = Queue();
  int _queued = 0;
  bool _pcmReady = false;
  Timer? _micKeepAlive;

  static const int _maxQueue = audioRate ~/ 4; // 250 ms: drop older audio (keeps latency low)

  // ------------------------------------------------------------ talk
  Future<String?> startTalk() async {
    if (talking) return null;
    if (!await _rec.hasPermission()) return 'Microphone permission denied';
    _tx ??= await RawDatagramSocket.bind(InternetAddress.anyIPv4, 0);
    final stream = await _rec.startStream(const RecordConfig(
      encoder: AudioEncoder.pcm16bits,
      sampleRate: audioRate,
      numChannels: 1,
      echoCancel: true,
      noiseSuppress: true,
    ));
    talking = true;
    notifyListeners();
    _recSub = stream.listen(_onMicBytes);
    return null;
  }

  void _onMicBytes(Uint8List bytes) {
    _pending.add(bytes);
    const frameBytes = audioFrame * 2;
    if (_pending.length < frameBytes) return;
    final all = _pending.takeBytes();
    var off = 0;
    final ip = InternetAddress.tryParse(link.robotIp);
    while (all.length - off >= frameBytes) {
      final frame = Int16List.view(Uint8List.fromList(all.sublist(off, off + frameBytes)).buffer);
      if (ip != null) _tx!.send(encodeAudio(_txSeq++, frame), ip, portSpeaker);
      off += frameBytes;
    }
    if (off < all.length) _pending.add(all.sublist(off));
  }

  Future<void> stopTalk() async {
    if (!talking) return;
    await _recSub?.cancel();
    _recSub = null;
    await _rec.stop();
    _pending.clear();
    talking = false;
    notifyListeners();
  }

  // ------------------------------------------------------------ listen
  Future<void> startListen() async {
    if (listening) return;
    if (!_pcmReady) {
      await FlutterPcmSound.setLogLevel(LogLevel.none);
      await FlutterPcmSound.setup(sampleRate: audioRate, channelCount: 1);
      await FlutterPcmSound.setFeedThreshold(audioFrame * 3); // ask for more below 60 ms
      FlutterPcmSound.setFeedCallback(_onFeed);
      _pcmReady = true;
    }
    _rx ??= await RawDatagramSocket.bind(InternetAddress.anyIPv4, portMic, reuseAddress: true);
    _rx!.listen(_onRobotAudio);
    listening = true;
    link.setMic(true);
    _micKeepAlive = Timer.periodic(const Duration(seconds: 1), (_) => link.setMic(true));
    FlutterPcmSound.start();
    notifyListeners();
  }

  void _onRobotAudio(RawSocketEvent e) {
    if (e != RawSocketEvent.read) return;
    final d = _rx?.receive();
    if (d == null || !listening) return;
    final pkt = decodeAudio(d.data);
    if (pkt == null) return;
    final (seq, samples) = pkt;
    if (_lastRxSeq >= 0 && ((seq - _lastRxSeq) & 0xFFFF) > 0x8000) return; // late packet
    _lastRxSeq = seq;
    var peak = 0;
    for (final s in samples) {
      if (s.abs() > peak) peak = s.abs();
    }
    level = peak / 32768;
    if (talking) return; // half duplex: do not play the robot hearing you
    _play.add(samples);
    _queued += samples.length;
    while (_queued > _maxQueue && _play.isNotEmpty) {
      _queued -= _play.removeFirst().length;
    }
  }

  void _onFeed(int remaining) {
    if (!listening) return;
    final out = <int>[];
    while (_play.isNotEmpty && out.length < audioFrame * 4) {
      final s = _play.removeFirst();
      _queued -= s.length;
      out.addAll(s);
    }
    if (out.isEmpty) out.addAll(List.filled(audioFrame, 0)); // keep the stream running
    FlutterPcmSound.feed(PcmArrayInt16.fromList(out));
  }

  Future<void> stopListen() async {
    if (!listening) return;
    listening = false;
    _micKeepAlive?.cancel();
    link.setMic(false);
    _rx?.close();
    _rx = null;
    _play.clear();
    _queued = 0;
    _lastRxSeq = -1;
    notifyListeners();
  }

  @override
  void dispose() {
    stopTalk();
    stopListen();
    _tx?.close();
    _rec.dispose();
    if (_pcmReady) FlutterPcmSound.release();
    super.dispose();
  }
}
