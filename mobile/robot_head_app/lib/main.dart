// Robot Head: phone camera face tracking -> ESP32 -> Arduino Uno -> 10 servos,
// plus two-way audio. See docs/phone_system.md in the RP project.

import 'dart:async';

import 'package:flutter/material.dart';
import 'package:flutter/services.dart';

import 'audio_link.dart';
import 'face_mapping.dart';
import 'face_source.dart';
import 'protocol.dart';
import 'robot_link.dart';

void main() {
  WidgetsFlutterBinding.ensureInitialized();
  SystemChrome.setPreferredOrientations([DeviceOrientation.portraitUp]);
  runApp(const RobotHeadApp());
}

class RobotHeadApp extends StatelessWidget {
  const RobotHeadApp({super.key});

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      title: 'Robot Head',
      debugShowCheckedModeBanner: false,
      theme: ThemeData(
        colorScheme: ColorScheme.fromSeed(seedColor: Colors.teal, brightness: Brightness.dark),
        useMaterial3: true,
      ),
      home: const HomePage(),
    );
  }
}

enum Mode { live, presets, manual }

/// Owns the pipeline: face events -> mapper -> link, and the 30 Hz sender for the
/// other modes.
class Controller extends ChangeNotifier {
  final link = RobotLink();
  late final audio = AudioLink(link);
  final face = FaceSource();
  final mapper = FaceMapper();

  Mode mode = Mode.live;
  List<double> angles = List.of(neutral);
  List<double> manual = List.of(neutral);
  int preset = 0;
  int emo = 0;
  bool swapSides = false;
  String? error;

  double faceFps = 0, faceLatencyMs = 0;
  int _frames = 0, _fpsStart = 0;
  int _lastFaceEventMs = 0;
  StreamSubscription<Map>? _faceSub;
  Timer? _ticker;

  Future<void> start() async {
    await link.start();
    _faceSub = face.events.listen(_onFace, onError: (e) {
      error = 'Tracker: $e';
      notifyListeners();
    });
    error = await face.start();
    _ticker = Timer.periodic(const Duration(milliseconds: 33), (_) => _tick());
    notifyListeners();
  }

  double get _now => DateTime.now().microsecondsSinceEpoch / 1e6;

  void _onFace(Map ev) {
    final nowMs = DateTime.now().millisecondsSinceEpoch;
    _lastFaceEventMs = nowMs;
    _frames++;
    faceLatencyMs = 0.8 * faceLatencyMs + 0.2 * ((ev['lat'] as num?)?.toDouble() ?? 0);
    if (nowMs - _fpsStart >= 1000) {
      faceFps = _frames * 1000 / (nowMs - _fpsStart);
      _frames = 0;
      _fpsStart = nowMs;
    }
    if (mode != Mode.live) return;
    final sample = extractSample(ev, swapSides: swapSides);
    angles = mapper.update(sample, _now);
    emo = mapper.emo;
    link.sendAngles(angles, emo); // send at once: no extra latency
    notifyListeners();
  }

  void _tick() {
    switch (mode) {
      case Mode.live:
        // no camera frames (camera paused/failed): keep the head alive, glide to neutral
        if (DateTime.now().millisecondsSinceEpoch - _lastFaceEventMs > 200) {
          angles = mapper.update(null, _now);
          emo = mapper.emo;
          link.sendAngles(angles, emo);
          notifyListeners();
        }
      case Mode.presets:
        angles = List.of(presets[preset]);
        emo = preset;
        link.sendAngles(angles, emo);
      case Mode.manual:
        angles = clampSafe(manual);
        emo = 0;
        link.sendAngles(angles, emo);
    }
  }

  void setMode(Mode m) {
    mode = m;
    if (m == Mode.manual) manual = List.of(angles);
    notifyListeners();
  }

  void setPreset(int p) {
    preset = p;
    notifyListeners();
  }

  void setManual(int ch, double v) {
    manual[ch] = v;
    notifyListeners();
  }

  void recalibrate() {
    mapper.recalibrate();
    notifyListeners();
  }

  void toggleSwap() {
    swapSides = !swapSides;
    notifyListeners();
  }

  @override
  void dispose() {
    _ticker?.cancel();
    _faceSub?.cancel();
    face.stop();
    audio.dispose();
    link.dispose();
    super.dispose();
  }
}

// ==================================================================== UI
class HomePage extends StatefulWidget {
  const HomePage({super.key});

  @override
  State<HomePage> createState() => _HomePageState();
}

class _HomePageState extends State<HomePage> {
  final c = Controller();

  @override
  void initState() {
    super.initState();
    c.start();
  }

  @override
  void dispose() {
    c.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return ListenableBuilder(
      listenable: Listenable.merge([c, c.link, c.audio]),
      builder: (context, _) => Scaffold(
        appBar: AppBar(
          title: const Text('Robot Head'),
          actions: [
            IconButton(
              icon: const Icon(Icons.settings),
              tooltip: 'Settings',
              onPressed: () => showModalBottomSheet(
                context: context,
                isScrollControlled: true,
                builder: (_) => SettingsSheet(c: c),
              ),
            ),
          ],
        ),
        body: SafeArea(
          child: Column(
            children: [
              StatusBar(c: c),
              Expanded(child: CameraPanel(c: c)),
              const SizedBox(height: 8),
              SegmentedButton<Mode>(
                segments: const [
                  ButtonSegment(value: Mode.live, icon: Icon(Icons.face), label: Text('Live')),
                  ButtonSegment(value: Mode.presets, icon: Icon(Icons.mood), label: Text('Presets')),
                  ButtonSegment(value: Mode.manual, icon: Icon(Icons.tune), label: Text('Manual')),
                ],
                selected: {c.mode},
                onSelectionChanged: (s) => c.setMode(s.first),
              ),
              const SizedBox(height: 8),
              SizedBox(height: c.mode == Mode.manual ? 200 : 56, child: ModePanel(c: c)),
              ControlBar(c: c),
            ],
          ),
        ),
      ),
    );
  }
}

class StatusBar extends StatelessWidget {
  const StatusBar({super.key, required this.c});
  final Controller c;

  @override
  Widget build(BuildContext context) {
    final t = c.link.telemetry;
    final link = c.link.state;
    final faceText = switch (c.mode == Mode.live ? c.mapper.state : null) {
      TrackState.calibrating => 'Calibrating ${(100 * c.mapper.calibrationProgress).round()}% - relax your face',
      TrackState.tracking => 'Tracking ${c.faceFps.toStringAsFixed(0)} fps',
      TrackState.headTurned => 'Head turned - expression held',
      TrackState.noFace => 'No face',
      null => c.mode == Mode.presets ? 'Preset' : 'Manual',
    };
    return Padding(
      padding: const EdgeInsets.fromLTRB(8, 4, 8, 4),
      child: Wrap(
        spacing: 6,
        runSpacing: 4,
        children: [
          _chip(
            link == LinkState.connected
                ? 'Robot ${c.link.rttMs >= 0 ? '${c.link.rttMs} ms' : 'OK'}'
                : link == LinkState.lost ? 'Robot lost' : 'Searching ${c.link.robotIp}',
            link == LinkState.connected ? Colors.green : Colors.orange,
            Icons.wifi,
          ),
          _chip(
            t == null ? 'Uno ?' : (t.unoOk ? 'Uno OK' : 'Uno no reply'),
            t != null && t.unoOk ? Colors.green : Colors.orange,
            Icons.memory,
          ),
          _chip(faceText, c.mapper.state == TrackState.tracking || c.mode != Mode.live ? Colors.green : Colors.blueGrey,
              Icons.face),
          _chip('Out ${c.link.sendRate.toStringAsFixed(0)}/s'
              '${t != null ? '  in ${t.packetRate.toStringAsFixed(0)}/s' : ''}',
              Colors.blueGrey, Icons.swap_vert),
          if (c.error != null) _chip(c.error!, Colors.red, Icons.error_outline),
        ],
      ),
    );
  }

  Widget _chip(String text, Color color, IconData icon) => Chip(
        avatar: Icon(icon, size: 16, color: color),
        label: Text(text, style: const TextStyle(fontSize: 12)),
        visualDensity: VisualDensity.compact,
        side: BorderSide(color: color.withValues(alpha: 0.6)),
      );
}

class CameraPanel extends StatelessWidget {
  const CameraPanel({super.key, required this.c});
  final Controller c;

  @override
  Widget build(BuildContext context) {
    return Padding(
      padding: const EdgeInsets.symmetric(horizontal: 8),
      child: ClipRRect(
        borderRadius: BorderRadius.circular(16),
        child: Stack(
          fit: StackFit.expand,
          children: [
            const CameraPreviewView(),
            if (c.link.estop)
              Container(
                color: Colors.red.withValues(alpha: 0.35),
                alignment: Alignment.center,
                child: const Text('E-STOP', style: TextStyle(fontSize: 40, fontWeight: FontWeight.bold)),
              ),
            Positioned(
              left: 8,
              top: 8,
              child: Container(
                padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 4),
                decoration: BoxDecoration(color: Colors.black54, borderRadius: BorderRadius.circular(8)),
                child: Text(emotionNames[c.emo], style: const TextStyle(fontSize: 16)),
              ),
            ),
            Positioned(right: 8, top: 8, bottom: 8, width: 130, child: ChannelBars(angles: c.angles)),
          ],
        ),
      ),
    );
  }
}

class ChannelBars extends StatelessWidget {
  const ChannelBars({super.key, required this.angles});
  final List<double> angles;

  @override
  Widget build(BuildContext context) {
    return Container(
      padding: const EdgeInsets.all(6),
      decoration: BoxDecoration(color: Colors.black54, borderRadius: BorderRadius.circular(8)),
      child: Column(
        mainAxisAlignment: MainAxisAlignment.spaceEvenly,
        children: List.generate(10, (i) {
          final span = (safeMax[i] - safeMin[i]);
          final v = ((angles[i] - safeMin[i]) / span).clamp(0.0, 1.0);
          final n = ((neutral[i] - safeMin[i]) / span).clamp(0.0, 1.0);
          return Row(children: [
            SizedBox(width: 52, child: Text(channelNames[i], style: const TextStyle(fontSize: 10))),
            Expanded(
              child: SizedBox(
                height: 8,
                child: CustomPaint(painter: _BarPainter(v, n)),
              ),
            ),
          ]);
        }),
      ),
    );
  }
}

class _BarPainter extends CustomPainter {
  _BarPainter(this.v, this.n);
  final double v, n;

  @override
  void paint(Canvas canvas, Size s) {
    canvas.drawRRect(RRect.fromRectAndRadius(Offset.zero & s, const Radius.circular(3)),
        Paint()..color = Colors.white24);
    final a = s.width * n, b = s.width * v;
    canvas.drawRect(Rect.fromLTRB(a < b ? a : b, 0, a < b ? b : a, s.height), Paint()..color = Colors.tealAccent);
    canvas.drawRect(Rect.fromLTWH(a - 1, 0, 2, s.height), Paint()..color = Colors.white);
  }

  @override
  bool shouldRepaint(_BarPainter o) => o.v != v || o.n != n;
}

class ModePanel extends StatelessWidget {
  const ModePanel({super.key, required this.c});
  final Controller c;

  @override
  Widget build(BuildContext context) {
    switch (c.mode) {
      case Mode.live:
        return Row(mainAxisAlignment: MainAxisAlignment.center, children: [
          FilledButton.tonalIcon(
            onPressed: c.recalibrate,
            icon: const Icon(Icons.center_focus_strong),
            label: const Text('Calibrate neutral face'),
          ),
        ]);
      case Mode.presets:
        return ListView(
          scrollDirection: Axis.horizontal,
          padding: const EdgeInsets.symmetric(horizontal: 8),
          children: List.generate(5, (i) => Padding(
                padding: const EdgeInsets.only(right: 6),
                child: ChoiceChip(
                  label: Text(emotionNames[i]),
                  selected: c.preset == i,
                  onSelected: (_) => c.setPreset(i),
                ),
              )),
        );
      case Mode.manual:
        return ListView.builder(
          itemCount: 10,
          itemBuilder: (_, i) => Row(children: [
            const SizedBox(width: 12),
            SizedBox(width: 70, child: Text(channelNames[i], style: const TextStyle(fontSize: 12))),
            Expanded(
              child: Slider(
                min: safeMin[i],
                max: safeMax[i],
                value: c.manual[i].clamp(safeMin[i], safeMax[i]),
                onChanged: (v) => c.setManual(i, v),
              ),
            ),
            IconButton(
              icon: const Icon(Icons.restart_alt, size: 18),
              tooltip: 'Centre',
              onPressed: () => c.setManual(i, neutral[i]),
            ),
          ]),
        );
    }
  }
}

class ControlBar extends StatelessWidget {
  const ControlBar({super.key, required this.c});
  final Controller c;

  @override
  Widget build(BuildContext context) {
    final a = c.audio;
    return Padding(
      padding: const EdgeInsets.fromLTRB(8, 8, 8, 12),
      child: Row(children: [
        Expanded(
          child: GestureDetector(
            onTapDown: (_) async {
              final err = await a.startTalk();
              if (err != null && context.mounted) {
                ScaffoldMessenger.of(context).showSnackBar(SnackBar(content: Text(err)));
              }
            },
            onTapUp: (_) => a.stopTalk(),
            onTapCancel: () => a.stopTalk(),
            child: FilledButton.icon(
              onPressed: () {},
              style: FilledButton.styleFrom(
                backgroundColor: a.talking ? Colors.teal : null,
                minimumSize: const Size.fromHeight(52),
              ),
              icon: Icon(a.talking ? Icons.mic : Icons.mic_none),
              label: Text(a.talking ? 'Talking...' : 'Hold to talk'),
            ),
          ),
        ),
        const SizedBox(width: 8),
        Expanded(
          child: OutlinedButton.icon(
            style: OutlinedButton.styleFrom(minimumSize: const Size.fromHeight(52)),
            onPressed: () => a.listening ? a.stopListen() : a.startListen(),
            icon: Icon(a.listening ? Icons.hearing : Icons.hearing_disabled),
            label: Text(a.listening ? 'Listening' : 'Listen'),
          ),
        ),
        const SizedBox(width: 8),
        FilledButton(
          style: FilledButton.styleFrom(
            backgroundColor: c.link.estop ? Colors.grey : Colors.red,
            minimumSize: const Size(96, 52),
          ),
          onPressed: () => c.link.setEstop(!c.link.estop),
          child: Text(c.link.estop ? 'RELEASE' : 'E-STOP', style: const TextStyle(fontWeight: FontWeight.bold)),
        ),
      ]),
    );
  }
}

class SettingsSheet extends StatefulWidget {
  const SettingsSheet({super.key, required this.c});
  final Controller c;

  @override
  State<SettingsSheet> createState() => _SettingsSheetState();
}

class _SettingsSheetState extends State<SettingsSheet> {
  late final robot = TextEditingController(text: widget.c.link.robotIp);
  late final twin = TextEditingController(text: widget.c.link.twinIp);
  double volume = 80, gain = 2;

  @override
  void initState() {
    super.initState();
    volume = (widget.c.link.telemetry?.volume ?? 80).toDouble();
  }

  @override
  Widget build(BuildContext context) {
    final c = widget.c;
    return Padding(
      padding: EdgeInsets.fromLTRB(16, 16, 16, 16 + MediaQuery.of(context).viewInsets.bottom),
      child: Column(mainAxisSize: MainAxisSize.min, crossAxisAlignment: CrossAxisAlignment.start, children: [
        Text('Settings', style: Theme.of(context).textTheme.titleLarge),
        const SizedBox(height: 12),
        TextField(
          controller: robot,
          decoration: const InputDecoration(labelText: 'Robot head IP (found automatically)'),
          keyboardType: TextInputType.number,
          onChanged: (v) => c.link.robotIp = v.trim(),
        ),
        TextField(
          controller: twin,
          decoration: const InputDecoration(labelText: 'Laptop twin IP (Simulink, optional)'),
          keyboardType: TextInputType.number,
          onChanged: (v) => c.link.twinIp = v.trim(),
        ),
        SwitchListTile(
          contentPadding: EdgeInsets.zero,
          title: const Text('Swap left / right'),
          subtitle: const Text('Use if raising your right brow moves the robot\'s left one'),
          value: c.swapSides,
          onChanged: (_) => setState(c.toggleSwap),
        ),
        Text('Robot speaker volume ${volume.round()}%'),
        Slider(
          value: volume,
          max: 100,
          onChanged: (v) => setState(() => volume = v),
          onChangeEnd: (v) => c.link.setVolume(v.round()),
        ),
        Text('Robot microphone gain x${1 << gain.round()}'),
        Slider(
          value: gain,
          max: 4,
          divisions: 4,
          onChanged: (v) => setState(() => gain = v),
          onChangeEnd: (v) => c.link.setMicGain(v.round()),
        ),
      ]),
    );
  }
}
