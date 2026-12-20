// Native on-device face tracking (android/.../FaceTracker.kt): CameraX + MediaPipe.

import 'dart:async';
import 'dart:io';

import 'package:flutter/foundation.dart';
import 'package:flutter/material.dart';
import 'package:flutter/services.dart';
import 'package:permission_handler/permission_handler.dart';

class FaceSource {
  static const _method = MethodChannel('robothead/tracker');
  static const _events = EventChannel('robothead/face');

  static bool get supported => Platform.isAndroid;

  Stream<Map>? _stream;
  Stream<Map> get events => _stream ??= _events.receiveBroadcastStream().cast<Map>();

  /// Returns an error message, or null when the camera is running.
  Future<String?> start({bool front = true}) async {
    if (!supported) return 'On-device tracking is implemented for Android (iOS: see docs).';
    if (!(await Permission.camera.request()).isGranted) return 'Camera permission denied';
    try {
      await _method.invokeMethod('start', {'front': front});
      return null;
    } on PlatformException catch (e) {
      return 'Camera failed: ${e.message}';
    }
  }

  Future<void> stop() async {
    if (supported) await _method.invokeMethod('stop');
  }
}

/// The camera preview rendered by CameraX (mirrored like a selfie camera).
class CameraPreviewView extends StatelessWidget {
  const CameraPreviewView({super.key});

  @override
  Widget build(BuildContext context) {
    if (defaultTargetPlatform != TargetPlatform.android) {
      return const ColoredBox(color: Colors.black);
    }
    return const AndroidView(viewType: 'robothead/preview');
  }
}
