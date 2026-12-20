package com.robothead.robot_head_app

import io.flutter.embedding.android.FlutterActivity
import io.flutter.embedding.engine.FlutterEngine
import io.flutter.plugin.common.EventChannel
import io.flutter.plugin.common.MethodChannel

class MainActivity : FlutterActivity() {
    private var tracker: FaceTracker? = null

    override fun configureFlutterEngine(flutterEngine: FlutterEngine) {
        super.configureFlutterEngine(flutterEngine)
        val t = FaceTracker(this, this)
        tracker = t
        val messenger = flutterEngine.dartExecutor.binaryMessenger
        MethodChannel(messenger, "robothead/tracker").setMethodCallHandler(t)
        EventChannel(messenger, "robothead/face").setStreamHandler(t)
        flutterEngine.platformViewsController.registry
            .registerViewFactory("robothead/preview", PreviewFactory(t))
    }

    override fun onDestroy() {
        tracker?.dispose()
        super.onDestroy()
    }
}
