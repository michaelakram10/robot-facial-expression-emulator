package com.robothead.robot_head_app

import android.content.Context
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.util.Log
import android.util.Size
import android.view.View
import android.view.ViewGroup
import androidx.camera.core.CameraSelector
import androidx.camera.core.ImageAnalysis
import androidx.camera.core.ImageProxy
import androidx.camera.core.Preview
import androidx.camera.core.resolutionselector.ResolutionSelector
import androidx.camera.core.resolutionselector.ResolutionStrategy
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.camera.view.PreviewView
import androidx.core.content.ContextCompat
import androidx.lifecycle.LifecycleOwner
import com.google.mediapipe.framework.image.BitmapImageBuilder
import com.google.mediapipe.framework.image.MPImage
import com.google.mediapipe.tasks.core.BaseOptions
import com.google.mediapipe.tasks.core.Delegate
import com.google.mediapipe.tasks.vision.core.ImageProcessingOptions
import com.google.mediapipe.tasks.vision.core.RunningMode
import com.google.mediapipe.tasks.vision.facelandmarker.FaceLandmarker
import com.google.mediapipe.tasks.vision.facelandmarker.FaceLandmarkerResult
import io.flutter.plugin.common.EventChannel
import io.flutter.plugin.common.MethodCall
import io.flutter.plugin.common.MethodChannel
import io.flutter.plugin.common.StandardMessageCodec
import io.flutter.plugin.platform.PlatformView
import io.flutter.plugin.platform.PlatformViewFactory
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors

/**
 * On-device face tracking: CameraX (front camera, 640x480, newest frame only) ->
 * MediaPipe FaceLandmarker (LIVE_STREAM, blendshapes + head pose) -> Dart.
 *
 * The same face_landmarker.task model as the laptop tracker, so the Dart side can use
 * the same tuned mapping (vision_tracker.py features_to_angles).
 *
 * Event per frame: {face: true, bs: {name: score}, m: 16 doubles (pose matrix),
 *   lm: 15 doubles (x,y,z of landmarks 33, 263, 61, 291, 13, normalised), w, h: upright
 *   image size, lat: ms from frame capture to result}  or  {face: false, lat}.
 */
class FaceTracker(
    private val context: Context,
    private val owner: LifecycleOwner,
) : EventChannel.StreamHandler, MethodChannel.MethodCallHandler {

    companion object {
        const val TAG = "FaceTracker"
        val LANDMARKS = intArrayOf(33, 263, 61, 291, 13)
    }

    val previewView: PreviewView = PreviewView(context).apply {
        implementationMode = PreviewView.ImplementationMode.COMPATIBLE   // TextureView: works inside Flutter
        scaleType = PreviewView.ScaleType.FILL_CENTER
    }

    private val main = Handler(Looper.getMainLooper())
    private val executor: ExecutorService = Executors.newSingleThreadExecutor()
    private var sink: EventChannel.EventSink? = null
    private var landmarker: FaceLandmarker? = null
    private var provider: ProcessCameraProvider? = null
    private var front = true
    private var lastTs = 0L
    @Volatile private var rotation = 0

    // ------------------------------------------------------------ Dart API
    override fun onMethodCall(call: MethodCall, result: MethodChannel.Result) {
        when (call.method) {
            "start" -> {
                front = call.argument<Boolean>("front") ?: true
                try { start(); result.success(null) }
                catch (e: Exception) { result.error("start", e.message, null) }
            }
            "stop" -> { stop(); result.success(null) }
            else -> result.notImplemented()
        }
    }

    override fun onListen(arguments: Any?, events: EventChannel.EventSink?) { sink = events }
    override fun onCancel(arguments: Any?) { sink = null }

    // ------------------------------------------------------------ camera + model
    private fun createLandmarker(delegate: Delegate): FaceLandmarker {
        val base = BaseOptions.builder()
            .setModelAssetPath("face_landmarker.task")
            .setDelegate(delegate)
            .build()
        val options = FaceLandmarker.FaceLandmarkerOptions.builder()
            .setBaseOptions(base)
            .setRunningMode(RunningMode.LIVE_STREAM)
            .setNumFaces(1)
            .setMinFaceDetectionConfidence(0.3f)
            .setMinFacePresenceConfidence(0.3f)
            .setMinTrackingConfidence(0.4f)
            .setOutputFaceBlendshapes(true)
            .setOutputFacialTransformationMatrixes(true)
            .setResultListener { result: FaceLandmarkerResult, image: MPImage -> onResult(result, image) }
            .setErrorListener { e: RuntimeException -> Log.e(TAG, "landmarker", e) }
            .build()
        return FaceLandmarker.createFromOptions(context, options)
    }

    private fun start() {
        if (landmarker == null) {
            landmarker = try { createLandmarker(Delegate.GPU) }
            catch (e: Exception) { Log.w(TAG, "GPU delegate unavailable, using CPU", e); createLandmarker(Delegate.CPU) }
        }
        val future = ProcessCameraProvider.getInstance(context)
        future.addListener({
            val p = future.get()
            provider = p
            val preview = Preview.Builder().build().also { it.setSurfaceProvider(previewView.surfaceProvider) }
            val selector = ResolutionSelector.Builder()
                .setResolutionStrategy(ResolutionStrategy(Size(640, 480),
                    ResolutionStrategy.FALLBACK_RULE_CLOSEST_LOWER_THEN_HIGHER))
                .build()
            val analysis = ImageAnalysis.Builder()
                .setResolutionSelector(selector)
                .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)   // never queue old frames
                .setOutputImageFormat(ImageAnalysis.OUTPUT_IMAGE_FORMAT_RGBA_8888)
                .build()
            analysis.setAnalyzer(executor) { proxy -> analyze(proxy) }
            val camera = if (front) CameraSelector.DEFAULT_FRONT_CAMERA else CameraSelector.DEFAULT_BACK_CAMERA
            p.unbindAll()
            p.bindToLifecycle(owner, camera, preview, analysis)
        }, ContextCompat.getMainExecutor(context))
    }

    fun stop() {
        provider?.unbindAll()
    }

    fun dispose() {
        stop()
        executor.shutdown()
        landmarker?.close()
        landmarker = null
    }

    private fun analyze(proxy: ImageProxy) {
        val lm = landmarker
        if (lm == null) { proxy.close(); return }
        try {
            rotation = proxy.imageInfo.rotationDegrees
            val bitmap = proxy.toBitmap()
            var ts = SystemClock.uptimeMillis()
            if (ts <= lastTs) ts = lastTs + 1                 // MediaPipe needs increasing timestamps
            lastTs = ts
            val opts = ImageProcessingOptions.builder().setRotationDegrees(rotation).build()
            lm.detectAsync(BitmapImageBuilder(bitmap).build(), opts, ts)
        } catch (e: Exception) {
            Log.e(TAG, "analyze", e)
        } finally {
            proxy.close()
        }
    }

    private fun onResult(result: FaceLandmarkerResult, image: MPImage) {
        val lat = SystemClock.uptimeMillis() - result.timestampMs()
        val event = HashMap<String, Any>()
        event["lat"] = lat
        val faces = result.faceLandmarks()
        val shapes = result.faceBlendshapes()
        val mats = result.facialTransformationMatrixes()
        if (faces.isEmpty() || !shapes.isPresent || shapes.get().isEmpty()
            || !mats.isPresent || mats.get().isEmpty()) {
            event["face"] = false
        } else {
            event["face"] = true
            val bs = HashMap<String, Double>()
            for (c in shapes.get()[0]) bs[c.categoryName()] = c.score().toDouble()
            event["bs"] = bs
            event["m"] = DoubleArray(16) { mats.get()[0][it].toDouble() }
            val pts = faces[0]
            event["lm"] = DoubleArray(15) { k ->
                val p = pts[LANDMARKS[k / 3]]
                when (k % 3) { 0 -> p.x().toDouble(); 1 -> p.y().toDouble(); else -> p.z().toDouble() }
            }
            val upright = rotation % 180 == 0
            event["w"] = if (upright) image.width else image.height
            event["h"] = if (upright) image.height else image.width
        }
        main.post { sink?.success(event) }
    }
}

/** Shows the CameraX preview inside the Flutter UI. */
class PreviewFactory(private val tracker: FaceTracker) : PlatformViewFactory(StandardMessageCodec.INSTANCE) {
    override fun create(context: Context, viewId: Int, args: Any?): PlatformView {
        val view = tracker.previewView
        (view.parent as? ViewGroup)?.removeView(view)
        return object : PlatformView {
            override fun getView(): View = view
            override fun dispose() {}
        }
    }
}
