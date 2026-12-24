package ch.scany.core

import android.content.Context
import android.opengl.GLSurfaceView
import android.view.MotionEvent
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.remember
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalInspectionMode
import androidx.compose.ui.viewinterop.AndroidView
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.compose.LocalLifecycleOwner
import kotlinx.coroutines.delay
import org.json.JSONObject
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10
import kotlin.math.hypot

/** Ein Eintrag der Szene: Dokument + Lage (Zeilen-weise 4x4-Matrix) + Anzeigeoptionen. */
class SceneItem(val doc: Long, val pose: FloatArray = IDENTITY, val visible: Boolean = true, val active: Boolean = false, val color: Int = 0) {
    companion object { val IDENTITY = floatArrayOf(1f, 0f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 0f, 1f) }
}

/** Steuerung der nativen 3D-Ansicht. Lebt im ViewModel; überdauert Drehungen des Bildschirms. */
class ViewerController : AutoCloseable {
    val handle: Long = Native.viewerCreate()
    internal var requestRender: () -> Unit = {}

    /** Einfacher Tipp (Pixelkoordinaten der Ansicht). */
    var onTap: ((Float, Float) -> Unit)? = null
    var onLongPress: ((Float, Float) -> Unit)? = null
    /** Wenn gesetzt, gehen Ein-Finger-Bewegungen hierhin (Lasso/Pinsel) statt an die Kamera. phase: 0 Start, 1 Bewegung, 2 Ende, 3 Abbruch */
    var onDraw: ((phase: Int, x: Float, y: Float) -> Unit)? = null
    /** Kamera wurde bewegt -> Beschriftungen neu projizieren. */
    var onCameraChanged: (() -> Unit)? = null

    fun setScene(items: List<SceneItem>) {
        Native.viewerScene(handle, LongArray(items.size) { items[it].doc },
            FloatArray(16 * items.size) { items[it / 16].pose[it % 16] },
            IntArray(items.size) { (if (items[it].visible) 1 else 0) or (if (items[it].active) 2 else 0) },
            IntArray(items.size) { items[it].color })
        requestRender()
    }
    fun attachScanner(scanner: Long) { Native.viewerScanner(handle, scanner); requestRender() }
    fun command(cmd: String, args: JSONObject = JSONObject()): JSONObject {
        val r = Native.viewerCommand(handle, cmd, args.toString())
        requestRender()
        return JSONObject(r.ifEmpty { "{}" })
    }
    fun invalidate() = requestRender()
    override fun close() = Native.viewerFree(handle)
}

private class NativeGLView(ctx: Context, val c: ViewerController) : GLSurfaceView(ctx), GLSurfaceView.Renderer {
    private var lastX = 0f; private var lastY = 0f; private var lastDist = 0f
    private var downX = 0f; private var downY = 0f; private var downT = 0L
    private var moved = false; private var multi = false; private var drawing = false
    private val slop = 8 * resources.displayMetrics.density
    private val longPress = Runnable {
        if (!moved && !multi && !drawing) { moved = true; c.onLongPress?.invoke(downX, downY) }
    }

    init {
        setEGLContextClientVersion(3)
        setEGLConfigChooser { egl, d ->
            // 4x MSAA wenn möglich, sonst ohne
            fun pick(samples: Int): EGLConfig? {
                val a = intArrayOf(0x3040, 0x40, 0x3024, 8, 0x3023, 8, 0x3022, 8, 0x3021, 8, 0x3025, 24, 0x3032, if (samples > 0) 1 else 0, 0x3031, samples, 0x3038)
                val out = arrayOfNulls<EGLConfig>(1); val n = IntArray(1)
                return if (egl.eglChooseConfig(d, a, out, 1, n) && n[0] > 0) out[0] else null
            }
            pick(4) ?: pick(0) ?: throw IllegalStateException("Keine passende OpenGL-Konfiguration")
        }
        preserveEGLContextOnPause = true
        setRenderer(this)
        renderMode = RENDERMODE_WHEN_DIRTY
    }
    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) = Native.viewerInit(c.handle)
    override fun onSurfaceChanged(gl: GL10?, w: Int, h: Int) = Native.viewerResize(c.handle, w, h)
    override fun onDrawFrame(gl: GL10?) { if (Native.viewerDraw(c.handle)) requestRender() }

    private fun gesture(type: Int, dx: Float, dy: Float, s: Float, fx: Float, fy: Float) {
        Native.viewerGesture(c.handle, type, dx, dy, s, fx, fy)
        requestRender(); c.onCameraChanged?.invoke()
    }
    override fun onTouchEvent(e: MotionEvent): Boolean {
        when (e.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                parent?.requestDisallowInterceptTouchEvent(true)
                downX = e.x; downY = e.y; lastX = e.x; lastY = e.y; downT = e.eventTime
                moved = false; multi = false
                drawing = c.onDraw != null
                if (drawing) c.onDraw?.invoke(0, e.x, e.y) else postDelayed(longPress, 450)
            }
            MotionEvent.ACTION_POINTER_DOWN -> {
                removeCallbacks(longPress)
                if (drawing) { drawing = false; c.onDraw?.invoke(3, e.x, e.y) }
                multi = true
                lastX = (e.getX(0) + e.getX(1)) / 2; lastY = (e.getY(0) + e.getY(1)) / 2
                lastDist = hypot(e.getX(0) - e.getX(1), e.getY(0) - e.getY(1))
            }
            MotionEvent.ACTION_MOVE -> {
                if (multi && e.pointerCount >= 2) {
                    val x = (e.getX(0) + e.getX(1)) / 2; val y = (e.getY(0) + e.getY(1)) / 2
                    val d = hypot(e.getX(0) - e.getX(1), e.getY(0) - e.getY(1))
                    gesture(1, x - lastX, y - lastY, if (lastDist > 1) d / lastDist else 1f, x, y)
                    lastX = x; lastY = y; lastDist = d
                } else if (drawing) {
                    for (i in 0 until e.historySize) c.onDraw?.invoke(1, e.getHistoricalX(i), e.getHistoricalY(i))
                    c.onDraw?.invoke(1, e.x, e.y)
                } else if (!multi) {
                    if (!moved && hypot(e.x - downX, e.y - downY) > slop) { moved = true; removeCallbacks(longPress); lastX = e.x; lastY = e.y }
                    if (moved) { gesture(0, e.x - lastX, e.y - lastY, 1f, e.x, e.y); lastX = e.x; lastY = e.y }
                }
            }
            MotionEvent.ACTION_UP -> {
                removeCallbacks(longPress)
                if (drawing) c.onDraw?.invoke(2, e.x, e.y)
                else if (!multi && !moved && e.eventTime - downT < 400) { c.onTap?.invoke(e.x, e.y); performClick() }
                drawing = false
            }
            MotionEvent.ACTION_CANCEL -> { removeCallbacks(longPress); if (drawing) c.onDraw?.invoke(3, e.x, e.y); drawing = false }
        }
        return true
    }
    override fun performClick(): Boolean { super.performClick(); return true }
}

/** 3D-Ansicht als Composable. [continuous] = laufend neu zeichnen (während des Scannens, 30-mal je Sekunde). */
@Composable
fun Viewer3D(controller: ViewerController, modifier: Modifier = Modifier, continuous: Boolean = false) {
    if (LocalInspectionMode.current) return
    val owner = LocalLifecycleOwner.current
    val holder = remember { arrayOfNulls<GLSurfaceView>(1) }
    AndroidView(modifier = modifier, factory = { ctx ->
        NativeGLView(ctx, controller).also { v -> holder[0] = v; controller.requestRender = { v.requestRender() } }
    }, update = { it.renderMode = GLSurfaceView.RENDERMODE_WHEN_DIRTY })
    // Während des Scannens 30-mal je Sekunde neu zeichnen – mehr liefern die Kameras nicht. Dauerzeichnen mit der vollen
    // Bildwiederholrate des Displays (bis 120 Hz) kostet nur Strom und heizt das Handy auf.
    if (continuous) LaunchedEffect(controller) { while (true) { controller.invalidate(); delay(33) } }
    DisposableEffect(owner) {
        val o = LifecycleEventObserver { _, ev ->
            if (ev == Lifecycle.Event.ON_RESUME) holder[0]?.onResume() else if (ev == Lifecycle.Event.ON_PAUSE) holder[0]?.onPause()
        }
        owner.lifecycle.addObserver(o)
        onDispose { owner.lifecycle.removeObserver(o); controller.requestRender = {} }
    }
}
