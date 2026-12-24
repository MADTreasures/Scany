package ch.scany.core

import android.graphics.Bitmap
import org.json.JSONObject

/** Fehler aus dem nativen Kern; [message] ist deutsch und für den Benutzer bestimmt. */
class NativeException(message: String) : RuntimeException(message)
class CancelledException : RuntimeException("Abgebrochen")

/** Rückgabe false bricht den laufenden Vorgang ab. Wird im Arbeits-Thread aufgerufen. */
fun interface ProgressListener { fun onProgress(fraction: Float, stage: String): Boolean }

/** Direkte Schnittstelle zum C++-Kern (core/jni). Vertrag: docs/NATIVE_API.md */
object Native {
    init { System.loadLibrary("scany_jni") }

    // Dokumente (Netz/Punktwolke + Bearbeitung)
    external fun docCreate(): Long
    external fun docFree(doc: Long)
    external fun docRun(doc: Long, op: String, args: String, progress: ProgressListener?): String
    external fun docAlign(src: Long, dst: Long, args: String, progress: ProgressListener?): String
    external fun docMerge(docs: LongArray, args: String, progress: ProgressListener?): Long

    // 3D-Ansicht (GL-Aufrufe nur im GL-Thread: viewerInit/viewerResize/viewerDraw)
    external fun viewerCreate(): Long
    external fun viewerFree(viewer: Long)
    external fun viewerInit(viewer: Long)
    external fun viewerResize(viewer: Long, w: Int, h: Int)
    external fun viewerDraw(viewer: Long): Boolean
    external fun viewerScene(viewer: Long, docs: LongArray, poses: FloatArray, flags: IntArray, colors: IntArray)
    external fun viewerScanner(viewer: Long, scanner: Long)
    external fun viewerCommand(viewer: Long, cmd: String, args: String): String
    external fun viewerGesture(viewer: Long, type: Int, dx: Float, dy: Float, scale: Float, fx: Float, fy: Float)

    // Scanner
    external fun scannerOpen(fd: Int, rawDescriptors: ByteArray, args: String): Long
    external fun scannerClose(scanner: Long)
    external fun scannerCommand(scanner: Long, cmd: String, args: String): String
    external fun scannerStatus(scanner: Long): String
    external fun scannerPreview(scanner: Long, kind: Int, bitmap: Bitmap): Int

    external fun logSince(no: Long): Array<String>
    /** Wie [logSince]; das erste Element ist die nächste laufende Nummer. */
    external fun logDrain(no: Long): Array<String>
    external fun logClear()
    external fun version(): String
}

/** Komfort-Hülle um ein natives Dokument. Alle run-Aufrufe blockieren -> aus Dispatchers.Default aufrufen. */
class Doc(val handle: Long = Native.docCreate()) : AutoCloseable {
    @Volatile private var closed = false
    fun run(op: String, args: JSONObject = JSONObject(), progress: ProgressListener? = null): JSONObject =
        JSONObject(Native.docRun(handle, op, args.toString(), progress).ifEmpty { "{}" })
    override fun close() { if (!closed) { closed = true; Native.docFree(handle) } }
}

fun json(vararg p: Pair<String, Any?>): JSONObject = JSONObject().apply { p.forEach { (k, v) -> if (v != null) put(k, v) } }
