package ch.scany.usb

import org.json.JSONArray
import org.json.JSONObject

/** USB-Kennungen der unterstützten Geräte (Orbbec-Vendor-ID). */
object ScannerIds {
    const val VENDOR = 0x2BC5
    val names = mapOf(
        0x06DA to "CR-Scan Otter", 0x0C04 to "CR-Scan Otter Lite", 0x0C09 to "CR-Scan Otter",
        0x069C to "CR-Scan Ferret", 0x06A1 to "CR-Scan Ferret Pro", 0x06A8 to "CR-Scan Raptor",
    )
    fun name(pid: Int) = names[pid] ?: "Orbbec-Gerät %04X".format(pid)
}

/** Regler aus `info.controls`. */
data class ScannerControl(val key: String, val label: String, val value: Float, val min: Float, val max: Float, val step: Float, val def: Float) {
    val isSwitch get() = min == 0f && max == 1f && step >= 1f
}

data class ScannerInfo(
    val model: String,
    val serial: String = "",
    val firmware: String = "",
    val pid: Int = 0,
    val usb: String = "",
    val modes: List<String> = emptyList(),
    val streams: List<String> = emptyList(),
    val controls: List<ScannerControl> = emptyList(),
    val calibration: List<Pair<String, String>> = emptyList(),
    val imu: Boolean = false,
    val colorOk: Boolean = true,
    val ledOk: Boolean = false,
) {
    companion object {
        fun parse(o: JSONObject, fallbackPid: Int): ScannerInfo {
            val pid = o.optInt("pid", fallbackPid)
            val cal = o.optJSONObject("calibration")
            return ScannerInfo(
                model = o.optString("model").ifEmpty { ScannerIds.name(pid) }, serial = o.optString("serial"), firmware = o.optString("firmware"), pid = pid,
                usb = o.optString("usb"), modes = o.optJSONArray("modes").strings(), streams = o.optJSONArray("streams").strings(),
                controls = parseControls(o.optJSONArray("controls")),
                calibration = cal?.keys()?.asSequence()?.map { it to "${cal.opt(it)}" }?.toList() ?: emptyList(),
                imu = o.optBoolean("imu"), colorOk = o.optBoolean("colorOk", true), ledOk = o.optBoolean("ledOk"),
            )
        }

        fun parseControls(a: JSONArray?): List<ScannerControl> = a.objects().mapNotNull { c ->
            val key = c.optString("key").ifEmpty { return@mapNotNull null }
            val min = c.optDouble("min", 0.0).toFloat(); val max = c.optDouble("max", 1.0).toFloat()
            if (!(max > min)) return@mapNotNull null
            ScannerControl(key, c.optString("label").ifEmpty { key }, num(c, "value").coerceIn(min, max), min, max, c.optDouble("step", 0.0).toFloat(), num(c, "def").coerceIn(min, max))
        }

        /** Schalter dürfen als Zahl oder als Wahrheitswert kommen. */
        private fun num(o: JSONObject, k: String): Float = when (val v = o.opt(k)) { is Boolean -> if (v) 1f else 0f; is Number -> v.toFloat(); else -> 0f }
    }
}

/** Momentaufnahme aus `scannerStatus`. */
data class ScanStatus(
    val state: String = "connecting",
    val error: String = "",
    val fpsDepth: Float = 0f, val fpsColor: Float = 0f, val fpsIr: Float = 0f, val fpsTrack: Float = 0f,
    val dropped: Int = 0, val mbps: Float = 0f,
    val distance: Float = 0f, val distanceState: Int = 0, val rangeMin: Float = 0f, val rangeMax: Float = 0f,
    val tracking: String = "none", val trackHint: String = "", val fitness: Float = 0f,
    val keyframes: Int = 0, val frames: Int = 0, val points: Long = 0, val triangles: Long = 0,
    val size: List<Float> = listOf(0f, 0f, 0f), val voxel: Float = 0f, val markers: Int = 0,
    val irExposure: Float = -1f, val irGain: Float = -1f, val coverage: Float = 1f, val depthSource: String = "",
    /** Klartext des Kerns, warum gerade keine Tiefe entsteht (leer = nichts Besonderes). */
    val depthHint: String = "",
    val buttons: List<Pair<Int, Long>> = emptyList(),
    val memoryMb: Float = 0f, val usbErrors: Int = 0, val warnings: List<String> = emptyList(),
) {
    companion object {
        fun parse(s: String): ScanStatus {
            val o = JSONObject(s); val z = o.optJSONArray("size")
            fun f(k: String, d: Double = 0.0) = o.optDouble(k, d).let { if (it.isFinite()) it.toFloat() else d.toFloat() }
            return ScanStatus(
                state = o.optString("state", "connecting"), error = if (o.isNull("error")) "" else o.optString("error"),
                fpsDepth = f("fpsDepth"), fpsColor = f("fpsColor"), fpsIr = f("fpsIr"), fpsTrack = f("fpsTrack"),
                dropped = o.optInt("dropped"), mbps = f("mbps"),
                distance = f("distance"), distanceState = o.optInt("distanceState"), rangeMin = f("rangeMin"), rangeMax = f("rangeMax"),
                tracking = o.optString("tracking", "none"), trackHint = if (o.isNull("trackHint")) "" else o.optString("trackHint"), fitness = f("fitness"),
                keyframes = o.optInt("keyframes"), frames = o.optInt("frames"), points = o.optLong("points"), triangles = o.optLong("triangles"),
                size = if (z != null && z.length() == 3) List(3) { z.optDouble(it, 0.0).toFloat() } else listOf(0f, 0f, 0f),
                voxel = f("voxel"), markers = o.optInt("markers"), irExposure = f("irExposure", -1.0), irGain = f("irGain", -1.0), coverage = f("coverage", 1.0), depthSource = o.optString("depthSource"),
                depthHint = if (o.isNull("depthHint")) "" else o.optString("depthHint"),
                buttons = o.optJSONArray("buttons").objects().map { it.optInt("code") to it.optLong("seq") },
                memoryMb = f("memoryMb"), usbErrors = o.optInt("usbErrors"), warnings = o.optJSONArray("warnings").strings(),
            )
        }
    }
}

/** Erkennt neue Tastendrücke am Scanner; die erste Abfrage legt nur den Ausgangsstand fest. */
class ButtonTracker {
    private val last = HashMap<Int, Long>()
    private var primed = false
    fun update(buttons: List<Pair<Int, Long>>): List<Int> {
        val out = ArrayList<Int>()
        for ((code, seq) in buttons.sortedBy { it.second }) {
            val old = last[code]
            if (primed && (old == null || seq > old)) out += code
            last[code] = seq
        }
        primed = true
        return out
    }
    fun reset() { last.clear(); primed = false }
}

/**
 * Was Android am USB-Anschluss meldet. [scannerListed] = ein Scanner steht in der Geräteliste; [others] = übrige Geräte (z. B. ein Hub);
 * [stuck] = ein Schritt der Anmeldung kehrt seit längerem nicht zurück ([stuckStep]).
 */
data class UsbPresence(val scannerListed: Boolean = false, val others: List<String> = emptyList(), val stuck: Boolean = false, val stuckStep: String = "")

sealed interface ConnectionState {
    data object NoDevice : ConnectionState
    data class NeedCameraPermission(val device: String) : ConnectionState
    data class NeedUsbPermission(val device: String, val denied: Boolean = false) : ConnectionState
    /** [attempt] > 1: Der erste Versuch schlug fehl, Scany versucht es selbst erneut. */
    data class Connecting(val device: String, val attempt: Int = 1) : ConnectionState
    data class Connected(val handle: Long, val info: ScannerInfo) : ConnectionState
    /** Verbindung weg; [scanning] = ein laufender Scan wartet auf das Gerät, [switching] = erwarteter Neustart nach dem Umschalten der Betriebsart. */
    data class Lost(val device: String, val scanning: Boolean, val secondsLeft: Int, val switching: Boolean = false) : ConnectionState
    data class Error(val message: String) : ConnectionState
}

internal fun JSONArray?.strings(): List<String> = if (this == null) emptyList() else (0 until length()).map { opt(it).toString() }
internal fun JSONArray?.objects(): List<JSONObject> = if (this == null) emptyList() else (0 until length()).mapNotNull { optJSONObject(it) }
