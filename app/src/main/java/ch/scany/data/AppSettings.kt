package ch.scany.data

import android.content.Context
import android.content.SharedPreferences
import ch.scany.core.json
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import org.json.JSONObject

/** Aufnahme-Einstellungen; Schlüsselwörter entsprechen docs/NATIVE_API.md → `configure`. */
data class ScanConfig(
    val mode: String = "object",
    val size: String = "medium",
    val track: String = "geometry",
    val accuracy: String = "fast",
    val color: Boolean = true,
    val turntable: Boolean = false,
    val removeBase: Boolean = false,
    /** mm, 0 = automatisch */
    val voxel: Float = 0f,
    val depthSource: String = "auto",
    /** 0 = automatisch: 30 mit externer Stromversorgung, sonst 15 */
    val fps: Int = 0,
    /** Spiegelung der Tiefenbilder: "auto", "on", "off" (eigener Befehl `mirror`) */
    val mirror: String = "auto",
) {
    fun effectiveFps(externalPower: Boolean) = if (fps != 0) fps else if (externalPower) 30 else 15

    fun toNative(externalPower: Boolean): JSONObject = json(
        "mode" to mode, "size" to size, "track" to track, "accuracy" to accuracy, "voxel" to voxel.toDouble(),
        "depthSource" to depthSource, "fps" to effectiveFps(externalPower), "color" to color,
        "turntable" to turntable, "removeBase" to removeBase,
    )

    fun toJson(): JSONObject = json(
        "mode" to mode, "size" to size, "track" to track, "accuracy" to accuracy, "color" to color, "turntable" to turntable,
        "removeBase" to removeBase, "voxel" to voxel.toDouble(), "depthSource" to depthSource, "fps" to fps, "mirror" to mirror,
    )

    companion object {
        fun fromJson(o: JSONObject): ScanConfig {
            val d = ScanConfig()
            return ScanConfig(
                o.optString("mode", d.mode), o.optString("size", d.size), o.optString("track", d.track), o.optString("accuracy", d.accuracy),
                o.optBoolean("color", d.color), o.optBoolean("turntable", d.turntable), o.optBoolean("removeBase", d.removeBase),
                o.optDouble("voxel", 0.0).toFloat(), o.optString("depthSource", d.depthSource), o.optInt("fps", d.fps), o.optString("mirror", d.mirror),
            )
        }
    }
}

data class AppPrefs(
    val haptics: Boolean = true,
    val sounds: Boolean = true,
    val followScanner: Boolean = true,
    val rewindFrames: Int = 15,
    val powerHintDismissed: Boolean = false,
)

class AppSettings(context: Context) {
    private val sp: SharedPreferences = context.getSharedPreferences("scany", Context.MODE_PRIVATE)
    private val _prefs = MutableStateFlow(read())
    val prefs: StateFlow<AppPrefs> = _prefs.asStateFlow()
    private val _scan = MutableStateFlow(runCatching { ScanConfig.fromJson(JSONObject(sp.getString("scan", "{}")!!)) }.getOrDefault(ScanConfig()))
    val scan: StateFlow<ScanConfig> = _scan.asStateFlow()

    private fun read() = AppPrefs().let { d ->
        AppPrefs(
            sp.getBoolean("haptics", d.haptics), sp.getBoolean("sounds", d.sounds), 
            sp.getBoolean("follow", d.followScanner), sp.getInt("rewind", d.rewindFrames), sp.getBoolean("powerHint", d.powerHintDismissed),
        )
    }

    fun update(f: (AppPrefs) -> AppPrefs) {
        val p = f(_prefs.value); _prefs.value = p
        sp.edit().putBoolean("haptics", p.haptics).putBoolean("sounds", p.sounds)
            .putBoolean("follow", p.followScanner).putInt("rewind", p.rewindFrames).putBoolean("powerHint", p.powerHintDismissed).apply()
    }

    fun updateScan(c: ScanConfig) { _scan.value = c; sp.edit().putString("scan", c.toJson().toString()).apply() }
}
