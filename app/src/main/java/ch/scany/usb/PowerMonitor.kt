package ch.scany.usb

import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.os.BatteryManager
import android.os.Build
import android.os.PowerManager
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlin.math.abs

data class PowerState(
    val external: Boolean = false,
    val charging: Boolean = false,
    /** Strom kommt über das Kabel am USB-Anschluss (nicht kabellos). */
    val wired: Boolean = false,
    val source: String = "Akku",
    val level: Int = -1,
    /** positiv = Akku wird geladen; null = nicht verfügbar */
    val currentMa: Int? = null,
    val temperature: Float? = null,
    val thermalStatus: Int = 0,
) {
    val hot get() = thermalStatus >= PowerManager.THERMAL_STATUS_MODERATE
    val thermalText get() = when (thermalStatus) {
        0 -> "Normal"
        1 -> "Leicht erhöht"
        2 -> "Warm"
        3 -> "Heiss – Leistung wird gedrosselt"
        4 -> "Kritisch heiss"
        else -> "Notabschaltung droht"
    }
}

/** Beobachtet Akku, Ladequelle und Wärmezustand. */
class PowerMonitor(private val context: Context) {
    private val battery = context.getSystemService(BatteryManager::class.java)
    private val power = context.getSystemService(PowerManager::class.java)
    private val _state = MutableStateFlow(PowerState())
    val state: StateFlow<PowerState> = _state.asStateFlow()

    private val receiver = object : BroadcastReceiver() { override fun onReceive(c: Context, i: Intent) = apply(i) }

    init {
        context.registerReceiver(receiver, IntentFilter(Intent.ACTION_BATTERY_CHANGED))?.let(::apply)
        if (Build.VERSION.SDK_INT >= 29) runCatching {
            _state.value = _state.value.copy(thermalStatus = power?.currentThermalStatus ?: 0)
            power?.addThermalStatusListener(context.mainExecutor) { s -> _state.value = _state.value.copy(thermalStatus = s) }
        }
    }

    private var lastPlugged = -1
    @Synchronized private fun apply(i: Intent) {
        val plugged = i.getIntExtra(BatteryManager.EXTRA_PLUGGED, 0)
        if (plugged != lastPlugged) {   // fürs Diagnosepaket: Wann lag Strom am Anschluss an?
            lastPlugged = plugged
            AppLog.add("Stromquelle: " + when (plugged) { 0 -> "Akku (kein Ladestrom)"; BatteryManager.BATTERY_PLUGGED_WIRELESS -> "kabelloses Laden"; BatteryManager.BATTERY_PLUGGED_USB -> "Ladestrom über USB"; else -> "Netzteil / PD" } +
                ", Akku ${i.getIntExtra(BatteryManager.EXTRA_LEVEL, -1)} %")
        }
        val status = i.getIntExtra(BatteryManager.EXTRA_STATUS, -1)
        val level = i.getIntExtra(BatteryManager.EXTRA_LEVEL, -1); val scale = i.getIntExtra(BatteryManager.EXTRA_SCALE, 100)
        _state.value = _state.value.copy(
            external = plugged != 0,
            wired = plugged != 0 && plugged != BatteryManager.BATTERY_PLUGGED_WIRELESS,
            charging = status == BatteryManager.BATTERY_STATUS_CHARGING || status == BatteryManager.BATTERY_STATUS_FULL,
            source = when (plugged) { 0 -> "Akku"; BatteryManager.BATTERY_PLUGGED_WIRELESS -> "Kabelloses Laden"; BatteryManager.BATTERY_PLUGGED_USB -> "USB"; else -> "Netzteil / PD" },
            level = if (level >= 0 && scale > 0) level * 100 / scale else -1,
            currentMa = current(plugged != 0 && status != BatteryManager.BATTERY_STATUS_DISCHARGING),
            temperature = i.getIntExtra(BatteryManager.EXTRA_TEMPERATURE, Int.MIN_VALUE).takeIf { it != Int.MIN_VALUE }?.let { it / 10f },
        )
    }

    /** Einheit und Vorzeichen sind je nach Hersteller verschieden (Samsung meldet teils mA statt µA). */
    private fun current(charging: Boolean): Int? {
        val v = runCatching { battery?.getIntProperty(BatteryManager.BATTERY_PROPERTY_CURRENT_NOW) }.getOrNull() ?: return null
        if (v == Int.MIN_VALUE || v == 0) return null
        val ma = if (abs(v) > 20_000) abs(v) / 1000 else abs(v)
        return if (charging) ma else -ma
    }

    fun refresh() { context.registerReceiver(null, IntentFilter(Intent.ACTION_BATTERY_CHANGED))?.let(::apply) }
}
