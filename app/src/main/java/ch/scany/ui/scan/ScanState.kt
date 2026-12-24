package ch.scany.ui.scan

import androidx.compose.runtime.mutableStateOf
import androidx.compose.ui.graphics.ImageBitmap
import ch.scany.data.ScanConfig
import ch.scany.ui.components.fmt
import ch.scany.usb.ConnectionState
import ch.scany.usb.PowerState
import ch.scany.usb.ScanStatus
import ch.scany.usb.ScannerControl
import ch.scany.usb.UsbPresence

enum class ScanPhase { NoScanner, Connecting, Preview, Scanning, Paused, DeviceLost, Finishing, Error }

enum class PreviewKind(val label: String) { Color("Farbe"), Infrared("Infrarot"), Depth("Tiefe") }

/** Aktuelle Vorschaubilder; wird nur in der Zeichenphase gelesen, damit 15 Bilder/s keine Neuzusammensetzung auslösen. */
class PreviewFrames { val images = PreviewKind.entries.associateWith { mutableStateOf<ImageBitmap?>(null) } }

data class ScanUiState(
    val connection: ConnectionState = ConnectionState.NoDevice,
    val status: ScanStatus = ScanStatus(),
    val config: ScanConfig = ScanConfig(),
    val power: PowerState = PowerState(),
    val controls: List<ScannerControl> = emptyList(),
    /** Eine Aufzeichnung ist begonnen (läuft oder pausiert). */
    val recording: Boolean = false,
    val finishing: Boolean = false,
    val follow: Boolean = true,
    val message: String? = null,
    val fault: String? = null,
    val usb: UsbPresence = UsbPresence(),
) {
    val phase: ScanPhase get() = when {
        finishing -> ScanPhase.Finishing
        connection is ConnectionState.Lost || (recording && connection !is ConnectionState.Connected) -> ScanPhase.DeviceLost
        connection is ConnectionState.Connecting -> ScanPhase.Connecting
        connection is ConnectionState.Error -> ScanPhase.Error
        connection !is ConnectionState.Connected -> ScanPhase.NoScanner
        status.state == "error" || fault != null -> ScanPhase.Error
        status.state == "scanning" -> ScanPhase.Scanning
        status.state == "paused" -> ScanPhase.Paused
        status.state == "lost" -> ScanPhase.DeviceLost
        recording -> ScanPhase.Paused
        status.state == "preview" -> ScanPhase.Preview
        else -> ScanPhase.Connecting
    }
}

class ScanActions(
    val back: () -> Unit = {},
    val toggle: () -> Unit = {},
    val finish: () -> Unit = {},
    val discard: () -> Unit = {},
    val rewind: () -> Unit = {},
    val setControl: (String, Float) -> Unit = { _, _ -> },
    val resetControls: () -> Unit = {},
    val setFollow: (Boolean) -> Unit = {},
    val connect: () -> Unit = {},
    val requestCamera: () -> Unit = {},
    val help: () -> Unit = {},
    val restartPreview: () -> Unit = {},
    val restartApp: () -> Unit = {},
    val messageShown: () -> Unit = {},
)

enum class Tone { Neutral, Good, Warn, Bad }
data class Guidance(val title: String, val text: String, val tone: Tone)

/** Wichtigste Anweisung für den Benutzer; immer nur eine, nach Dringlichkeit. */
fun guidance(s: ScanUiState): Guidance? {
    val st = s.status
    fun range() = if (st.rangeMax > st.rangeMin && st.rangeMin > 0) " Optimal sind ${fmt(st.rangeMin.toDouble(), 0)}–${fmt(st.rangeMax.toDouble(), 0)} mm." else ""
    val near = when (st.distanceState) {
        -2 -> Guidance("Viel zu nah", "Scanner vom Objekt wegbewegen.${range()}", Tone.Bad)
        2 -> Guidance("Zu weit weg", "Näher an das Objekt herangehen.${range()}", Tone.Bad)
        else -> null
    }
    val slightly = when (st.distanceState) {
        -1 -> Guidance("Etwas zu nah", "Ein wenig zurückgehen.${range()}", Tone.Warn)
        1 -> Guidance("Etwas zu weit", "Ein wenig näher herangehen.${range()}", Tone.Warn)
        else -> null
    }
    val noDepth = st.coverage < .04f
    // Der Kern weiss genauer, warum keine Tiefe entsteht (zu nah für die gewählte Objektgrösse, Muster nicht auswertbar …)
    val hint = st.depthHint.takeIf { it.isNotBlank() }?.let { h ->
        val title = when { h.startsWith("Zu nah") -> "Zu nah"; h.startsWith("Zu weit") -> "Zu weit weg"; h.startsWith("Kein Objekt") -> "Kein Objekt im Messbereich"; else -> "Keine Tiefe" }
        Guidance(title, h, if (h.startsWith("Kein Objekt")) Tone.Warn else Tone.Bad)
    }
    return when (s.phase) {
        ScanPhase.Preview -> hint ?: near ?: when {
            noDepth -> Guidance("Kein Objekt im Messbereich", "Scanner auf das Objekt richten.${range()}", Tone.Warn)
            slightly != null -> slightly
            else -> Guidance("Bereit", "Abstand passt. Mit Start beginnen – am Bildschirm oder mit der Taste am Scanner.", Tone.Good)
        }
        ScanPhase.Scanning -> when {
            st.tracking == "lost" -> Guidance("Position verloren", "Zurück zu einer bereits gescannten Stelle bewegen und kurz ruhig halten.", Tone.Bad)
            near != null -> near
            st.tracking == "weak" -> Guidance("Erfassung unsicher", st.trackHint.ifEmpty { "Langsamer bewegen und eine Stelle mit mehr Form ins Bild nehmen." }, Tone.Warn)
            slightly != null -> slightly
            st.tracking == "good" -> Guidance("Gute Erfassung", st.trackHint.ifEmpty { "Gleichmässig um das Objekt herumbewegen." }, Tone.Good)
            else -> Guidance("Erfassung startet", "Scanner ruhig auf das Objekt richten.", Tone.Neutral)
        }
        ScanPhase.Paused -> Guidance("Pausiert", "Zum Fortsetzen auf eine bereits gescannte Stelle richten und Start drücken.", Tone.Neutral)
        else -> null
    }
}

/** Hinweise aus Kern und App, die nicht schon in [guidance] stehen. */
fun scanWarnings(s: ScanUiState): List<String> = buildList {
    addAll(s.status.warnings)
    if (s.phase == ScanPhase.Scanning || s.phase == ScanPhase.Preview) {
        if (s.status.usbErrors > 50) add("USB-Übertragung gestört (${s.status.usbErrors} Fehler) – Kabel und Hub prüfen")
        if (s.power.hot) add("Handy ist ${if (s.power.thermalStatus >= 3) "heiss" else "warm"} – die Bildrate kann sinken")
        if (s.power.level in 1..14 && !s.power.external) add("Akku bei ${s.power.level} % – Netzteil am Hub anschliessen")
    }
}.distinct()

/** Position der Abstandsmarke 0 (nah) … 1 (weit); das mittlere Drittel ist der optimale Bereich. */
fun distanceFraction(d: Float, min: Float, max: Float): Float? {
    if (d <= 0f || max <= min) return null
    return ((d - min) / (max - min) * .4f + .3f).coerceIn(0f, 1f)
}
