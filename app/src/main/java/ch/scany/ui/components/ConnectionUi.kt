package ch.scany.ui.components

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.ArrowBack
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.*
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.unit.dp
import ch.scany.ui.theme.ScanyColors
import ch.scany.usb.ConnectionState
import ch.scany.usb.PowerState
import ch.scany.usb.UsbPresence

/** Rundes, getöntes Symbolfeld. */
@Composable
fun IconBadge(icon: ImageVector, color: Color, modifier: Modifier = Modifier, size: Int = 48) =
    Box(modifier.size(size.dp).clip(CircleShape).background(color.copy(alpha = .16f)), contentAlignment = Alignment.Center) {
        Icon(icon, null, Modifier.size((size * .52f).dp), tint = color)
    }

/** Titel, Erklärung und empfohlene Aktion zu einem Verbindungszustand – eine Quelle für alle Bildschirme. */
data class ConnectionText(val title: String, val text: String, val icon: ImageVector, val color: Color, val action: Action = Action.NONE, val busy: Boolean = false) {
    enum class Action(val label: String) { NONE(""), HELP("Anleitung öffnen"), CAMERA("Berechtigung erteilen"), USB("Zugriff erlauben"), RETRY("Erneut versuchen"), RESTART("Scany neu starten") }
}

/** Ohne Scanner: sagen, was das Handy am Anschluss tatsächlich meldet – daran entscheidet sich, wo zu suchen ist. */
private fun noDevice(power: PowerState, usb: UsbPresence): ConnectionText = when {
    usb.others.isNotEmpty() -> ConnectionText("Scanner meldet sich nicht an",
        "Das Handy sieht am Anschluss: ${usb.others.joinToString()}. Der Scanner fehlt. Leuchtet er? Dann sein Kabel an beiden Enden neu einstecken – sonst bekommt er keinen Strom.",
        Icons.Rounded.UsbOff, ScanyColors.warn, ConnectionText.Action.HELP)
    power.wired -> ConnectionText("Handy lädt – kein Scanner am Anschluss",
        "Das Handy meldet Ladestrom, aber kein Gerät. Mit dem Y-Kabel des Scanners: alles abziehen, zuerst Scanner und Handy verbinden, das Netzteil erst danach. Am Hub: Kabel des Scanners neu einstecken.",
        Icons.Rounded.UsbOff, ScanyColors.textDim, ConnectionText.Action.HELP)
    else -> ConnectionText("Kein Scanner am Anschluss",
        "Das Handy meldet kein USB-Gerät. Stecker ziehen, drei Sekunden warten, fest einstecken – Scany prüft den Anschluss laufend und verbindet sich von selbst.",
        Icons.Rounded.UsbOff, ScanyColors.textDim, ConnectionText.Action.HELP)
}

fun describe(c: ConnectionState, power: PowerState, usb: UsbPresence = UsbPresence()): ConnectionText = if (usb.stuck) ConnectionText("Anmeldung reagiert nicht",
    "Der Schritt «${usb.stuckStep}» kommt nicht zum Ende. Ein Neustart von Scany behebt das; der Scanner kann eingesteckt bleiben.", Icons.Rounded.ErrorOutline, ScanyColors.error, ConnectionText.Action.RESTART)
else when (c) {
    ConnectionState.NoDevice -> noDevice(power, usb)
    is ConnectionState.NeedCameraPermission -> ConnectionText("${c.device} erkannt",
        "Der Scanner meldet sich als USB-Kamera an. Android gibt ihn deshalb nur mit der Kamera-Berechtigung frei. Die Kamera des Handys verwendet Scany nicht.",
        Icons.Rounded.VideocamOff, ScanyColors.warn, ConnectionText.Action.CAMERA)
    is ConnectionState.NeedUsbPermission -> ConnectionText("${c.device} erkannt",
        if (c.denied) "Der USB-Zugriff wurde abgelehnt. Bitte erneut erlauben und prüfen, ob in den Schnelleinstellungen der Kamerazugriff eingeschaltet ist."
        else "Bitte den USB-Zugriff im Dialog von Android bestätigen. Mit «Immer mit Scany öffnen» entfällt die Nachfrage beim nächsten Mal.",
        Icons.Rounded.Lock, ScanyColors.warn, ConnectionText.Action.USB)
    is ConnectionState.Connecting -> if (c.attempt > 1) ConnectionText("${c.device} wird verbunden … (Versuch ${c.attempt})",
        "Der Scanner hat noch nicht geantwortet. Scany versucht es selbst erneut; bitte eingesteckt lassen.", Icons.Rounded.Usb, ScanyColors.info, busy = true)
    else ConnectionText("${c.device} wird verbunden …", "Kameras und Kalibrierdaten werden geladen. Das dauert einige Sekunden.", Icons.Rounded.Usb, ScanyColors.info, busy = true)
    is ConnectionState.Connected -> ConnectionText(c.info.model, listOfNotNull(
        c.info.serial.takeIf { it.isNotBlank() }?.let { "Seriennummer $it" }, c.info.firmware.takeIf { it.isNotBlank() }?.let { "Firmware $it" }).joinToString("\n").ifEmpty { "Verbunden" },
        Icons.Rounded.Sensors, ScanyColors.ok)
    is ConnectionState.Lost -> {
        val why = if (power.external) "Bitte Kabel und Stecker prüfen." else "Wahrscheinlich ist die Versorgungsspannung eingebrochen: Der Scanner braucht kurzzeitig bis zu 2,7 A. Ein aktiver USB-C-Hub mit Netzteil oder Powerbank (ab 30 W) behebt das."
        if (c.switching && c.secondsLeft > 0) ConnectionText("Scanner startet neu …", "Er wechselt die Betriebsart und meldet sich in 3–6 Sekunden wieder an. Bitte nicht ausstecken.", Icons.Rounded.Usb, ScanyColors.info, busy = true)
        else if (c.secondsLeft > 0) ConnectionText("Verbindung wird wiederhergestellt …", (if (c.scanning) "Der Scan bleibt erhalten. " else "Der Scanner meldet sich neu an. ") + why, Icons.Rounded.UsbOff, ScanyColors.warn, busy = true)
        else ConnectionText("Scanner nicht erreichbar", (if (c.scanning) "Der bisherige Scan ist gesichert. Scanner neu einstecken, um weiterzuscannen, oder jetzt fertigstellen. " else "") + why, Icons.Rounded.UsbOff, ScanyColors.error, ConnectionText.Action.HELP)
    }
    is ConnectionState.Error -> ConnectionText("Verbindung fehlgeschlagen", c.message, Icons.Rounded.ErrorOutline, ScanyColors.error, ConnectionText.Action.RETRY)
}

data class ConnectionActions(val requestCamera: () -> Unit = {}, val connect: () -> Unit = {}, val help: () -> Unit = {}, val restart: () -> Unit = {}) {
    fun run(a: ConnectionText.Action) = when (a) {
        ConnectionText.Action.NONE -> Unit
        ConnectionText.Action.HELP -> help()
        ConnectionText.Action.CAMERA -> requestCamera()
        ConnectionText.Action.USB, ConnectionText.Action.RETRY -> connect()
        ConnectionText.Action.RESTART -> restart()
    }
}

/** Hinweis «Betrieb ohne Zusatzstrom». */
@Composable
fun PowerWarning(onHelp: () -> Unit, onDismiss: () -> Unit, modifier: Modifier = Modifier) =
    Surface(modifier.fillMaxWidth(), shape = MaterialTheme.shapes.large, color = ScanyColors.warn.copy(alpha = .10f),
        border = androidx.compose.foundation.BorderStroke(1.dp, ScanyColors.warn.copy(alpha = .35f))) {
        Row(Modifier.padding(start = 16.dp, top = 12.dp, bottom = 4.dp, end = 4.dp)) {
            Icon(Icons.Rounded.BatteryAlert, null, Modifier.padding(top = 2.dp).size(24.dp), tint = ScanyColors.warn)
            Spacer(Modifier.width(12.dp))
            Column(Modifier.weight(1f)) {
                Text("Betrieb ohne Zusatzstrom", style = MaterialTheme.typography.titleMedium)
                Text("Das Handy liefert meist nur 500–900 mA, der Scanner braucht rund 1 A und kurzzeitig bis 2,7 A. Ohne aktiven Hub kann die Verbindung abbrechen.",
                    style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim)
                TextButton(onHelp, contentPadding = PaddingValues(0.dp), modifier = Modifier.heightIn(min = 48.dp)) { Text("Richtig anschliessen", color = ScanyColors.warn) }
            }
            IconButton(onDismiss) { Icon(Icons.Rounded.Close, "Hinweis ausblenden", tint = ScanyColors.textDim) }
        }
    }

/** Kopfzeile der einfachen Seiten. */
@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun ScanyTopBar(title: String, onBack: () -> Unit, actions: @Composable RowScope.() -> Unit = {}) =
    TopAppBar(title = { Text(title, style = MaterialTheme.typography.titleLarge) },
        navigationIcon = { IconButton(onBack) { Icon(Icons.AutoMirrored.Rounded.ArrowBack, "Zurück") } }, actions = actions,
        colors = TopAppBarDefaults.topAppBarColors(containerColor = ScanyColors.bg, scrolledContainerColor = ScanyColors.surface, titleContentColor = ScanyColors.text, navigationIconContentColor = ScanyColors.text, actionIconContentColor = ScanyColors.text))
