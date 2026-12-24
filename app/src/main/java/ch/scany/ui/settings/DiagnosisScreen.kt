package ch.scany.ui.settings

import android.app.Application
import android.content.ClipData
import android.content.Intent
import android.os.Build
import androidx.compose.foundation.background
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.lazy.rememberLazyListState
import androidx.compose.foundation.rememberScrollState
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.core.content.FileProvider
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.compose.LifecycleStartEffect
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.lifecycle.viewModelScope
import androidx.lifecycle.viewmodel.compose.viewModel
import ch.scany.BuildConfig
import ch.scany.core.Native
import ch.scany.core.json
import ch.scany.scany
import ch.scany.ui.components.*
import ch.scany.ui.theme.ScanyColors
import ch.scany.usb.AppLog
import ch.scany.usb.ConnectionState
import ch.scany.usb.PowerState
import ch.scany.usb.UsbSummary
import ch.scany.usb.userMessage
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.zip.ZipEntry
import java.util.zip.ZipOutputStream

/** Ergebnis der Ebenen-Messung in mm. */
data class PlaneResult(val rms: Double, val distance: Double, val scaleHint: String)
/** Rolle des USB-C-Anschlusses, soweit das System sie Apps zeigt (oft gesperrt – dann steht das hier). */
private fun portState(): String = buildString {
    append("USB-C-Anschluss:")
    val ports = runCatching { File("/sys/class/typec").listFiles()?.filter { it.name.startsWith("port") }?.sortedBy { it.name } }.getOrNull()
    if (ports.isNullOrEmpty()) { append(" nicht lesbar\n"); return@buildString }
    append('\n')
    for (p in ports) {
        val v = listOf("data_role", "power_role", "power_operation_mode", "vconn_source", "orientation", "type", "accessory_mode", "usb_power_delivery_revision")
            .mapNotNull { k -> runCatching { File(p, k).readText().trim() }.getOrNull()?.takeIf { it.isNotEmpty() }?.let { "$k=$it" } }
        append("  ${p.name}: ").append(if (v.isEmpty()) "gesperrt" else v.joinToString()).append('\n')
    }
}

data class DiagnosisUiState(val log: List<String> = emptyList(), val busy: Busy? = null, val plane: PlaneResult? = null, val message: String? = null, val share: File? = null)

class DiagnosisViewModel(app: Application) : AndroidViewModel(app) {
    private val con = app.scany.connection
    private val _ui = MutableStateFlow(DiagnosisUiState())
    val ui: StateFlow<DiagnosisUiState> = _ui.asStateFlow()
    private var job: Job? = null

    fun start() {
        job?.cancel()
        job = viewModelScope.launch(Dispatchers.Default) {
            while (isActive) {
                // Vollständig lesen: Der Ringpuffer im Kern verschiebt seine Zählung, sobald er voll ist.
                val native = runCatching { Native.logSince(0L).toList() }.getOrDefault(emptyList())
                val all = (AppLog.all() + native.takeLast(1500)).sortedBy { it.take(12) }
                if (all != _ui.value.log) _ui.update { it.copy(log = all) }
                delay(1000)
            }
        }
    }
    fun stop() { job?.cancel() }
    fun messageShown() = _ui.update { it.copy(message = null) }
    fun shared() = _ui.update { it.copy(share = null) }

    private fun work(title: String, block: suspend () -> Unit) = viewModelScope.launch(Dispatchers.Default) {
        if (_ui.value.busy != null) return@launch
        _ui.update { it.copy(busy = Busy(title)) }
        runCatching { block() }.onFailure { t -> AppLog.add("$title: fehlgeschlagen", t); _ui.update { it.copy(message = userMessage(t)) } }
        _ui.update { it.copy(busy = null) }
    }

    /** Misst eine ebene Fläche; die Kameras laufen nur für die Dauer der Messung. */
    fun checkPlane() = work("Ebene wird gemessen") {
        val app = getApplication<Application>().scany
        con.command("configure", app.settings.scan.value.toNative(app.power.state.value.external)) ?: error("Kein Scanner verbunden.")
        con.command("preview.start")
        try {
            var ready = false
            for (i in 0 until 80) { if (con.use { org.json.JSONObject(Native.scannerStatus(it)).optString("state") } == "preview") { ready = true; break }; delay(100) }
            check(ready) { "Die Kameras sind nicht gestartet." }
            delay(800)   // Belichtungsautomatik einschwingen lassen
            val r = con.command("calibrate.plane") ?: error("Die Verbindung zum Scanner ging verloren.")
            _ui.update { it.copy(plane = PlaneResult(r.optDouble("rms", 0.0), r.optDouble("distance", 0.0), r.opt("scaleHint")?.toString().orEmpty())) }
        } finally { runCatching { con.command("preview.stop") } }
    }

    fun createPackage() = work("Diagnosepaket wird erstellt") {
        val app = getApplication<Application>().scany
        val stamp = SimpleDateFormat("yyyyMMdd-HHmmss", Locale.GERMANY).format(Date())
        val dir = File(app.cacheDir, "diag/$stamp").apply { mkdirs() }
        try {
            var note = ""
            runCatching { con.command("diag.dump", json("dir" to dir.path)) ?: run { note = "Kein Scanner verbunden: Rohbilder und Kalibrierdaten fehlen.\n" } }.onFailure { note = "diag.dump: ${userMessage(it)}\n" }
            File(dir, "app.txt").writeText(buildString {
                append(note); append("Scany ${BuildConfig.VERSION_NAME} (${BuildConfig.VERSION_CODE}), Kern ${runCatching { Native.version() }.getOrElse { "nicht geladen: ${it.message}" }}\n")
                append("${Build.MANUFACTURER} ${Build.MODEL}, Android ${Build.VERSION.RELEASE} (API ${Build.VERSION.SDK_INT}), ${if (Build.VERSION.SDK_INT >= 31) Build.SOC_MODEL else Build.HARDWARE}\n")
                append("Verbindung: ${con.state.value}\nAnschluss: ${con.presence.value}\nUSB: ${con.usbInfo.value}\nStrom: ${app.power.state.value}\nScan-Vorgaben: ${app.settings.scan.value}\n")
                append(portState())
                con.rawDescriptors()?.let { append("Deskriptoren: ").append(it.joinToString("") { b -> "%02x".format(b) }).append('\n') }
            })
            File(dir, "log.txt").writeText((AppLog.all() + runCatching { Native.logSince(0L).toList() }.getOrDefault(emptyList())).joinToString("\n"))
            // Dauerprotokoll über alle Sitzungen: zeigt auch frühere Anmeldeversuche, Abstürze und Neustarts
            AppLog.sync()
            File(dir, "verlauf.txt").outputStream().use { o -> AppLog.files().forEach { f -> runCatching { f.inputStream().use { it.copyTo(o) } } } }
            val out = File(app.cacheDir, "share").apply { deleteRecursively(); mkdirs() }.let { File(it, "scany-diagnose-$stamp.zip") }
            ZipOutputStream(out.outputStream().buffered()).use { z -> dir.walkTopDown().filter { it.isFile }.forEach { f -> z.putNextEntry(ZipEntry(f.relativeTo(dir).path)); f.inputStream().use { it.copyTo(z) }; z.closeEntry() } }
            _ui.update { it.copy(share = out) }
        } finally { File(app.cacheDir, "diag").deleteRecursively() }
    }
}

@Composable
fun DiagnosisScreen(onBack: () -> Unit, vm: DiagnosisViewModel = viewModel()) {
    val ctx = LocalContext.current; val app = ctx.scany
    val ui by vm.ui.collectAsStateWithLifecycle()
    val connection by app.connection.state.collectAsStateWithLifecycle()
    val usb by app.connection.usbInfo.collectAsStateWithLifecycle()
    val power by app.power.state.collectAsStateWithLifecycle()
    LifecycleStartEffect(vm) { vm.start(); onStopOrDispose { vm.stop() } }
    LaunchedEffect(ui.share) {
        ui.share?.let { f ->
            vm.shared()
            val uri = FileProvider.getUriForFile(ctx, ctx.packageName + ".files", f)
            val i = Intent(Intent.ACTION_SEND).setType("application/zip").putExtra(Intent.EXTRA_STREAM, uri).putExtra(Intent.EXTRA_SUBJECT, "Scany Diagnosepaket").addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
            i.clipData = ClipData.newRawUri(null, uri)
            ctx.startActivity(Intent.createChooser(i, "Diagnosepaket teilen"))
        }
    }
    DiagnosisScreenContent(ui, connection, usb, power, onBack, { vm.checkPlane() }, { vm.createPackage() }, { vm.messageShown() })
}

@Composable
fun DiagnosisScreenContent(ui: DiagnosisUiState, c: ConnectionState, usb: UsbSummary?, power: PowerState, onBack: () -> Unit, onPlane: () -> Unit, onPackage: () -> Unit, onMessageShown: () -> Unit) {
    val info = (c as? ConnectionState.Connected)?.info
    Page("Diagnose", onBack) {
        Panel(Modifier.fillMaxWidth()) {
            SectionTitle("Scanner")
            if (info == null) { val t = describe(c, power); StatusChip(t.title, t.color, icon = t.icon); Hint("Schliesse den Scanner an, um Geräteinformationen zu sehen und die Genauigkeit zu prüfen.", Modifier.padding(top = 10.dp)) }
            else {
                StatRow("Modell", info.model)
                if (info.serial.isNotBlank()) StatRow("Seriennummer", info.serial)
                if (info.firmware.isNotBlank()) StatRow("Firmware", info.firmware)
                StatRow("Lagesensor", if (info.imu) "Vorhanden" else "Nicht verfügbar")
                if (info.streams.isNotEmpty()) StatRow("Datenströme", "${info.streams.size}")
                info.calibration.take(8).forEach { (k, v) -> StatRow(calLabel(k), v.toDoubleOrNull()?.let { fmt(it, 3) } ?: when (v) { "true" -> "Ja"; "false" -> "Nein"; else -> v }) }
            }
        }
        if (usb != null) Panel(Modifier.fillMaxWidth()) {
            SectionTitle("USB")
            StatRow("Kennung", "%04X:%04X".format(usb.vendorId, usb.productId))
            StatRow("Verbindung", if (usb.superSpeed) "USB ${usb.usbVersion} – SuperSpeed" else "USB ${usb.usbVersion} – langsam", color = if (usb.superSpeed) ScanyColors.ok else ScanyColors.warn)
            if (!usb.superSpeed) Hint("Der Scanner läuft nur mit USB-2-Geschwindigkeit. Kabel und Hub müssen USB 3 unterstützen.", Modifier.padding(bottom = 6.dp), ScanyColors.warn)
            if (usb.maxPowerMa > 0) StatRow("Angemeldeter Strom", "${usb.maxPowerMa} mA")
            usb.interfaces.groupBy { it.number }.forEach { (n, l) -> StatRow("Schnittstelle $n", l.first().name + if (l.size > 1) " (${l.size} Varianten)" else "") }
        }
        Panel(Modifier.fillMaxWidth()) {
            SectionTitle("Genauigkeit prüfen")
            Text("Richte den Scanner auf eine glatte, matte Wand oder Tischplatte. Halte den mittleren Arbeitsabstand ein und den Scanner ruhig.", style = MaterialTheme.typography.bodyMedium, color = ScanyColors.textDim)
            ui.plane?.let { r ->
                Spacer(Modifier.height(10.dp))
                StatRow("Abweichung von der Ebene", fmtMm(r.rms, 3), color = if (r.rms < .1) ScanyColors.ok else if (r.rms < .3) ScanyColors.warn else ScanyColors.error)
                StatRow("Abstand", fmtMm(r.distance, 1))
                if (r.scaleHint.isNotBlank()) Hint(r.scaleHint, Modifier.padding(top = 4.dp))
            }
            Spacer(Modifier.height(14.dp))
            SecondaryButton(if (ui.plane == null) "Messung starten" else "Erneut messen", onPlane, Modifier.fillMaxWidth(), Icons.Rounded.Straighten, enabled = info != null && ui.busy == null)
        }
        Panel(Modifier.fillMaxWidth()) {
            SectionTitle("Protokoll")
            LogView(ui.log)
            Spacer(Modifier.height(14.dp))
            PrimaryButton("Diagnosepaket erstellen", onPackage, Modifier.fillMaxWidth(), Icons.Rounded.Share, enabled = ui.busy == null)
            Hint("Dauert etwa 30 Sekunden: Scany schaltet alle Betriebsarten des Scanners einmal durch und nimmt je ein Rohbild auf. Richte den Scanner so lange ruhig auf ein Objekt in etwa 25 cm Abstand, am besten mit etwas gedruckter Schrift im Bild. " +
                "Das Paket enthält Protokoll, USB-Daten, Kalibrierdaten und diese Rohbilder. Du entscheidest, mit wem du es teilst.", Modifier.padding(top = 8.dp))
        }
        ui.busy?.let { BusyCard(it) }
    }
    ui.message?.let { AlertDialog(onMessageShown, title = { Text("Das hat nicht geklappt") }, text = { Text(it) }, confirmButton = { TextButton(onMessageShown) { Text("OK") } }, containerColor = ScanyColors.surfaceHigh) }
}

private fun calLabel(k: String) = when (k) { "baseline" -> "Kamerabasis (mm)"; "fx" -> "Brennweite X (px)"; "fy" -> "Brennweite Y (px)"; "focal" -> "Brennweite Tiefe (px)"; "cx" -> "Bildmitte X (px)"; "cy" -> "Bildmitte Y (px)"; "unit" -> "Tiefeneinheit (mm)"; "dispOffset" -> "Disparitätsversatz"; "farbe" -> "Farbkamera kalibriert"; else -> "Kalibrierung: $k" }

@Composable
private fun LogView(lines: List<String>) {
    val state = rememberLazyListState()
    val atEnd by remember { derivedStateOf { !state.canScrollForward } }
    LaunchedEffect(lines.size) { if (lines.isNotEmpty() && (atEnd || state.firstVisibleItemIndex == 0)) state.scrollToItem(lines.lastIndex) }
    Box(Modifier.fillMaxWidth().height(260.dp).clip(MaterialTheme.shapes.small).background(ScanyColors.bg)) {
        if (lines.isEmpty()) Hint("Noch keine Einträge.", Modifier.align(Alignment.Center))
        LazyColumn(Modifier.fillMaxSize().horizontalScroll(rememberScrollState()), state, contentPadding = PaddingValues(12.dp)) {
            items(lines) { Text(it, fontFamily = FontFamily.Monospace, fontSize = 11.sp, lineHeight = 16.sp, softWrap = false, color = when { it.contains("fehl", true) || it.contains("error", true) -> ScanyColors.error; it.contains("warn", true) -> ScanyColors.warn; else -> ScanyColors.textDim }) }
        }
    }
}
