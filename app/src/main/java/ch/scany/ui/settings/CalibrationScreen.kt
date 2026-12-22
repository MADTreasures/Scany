package ch.scany.ui.settings

import android.app.Application
import android.graphics.Bitmap
import androidx.compose.animation.animateContentSize
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.*
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalView
import androidx.compose.ui.unit.dp
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.compose.LifecycleStartEffect
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.lifecycle.viewModelScope
import androidx.lifecycle.viewmodel.compose.viewModel
import ch.scany.core.Native
import ch.scany.core.json
import ch.scany.scany
import ch.scany.ui.components.*
import ch.scany.ui.theme.ScanyColors
import ch.scany.usb.AppLog
import ch.scany.usb.ConnectionState
import ch.scany.usb.PowerState
import ch.scany.usb.userMessage
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.NonCancellable
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import org.json.JSONObject
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/** Laufende Aufnahme der Platte (Befehl board.status). [seen]: erkannte Punkte, abwechselnd x und y von 0 bis 1. */
data class BoardProgress(val step: Int, val steps: Int, val have: Int, val need: Int, val text: String, val hint: String, val good: Boolean,
                         val distance: Double, val tilt: Double, val dots: Int, val seen: FloatArray, val done: Boolean)
/** Auswertung (Befehl board.solve). Massfehler in Prozent, Ebenheit in mm. */
data class BoardOutcome(val ok: Boolean, val message: String, val absolute: Boolean, val pitchMeasured: Double, val pitch: Double,
                        val scaleBefore: Double, val scaleAfter: Double, val flatBefore: Double, val flatAfter: Double)
/** Gespeicherte Kalibrierung dieses Scanners. */
data class BoardSaved(val date: String, val scaleBefore: Double, val scaleAfter: Double, val absolute: Boolean)
data class CalibrationUiState(val progress: BoardProgress? = null, val outcome: BoardOutcome? = null, val saved: BoardSaved? = null, val busy: Busy? = null,
                              val message: String? = null, val justSaved: Boolean = false)

class CalibrationViewModel(app: Application) : AndroidViewModel(app) {
    private val con = app.scany.connection
    private val _ui = MutableStateFlow(CalibrationUiState())
    val ui: StateFlow<CalibrationUiState> = _ui.asStateFlow()
    val image = mutableStateOf<ImageBitmap?>(null)
    private var job: Job? = null
    private val busy = Mutex()

    fun messageShown() = _ui.update { it.copy(message = null) }

    private fun work(title: String, block: suspend () -> Unit) = viewModelScope.launch(Dispatchers.Default) {
        if (!busy.tryLock()) return@launch
        try {
            _ui.update { it.copy(busy = Busy(title)) }
            runCatching { block() }.onFailure { t -> AppLog.add("$title: fehlgeschlagen", t); _ui.update { it.copy(message = userMessage(t)) } }
        } finally { _ui.update { it.copy(busy = null) }; busy.unlock() }
    }

    fun load() = viewModelScope.launch(Dispatchers.Default) { runCatching { readSaved() } }
    private fun readSaved() {
        val b = con.command("info")?.optJSONObject("board")
        val e = b?.let { it.optJSONObject("chip") ?: it.optJSONObject("stereo") }
        _ui.update { it.copy(saved = e?.let { o -> BoardSaved(SimpleDateFormat("d. MMMM yyyy", Locale.GERMAN).format(Date(o.optLong("time") * 1000)), o.optDouble("scaleBefore", .0), o.optDouble("scaleAfter", .0), o.optBoolean("absolute")) }) }
    }

    fun begin() = work("Kameras werden gestartet") {
        con.expectRestart()
        val s = con.command("board.start") ?: error("Kein Scanner verbunden.")
        _ui.update { it.copy(progress = parse(s), outcome = null, justSaved = false) }
        job?.cancel()
        job = viewModelScope.launch(Dispatchers.Default) { watch() }
    }

    private suspend fun watch() {
        val buf = arrayOfNulls<Bitmap>(3); var idx = 0; var seen = -1; var lost = 0
        var tick = 0
        while (viewModelScope.isActive && currentCoroutineIsActive()) {
            val b = buf[idx] ?: Bitmap.createBitmap(960, 540, Bitmap.Config.ARGB_8888).also { buf[idx] = it }
            val n = runCatching { con.use { Native.scannerPreview(it, 0, b) } }.getOrNull() ?: -1
            if (n >= 0 && n != seen) { seen = n; idx = (idx + 1) % 3; image.value = b.asImageBitmap() }
            if (tick++ % 3 == 0) {
                val s = runCatching { con.command("board.status") }.getOrNull()
                if (s == null || !s.optBoolean("active")) { if (++lost > 60) { _ui.update { it.copy(message = "Die Verbindung zum Scanner ging verloren. Bitte die Kalibrierung neu starten.", progress = null) }; return } }
                else { lost = 0; val p = parse(s); _ui.update { it.copy(progress = p) }; if (p.done) return }
            }
            delay(40)
        }
    }
    private suspend fun currentCoroutineIsActive() = kotlinx.coroutines.currentCoroutineContext().isActive

    private fun parse(s: JSONObject): BoardProgress {
        val a = s.optJSONArray("seen")
        return BoardProgress(s.optInt("step"), s.optInt("steps", 8), s.optInt("have"), s.optInt("need", 3), s.optString("text"), s.optString("hint"), s.optBoolean("good"),
            s.optDouble("distance", .0), s.optDouble("tilt", .0), s.optInt("dots"), FloatArray(a?.length() ?: 0) { a!!.optDouble(it, .0).toFloat() }, s.optBoolean("done"))
    }

    /** [pitch] in mm, 0 = unbekannt. */
    fun solve(pitch: Double) = work("Aufnahmen werden ausgewertet") {
        val r = con.command("board.solve", json("pitch" to pitch)) ?: error("Die Verbindung zum Scanner ging verloren.")
        _ui.update { it.copy(outcome = BoardOutcome(r.optBoolean("ok"), r.optString("message"), r.optBoolean("absolute"), r.optDouble("pitchMeasured", .0), r.optDouble("pitch", .0),
            r.optDouble("scaleBefore", .0), r.optDouble("scaleAfter", .0), r.optDouble("flatBefore", .0), r.optDouble("flatAfter", .0))) }
    }
    fun apply() = work("Kalibrierung wird gespeichert") {
        con.command("board.apply") ?: error("Die Verbindung zum Scanner ging verloren.")
        finish(); readSaved(); _ui.update { it.copy(justSaved = true) }
    }
    fun reset() = work("Werkskalibrierung wird wiederhergestellt") { con.command("board.reset") ?: error("Kein Scanner verbunden."); readSaved(); _ui.update { it.copy(justSaved = false) } }
    fun cancel() = viewModelScope.launch(Dispatchers.Default + NonCancellable) { busy.withLock { runCatching { con.command("board.cancel") }; finish() } }
    private fun finish() {
        job?.cancel(); job = null
        runCatching { con.command("preview.stop") }
        image.value = null
        _ui.update { it.copy(progress = null, outcome = null) }
    }
    /** Beim Verlassen des Bildschirms: Kameras aus. */
    fun leave() { if (_ui.value.progress != null) cancel() }
}

@Composable
fun CalibrationScreen(onBack: () -> Unit, vm: CalibrationViewModel = viewModel()) {
    val app = LocalContext.current.scany
    val ui by vm.ui.collectAsStateWithLifecycle()
    val connection by app.connection.state.collectAsStateWithLifecycle()
    val power by app.power.state.collectAsStateWithLifecycle()
    val connected = connection is ConnectionState.Connected
    LaunchedEffect(connected) { if (connected) vm.load() }
    LifecycleStartEffect(vm) { onStopOrDispose { vm.leave() } }
    val view = LocalView.current
    DisposableEffect(ui.progress != null) { view.keepScreenOn = ui.progress != null; onDispose { view.keepScreenOn = false } }
    CalibrationScreenContent(ui, vm.image, connection, power, onBack, { vm.begin() }, { vm.solve(it) }, { vm.apply() }, { vm.cancel() }, { vm.reset() }, { vm.messageShown() })
}

@Composable
fun CalibrationScreenContent(ui: CalibrationUiState, image: State<ImageBitmap?>, c: ConnectionState, power: PowerState, onBack: () -> Unit, onStart: () -> Unit, onSolve: (Double) -> Unit,
                             onApply: () -> Unit, onCancel: () -> Unit, onReset: () -> Unit, onMessageShown: () -> Unit) {
    val connected = c is ConnectionState.Connected
    Page("Kalibrierung", onBack) {
        val p = ui.progress; val o = ui.outcome
        when {
            p == null -> Intro(ui, c, power, connected, onStart, onReset)
            !p.done -> Capture(p, image, onCancel)
            o == null -> Evaluate(onSolve, onCancel, ui.busy == null)
            else -> Outcome(o, onSolve, onApply, onCancel, ui.busy == null)
        }
        ui.busy?.let { BusyCard(it) }
    }
    ui.message?.let { AlertDialog(onMessageShown, title = { Text("Das hat nicht geklappt") }, text = { Text(it) }, confirmButton = { TextButton(onMessageShown) { Text("OK") } }, containerColor = ScanyColors.surfaceHigh) }
}

@Composable
private fun Intro(ui: CalibrationUiState, c: ConnectionState, power: PowerState, connected: Boolean, onStart: () -> Unit, onReset: () -> Unit) {
    Panel(Modifier.fillMaxWidth()) {
        SectionTitle("Aktiv")
        val s = ui.saved
        if (!connected) { val t = describe(c, power); StatusChip(t.title, t.color, icon = t.icon); Hint("Schliesse den Scanner an, um ihn zu kalibrieren.", Modifier.padding(top = 10.dp)) }
        else if (s == null) { StatusChip("Werkskalibrierung", ScanyColors.accent, icon = Icons.Rounded.Verified); Hint("Scany liest die Werte ab Werk bei jedem Start aus dem Scanner. Du kannst sofort scannen; eine eigene Kalibrierung ist nur nötig, wenn Masse nicht stimmen oder der Scanner einen Stoss abbekommen hat.", Modifier.padding(top = 10.dp)) }
        else {
            StatusChip(if (ui.justSaved) "Gespeichert und aktiv" else "Eigene Kalibrierung", ScanyColors.ok, icon = Icons.Rounded.CheckCircle)
            Spacer(Modifier.height(8.dp))
            StatRow("Erstellt", s.date)
            StatRow("Massfehler vorher", fmt(s.scaleBefore, 3) + " %")
            StatRow("Massfehler nachher", fmt(s.scaleAfter, 3) + " %", color = ScanyColors.ok)
            Spacer(Modifier.height(10.dp))
            SecondaryButton("Zurück zur Werkskalibrierung", onReset, Modifier.fillMaxWidth(), Icons.Rounded.RestartAlt, enabled = ui.busy == null)
        }
    }
    Panel(Modifier.fillMaxWidth()) {
        SectionTitle("Mit der Kalibrierplatte")
        Text("Scany führt dich durch acht Positionen und nimmt die Bilder von selbst auf, sobald du ruhig hältst. Das dauert etwa zwei Minuten.", style = MaterialTheme.typography.bodyMedium, color = ScanyColors.textDim)
        Spacer(Modifier.height(12.dp))
        listOf("Lass den Scanner am besten 30 Minuten warm laufen.", "Lege die Platte flach hin, Seite mit den Punkten nach oben.", "Sorge für gleichmässiges Licht ohne Spiegelungen auf der Platte.", "Bewege nur den Scanner, nicht die Platte.").forEachIndexed { i, t ->
            Row(Modifier.padding(vertical = 5.dp)) { Text("${i + 1}", Modifier.width(24.dp), color = ScanyColors.accent, style = MaterialTheme.typography.titleSmall); Text(t, style = MaterialTheme.typography.bodyMedium) }
        }
        Spacer(Modifier.height(14.dp))
        PrimaryButton(if (ui.saved == null) "Kalibrierung starten" else "Neu kalibrieren", onStart, Modifier.fillMaxWidth(), Icons.Rounded.GridOn, enabled = connected && ui.busy == null)
        Hint("Die Werte im Scanner bleiben unverändert. Das Ergebnis wird nur auf diesem Handy gespeichert.", Modifier.padding(top = 8.dp))
    }
}

@Composable
private fun Capture(p: BoardProgress, image: State<ImageBitmap?>, onCancel: () -> Unit) {
    Panel(Modifier.fillMaxWidth()) {
        Text("Position ${p.step + 1} von ${p.steps}", style = MaterialTheme.typography.labelLarge, color = ScanyColors.accent)
        Spacer(Modifier.height(4.dp))
        Text(p.text, style = MaterialTheme.typography.titleMedium)
        Spacer(Modifier.height(12.dp))
        Box(Modifier.fillMaxWidth().aspectRatio(16f / 9).clip(MaterialTheme.shapes.medium).background(ScanyColors.bg)) {
            image.value?.let { Image(it, "Bild der Farbkamera", Modifier.fillMaxSize(), contentScale = ContentScale.FillBounds) }
            val col = if (p.dots > 0) ScanyColors.ok else ScanyColors.warn
            Canvas(Modifier.fillMaxSize()) { for (i in 0 until p.seen.size / 2) drawCircle(col, 5.dp.toPx(), Offset(p.seen[2 * i] * size.width, p.seen[2 * i + 1] * size.height), style = Stroke(1.5.dp.toPx())) }
        }
        Spacer(Modifier.height(12.dp))
        StatusChip(p.hint.ifEmpty { "Platte ins Bild nehmen" }, if (p.good) ScanyColors.ok else ScanyColors.warn, icon = if (p.good) Icons.Rounded.CheckCircle else Icons.Rounded.OpenWith)
        Spacer(Modifier.height(12.dp))
        LinearProgressIndicator({ (p.step + p.have / p.need.toFloat()) / p.steps }, Modifier.fillMaxWidth())
        Spacer(Modifier.height(8.dp))
        StatRow("Abstand", if (p.dots > 0) fmt(p.distance / 10, 1) + " cm" else "–")
        StatRow("Neigung", if (p.dots > 0) fmt(p.tilt, 0) + "°" else "–")
        StatRow("Erkannte Punkte", p.dots.toString())
        Spacer(Modifier.height(10.dp))
        SecondaryButton("Abbrechen", onCancel, Modifier.fillMaxWidth(), Icons.Rounded.Close)
    }
}

/** Punktabstand der Platte: am genauesten über viele Punkte mit dem Messschieber gemessen. */
@Composable
private fun PitchInput(onSolve: (Double) -> Unit, enabled: Boolean, label: String) {
    var known by remember { mutableStateOf(false) }
    var length by remember { mutableDoubleStateOf(50.0) }
    var gaps by remember { mutableDoubleStateOf(5.0) }
    Column(Modifier.animateContentSize()) {
        SwitchRow("Punktabstand ist bekannt", known, { known = it }, hint = "Dann stimmt auch der Gesamtmassstab. Ohne diese Angabe korrigiert Scany nur, dass Masse je nach Abstand verschieden ausfallen.")
        if (known) {
            Hint("Miss mit dem Messschieber über möglichst viele Punkte, von Mitte zu Mitte entlang einer geraden Reihe.", Modifier.padding(vertical = 8.dp))
            NumberField("Strecke", length, { length = it }, min = 5.0, max = 1000.0)
            Spacer(Modifier.height(10.dp))
            NumberField("Zwischenräume auf dieser Strecke", gaps, { gaps = Math.rint(it) }, unit = "", step = 1.0, digits = 0, min = 1.0, max = 200.0)
            Hint("Ergibt einen Punktabstand von ${fmtMm(length / gaps, 3)}", Modifier.padding(top = 8.dp))
        }
        Spacer(Modifier.height(14.dp))
        PrimaryButton(label, { onSolve(if (known) length / gaps else 0.0) }, Modifier.fillMaxWidth(), Icons.Rounded.Calculate, enabled = enabled)
    }
}

@Composable
private fun Evaluate(onSolve: (Double) -> Unit, onCancel: () -> Unit, enabled: Boolean) = Panel(Modifier.fillMaxWidth()) {
    SectionTitle("Alle Aufnahmen sind da")
    PitchInput(onSolve, enabled, "Auswerten")
    Spacer(Modifier.height(10.dp))
    SecondaryButton("Verwerfen", onCancel, Modifier.fillMaxWidth(), Icons.Rounded.Close, enabled = enabled)
}

@Composable
private fun Outcome(o: BoardOutcome, onSolve: (Double) -> Unit, onApply: () -> Unit, onCancel: () -> Unit, enabled: Boolean) {
    val better = o.ok && (o.scaleAfter < o.scaleBefore || o.flatAfter < o.flatBefore)
    Panel(Modifier.fillMaxWidth()) {
        SectionTitle("Ergebnis")
        if (!o.ok) { StatusChip("Keine gültige Kalibrierung", ScanyColors.error, icon = Icons.Rounded.ErrorOutline); Hint(o.message, Modifier.padding(top = 10.dp)) }
        else {
            StatusChip(if (!better || o.scaleBefore < 0.03) "Die bisherigen Werte sind bereits gut" else "Verbesserung gefunden", if (better) ScanyColors.ok else ScanyColors.accent, icon = Icons.Rounded.CheckCircle)
            Spacer(Modifier.height(8.dp))
            StatRow("Massfehler vorher", fmt(o.scaleBefore, 3) + " %")
            StatRow("Massfehler nachher", fmt(o.scaleAfter, 3) + " %", color = ScanyColors.ok)
            StatRow("Auf 100 mm", "${fmtMm(o.scaleBefore, 2)} → ${fmtMm(o.scaleAfter, 2)}")
            StatRow("Ebenheit", "${fmtMm(o.flatBefore, 3)} → ${fmtMm(o.flatAfter, 3)}")
            StatRow("Punktabstand", if (o.absolute) "${fmtMm(o.pitchMeasured, 3)} → ${fmtMm(o.pitch, 3)}" else fmtMm(o.pitch, 3))
            Spacer(Modifier.height(12.dp))
            PrimaryButton("Übernehmen", onApply, Modifier.fillMaxWidth(), Icons.Rounded.Check, enabled = enabled && better)
        }
        Spacer(Modifier.height(10.dp))
        SecondaryButton("Verwerfen", onCancel, Modifier.fillMaxWidth(), Icons.Rounded.Close, enabled = enabled)
    }
    Panel(Modifier.fillMaxWidth()) { SectionTitle("Punktabstand anpassen"); PitchInput(onSolve, enabled, "Neu auswerten") }
}
