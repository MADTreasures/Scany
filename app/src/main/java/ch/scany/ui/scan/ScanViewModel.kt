package ch.scany.ui.scan

import android.app.Application
import android.graphics.Bitmap
import android.os.SystemClock
import androidx.compose.ui.graphics.asImageBitmap
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.SavedStateHandle
import androidx.lifecycle.viewModelScope
import ch.scany.core.Native
import ch.scany.core.ViewerController
import ch.scany.core.json
import ch.scany.data.ItemKind
import ch.scany.data.ProjectItem
import ch.scany.scany
import ch.scany.ui.components.fmt
import ch.scany.usb.AppLog
import ch.scany.usb.ButtonTracker
import ch.scany.usb.ConnectionState
import ch.scany.usb.Feedback
import ch.scany.usb.ScanService
import ch.scany.usb.ScanStatus
import ch.scany.usb.ScannerConnection
import ch.scany.usb.ScannerInfo
import ch.scany.usb.userMessage
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.asCoroutineDispatcher
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.receiveAsFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import org.json.JSONObject
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.Executors

sealed interface ScanEvent {
    data class OpenEditor(val projectId: String, val itemId: String) : ScanEvent
    data object Leave : ScanEvent
}

/** Steuert Vorschau und Aufzeichnung. Alle Kern-Aufrufe laufen im Hintergrund und nacheinander ([gate]). */
class ScanViewModel(app: Application, saved: SavedStateHandle) : AndroidViewModel(app) {
    private val scany = app.scany
    private val con = scany.connection
    private val store = scany.store
    private val feedback = Feedback(app, scany.settings)
    private val gate = Mutex()
    private val buttons = ButtonTracker()

    private var projectId: String? = saved.get<String>("project")?.takeIf { it.isNotEmpty() }
    private var createdProject = false
    private var itemId: String? = null
    private val poller = Executors.newSingleThreadExecutor { Thread(it, "scan-status") }.asCoroutineDispatcher()
    @Volatile private var active = false      // Bildschirm sichtbar
    @Volatile private var lastTracking = "none"
    @Volatile private var lostSince = 0L
    @Volatile private var previewHandle = 0L  // Handle, für das die Kameras bereits gestartet sind

    private val _ui = MutableStateFlow(ScanUiState(connection = con.state.value, config = scany.settings.scan.value, power = scany.power.state.value, follow = scany.settings.prefs.value.followScanner))
    val ui: StateFlow<ScanUiState> = _ui.asStateFlow()
    val frames = PreviewFrames()
    private val _viewer = MutableStateFlow<ViewerController?>(null)
    val viewer: StateFlow<ViewerController?> = _viewer.asStateFlow()
    private val _events = Channel<ScanEvent>(Channel.BUFFERED)
    val events = _events.receiveAsFlow()

    var viewWidth = 0; var viewHeight = 0

    private val handles = ScannerConnection.HandleListener { h -> runCatching { _viewer.value?.attachScanner(h) }; if (h != 0L) { buttons.reset(); _ui.update { it.copy(fault = null) }; launchNative { if (_ui.value.recording) resumed(h) else startCameras() } } }

    init {
        viewModelScope.launch(Dispatchers.Default) {
            runCatching { ViewerController() }.onSuccess { v ->
                _viewer.value = v
                runCatching { v.command("style", json("grid" to true, "axes" to false, "points" to true, "mode" to if (_ui.value.config.color) "color" else "shaded")); applyFollow(v, _ui.value.follow) }
            }.onFailure { AppLog.add("3D-Ansicht nicht verfügbar", it) }
            con.addListener(handles)
        }
        viewModelScope.launch { con.state.collect { c -> _ui.update { it.copy(connection = c, controls = (c as? ConnectionState.Connected)?.info?.controls ?: it.controls) } } }
        viewModelScope.launch { scany.power.state.collect { p -> _ui.update { it.copy(power = p) } } }
        // Wärmestufe des Handys an die Verarbeitung melden: Sie senkt dann die Bildrate, bevor Android den Prozessor drosselt.
        viewModelScope.launch(Dispatchers.Default) {
            var sent = -1
            scany.power.state.collect { p -> if (p.thermalStatus != sent) { sent = p.thermalStatus; sendThermal() } }
        }
        viewModelScope.launch { con.presence.collect { p -> _ui.update { it.copy(usb = p) } } }
        // Eigener Thread: Der Kern merkt sich Zwischenwerte je Thread, damit die Verarbeitung nie auf die Anzeige wartet.
        viewModelScope.launch(poller) { while (isActive) { if (active || _ui.value.recording) pollStatus(); delay(100) } }
        viewModelScope.launch(Dispatchers.Default) { previewLoop() }
    }

    // ---- Lebenszyklus des Bildschirms --------------------------------------------------------------------

    fun onStart() { if (active) return; active = true; con.refresh(); launchNative { if (con.state.value is ConnectionState.Connected) startCameras() } }
    fun onStop() {
        active = false
        launchNative {
            if (_ui.value.recording) { if (_ui.value.status.state == "scanning") { con.command("scan.pause"); feedback.play(Feedback.Cue.PAUSE) } }
            else { previewHandle = 0L; con.command("preview.stop") }
        }
    }

    private fun launchNative(block: suspend () -> Unit): Job = viewModelScope.launch(Dispatchers.Default) {
        gate.withLock { runCatching { block() }.onFailure { AppLog.add("Befehl fehlgeschlagen", it); note(userMessage(it)) } }
    }
    private fun note(m: String) = _ui.update { it.copy(message = m) }
    fun messageShown() = _ui.update { it.copy(message = null) }

    /** Der Kern hat die laufende Sitzung auf die neue Verbindung übernommen. */
    private fun resumed(h: Long) {
        previewHandle = h
        note("Verbindung wiederhergestellt – auf eine bereits gescannte Stelle richten."); feedback.play(Feedback.Cue.FOUND)
    }

    private fun sendThermal() {
        runCatching { con.command("thermal", json("level" to scany.power.state.value.thermalStatus)) }
    }

    /** Vorschau starten (nicht während einer Aufzeichnung). */
    private fun startCameras() {
        if (!active) return
        val h = con.use { it } ?: return
        if (_ui.value.recording || (h == previewHandle && _ui.value.fault == null)) return
        try {
            con.expectRestart()
            con.command("configure", _ui.value.config.toNative(_ui.value.power.external))
            sendThermal()
            runCatching { con.command("mirror", json("value" to _ui.value.config.mirror)) }.onFailure { AppLog.add("Spiegelung nicht gesetzt", it) }
            con.command("preview.start")
            previewHandle = h
            _ui.update { it.copy(fault = null) }
        } catch (t: Throwable) { AppLog.add("Vorschau nicht gestartet", t); _ui.update { it.copy(fault = userMessage(t)) } }
    }
    fun restartPreview() = launchNative { previewHandle = 0L; runCatching { con.command("preview.stop") }; _ui.update { it.copy(fault = null) }; startCameras() }
    fun connect() = con.connect()

    // ---- Aufzeichnung ------------------------------------------------------------------------------------

    fun toggle() {
        when (_ui.value.phase) {
            ScanPhase.Preview -> start()
            ScanPhase.Scanning -> launchNative { con.command("scan.pause"); feedback.play(Feedback.Cue.PAUSE) }
            ScanPhase.Paused -> launchNative { con.command("scan.resume"); lastTracking = "none"; feedback.play(Feedback.Cue.START) }
            else -> Unit
        }
    }

    private fun start() = launchNative {
        if (_ui.value.recording) return@launchNative
        val pid = projectId ?: store.create("Scan " + SimpleDateFormat("dd.MM.yyyy HH:mm", Locale.GERMANY).format(Date())).id.also { projectId = it; createdProject = true }
        val item = store.newItemId(); val dir = store.scanDir(pid, item)
        try {
            check(dir.mkdirs() || dir.isDirectory) { "Der Scan-Ordner konnte nicht angelegt werden. Ist genug Speicher frei?" }
            con.command("scan.start", json("dir" to dir.path)) ?: error("Der Scanner ist nicht verbunden.")
            itemId = item; lastTracking = "none"
            con.beginScan(); ScanService.start(getApplication())
            _ui.update { it.copy(recording = true) }
            feedback.play(Feedback.Cue.START)
        } catch (t: Throwable) { dir.deleteRecursively(); dropEmptyProject(); feedback.play(Feedback.Cue.ERROR); throw t }
    }

    fun finish() {
        if (!_ui.value.recording || _ui.value.finishing) return
        _ui.update { it.copy(finishing = true) }
        launchNative {
            val item = saveScan()
            endSession()
            val pid = projectId
            if (item != null && pid != null) { feedback.play(Feedback.Cue.DONE); _events.send(ScanEvent.OpenEditor(pid, item)) }
            else { feedback.play(Feedback.Cue.ERROR); note("Es wurden keine verwertbaren Aufnahmen gespeichert."); previewHandle = 0L; if (active) startCameras() }
        }
    }

    /** Schliesst die Aufzeichnung ab und trägt sie ins Projekt ein; null, wenn nichts aufgenommen wurde. */
    private fun saveScan(): String? {
        val pid = projectId ?: return null; val item = itemId ?: return null
        val st = _ui.value.status; val dir = store.scanDir(pid, item)
        val r = runCatching { con.command("scan.stop") }.onFailure { AppLog.add("scan.stop fehlgeschlagen", it) }.getOrNull()
        val keyframes = r?.optInt("keyframes", st.keyframes) ?: st.keyframes
        if (keyframes <= 0 || java.io.File(dir, "frames.bin").length() == 0L) { dir.deleteRecursively(); dropEmptyProject(); return null }
        val p = store.load(pid)
        val n = p.items.count { it.kind == ItemKind.SCAN } + 1
        store.save(p.copy(items = p.items + ProjectItem(id = item, name = "Scan $n", kind = ItemKind.SCAN, frames = keyframes, points = r?.optLong("points", st.points) ?: st.points)))
        createdProject = false
        return item
    }

    fun discard() = launchNative {
        runCatching { con.command("scan.cancel") }.onFailure { AppLog.add("scan.cancel fehlgeschlagen", it) }
        val pid = projectId; val item = itemId
        if (pid != null && item != null) store.scanDir(pid, item).deleteRecursively()
        endSession(); dropEmptyProject()
        _events.send(ScanEvent.Leave)
    }

    private fun endSession() {
        itemId = null
        con.endScan(); ScanService.stop(getApplication())
        _ui.update { it.copy(recording = false, finishing = false) }
    }
    private fun dropEmptyProject() {
        val pid = projectId ?: return
        if (createdProject && runCatching { store.load(pid).items.isEmpty() }.getOrDefault(false)) { store.delete(pid); projectId = null; createdProject = false }
    }

    fun rewind() = launchNative {
        val n = scany.settings.prefs.value.rewindFrames
        val wasScanning = _ui.value.status.state == "scanning"
        if (wasScanning) con.command("scan.pause")
        con.command("scan.rewind", json("frames" to n))
        feedback.play(Feedback.Cue.PAUSE)
        note(if (wasScanning) "Pausiert – die letzten $n Aufnahmen wurden zurückgenommen." else "Die letzten $n Aufnahmen wurden zurückgenommen.")
    }

    // ---- Regler und Ansicht ------------------------------------------------------------------------------

    fun setControl(key: String, value: Float) {
        _ui.update { s -> s.copy(controls = s.controls.map { if (it.key == key) it.copy(value = value) else it }) }
        launchNative { con.command("set", json("key" to key, "value" to value.toDouble())); refreshControls() }
    }
    fun resetControls() = launchNative {
        // Zuerst die Werte, dann die Automatik, damit diese am Ende wieder das Sagen hat
        _ui.value.controls.sortedBy { it.key.endsWith("Auto") }.forEach { c -> runCatching { con.command("set", json("key" to c.key, "value" to c.def.toDouble())) }.onFailure { AppLog.add("Regler ${c.key}", it) } }
        refreshControls()
    }
    private fun refreshControls() { con.command("info")?.let { o -> val c = ScannerInfo.parseControls(o.optJSONArray("controls")); if (c.isNotEmpty()) _ui.update { it.copy(controls = c) } } }

    fun setFollow(on: Boolean) {
        _ui.update { it.copy(follow = on) }
        scany.settings.update { it.copy(followScanner = on) }
        launchNative { _viewer.value?.let { applyFollow(it, on); if (!on) it.command("view", json("dir" to "fit")) } }
    }
    private fun applyFollow(v: ViewerController, on: Boolean) { v.command("follow", json("mode" to if (on) "scanner" else "free")) }

    private fun onButton(code: Int) {
        when (code) {
            1 -> toggle()
            2, 3 -> brightness(if (code == 3) 1 else -1)
            4, 5 -> _viewer.value?.let { v -> runCatching { Native.viewerGesture(v.handle, 1, 0f, 0f, if (code == 4) 1.18f else 1 / 1.18f, viewWidth / 2f, viewHeight / 2f); v.invalidate() } }
        }
    }
    private fun brightness(dir: Int) {
        val c = _ui.value.controls
        val exp = c.find { it.key == "irExposure" } ?: return
        if ((c.find { it.key == "irAuto" }?.value ?: 0f) >= .5f) setControl("irAuto", 0f)
        // Belichtung wirkt verhältnismässig: jede Stufe ändert sie um ein Viertel
        val v = (if (dir > 0) maxOf(exp.value * 1.25f, exp.value + exp.step) else minOf(exp.value / 1.25f, exp.value - exp.step)).coerceIn(exp.min, exp.max)
        setControl("irExposure", v)
        note("IR-Belichtung " + fmt(v.toDouble(), 0))
    }

    // ---- Abfragen ----------------------------------------------------------------------------------------

    private fun pollStatus() {
        val h = LongArray(1)
        val st = runCatching { con.use { h[0] = it; Native.scannerStatus(it) }?.let(ScanStatus::parse) }.onFailure { if (it !is org.json.JSONException) AppLog.add("Status nicht lesbar", it) }.getOrNull() ?: return
        _ui.update { s ->
            // Solange die Automatik regelt, zeigen die Regler deren aktuelle Werte
            val auto = (s.controls.find { it.key == "irAuto" }?.value ?: 0f) >= .5f
            fun live(key: String) = when (key) { "irExposure" -> st.irExposure; "irGain" -> st.irGain; else -> -1f }
            val c = if (auto && s.controls.any { live(it.key).let { v -> v >= 0 && v != it.value } }) s.controls.map { c -> live(c.key).let { if (it >= 0) c.copy(value = it.coerceIn(c.min, c.max)) else c } } else s.controls
            s.copy(status = st, controls = c)
        }
        buttons.update(st.buttons).forEach { code -> viewModelScope.launch { onButton(code) } }
        if (st.state == "scanning" && st.tracking != lastTracking) {
            if (st.tracking == "lost") feedback.play(Feedback.Cue.LOST) else if (lastTracking == "lost") feedback.play(Feedback.Cue.FOUND)
            lastTracking = st.tracking
        }
        if (st.state == "lost") {
            val now = SystemClock.elapsedRealtime()
            if (lostSince == 0L) lostSince = now else if (now - lostSince > 1200) { lostSince = 0L; con.reportLost(h[0]) }
        } else lostSince = 0L
    }

    private suspend fun previewLoop() {
        val buf = PreviewKind.entries.associateWith { arrayOfNulls<Bitmap>(3) }
        val idx = IntArray(3); val seen = IntArray(3) { -1 }
        while (viewModelScope.isActive) {
            val t0 = SystemClock.elapsedRealtime()
            val live = active && _ui.value.phase.let { it == ScanPhase.Preview || it == ScanPhase.Scanning || it == ScanPhase.Paused }
            PreviewKind.entries.forEach { k ->
                val i = k.ordinal; val out = frames.images.getValue(k)
                if (!live) { if (out.value != null) out.value = null; seen[i] = -1; return@forEach }
                val b = buf.getValue(k)[idx[i]] ?: Bitmap.createBitmap(640, 400, Bitmap.Config.ARGB_8888).also { buf.getValue(k)[idx[i]] = it }
                val n = runCatching { con.use { Native.scannerPreview(it, i, b) } }.getOrNull() ?: -1
                if (n >= 0 && n != seen[i]) { seen[i] = n; idx[i] = (idx[i] + 1) % 3; out.value = b.asImageBitmap() }
            }
            delay((66 - (SystemClock.elapsedRealtime() - t0)).coerceAtLeast(5))
        }
    }

    override fun onCleared() {
        con.removeListener(handles); poller.close()
        val v = _viewer.value; val rec = _ui.value.recording
        // Läuft beim Schliessen noch eine Aufzeichnung, wird sie gesichert statt verworfen.
        CoroutineScope(SupervisorJob() + Dispatchers.Default).launch {
            gate.withLock {
                if (rec) runCatching { saveScan(); endSession() }.onFailure { AppLog.add("Sichern beim Schliessen fehlgeschlagen", it) }
                runCatching { con.command("preview.stop") }
                runCatching { v?.attachScanner(0L) }
                feedback.release()
            }
            delay(800)   // der GL-Thread der Ansicht muss vorher beendet sein
            runCatching { v?.close() }
        }
    }
}
