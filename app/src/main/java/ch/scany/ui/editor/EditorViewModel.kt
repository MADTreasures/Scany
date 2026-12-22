package ch.scany.ui.editor

import android.app.Application
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import ch.scany.core.CancelledException
import ch.scany.core.Doc
import ch.scany.core.NativeException
import ch.scany.core.ProgressListener
import ch.scany.core.ViewerController
import ch.scany.core.json
import ch.scany.data.Project
import ch.scany.data.ProjectStore
import ch.scany.ui.components.Busy
import ch.scany.ui.components.fmtCount
import ch.scany.ui.editor.logic.AlignController
import ch.scany.ui.editor.logic.CadController
import ch.scany.ui.editor.logic.ExportController
import ch.scany.ui.editor.logic.ItemController
import ch.scany.ui.editor.logic.MeasureController
import ch.scany.ui.editor.logic.PrintController
import ch.scany.ui.editor.logic.ViewerSync
import kotlinx.coroutines.withContext
import kotlinx.coroutines.NonCancellable
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import org.json.JSONObject
import java.io.File
import java.util.concurrent.ConcurrentHashMap

/** Überlebt das ViewModel: letztes Speichern und Freigeben der Dokumente darf nicht abgebrochen werden. */
internal object EditorIo {
    val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    @Volatile var closing: Job? = null
}

/** Zustand und Ablauf des Editors. Fachliche Teile liegen in den Controllern unter `logic/`. */
class EditorViewModel(app: Application, val projectId: String, startItemId: String?) : AndroidViewModel(app), EditorActions {
    internal val store = ProjectStore(app)
    internal val docs = ConcurrentHashMap<String, Doc>()
    internal val previews = ConcurrentHashMap<String, Doc>()
    val viewer = ViewerController()

    private val _state = MutableStateFlow(EditorState(projectId = projectId, activeId = startItemId))
    val state: StateFlow<EditorState> = _state
    val messages = MutableSharedFlow<String>(extraBufferCapacity = 16)
    /** Wünsche an die Oberfläche (Teilen, Datei wählen, neuer Scan …), die einen Activity-Kontext brauchen. */
    val requests = MutableSharedFlow<UiRequest>(extraBufferCapacity = 4)

    override val items = ItemController(this)
    override val cad = CadController(this)
    override val measure = MeasureController(this)
    override val print = PrintController(this)
    override val align = AlignController(this)
    override val export = ExportController(this)
    internal val sync = ViewerSync(this)

    @Volatile private var job: Job? = null
    /** Für Tests: läuft gerade ein Vorgang? */
    internal val isWorking: Boolean get() = job?.isActive == true
    @Volatile private var jobQuick = false
    @Volatile private var cancelRequested = false
    private val dirty = ConcurrentHashMap.newKeySet<String>()
    private var saveJob: Job? = null
    private val saveLock = Mutex()
    private val projectLock = Any()

    internal val s: EditorState get() = _state.value
    internal fun update(f: EditorState.() -> EditorState) = _state.update(f)
    internal fun say(text: String) { if (text.isNotBlank()) messages.tryEmit(text) }
    private fun failed(e: NativeException) = say(e.message?.swiss() ?: "Der Vorgang ist fehlgeschlagen")
    internal val app: Application get() = getApplication()

    init {
        launchOp("Projekt wird geöffnet") { p ->
            EditorIo.closing?.join()
            reloadProject()
            update { copy(loading = false, tool = defaultTool()) }
            s.items.filter { it.item.visible || it.id == s.activeId }.sortedByDescending { it.id == s.activeId }.forEach { load(it.id, p) }
            sync.fit()
            if (!store.thumb(projectId).exists() && (docs.isNotEmpty() || previews.isNotEmpty())) sync.screenshot(store.thumb(projectId))
        }
        sync.start()
    }

    // ---- Projekt --------------------------------------------------------------------------------

    /** Lesen-Ändern-Schreiben, damit gleichzeitig hinzugekommene Scans nie überschrieben werden. */
    internal fun editProject(f: (Project) -> Project) {
        val p = synchronized(projectLock) { store.save(f(store.load(projectId))) }
        adopt(p)
    }

    private fun adopt(p: Project) = update {
        val old = items.associateBy { it.id }
        val list = p.items.map { stored ->
            // Verarbeitet gilt nur, was auch wirklich vorliegt (App könnte vor dem Speichern beendet worden sein)
            val i = if (stored.fused && !docs.containsKey(stored.id) && !store.docFile(projectId, stored.id).exists()) stored.copy(fused = false) else stored
            val frames = File(store.scanDir(projectId, i.id), "frames.bin").exists()
            old[i.id]?.copy(item = i, hasFrames = frames) ?: EditorItem(i, hasFrames = frames)
        }
        copy(projectName = p.name, items = list, activeId = activeId?.takeIf { a -> list.any { it.id == a } } ?: list.lastOrNull()?.id, checked = checked.filter { c -> list.any { it.id == c } }.toSet())
    }

    private fun reloadProject() = adopt(synchronized(projectLock) { store.load(projectId) })

    /** Bei Rückkehr aus dem Scannen: neue Scans übernehmen und den neuesten aktivieren. */
    fun onStart() {
        if (s.loading) return
        viewModelScope.launch(Dispatchers.Default) {
            val before = s.items.map { it.id }.toSet()
            runCatching { reloadProject() }
            val fresh = s.items.filter { it.id !in before }
            if (fresh.isNotEmpty()) { items.activate(fresh.last().id); update { copy(mode = Mode.PROCESS, tool = defaultTool()) } }
        }
    }

    fun onStop() { if (dirty.isNotEmpty()) { saveJob?.cancel(); EditorIo.scope.launch { saveDirty() } } }

    /** Dokument laden (oder beim unverarbeiteten Scan die grobe Vorschau). Blockiert. */
    internal fun load(id: String, p: ProgressListener? = null) {
        val it = s.item(id) ?: return
        if (docs.containsKey(id)) return
        val file = store.docFile(projectId, id)
        if (it.item.fused && file.exists()) {
            val doc = Doc()
            try {
                val info = DocInfo.from(doc.run("open", json("path" to file.path), p))
                docs[id] = doc
                setInfo(id, info, preview = false)
                if (id == s.activeId) cad.refresh(info)
            } catch (e: Throwable) { doc.close(); throw e }
        } else if (!previews.containsKey(id)) {
            val ply = File(store.scanDir(projectId, id), "preview.ply")
            if (!ply.exists() || ply.length() == 0L) return
            val doc = Doc()
            try {
                val info = DocInfo.from(doc.run("import", json("path" to ply.path), p))
                previews[id] = doc
                setInfo(id, info, preview = true)
            } catch (e: NativeException) { doc.close() }
        }
    }

    internal fun setInfo(id: String, info: DocInfo, preview: Boolean = false) {
        update { copy(items = items.map { if (it.id == id) it.copy(info = info, loaded = true, preview = preview) else it }) }
        viewer.invalidate()
    }

    // ---- Vorgänge -------------------------------------------------------------------------------

    /**
     * Ein Vorgang zur Zeit, immer im Hintergrund. [quick]: Fortschritt erst zeigen, wenn es spürbar dauert.
     * [wait]: hinter einem laufenden Vorgang einreihen, statt abzulehnen.
     * Fehlertexte des Kerns sind für den Benutzer geschrieben und gehen unverändert in die Meldung.
     */
    internal fun launchOp(title: String, quick: Boolean = false, wait: Boolean = false, block: suspend (ProgressListener) -> Unit): Boolean {
        val previous = job?.takeIf { it.isActive }
        // Auf kurze Vorgänge wird gewartet, neben einer langen Berechnung startet nichts Zweites
        if (previous != null && !jobQuick && !wait) { if (!quick) say("Es läuft noch eine Berechnung"); return false }
        jobQuick = quick
        val progress = Progress()
        job = viewModelScope.launch(Dispatchers.Default) {
            previous?.join()
            cancelRequested = false
            val ticker = launch {
                if (quick) delay(300)
                while (isActive) {
                    val stage = if (cancelRequested) "Wird abgebrochen …" else progress.stage
                    update { copy(busy = Busy(title, stage, progress.fraction, if (cancelRequested) null else ({ cancelRequested = true }))) }
                    delay(90)
                }
            }
            try { block(progress) }
            catch (e: CancelledException) { say("Abgebrochen") }
            catch (e: NativeException) { failed(e) }
            catch (e: kotlinx.coroutines.CancellationException) { throw e }
            catch (e: OutOfMemoryError) { say("Zu wenig Arbeitsspeicher. Bitte das Netz zuerst vereinfachen.") }
            catch (e: Exception) { say("Unerwarteter Fehler: ${e.message ?: e.javaClass.simpleName}") }
            finally {
                ticker.cancel()
                viewer.invalidate() // der Kern ändert Dokumente ohne Zutun der Ansicht; gezeichnet wird nur auf Anforderung
                withContext(NonCancellable) { ticker.join() }
                update { copy(busy = null) }
            }
        }
        return true
    }

    private inner class Progress : ProgressListener {
        @Volatile var fraction = -1f; @Volatile var stage = ""
        override fun onProgress(fraction: Float, stage: String): Boolean { this.fraction = fraction.coerceIn(0f, 1f); this.stage = stage.swiss(); return !cancelRequested }
    }

    internal fun activeDoc(): Doc = s.activeId?.let { docs[it] } ?: throw NativeException("Dieses Objekt ist noch nicht verarbeitet")

    /** Ergebnis einer ändernden Operation übernehmen. [geometry] = Form hat sich geändert, abgeleitete Werte verfallen. */
    internal fun changed(id: String, r: JSONObject, geometry: Boolean = true, keepRedo: Boolean = false): DocInfo {
        val doc = docs.getValue(id)
        val o = r.optJSONObject("info") ?: r
        val info = DocInfo.from(if (o.has("hasMesh")) o else doc.run("info"))
        setInfo(id, info)
        if (geometry) {
            update {
                copy(redo = if (keepRedo) redo else emptyList(), holes = null, holeSelected = -1, compare = compare.copy(stats = null), measure = measure.copy(outdated = measure.list.isNotEmpty(), pending = emptyList()),
                    print = print.copy(report = null, orientations = null, chosen = -1))
            }
            markDirty(id)
            if (id == s.activeId) { if (r.has("features") && r.opt("features") is org.json.JSONArray) cad.adopt(r) else cad.refresh(info) }
        }
        return info
    }

    override fun run(title: String, op: String, args: JSONObject) {
        val id = s.activeId ?: return
        val selection = op.startsWith("select.") && op != "select.delete" && op != "select.keep"
        launchOp(title, quick = selection) { p ->
            val r = activeDoc().run(op, args, p)
            changed(id, r, geometry = !selection)
            when {
                r.has("removed") -> r.optLong("removed").let { n -> say(when {
                    n == 0L -> "Nichts zu entfernen gefunden"
                    op.startsWith("cloud") -> "${fmtCount(n)} Punkte entfernt"
                    op == "mesh.islands" -> if (n == 1L) "1 loses Teil entfernt" else "${fmtCount(n)} lose Teile entfernt"
                    else -> "Auflagefläche entfernt"
                }) }
                r.has("filled") -> r.optInt("filled").let { n -> say(if (n == 0) "Keine passenden Löcher gefunden" else if (n == 1) "1 Loch geschlossen" else "$n Löcher geschlossen") }
                r.has("changed") -> r.optLong("changed").let { n -> say(if (n == 0L) "Keine Stacheln gefunden" else "${fmtCount(n)} Punkte korrigiert") }
            }
            afterTool()
        }
    }

    override fun undo() {
        val id = s.activeId ?: return
        val name = s.info?.undoName.orEmpty()
        launchOp("Rückgängig", quick = true) { changed(id, activeDoc().run("undo"), keepRedo = true); update { copy(redo = redo + name) }; afterTool() }
    }

    override fun redo() {
        val id = s.activeId ?: return
        launchOp("Wiederholen", quick = true) { changed(id, activeDoc().run("redo"), keepRedo = true); update { copy(redo = redo.dropLast(1)) }; afterTool() }
    }

    // ---- Verarbeiten ----------------------------------------------------------------------------

    private fun fuseInto(id: String, args: JSONObject, p: ProgressListener) {
        val fresh = docs[id] == null
        val doc = docs[id] ?: Doc()
        val r = try { doc.run("fuse", args.put("dir", store.scanDir(projectId, id).path), p) } catch (e: Throwable) { if (fresh) doc.close(); throw e }
        docs[id] = doc
        editProject { q -> q.copy(items = q.items.map { if (it.id == id) it.copy(fused = true) else it }) }
        changed(id, r)
        previews.remove(id)?.let { old -> sync.releaseAfterScene(old) }
    }

    override fun oneTap(quality: Int) {
        val it = s.active ?: return
        launchOp("Scan wird verarbeitet") { p ->
            if (it.hasFrames) fuseInto(it.id, json("voxel" to 0, "optimize" to true, "removeBase" to true, "color" to true), p)
            val doc = activeDoc()
            val r = doc.run("mesh.fromCloudOneTap", json("quality" to quality, "dir" to if (it.hasFrames) store.scanDir(projectId, it.id).path else null), p)
            val info = changed(it.id, r)
            doc.run("mesh.setOriginal")
            changed(it.id, doc.run("info"))
            update { copy(tool = null, view = view.copy(points = false, shade = if (info.hasTexture || info.hasColor) Shade.COLOR else Shade.SHADED)) }
            sync.fit()
            // Der Kern lässt die Standfläche offen und verzichtet ohne Farbbilder auf die Textur: beides sagen statt verschweigen
            say(listOfNotNull("Fertig: ${fmtCount(info.faces)} Dreiecke.", "Ohne Textur, da keine brauchbaren Farbbilder vorliegen.".takeIf { _ -> r.has("textured") && !r.optBoolean("textured") },
                "Grosse Öffnungen sind noch offen: „Bearbeiten › Löcher“.".takeIf { !info.closed }).joinToString(" "))
        }
    }

    override fun fuse(voxel: Double, optimize: Boolean, removeBase: Boolean, color: Boolean) {
        val it = s.active ?: return
        launchOp("Fusion") { p ->
            fuseInto(it.id, json("voxel" to voxel, "optimize" to optimize, "removeBase" to removeBase, "color" to color), p)
            update { copy(tool = Tool.CLOUD, view = view.copy(points = true)) }
            sync.fit()
        }
    }

    override fun createMesh(tsdf: Boolean, depth: Int, watertight: Boolean, faces: Long) {
        val id = s.activeId ?: return
        launchOp("Netz wird erzeugt") { p ->
            val doc = activeDoc()
            changed(id, doc.run("mesh.create", json("method" to if (tsdf) "tsdf" else "poisson", "depth" to depth, "trim" to if (watertight) 0 else 6, "faces" to faces), p))
            doc.run("mesh.setOriginal")
            changed(id, doc.run("info"))
            update { copy(tool = Tool.MESH_OPT, view = view.copy(points = false)) }
        }
    }

    override fun buildTexture(size: Int, correction: Boolean) {
        val it = s.active ?: return
        launchOp("Textur wird berechnet") { p ->
            changed(it.id, activeDoc().run("texture.build", json("dir" to store.scanDir(projectId, it.id).path, "size" to size, "correction" to correction), p))
            update { copy(view = view.copy(shade = Shade.COLOR)) }
        }
    }

    // ---- Oberfläche -----------------------------------------------------------------------------

    private fun EditorState.defaultTool(): Tool? = if (active?.unprocessed == true) Tool.ONE_TAP else if (info?.hasMesh == false && info != null) Tool.MESH else null

    /** Beim Bearbeiten der Punktwolke ist sie auch zu sehen, danach wieder das Netz. */
    private fun EditorState.showing(t: Tool?) = view.copy(points = t == Tool.CLOUD || (view.points && tool != Tool.CLOUD))

    override fun mode(m: Mode) {
        update { copy(mode = m, align = null, panelOpen = true, cad = cad.copy(role = null), tool = when (m) {
            Mode.PROCESS -> defaultTool()
            Mode.EDIT -> null
            Mode.CAD -> if (cad.analyzed) Tool.CAD_FEATURES else Tool.CAD_DETECT
            Mode.MEASURE -> Tool.M_DISTANCE
            Mode.COMPARE -> Tool.CMP_MAP
            Mode.PRINT -> Tool.P_CHECK
        }).let { n -> n.copy(view = showing(n.tool)) } }
        toolChanged()
    }

    override fun tool(t: Tool?) {
        // Erste Schnittlage waagrecht: frisch gescannte Teile haben Y oben, aufgestellte Z
        val level = if (s.info?.up == "y") CutAxis.Y else CutAxis.Z
        if (t == Tool.CUT && s.cut == CutState()) update { copy(cut = cut.copy(plane = cut.plane.copy(axis = level))) }
        if (t == Tool.M_SECTION && s.measure.section == CutPlane()) update { copy(measure = measure.copy(section = measure.section.copy(axis = level))) }
        update { copy(tool = if (t == tool) (if (mode == Mode.EDIT || mode == Mode.PROCESS) null else t) else t, panelOpen = true, cad = cad.copy(role = null), measure = measure.copy(pending = emptyList())).let { n -> n.copy(view = showing(n.tool)) } }
        toolChanged()
    }

    override fun panel(open: Boolean) = update { copy(panelOpen = open) }

    private fun toolChanged() {
        if (s.active?.preview != false || !s.hasMesh) return
        val t = s.tool ?: return
        val needs = (t == Tool.HOLES && s.holes == null) || (s.mode == Mode.COMPARE && s.compare.stats == null && s.info?.hasOriginal == true) || (t == Tool.P_CHECK && s.print.report == null) ||
            (t == Tool.P_ORIENT && s.print.orientations == null)
        if (needs) launchOp(when (s.mode) { Mode.COMPARE -> "Abweichung wird berechnet"; Mode.PRINT -> "Druckbarkeit wird geprüft"; else -> "Löcher werden gesucht" }, quick = true) { afterTool(it) }
        if (t == Tool.M_BOX) measure.runBox()
    }

    /** Lädt nach, was das offene Werkzeug anzeigt. Läuft innerhalb eines Vorgangs. */
    internal fun afterTool(p: ProgressListener? = null) {
        val info = s.info ?: return
        if (!info.hasMesh) return
        val doc = activeDoc()
        when {
            s.tool == Tool.HOLES && s.holes == null -> { val h = Hole.list(doc.run("mesh.holes")); update { copy(holes = h) } }
            s.mode == Mode.COMPARE && s.compare.stats == null && info.hasOriginal -> compareNow(p)
            s.tool == Tool.P_CHECK && s.print.report == null -> print.checkNow(p)
            s.tool == Tool.P_ORIENT && s.print.orientations == null -> print.orientationsNow(p)
        }
    }

    private fun compareNow(p: ProgressListener?) {
        // Suchweite mit der Modellgrösse wachsen lassen: gross genug für echte Änderungen, ohne Gegenseiten zu treffen
        val reach = ((s.info?.diagonal ?: 100.0) * .05).coerceIn(1.0, 50.0)
        val st = CompareStats.from(activeDoc().run("compare.run", json("maxDist" to reach), p))
        val range = (st.p95 * 1.5).coerceIn(.02, 10.0)
        update { copy(compare = compare.copy(stats = st, range = niceRange(range))) }
    }

    override fun view(v: ViewState) = update { copy(view = v) }
    override fun camera(dir: String) = sync.camera(dir)
    override fun stageChanged() = sync.stageChanged()
    override fun covered(top: Int) = sync.covered(top)
    override fun select(s: SelectState) = update { copy(select = s) }
    override fun cut(c: CutState) = update { copy(cut = c) }
    override fun compare(c: CompareState) = update { copy(compare = c) }
    override fun runCompare() { launchOp("Abweichung wird berechnet", quick = true, wait = true) { compareNow(it) } }

    override fun applyCut() {
        val info = s.info ?: return
        val c = s.cut
        if (!c.plane.complete) return
        val id = s.activeId ?: return
        launchOp("Schneiden") { p ->
            changed(id, activeDoc().run("mesh.cut", json("n" to c.plane.normal.json(), "d" to c.plane.d(info), "cap" to c.cap), p))
            update { copy(cut = cut.copy(plane = CutPlane(axis = c.plane.axis, flip = c.plane.flip, fraction = if (c.plane.flip) 1f else 0f)), tool = null) }
        }
    }

    override fun fillHole(index: Int, flat: Boolean) = run("Loch wird geschlossen", "mesh.fillHole", json("index" to index, "mode" to if (flat) "flat" else "smooth"))
    override fun selectHole(index: Int) = update { copy(holeSelected = if (holeSelected == index) -1 else index) }

    override fun label(id: String) {
        val n = id.substringAfter(':').toIntOrNull() ?: return
        when (id.substringBefore(':')) { "hole" -> selectHole(n); "feature" -> cad.select(n); "measure" -> measure.select(n) }
    }

    /** Antippen des Modells. Läuft im Hintergrund; [Pick] ist in Weltkoordinaten. */
    internal fun tapped(x: Float, y: Float) {
        if (job?.isActive == true) return
        launchOp("Bitte warten", quick = true) {
            val hit = sync.pick(x, y, original = s.mode == Mode.COMPARE && s.compare.onlyOriginal)
            val target = sync.itemAt(hit.doc)
            if (s.align != null) { if (hit.hit && target != null) align.tapped(hit, target); return@launchOp }
            if (!hit.hit) { if (s.mode == Mode.CAD && s.cad.role == null) cad.select(-1); return@launchOp }
            if (target != null && target != s.activeId) { items.activateNow(target); return@launchOp }
            val pose = s.active?.pose ?: Pose.IDENTITY
            when {
                s.tool == Tool.CUT && s.cut.plane.axis == CutAxis.POINTS -> { val q = pose.inverse().point(hit.p); update { copy(cut = cut.copy(plane = cut.plane.copy(points = if (cut.plane.points.size >= 3) listOf(q) else cut.plane.points + q))) } }
                s.tool == Tool.HOLES -> { val q = pose.inverse().point(hit.p); s.holes.orEmpty().minByOrNull { h -> (h.center - q).length - h.diameter / 2 }?.let { h -> selectHole(h.index) } }
                s.mode == Mode.CAD -> cad.tapped(hit, pose)
                s.mode == Mode.MEASURE -> measure.tapped(hit, pose)
                s.tool == Tool.P_FACE -> print.placeOnFace(hit.face, it)
            }
        }
    }

    // ---- Speichern ------------------------------------------------------------------------------

    internal fun markDirty(id: String) {
        dirty += id
        saveJob?.cancel()
        saveJob = viewModelScope.launch(Dispatchers.IO) { delay(1500); EditorIo.scope.launch { saveDirty() } }
    }

    internal suspend fun saveDirty() = saveLock.withLock {
        var any = false
        for (id in dirty.toList()) {
            val doc = docs[id] ?: continue
            dirty -= id
            val file = store.docFile(projectId, id); val tmp = File(file.parentFile, "$id.tmp.scany")
            try {
                val info = DocInfo.from(doc.run("save", json("path" to tmp.path)))
                if (!tmp.renameTo(file)) { file.delete(); tmp.renameTo(file) }
                editProject { p -> p.copy(items = p.items.map { if (it.id == id) it.copy(fused = true, points = info.points, faces = info.faces) else it }) }
                any = true
            } catch (e: Exception) { tmp.delete(); dirty += id; say("Speichern fehlgeschlagen: ${e.message}") }
        }
        if (any) runCatching { sync.screenshot(store.thumb(projectId)) }
    }

    /** Dokumente aus dem Bestand nehmen, ohne einem laufenden Speichern in die Quere zu kommen. */
    internal suspend fun detach(id: String): List<Doc> = saveLock.withLock { dirty -= id; listOfNotNull(docs.remove(id), previews.remove(id)) }

    override fun back() { requests.tryEmit(UiRequest.Back) }

    override fun onCleared() {
        cancelRequested = true
        sync.stop()
        val running = job
        EditorIo.closing = EditorIo.scope.launch {
            running?.join()
            sync.join()
            runCatching { saveDirty() }
            saveLock.withLock {
                val all = docs.values + previews.values
                docs.clear(); previews.clear()
                delay(400) // letztes Bild des GL-Threads abwarten, bevor Dokumente und Ansicht freigegeben werden
                viewer.close()
                all.forEach { it.close() }
            }
        }
    }
}

sealed interface UiRequest {
    data object Back : UiRequest
    data object NewScan : UiRequest
    data class PickSaveLocation(val fileName: String, val mime: String) : UiRequest
    data class Share(val files: List<File>, val mime: String) : UiRequest
    data class OpenWith(val file: File, val mime: String) : UiRequest
    data class Copy(val text: String) : UiRequest
}

/** Der Kern schreibt teils mit ß; die Oberfläche durchgehend in Schweizer Schreibweise. */
internal fun String.swiss() = replace("ß", "ss")

/** Skalenendwert auf 1-2-5-Stufen runden, damit die Legende lesbare Zahlen zeigt. */
internal fun niceRange(v: Double): Float {
    if (v <= 0) return .1f
    val e = Math.pow(10.0, Math.floor(Math.log10(v)))
    return (listOf(1.0, 2.0, 5.0, 10.0).first { it * e >= v * .999 } * e).toFloat()
}
