package ch.scany.ui.editor.logic

import androidx.lifecycle.viewModelScope
import ch.scany.core.Doc
import ch.scany.core.SceneItem
import ch.scany.core.json
import ch.scany.ui.editor.*
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import org.json.JSONArray
import org.json.JSONObject
import java.io.File

/** Überträgt den Zustand in die native Ansicht (nur Änderungen) und meldet Beschriftungslagen und Zeichnungen zurück. */
@OptIn(ExperimentalCoroutinesApi::class)
class ViewerSync(private val vm: EditorViewModel) {
    val labels = MutableStateFlow<List<ScreenLabel>>(emptyList())
    val stroke = MutableStateFlow<Stroke2D?>(null)
    /** Pixel je dp, von der Oberfläche gesetzt (Pinselgrösse). */
    @Volatile var density = 2.5f

    private val thread = Dispatchers.Default.limitedParallelism(1)
    private val scope = CoroutineScope(SupervisorJob() + thread)
    private val camera = Channel<Unit>(Channel.CONFLATED)
    private val drawing = Channel<Pair<JSONObject, Boolean>>(Channel.UNLIMITED)
    @Volatile private var sceneIds: List<String> = emptyList()
    private var lastScene: Any? = null
    private val last = HashMap<String, String>()
    private var lastLabels: List<Label3D> = emptyList()
    private var placed = false

    fun start() {
        val v = vm.viewer
        v.onTap = { x, y -> vm.tapped(x, y) }
        v.onCameraChanged = { camera.trySend(Unit) }
        scope.launch { vm.state.collect { runCatching { apply(it) } } }
        scope.launch { for (u in camera) { runCatching { project() }; delay(8) } }
        scope.launch { for ((args, done) in drawing) select(args, done) }
    }

    fun stop() {
        val v = vm.viewer
        v.onTap = null; v.onDraw = null; v.onCameraChanged = null; v.onLongPress = null
        scope.cancel()
    }
    /** Wartet, bis kein Befehl mehr in der nativen Ansicht läuft. */
    suspend fun join() { scope.coroutineContext[Job]?.join() }

    // ---- Zustand -> Ansicht ---------------------------------------------------------------------

    private fun send(cmd: String, args: JSONObject) {
        val t = args.toString()
        if (last.put(cmd, t) != t) vm.viewer.command(cmd, args)
    }

    private fun apply(s: EditorState) {
        applyScene(s)
        val map = s.mode == Mode.COMPARE && s.compare.stats != null && s.align == null
        val mode = when {
            s.align != null -> "shaded"
            map -> "heatmap"
            s.mode == Mode.CAD && s.cad.analyzed && s.cad.showColors -> "features"
            else -> s.view.shade.key
        }
        val original = when { s.mode != Mode.COMPARE -> 0; s.tool == Tool.CMP_OVERLAY -> 1; s.tool == Tool.CMP_SPLIT -> 2; else -> 0 }
        send("style", json("mode" to mode, "wire" to s.view.wire, "points" to (s.view.points || (s.active?.info?.hasMesh == false)), "pointSize" to s.view.pointSize.toDouble(), "grid" to s.view.grid, "axes" to s.view.axes,
            "ortho" to s.view.ortho, "heatRange" to s.compare.range.toDouble(), "original" to original,
            // „Nur Original“ = Teilung ganz aufgezogen
            "split" to (if (s.compare.onlyOriginal && original != 0) 1.0 else s.compare.split.toDouble())).also { if (s.compare.onlyOriginal && original != 0) it.put("original", 2) })
        applyClip(s)
        send("highlight", JSONObject().put("ids", JSONArray().apply { if (s.mode == Mode.CAD) highlightOf(s.cad).forEach { put(it) } }))
        send("overlay", JSONObject().put("items", JSONArray().apply { overlaysOf(s).forEach { put(it.json()) } }))
        vm.viewer.onDraw = if (s.mode == Mode.EDIT && s.tool == Tool.SELECT && s.select.kind != DrawKind.NONE && s.busy == null && s.hasMesh) ::onDraw else null
        val l = labelsOf(s)
        if (l != lastLabels) { lastLabels = l; project() }
    }

    private fun applyScene(s: EditorState) {
        val a = s.align
        val list = s.items.mapNotNull { i ->
            val h = (vm.docs[i.id] ?: vm.previews[i.id])?.handle ?: return@mapNotNull null
            val visible = if (a != null) i.id in setOf(a.source, a.target) && (a.show == AlignShow.BOTH || (a.show == AlignShow.SOURCE) == (i.id == a.source)) else i.item.visible || i.id == s.activeId
            val color = if (a == null) i.item.color else if (i.id == a.source) ColorSource else ColorTarget
            i.id to SceneItem(h, i.item.pose.toFloatArray(), visible, i.id == s.activeId, color)
        }
        val key = list.map { (id, e) -> listOf(id, e.doc, e.pose.toList(), e.visible, e.active, e.color) }
        if (key == lastScene) return
        lastScene = key
        sceneIds = list.map { it.first }
        vm.viewer.setScene(list.map { it.second })
        project()
    }

    private fun applyClip(s: EditorState) {
        val info = s.info
        val plane = when {
            info == null || s.align != null -> null
            s.mode == Mode.EDIT && s.tool == Tool.CUT -> s.cut.plane
            s.mode == Mode.MEASURE && s.tool == Tool.M_SECTION -> s.measure.section
            s.view.clip -> s.view.clipPlane
            else -> null
        }?.takeIf { it.complete }
        if (plane == null || info == null) { send("clip", json("enabled" to false)); return }
        val (n, d) = (s.active?.pose ?: Pose.IDENTITY).plane(plane.normal, plane.d(info))
        send("clip", json("enabled" to true, "n" to n.json(), "d" to d))
    }

    private fun project() {
        if (lastLabels.isEmpty()) { labels.value = emptyList(); return }
        val r = vm.viewer.command("project", JSONObject().put("points", JSONArray().apply { lastLabels.forEach { put(it.p.json()) } })).optJSONArray("points") ?: return
        labels.value = lastLabels.mapIndexedNotNull { i, l -> r.optJSONArray(i)?.let { q -> ScreenLabel(l, q.num(0).toFloat(), q.num(1).toFloat(), q.num(2) > .5) } }
    }

    // ---- Befehle --------------------------------------------------------------------------------

    fun camera(dir: String) { scope.launch { runCatching { vm.viewer.command("view", json("dir" to dir)) }; repeat(24) { runCatching { project() }; delay(25) } } }
    fun fit() = camera("fit")

    /** Die neue Grösse gilt erst, wenn der GL-Thread sie übernommen hat; darum kurz nachführen. Beim ersten Mal einpassen. */
    fun covered(top: Int) { scope.launch { runCatching { send("inset", json("top" to top)) } } }
    fun stageChanged() {
        if (!placed) { placed = true; fit(); return }
        scope.launch { repeat(8) { delay(40); runCatching { project() } } }
    }
    fun itemAt(index: Int): String? = sceneIds.getOrNull(index)
    suspend fun pick(x: Float, y: Float, original: Boolean = false): Pick = withContext(thread) {
        Pick.from(vm.viewer.command(if (original) "pickOriginal" else "pick", json("x" to x.toDouble(), "y" to y.toDouble())))
    }
    fun screenshot(file: File) { vm.viewer.command("screenshot", json("path" to file.path, "w" to 640, "h" to 400)) }

    /** Dokument erst freigeben, wenn die Szene es nicht mehr benutzt. */
    fun releaseAfterScene(old: Doc) { scope.launch { applyScene(vm.state.value); old.close() } }

    // ---- Auswahl zeichnen -----------------------------------------------------------------------

    private var pts = ArrayList<Float>()
    private var brushFrom = 0

    private fun onDraw(phase: Int, x: Float, y: Float) {
        val sel = vm.state.value.select
        val radius = sel.radiusDp * density
        if (phase == 3) { stroke.value = null; pts = ArrayList(); return }
        if (phase == 0) { pts = ArrayList(); brushFrom = 0 }
        if (sel.kind == DrawKind.RECT && pts.size >= 4) { pts[2] = x; pts[3] = y }
        else if (pts.size < 2 || phase == 2 || kotlin.math.hypot(pts[pts.size - 2] - x, pts[pts.size - 1] - y) > 3f) { pts.add(x); pts.add(y) }
        if (sel.kind == DrawKind.RECT && pts.size == 2) { pts.add(x); pts.add(y) }
        if (sel.kind == DrawKind.BRUSH) {
            if (phase == 2 || pts.size - brushFrom >= 12) { sendSelect(sel, pts.subList(brushFrom, pts.size).toList(), radius, phase == 2); brushFrom = maxOf(0, pts.size - 2) }
        } else if (phase == 2 && pts.size >= (if (sel.kind == DrawKind.RECT) 4 else 6)) sendSelect(sel, pts.toList(), radius, true)
        stroke.value = if (phase == 2) null else Stroke2D(sel.kind, pts.toList(), radius, sel.subtract)
    }

    private fun sendSelect(sel: SelectState, points: List<Float>, radius: Float, done: Boolean) {
        val a = JSONArray(); points.forEach { a.put(it.toDouble()) }
        drawing.trySend(json("kind" to sel.kind.key, "points" to a, "radius" to radius.toDouble(), "op" to if (sel.subtract) "sub" else "add", "through" to sel.through) to done)
    }

    private fun select(args: JSONObject, done: Boolean) {
        val r = runCatching { vm.viewer.command("select", args) }.getOrNull() ?: return
        val id = vm.state.value.activeId ?: return
        if (done || r.has("selected")) vm.update { copy(items = items.map { if (it.id == id && it.info != null) it.copy(info = it.info.copy(selected = r.optLong("selected"))) else it }) }
    }
}
