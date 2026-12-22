package ch.scany.ui.editor.logic

import ch.scany.core.NativeException
import ch.scany.core.json
import ch.scany.ui.components.fmt
import ch.scany.ui.components.fmtMm
import ch.scany.ui.editor.*
import org.json.JSONArray
import org.json.JSONObject
import kotlin.math.abs

class MeasureController(private val vm: EditorViewModel) : MeasureActions {
    private var nextId = 1
    private fun st(f: MeasureState.() -> MeasureState) = vm.update { copy(measure = measure.f()) }

    override fun snap(on: Boolean) = st { copy(snap = on) }
    override fun select(id: Int) = st { copy(selected = if (selected == id) -1 else id) }
    override fun delete(id: Int) = st { copy(list = list.filter { it.id != id }, selected = -1, outdated = outdated && list.size > 1) }
    override fun clear() = st { copy(list = emptyList(), pending = emptyList(), selected = -1, outdated = false) }
    override fun undoPoint() = st { copy(pending = pending.dropLast(1)) }
    override fun section(p: CutPlane) = st { copy(section = p) }

    private fun add(tool: Tool, value: String, anchor: Vec3, geos: List<Geo>, details: List<Pair<String, String>> = emptyList()) {
        val m = Measurement(nextId++, tool, value, details, anchor, geos)
        st { copy(list = list + m, selected = m.id, pending = emptyList()) }
    }

    internal fun tapped(hit: Pick, pose: Pose) {
        val s = vm.s
        val tool = s.tool ?: return
        // Einrasten nur in der Nähe: 2 % der Modellgrösse
        val near = hit.snap?.takeIf { s.measure.snap && (it - hit.p).length < (s.info?.diagonal ?: 0.0) * .02 }
        val q = if (near != null) hit.copy(p = near) else hit
        val doc = vm.activeDoc()
        val inv = pose.inverse()
        fun at(h: Pick) = json("face" to h.face, "p" to inv.point(h.p).json())
        when (tool) {
            Tool.M_DIAMETER -> {
                val r = doc.run("measure.round", at(hit))
                val kind = r.optString("kind")
                if (kind != "cylinder" && kind != "sphere") throw NativeException("An dieser Stelle ist nichts Rundes erkennbar")
                val c = pose.point(Vec3.from(r.optJSONArray("center"))); val ax = pose.dir(Vec3.from(r.optJSONArray("axis"))); val d = r.num("diameter")
                add(tool, "⌀ ${fmtMm(d)}", hit.p, listOf(Geo.circle(c, ax, d / 2), Geo.axis(c - ax * (d * .75), ax, d * 1.5)),
                    listOf("Form" to if (kind == "sphere") "Kugel" else if (r.optBoolean("concave")) "Bohrung" else "Welle", "Radius" to fmtMm(d / 2), "Abweichung" to "± ${fmtMm(r.num("rms"), 3)}"))
            }
            Tool.M_THICKNESS -> {
                val t = doc.run("measure.thickness", at(hit)).num("thickness", -1.0)
                if (t < 0) throw NativeException("Keine gegenüberliegende Fläche gefunden")
                val end = hit.p - hit.n.normalized() * t
                add(tool, fmtMm(t), hit.p, listOf(Geo.line(hit.p, end), Geo.point(hit.p), Geo.point(end)))
            }
            Tool.M_DISTANCE, Tool.M_ANGLE, Tool.M_SURFACE -> {
                val first = s.measure.pending.firstOrNull()
                if (first == null) { st { copy(pending = listOf(if (tool == Tool.M_ANGLE) hit else q)) }; return }
                pair(tool, first, if (tool == Tool.M_ANGLE) hit else q, pose)
            }
            Tool.M_CIRCLE -> {
                val p = s.measure.pending + q
                if (p.size < 3) { st { copy(pending = p) }; return }
                val r = doc.run("measure.circle", json("points" to JSONArray().apply { p.forEach { put(inv.point(it.p).json()) } }))
                if (!r.optBoolean("ok")) { st { copy(pending = emptyList()) }; throw NativeException("Die drei Punkte ergeben keinen Kreis") }
                val c = pose.point(Vec3.from(r.optJSONArray("center"))); val d = r.num("diameter")
                add(tool, "⌀ ${fmtMm(d)}", p.last().p, listOf(Geo.circle(c, pose.dir(Vec3.from(r.optJSONArray("normal"))), d / 2), Geo.point(c)), listOf("Radius" to fmtMm(d / 2)))
            }
            else -> Unit
        }
    }

    private fun pair(tool: Tool, a: Pick, b: Pick, pose: Pose) {
        val doc = vm.activeDoc(); val inv = pose.inverse()
        val mid = (a.p + b.p) * .5
        when (tool) {
            Tool.M_DISTANCE -> {
                val d = inv.dir(b.p - a.p)
                add(tool, fmtMm(d.length), mid, listOf(Geo.line(a.p, b.p), Geo.point(a.p), Geo.point(b.p)), listOf("Δx" to fmtMm(abs(d.x)), "Δy" to fmtMm(abs(d.y)), "Δz" to fmtMm(abs(d.z))))
            }
            Tool.M_ANGLE -> {
                val w = doc.run("measure.angle", json("f1" to a.face, "f2" to b.face)).num("angle")
                val l = (vm.s.info?.diagonal ?: 50.0) * .08
                add(tool, "${fmt(w, 1)}°", mid, listOf(Geo.line(a.p, a.p + a.n * l), Geo.line(b.p, b.p + b.n * l), Geo.point(a.p), Geo.point(b.p)), listOf("Ergänzung" to "${fmt(180 - w, 1)}°"))
            }
            else -> {
                val r = doc.run("measure.geodesic", json("a" to inv.point(a.p).json(), "fa" to a.face, "b" to inv.point(b.p).json(), "fb" to b.face))
                val path = points(r.optJSONArray("path")).map(pose::point)
                add(tool, fmtMm(r.num("length")), path.getOrNull(path.size / 2) ?: mid, listOf(Geo.polyline(path.ifEmpty { listOf(a.p, b.p) }), Geo.point(a.p), Geo.point(b.p)), listOf("Luftlinie" to fmtMm((a.p - b.p).length)))
            }
        }
    }

    private fun points(a: JSONArray?): List<Vec3> = if (a == null) emptyList() else List(a.length()) { Vec3.from(a.optJSONArray(it)) }

    override fun runSection() {
        val s = vm.s; val info = s.info ?: return
        val plane = s.measure.section
        if (!plane.complete) return
        val pose = s.active?.pose ?: Pose.IDENTITY
        vm.launchOp("Schnitt wird berechnet", quick = true) { p ->
            val r = vm.activeDoc().run("measure.section", json("n" to plane.normal.json(), "d" to plane.d(info)), p)
            val loops = r.optJSONArray("loops").mapObjects<JSONObject> { it }.sortedByDescending { it.num("length") }
            if (loops.isEmpty()) throw NativeException("Die Ebene schneidet das Modell nicht")
            val lines = loops.take(12).map { l -> points(l.optJSONArray("points")).let { q -> if (q.size > 800) q.filterIndexed { i, _ -> i % (q.size / 800 + 1) == 0 } else q }.map(pose::point) }
            val top = loops.first()
            add(Tool.M_SECTION, "${fmt(top.num("width"))} × ${fmtMm(top.num("height"))}", lines.first().maxByOrNull { it.z } ?: pose.point(info.center), lines.filter { it.size > 1 }.map { Geo.polyline(it, closed = true) },
                loops.take(6).mapIndexed { i, l -> "Kontur ${i + 1}" to "${fmt(l.num("width"))} × ${fmt(l.num("height"))} mm, Umfang ${fmtMm(l.num("length"), 1)}" })
        }
    }

    override fun runBox() {
        val s = vm.s; val info = s.info ?: return
        if (s.measure.list.any { it.tool == Tool.M_BOX } && !s.measure.outdated) return
        val pose = s.active?.pose ?: Pose.IDENTITY
        val h = info.size * .5
        fun c(i: Int) = pose.point(info.center + Vec3(if (i and 1 == 0) -h.x else h.x, if (i and 2 == 0) -h.y else h.y, if (i and 4 == 0) -h.z else h.z))
        val edges = listOf(0 to 1, 2 to 3, 4 to 5, 6 to 7, 0 to 2, 1 to 3, 4 to 6, 5 to 7, 0 to 4, 1 to 5, 2 to 6, 3 to 7)
        st { copy(list = list.filter { it.tool != Tool.M_BOX }) }
        add(Tool.M_BOX, "${fmt(info.size.x, 1)} × ${fmt(info.size.y, 1)} × ${fmtMm(info.size.z, 1)}", c(7), edges.map { (a, b) -> Geo.line(c(a), c(b), Geo.Info) },
            info.axisNames.zip(listOf(info.size.x, info.size.y, info.size.z).map { fmtMm(it) }) + listOfNotNull(if (info.closed) "Volumen" to "${fmt(info.volume / 1000)} cm³" else null, "Oberfläche" to "${fmt(info.area / 100)} cm²"))
    }

    override fun copyAll() {
        val s = vm.s
        vm.requests.tryEmit(UiRequest.Copy(measurementText(s.projectName, s.active?.item?.name.orEmpty(), s.measure.list)))
        vm.say("Messwerte kopiert")
    }
}

internal fun measurementText(project: String, item: String, list: List<Measurement>): String = buildString {
    append("$project – $item\n")
    list.forEachIndexed { i, m ->
        append("${i + 1}. ${m.tool.label}: ${m.value}")
        if (m.details.isNotEmpty()) append(m.details.joinToString(", ", " (", ")") { "${it.first} ${it.second}" })
        append('\n')
    }
}
