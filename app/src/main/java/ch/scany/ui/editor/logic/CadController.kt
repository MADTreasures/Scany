package ch.scany.ui.editor.logic

import ch.scany.core.NativeException
import ch.scany.core.json
import ch.scany.ui.editor.*
import org.json.JSONArray
import org.json.JSONObject
import kotlin.math.abs

class CadController(private val vm: EditorViewModel) : CadActions {
    private fun cad(f: CadState.() -> CadState) = vm.update { copy(cad = cad.f()) }

    /** Merkmale aus dem Dokument holen (nach Laden, Undo oder Netzänderungen). Blockiert. */
    internal fun refresh(info: DocInfo) {
        if (info.features > 0) adopt(vm.activeDoc().run("cad.features"))
        else cad { copy(analyzed = false, features = emptyList(), selected = -1, relations = null, role = null, distance = null, filter = null) }
    }

    internal fun adopt(r: JSONObject) {
        val list = r.optJSONArray("features").mapObjects(Feature::from)
        cad {
            copy(analyzed = true, noise = r.num("noise", noise), tolerance = r.num("tolerance", tolerance), features = list, relations = null,
                selected = if (list.any { it.id == selected }) selected else -1, filter = filter?.takeIf { t -> list.any { it.type == t } })
        }
    }

    private fun op(title: String, op: String, args: JSONObject, done: (JSONObject) -> Unit = {}) {
        val id = vm.s.activeId ?: return
        vm.launchOp(title) { p ->
            val r = vm.activeDoc().run(op, args, p)
            vm.changed(id, r)
            done(r)
        }
    }

    override fun analyze(sensitivity: Float, tolerance: Double) {
        val id = vm.s.activeId ?: return
        vm.launchOp("Geometrie wird erkannt") { p ->
            val r = vm.activeDoc().run("cad.analyze", json("sensitivity" to sensitivity.toDouble(), "tolerance" to tolerance, "minArea" to 0), p)
            adopt(r)
            vm.changed(id, r, geometry = false)
            vm.update { copy(redo = emptyList()) }
            vm.markDirty(id)
            val n = vm.s.cad.features.count { it.type != FeatureType.FREEFORM }
            if (n == 0) vm.say("Keine regelmässigen Formen erkannt. Empfindlichkeit erhöhen oder Flächen auswählen und „Auswahl als …“ verwenden.")
            else vm.update { copy(tool = Tool.CAD_FEATURES) }
        }
    }

    override fun filter(t: FeatureType?) = cad { copy(filter = if (filter == t) null else t) }
    override fun select(id: Int) = vm.update { copy(cad = cad.copy(selected = id, role = null, distance = null), tool = if (id >= 0 && tool != Tool.CAD_ADD) Tool.CAD_FEATURES else tool, panelOpen = panelOpen || id >= 0) }
    override fun colors(on: Boolean) = cad { copy(showColors = on) }
    override fun edit(id: Int, title: String, args: JSONObject) = op(title, "cad.edit", args.put("id", id))
    override fun remove(id: Int) = op("Merkmal wird entfernt", "cad.remove", json("id" to id)) { cad { copy(selected = -1) } }
    override fun pick(role: PickRole?) = cad { copy(role = role, distance = null) }
    override fun distance(d: DistanceEdit?) = cad { copy(distance = d) }

    override fun applyDistance(value: Double) {
        val c = vm.s.cad
        val d = c.distance ?: return
        cad { copy(distance = null) }
        op("Abstand wird gesetzt", "cad.distance", json("a" to d.a, "b" to d.b, "distance" to value))
    }

    override fun relations(angleTol: Double, distTol: Double) {
        vm.launchOp("Beziehungen werden gesucht", quick = true, wait = true) { p ->
            val r = vm.activeDoc().run("cad.relations", json("angleTol" to angleTol, "distTol" to distTol), p)
            cad { copy(relations = Relation.list(r)) }
        }
    }

    override fun correct(parallelPerpendicular: Boolean, coaxial: Boolean, round: Boolean, angleTol: Double, only: List<Int>?) =
        op("Geometrie wird korrigiert", "cad.correct", json("parallelPerpendicular" to parallelPerpendicular, "coaxial" to coaxial, "roundDimensions" to round, "angleTol" to angleTol,
            "only" to only?.let { JSONArray(it) })) { vm.say("Geometrie korrigiert") }

    override fun add(n: NewFeature) = cad { copy(add = n) }

    override fun applyAdd() {
        val n = vm.s.cad.add
        val p = n.point ?: return
        val base = json("point" to p.json(), "axis" to n.normal.json())
        val done: (JSONObject) -> Unit = { cad { copy(add = add.copy(point = null)) } }
        when (n.shape) {
            NewShape.BORE -> op("Bohrung wird erstellt", "cad.addBore", base.put("diameter", n.diameter).put("depth", if (n.through) 0.0 else n.depth), done)
            NewShape.SHAFT -> op("Zapfen wird erstellt", "cad.addShaft", base.put("diameter", n.diameter).put("height", n.depth), done)
            NewShape.BOX, NewShape.POCKET -> op(if (n.shape == NewShape.BOX) "Quader wird erstellt" else "Tasche wird erstellt", "cad.addBox",
                base.put("u", inPlaneU(n.normal, n.rotation).json()).put("length", n.length).put("width", n.width).put("height", if (n.shape == NewShape.BOX) n.depth else -n.depth), done)
        }
    }

    override fun fitSelection(type: FeatureType?) = op("Form wird eingepasst", "cad.fitSelection", json("type" to (type?.key ?: "auto"))) { r -> select(r.optInt("id", -1)) }

    internal fun tapped(hit: Pick, pose: Pose) {
        val s = vm.s
        val inv = pose.inverse()
        if (s.tool == Tool.CAD_ADD) {
            // Auf erkannten Ebenen die exakte Normale verwenden, sonst die Flächennormale am Punkt
            val plane = s.cad.find(hit.feature)?.takeIf { it.type == FeatureType.PLANE }
            cad { copy(add = add.copy(point = inv.point(hit.p), normal = plane?.axis ?: inv.dir(hit.n).normalized(), onFeature = plane?.id ?: -1)) }
            return
        }
        if (!s.cad.analyzed) throw NativeException("Zuerst „Geometrie erkennen“ antippen")
        val role = s.cad.role
        if (role == null) { select(hit.feature); return }
        val other = s.cad.find(hit.feature)
        val own = s.cad.find(s.cad.selected)
        if (other == null || own == null) { vm.say("Hier wurde keine Form erkannt"); return }
        if (other.id == own.id) { vm.say("Bitte ein anderes Merkmal antippen"); return }
        cad { copy(role = null) }
        when (role) {
            PickRole.DISTANCE -> {
                // Ein Kreis ist nur der Rand seiner Bohrung oder Welle; bewegt wird diese
                val moved = if (own.type == FeatureType.CIRCLE) s.cad.find(own.b) ?: own else own
                cad { copy(distance = DistanceEdit(other.id, moved.id, featureDistance(other, moved), other.type.isAxial && moved.type.isAxial)) }
            }
            else -> {
                if (role == PickRole.COAXIAL && !other.type.isAxial) { vm.say("Dafür wird eine Bohrung oder Welle benötigt"); return }
                val id = s.activeId ?: return
                val r = vm.activeDoc().run("cad.edit", json("id" to own.id, "alignTo" to other.id, "alignMode" to when (role) { PickRole.PARALLEL -> 0; PickRole.PERPENDICULAR -> 1; else -> 2 }))
                vm.changed(id, r)
                vm.say("${s.cad.name(own.id)} ausgerichtet")
            }
        }
    }
}

/** Abstand zweier Ebenen, zweier Achsen oder einer Achse zu einer Ebene. */
internal fun featureDistance(a: Feature, b: Feature): Double {
    val v = b.p - a.p
    return when {
        a.type == FeatureType.PLANE -> abs(v.dot(a.axis))
        b.type == FeatureType.PLANE -> abs(v.dot(b.axis))
        a.type.isAxial -> (v - a.axis * v.dot(a.axis)).length
        b.type.isAxial -> (v - b.axis * v.dot(b.axis)).length
        else -> v.length
    }
}
