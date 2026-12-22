package ch.scany.ui.editor.logic

import ch.scany.core.Doc
import ch.scany.core.NativeException
import ch.scany.core.Native
import ch.scany.core.ProgressListener
import ch.scany.core.json
import ch.scany.data.ItemKind
import ch.scany.data.ProjectItem
import ch.scany.ui.components.fmt
import ch.scany.ui.editor.*
import org.json.JSONArray
import org.json.JSONObject

class AlignController(private val vm: EditorViewModel) : AlignActions {
    private fun st(f: AlignState.() -> AlignState) = vm.update { copy(align = align?.f()) }
    /** Lage des beweglichen Objekts zu Beginn einer Handverschiebung. */
    private var nudgeBase: Pose? = null

    internal fun start(ids: List<String>) {
        val target = ids.first()
        vm.update { copy(align = AlignState(ids, target, ids[1], startPoses = ids.associateWith { item(it)?.pose ?: Pose.IDENTITY }), itemsOpen = false, panelOpen = true) }
        nudgeBase = null
        vm.sync.fit()
    }

    override fun set(a: AlignState) {
        val old = vm.s.align
        val changed = old?.source != a.source || old.target != a.target
        nudgeBase = null
        st { if (changed) a.copy(sourcePts = emptyList(), targetPts = emptyList(), nudge = Nudge()) else a.copy(nudge = Nudge(), show = when { a.mode == old?.mode -> a.show; a.mode == AlignMode.POINTS -> AlignShow.SOURCE; else -> AlignShow.BOTH }) }
    }

    private fun poseOf(id: String) = vm.s.item(id)?.pose ?: Pose.IDENTITY
    private fun setPose(id: String, pose: Pose) = vm.editProject { q -> q.copy(items = q.items.map { if (it.id == id) it.copy(pose = pose.floats()) else it }) }
    /** Nur Anzeige, ohne Projektdatei (beim Ziehen der Regler). */
    private fun previewPose(id: String, pose: Pose) = vm.update { copy(items = items.map { if (it.id == id) it.copy(item = it.item.copy(pose = pose.floats())) else it }) }

    private fun register(source: String, target: String, args: JSONObject, p: ProgressListener): AlignResult {
        val a = vm.docs[source] ?: throw NativeException("Das Objekt ist noch nicht verarbeitet")
        val b = vm.docs[target] ?: throw NativeException("Das Objekt ist noch nicht verarbeitet")
        val r = JSONObject(Native.docAlign(a.handle, b.handle, args.toString(), p).ifEmpty { "{}" })
        val res = AlignResult(r.optBoolean("ok"), r.num("fitness"), r.num("rmse"))
        // matrix: Ziel <- Quelle in Dokument-Koordinaten
        if (res.ok) setPose(source, poseOf(target) * Pose.from(r.optJSONArray("matrix")))
        st { copy(results = results + (source to res), nudge = Nudge()) }
        nudgeBase = null
        return res
    }

    private fun report(r: AlignResult, name: String) = vm.say(if (r.ok) "$name ausgerichtet: ${fmt(r.fitness * 100, 0)} % Überdeckung, ${fmt(r.rmse, 3)} mm" else "$name konnte nicht zugeordnet werden. Bitte über Punkte ausrichten.")

    override fun auto() {
        val a = vm.s.align ?: return
        vm.launchOp("Automatisch ausrichten") { p ->
            for (id in a.ids.filter { it != a.target }) {
                st { copy(source = id) }
                report(register(id, a.target, json("mode" to "auto"), p), vm.s.item(id)?.item?.name.orEmpty())
            }
            st { copy(show = AlignShow.BOTH) }
            vm.sync.fit()
        }
    }

    override fun markers() {
        val a = vm.s.align ?: return
        vm.launchOp("Über Marker ausrichten") { p -> report(register(a.source, a.target, json("mode" to "markers"), p), vm.s.item(a.source)?.item?.name.orEmpty()); st { copy(show = AlignShow.BOTH) }; vm.sync.fit() }
    }

    override fun points() {
        val a = vm.s.align ?: return
        val n = minOf(a.sourcePts.size, a.targetPts.size)
        if (n < 3) { vm.say("Es braucht mindestens drei Punktpaare"); return }
        fun arr(l: List<Vec3>) = JSONArray().apply { l.take(n).forEach { put(it.json()) } }
        vm.launchOp("Über Punkte ausrichten") { p ->
            report(register(a.source, a.target, json("mode" to "points", "src" to arr(a.sourcePts), "dst" to arr(a.targetPts)), p), vm.s.item(a.source)?.item?.name.orEmpty())
            st { copy(show = AlignShow.BOTH) }
            vm.sync.fit()
        }
    }

    override fun icp() {
        val a = vm.s.align ?: return
        vm.launchOp("Feinausrichtung") { p ->
            val init = poseOf(a.target).inverse() * poseOf(a.source)
            report(register(a.source, a.target, json("mode" to "icp", "init" to init.json(), "maxDist" to a.icpDist.toDouble()), p), vm.s.item(a.source)?.item?.name.orEmpty())
        }
    }

    override fun undoPoint() = st { if (sourcePts.size > targetPts.size) copy(sourcePts = sourcePts.dropLast(1), show = AlignShow.SOURCE) else copy(targetPts = targetPts.dropLast(1), show = if (targetPts.isEmpty()) AlignShow.SOURCE else AlignShow.TARGET) }

    /** Punkte abwechselnd: erst auf dem beweglichen, dann auf dem festen Objekt; die Ansicht wechselt mit. */
    internal fun tapped(hit: Pick, id: String) {
        val a = vm.s.align ?: return
        if (a.mode != AlignMode.POINTS) { if (id != a.target) st { copy(source = id) }; return }
        val p = vm.s.item(id)?.pose?.inverse()?.point(hit.p) ?: return
        val both = a.show == AlignShow.BOTH
        when (id) {
            a.source -> if (a.sourcePts.size <= a.targetPts.size) st { copy(sourcePts = sourcePts + p, show = if (both) show else AlignShow.TARGET) } else vm.say("Jetzt den gleichen Punkt auf dem festen Objekt antippen")
            a.target -> if (a.targetPts.size < a.sourcePts.size) st { copy(targetPts = targetPts + p, show = if (both) show else AlignShow.SOURCE) } else vm.say("Zuerst einen Punkt auf dem beweglichen Objekt antippen")
        }
    }

    override fun nudge(n: Nudge) {
        val a = vm.s.align ?: return
        val base = nudgeBase ?: poseOf(a.source).also { nudgeBase = it }
        val c = base.point(vm.s.item(a.source)?.info?.center ?: Vec3.ZERO)
        val t = Vec3(n.x.toDouble(), n.y.toDouble(), n.z.toDouble())
        st { copy(nudge = n) }
        previewPose(a.source, Pose.translation(c + t) * Pose.rotation(n.rx.toDouble(), n.ry.toDouble(), n.rz.toDouble()) * Pose.translation(-c) * base)
    }

    override fun applyNudge() {
        val a = vm.s.align ?: return
        setPose(a.source, poseOf(a.source)); nudgeBase = null
        st { copy(nudge = Nudge()) }
    }

    override fun reset() {
        val a = vm.s.align ?: return
        vm.editProject { q -> q.copy(items = q.items.map { i -> a.startPoses[i.id]?.let { i.copy(pose = it.floats()) } ?: i }) }
        nudgeBase = null
        st { copy(results = emptyMap(), sourcePts = emptyList(), targetPts = emptyList(), nudge = Nudge(), show = if (mode == AlignMode.POINTS) AlignShow.SOURCE else AlignShow.BOTH) }
    }

    override fun close() { applyNudge(); vm.update { copy(align = null, checked = emptySet()) } }

    override fun merge() { val a = vm.s.align ?: return; applyNudge(); mergeItems(a.ids, a.mergeMesh) }

    internal fun mergeItems(ids: List<String>, mesh: Boolean) {
        vm.launchOp("Zusammenführen") { p ->
            ids.forEach { vm.load(it, p) }
            val list = ids.map { vm.docs[it] ?: throw NativeException("„${vm.s.item(it)?.item?.name}“ ist noch nicht verarbeitet") }
            val poses = JSONArray(); ids.forEach { id -> poseOf(id).m.forEach { poses.put(it) } }
            val h = Native.docMerge(LongArray(list.size) { list[it].handle }, json("poses" to poses, "voxel" to 0, "mesh" to mesh).toString(), p)
            if (h == 0L) throw NativeException("Zusammenführen fehlgeschlagen")
            val doc = Doc(h)
            val id = vm.store.newItemId()
            vm.docs[id] = doc
            vm.editProject { q ->
                val n = q.items.count { it.kind == ItemKind.MODEL } + 1
                q.copy(items = q.items.map { if (it.id in ids) it.copy(visible = false) else it } + ProjectItem(id, "Modell $n", ItemKind.MODEL))
            }
            val info = DocInfo.from(doc.run("info"))
            vm.setInfo(id, info)
            vm.markDirty(id)
            vm.update { copy(align = null, checked = emptySet(), mode = Mode.PROCESS, tool = if (info.hasMesh) null else Tool.CLOUD, itemsOpen = false) }
            vm.items.activateNow(id)
            vm.sync.fit()
            vm.say("${ids.size} Objekte zusammengeführt")
        }
    }
}
