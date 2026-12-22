package ch.scany.ui.editor.logic

import ch.scany.core.ProgressListener
import ch.scany.core.json
import ch.scany.ui.editor.*
import org.json.JSONObject

class PrintController(private val vm: EditorViewModel) : PrintActions {
    private fun st(f: PrintState.() -> PrintState) = vm.update { copy(print = print.f()) }

    override fun set(p: PrintState) {
        val old = vm.s.print
        st { p }
        if (p.report != null && (old.material != p.material || old.minWall != p.minWall || old.overhang != p.overhang)) check()
    }

    internal fun checkNow(p: ProgressListener?) {
        val s = vm.s.print
        val r = PrintReport.from(vm.activeDoc().run("print.check", json("overhang" to s.overhang, "minWall" to s.minWall, "density" to s.material.density), p))
        st { copy(report = r) }
    }

    internal fun orientationsNow(p: ProgressListener?) {
        val r = Orientation.list(vm.activeDoc().run("print.orientations", json("overhang" to vm.s.print.overhang), p))
        st { copy(orientations = r) }
    }

    override fun check() { vm.launchOp("Druckbarkeit wird geprüft", quick = true, wait = true) { checkNow(it) } }
    override fun orientations() { vm.launchOp("Aufstellungen werden gesucht", quick = true) { orientationsNow(it) } }

    /** Druckfunktionen rechnen im Dokument; eine Lage aus dem Ausrichten vorher fest übernehmen. */
    private fun bakePose(id: String, p: ProgressListener?) {
        val pose = vm.s.item(id)?.pose ?: return
        if (pose.isIdentity) return
        vm.activeDoc().run("transform", json("matrix" to pose.json()), p)
        vm.editProject { q -> q.copy(items = q.items.map { if (it.id == id) it.copy(pose = Pose.IDENTITY.floats()) else it }) }
    }

    private fun op(title: String, op: String, args: JSONObject, thenCheck: Boolean = true, done: () -> Unit = {}) {
        val id = vm.s.activeId ?: return
        vm.launchOp(title) { p -> apply(id, op, args, p, thenCheck); done() }
    }

    private fun apply(id: String, op: String, args: JSONObject, p: ProgressListener?, thenCheck: Boolean) {
        bakePose(id, p)
        vm.changed(id, vm.activeDoc().run(op, args, p))
        vm.sync.fit()
        if (thenCheck) checkNow(p)
    }

    override fun prepare() {
        val s = vm.s.print; val o = s.prepare
        op("Druck wird vorbereitet", "print.prepare", json("repair" to o.repair, "closeHoles" to o.closeHoles, "autoOrient" to o.autoOrient, "flatBase" to o.flatBase, "flatBaseCut" to o.flatBaseCut,
            "overhang" to s.overhang, "dropToBed" to o.dropToBed)) { vm.update { copy(tool = Tool.P_CHECK) }; vm.say("Druckfertig vorbereitet") }
    }

    /** Eine andere Aufstellung ersetzt die vorige, statt darauf aufzubauen: die Liste bezieht sich auf die Ausgangslage. */
    override fun orient(index: Int) {
        val id = vm.s.activeId ?: return
        val before = vm.s.print
        vm.launchOp("Modell wird aufgestellt", quick = true) { p ->
            val doc = vm.activeDoc()
            if (before.chosen >= 0) vm.changed(id, doc.run("undo"))
            bakePose(id, p)
            doc.run("print.orientations", json("overhang" to before.overhang), p)
            vm.changed(id, doc.run("print.orient", json("index" to index), p))
            st { copy(orientations = before.orientations, chosen = index) }
            vm.sync.fit()
        }
    }

    internal fun placeOnFace(face: Int, p: ProgressListener) {
        val id = vm.s.activeId ?: return
        apply(id, "print.placeOnFace", json("face" to face), p, thenCheck = false)
        vm.say("Fläche liegt auf dem Druckbett")
    }

    override fun hollow(wall: Double, drain: Double) = op("Modell wird ausgehöhlt", "print.hollow", json("wall" to wall, "drain" to drain))
    override fun scale(factor: Double) = op("Skalieren", "print.scale", json("factor" to factor))
    override fun scale(x: Double, y: Double, z: Double) = op("Skalieren", "print.scale", json("x" to x, "y" to y, "z" to z))

    override fun openSlicer(stl: Boolean) {
        val f = if (stl) ExportFormat.STL else ExportFormat.MF3
        vm.launchOp("Datei wird erstellt") { p ->
            val file = vm.export.write(ExportOptions(format = f, name = vm.export.defaultName()), p).first()
            vm.requests.tryEmit(UiRequest.OpenWith(file, f.mime))
        }
    }
}
