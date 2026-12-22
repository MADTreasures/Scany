package ch.scany.ui.editor

import android.net.Uri
import org.json.JSONObject

/** Alles, was die zustandslose Oberfläche auslösen kann. Leere Voreinstellungen erlauben Tests ohne nativen Kern. */
interface EditorActions {
    val items: ItemActions get() = object : ItemActions {}
    val cad: CadActions get() = object : CadActions {}
    val measure: MeasureActions get() = object : MeasureActions {}
    val print: PrintActions get() = object : PrintActions {}
    val align: AlignActions get() = object : AlignActions {}
    val export: ExportActions get() = object : ExportActions {}

    fun back() {}
    fun undo() {}
    fun redo() {}
    fun mode(m: Mode) {}
    fun tool(t: Tool?) {}
    fun panel(open: Boolean) {}
    /** Einfache Operation auf dem aktiven Dokument (docs/NATIVE_API.md). */
    fun run(title: String, op: String, args: JSONObject = JSONObject()) {}

    fun oneTap(quality: Int) {}
    fun fuse(voxel: Double, optimize: Boolean, removeBase: Boolean, color: Boolean) {}
    fun createMesh(tsdf: Boolean, depth: Int, watertight: Boolean, faces: Long) {}
    fun buildTexture(size: Int, correction: Boolean) {}

    fun view(v: ViewState) {}
    fun camera(dir: String) {}
    /** Grösse der Bühne hat sich geändert (Blatt auf/zu, Drehen): Beschriftungen neu setzen. */
    fun stageChanged() {}
    /** Höhe der oberen Leiste in Pixeln: die 3D-Ansicht zentriert das Modell darunter. */
    fun covered(top: Int) {}
    fun select(s: SelectState) {}
    fun cut(c: CutState) {}
    fun applyCut() {}
    fun fillHole(index: Int, flat: Boolean) {}
    fun selectHole(index: Int) {}
    fun compare(c: CompareState) {}
    fun runCompare() {}
    fun label(id: String) {}
}

interface ItemActions {
    fun open(show: Boolean) {}
    fun activate(id: String) {}
    fun visible(id: String, on: Boolean) {}
    fun rename(id: String, name: String) {}
    fun color(id: String, argb: Int) {}
    fun delete(id: String) {}
    fun duplicate(id: String) {}
    fun check(id: String, on: Boolean) {}
    fun newScan() {}
    fun import(uris: List<Uri>) {}
    fun align(ids: Set<String>) {}
    fun merge(ids: Set<String>) {}
}

interface CadActions {
    fun analyze(sensitivity: Float, tolerance: Double) {}
    fun filter(t: FeatureType?) {}
    fun select(id: Int) {}
    fun edit(id: Int, title: String, args: JSONObject) {}
    fun remove(id: Int) {}
    fun pick(role: PickRole?) {}
    fun distance(d: DistanceEdit?) {}
    fun applyDistance(value: Double) {}
    fun relations(angleTol: Double, distTol: Double) {}
    fun correct(parallelPerpendicular: Boolean, coaxial: Boolean, round: Boolean, angleTol: Double, only: List<Int>?) {}
    fun add(n: NewFeature) {}
    fun applyAdd() {}
    fun fitSelection(type: FeatureType?) {}
    fun colors(on: Boolean) {}
}

interface MeasureActions {
    fun snap(on: Boolean) {}
    fun select(id: Int) {}
    fun delete(id: Int) {}
    fun clear() {}
    fun undoPoint() {}
    fun section(p: CutPlane) {}
    fun runSection() {}
    fun runBox() {}
    fun copyAll() {}
}

interface PrintActions {
    fun set(p: PrintState) {}
    fun check() {}
    fun prepare() {}
    fun orientations() {}
    fun orient(index: Int) {}
    fun hollow(wall: Double, drain: Double) {}
    fun scale(factor: Double) {}
    fun scale(x: Double, y: Double, z: Double) {}
    fun openSlicer(stl: Boolean) {}
}

interface AlignActions {
    fun set(a: AlignState) {}
    fun auto() {}
    fun points() {}
    fun markers() {}
    fun icp() {}
    fun undoPoint() {}
    fun nudge(n: Nudge) {}
    fun applyNudge() {}
    fun reset() {}
    fun close() {}
    fun merge() {}
}

interface ExportActions {
    fun open(format: ExportFormat? = null) {}
    fun close() {}
    fun options(o: ExportOptions) {}
    /** Dateiauswahl des Systems öffnen, danach speichern. */
    fun save() {}
    fun share() {}
}
