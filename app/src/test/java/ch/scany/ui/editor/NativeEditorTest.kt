package ch.scany.ui.editor

import android.app.Application
import androidx.test.core.app.ApplicationProvider
import ch.scany.core.Native
import ch.scany.core.json
import ch.scany.data.ItemKind
import ch.scany.data.ProjectItem
import ch.scany.data.ProjectStore
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.io.File
import java.util.concurrent.CopyOnWriteArrayList
import kotlin.math.abs

/**
 * App-Logik gegen den echten C++-Kern (PC-Fassung der JNI-Bibliothek, siehe docs/BUILD.md).
 * Läuft nur mit SCANY_HOST_LIB (Ordner von libscany_jni.so) und SCANY_FIXTURES (scan/, bore.ply).
 */
@RunWith(RobolectricTestRunner::class)
class NativeEditorTest {
    private val fix = File(System.getenv("SCANY_FIXTURES") ?: "/nichts")
    private val app: Application get() = ApplicationProvider.getApplicationContext()
    private val said = CopyOnWriteArrayList<String>()

    @Before fun native() { assumeTrue(System.getenv("SCANY_HOST_LIB") != null && fix.isDirectory); println(Native.version()) }

    private fun open(vararg items: Pair<ProjectItem, File?>): EditorViewModel {
        val store = ProjectStore(app)
        val p = store.create("Test")
        items.forEach { (i, f) -> if (f != null) f.copyRecursively(store.scanDir(p.id, i.id), true) }
        store.save(p.copy(items = items.map { it.first }))
        val vm = EditorViewModel(app, p.id, items.firstOrNull()?.first?.id)
        CoroutineScope(Dispatchers.Unconfined).launch { vm.messages.collect { said += it } }
        idle(vm)
        return vm
    }

    /** Wartet, bis der laufende Vorgang fertig ist, und gibt die Meldungen seit dem letzten Aufruf zurück. */
    private fun idle(vm: EditorViewModel, sec: Int = 120): List<String> {
        val t = System.currentTimeMillis()
        Thread.sleep(40)
        while (vm.s.loading || vm.isWorking) { org.robolectric.shadows.ShadowLooper.idleMainLooper(); Thread.sleep(15); assertTrue("Zeitüberschreitung: ${vm.s.busy}", System.currentTimeMillis() - t < sec * 1000) }
        org.robolectric.shadows.ShadowLooper.idleMainLooper()
        val m = said.toList(); said.clear()
        m.forEach { println("  Meldung: $it") }
        assertTrue("Fehler: $m", m.none { it.startsWith("Unerwarteter Fehler") })
        return m
    }
    private fun EditorViewModel.go(what: String, f: EditorViewModel.() -> Unit): List<String> {
        val t = System.nanoTime(); f(); val m = idle(this)
        println("%-28s %5d ms  %d Dreiecke, geschlossen %s, %.2f x %.2f x %.2f mm".format(what, (System.nanoTime() - t) / 1000000, s.info?.faces, s.info?.closed, s.info?.size?.x, s.info?.size?.y, s.info?.size?.z))
        return m
    }
    private fun EditorViewModel.import(name: String, f: File) {
        go("Import $name") {
            val dir = File(app.cacheDir, "in").apply { mkdirs() }; f.copyTo(File(dir, f.name), true)
            items.import(listOf(android.net.Uri.fromFile(File(dir, f.name))))
        }
    }

    @Test fun scanToTexturedMesh() {
        assumeTrue(File(fix, "scan").isDirectory)
        val vm = open(ProjectItem("a", "Scan 1", ItemKind.SCAN, frames = 60) to File(fix, "scan"))
        assertTrue(vm.s.active!!.unprocessed && vm.s.active!!.hasFrames)
        assertTrue("Vorschau geladen", vm.s.active!!.preview && vm.s.active!!.info!!.points > 1000)
        vm.go("Ein Klick") { oneTap(1) }
        val i = vm.s.info!!
        assertTrue(i.hasMesh && i.faces > 20_000); assertTrue("Textur", i.hasTexture); assertTrue(i.hasOriginal)
        vm.go("Vergleich") { mode(Mode.COMPARE) }
        assertTrue(vm.s.compare.stats!!.count > 0)
        vm.go("Fusion 0.5") { fuse(0.5, true, false, true) }
        assertTrue(vm.s.info!!.points > 1000)
        vm.go("Punktwolke") { run("x", "cloud.outliers", json("k" to 16, "std" to 2.0)) }
        vm.go("Netz (TSDF)") { createMesh(true, 9, false, 0) }
        vm.go("Netz (Poisson)") { createMesh(false, 8, true, 100_000) }
        assertTrue(vm.s.info!!.faces in 1000..110_000)
        vm.go("Textur") { buildTexture(2048, true) }
        assertTrue(vm.s.info!!.hasTexture)
        vm.go("Farbe anpassen") { run("Farbe", "color.adjust", json("brightness" to .1, "contrast" to 1.1, "saturation" to 1.2, "temperature" to 0, "gamma" to 1.0)) }
        exportAll(vm, "scan")
        vm.go("In Punktfarben") { run("x", "color.fromTexture") }
        assertTrue(vm.s.info!!.hasColor && !vm.s.info!!.hasTexture)
        repeat(3) { vm.go("Rückgängig") { undo() } }
        vm.go("Wiederholen") { redo() }
        // speichern und wieder öffnen
        kotlinx.coroutines.runBlocking { vm.saveDirty() }
        assertTrue(ProjectStore(app).docFile(vm.projectId, "a").length() > 1000)
        val again = EditorViewModel(app, vm.projectId, "a"); idle(again)
        assertEquals(vm.s.info!!.faces, again.s.info!!.faces)
    }

    private fun exportAll(vm: EditorViewModel, tag: String, formats: List<ExportFormat> = ExportFormat.entries) {
        for (f in formats) {
            vm.go("Export $f") { export.open(f); export.share() }
            val r = vm.s.export!!.result
            assertTrue("$f ohne Ergebnis", r != null && r.bytes > 100)
            println("    ${r!!.fileName} ${r.bytes} Byte ${r.lines} ${r.solid ?: ""} ${r.note}")
            System.getenv("SCANY_OUT")?.let { o -> File(app.cacheDir, "share/${r.fileName}").copyTo(File(File(o, tag).apply { mkdirs() }, r.fileName), true) }
        }
    }

    @Test fun boreToEightMillimetres() {
        val vm = open()
        vm.import("Platte", File(fix, "bore.ply"))
        vm.go("Erkennen") { cad.analyze(.5f, 0.0) }
        println("  ${vm.s.cad.counts}")
        val bore = vm.s.cad.features.firstOrNull { it.type == FeatureType.BORE }
        assertTrue("Bohrung gefunden", bore != null)
        println("  Bohrung d=${bore!!.diameter} Vorschlag ${bore.suggested}")
        vm.go("Durchmesser 8") { cad.edit(bore.id, "Durchmesser", json("diameter" to 8.0)) }
        val now = vm.s.cad.find(bore.id) ?: vm.s.cad.features.first { it.type == FeatureType.BORE }
        assertEquals(8.0, now.diameter, 1e-6)
        assertTrue(vm.s.info!!.closed)
        vm.go("Vergleich") { mode(Mode.COMPARE) }
        assertTrue(abs(vm.s.compare.stats!!.maxPos) + abs(vm.s.compare.stats!!.maxNeg) > .05)
        vm.go("Beziehungen") { mode(Mode.CAD); cad.relations(2.0, .3) }
        println("  ${vm.s.cad.relations?.size} Beziehungen")
        vm.go("Korrigieren") { cad.correct(true, true, true, 2.0, null) }
        val c = vm.s.info!!.center
        vm.go("Neue Bohrung") { cad.add(NewFeature(NewShape.BORE, Vec3(c.x + 13, c.y + 5, c.z + 10), Vec3.Z, diameter = 5.0, through = true)); cad.applyAdd() }
        vm.go("Neuer Zapfen") { cad.add(NewFeature(NewShape.SHAFT, Vec3(c.x - 13, c.y - 5, c.z + 10), Vec3.Z, diameter = 6.0, depth = 7.0)); cad.applyAdd() }
        vm.go("Neue Tasche") { cad.add(NewFeature(NewShape.POCKET, Vec3(c.x - 13, c.y + 9, c.z + 10), Vec3.Z, length = 8.0, width = 5.0, depth = 3.0)); cad.applyAdd() }
        assertTrue(vm.s.info!!.closed)
        exportAll(vm, "cad")
        vm.go("Druck prüfen") { mode(Mode.PRINT) }
        assertTrue(vm.s.print.report!!.closed); println("  ${vm.s.print.report}")
        vm.go("Vorbereiten") { print.prepare() }
        vm.go("Aufstellungen") { print.orientations() }
        assertTrue(vm.s.print.orientations!!.isNotEmpty())
        vm.go("Aufstellen") { print.orient(vm.s.print.orientations!!.last().index) }
        vm.go("Skalieren") { print.scale(2.0) }
        vm.go("Aushöhlen") { print.hollow(2.0, 3.0) }
        assertTrue(vm.s.info!!.closed)
        vm.go("Schneiden") { tool(Tool.CUT); applyCut() }
        repeat(4) { vm.go("Rückgängig") { undo() } }
    }

    @Test fun editMeasureAlignMerge() {
        val vm = open()
        vm.import("A", File(fix, "bore.ply")); vm.import("B", File(fix, "bore.ply"))
        for (op in listOf("mesh.repair" to json(), "mesh.islands" to json("minFraction" to .02, "largestOnly" to false), "mesh.smooth" to json("type" to "feature", "iterations" to 5, "strength" to .4, "selection" to false),
            "mesh.smooth" to json("type" to "taubin", "iterations" to 5, "strength" to .4, "selection" to false), "mesh.spikes" to json("sensitivity" to .5), "mesh.sharpen" to json("amount" to .3),
            "mesh.subdivide" to json(), "mesh.remesh" to json("edge" to .8), "mesh.simplify" to json("percent" to 50), "mesh.fillHoles" to json("maxPerimeter" to 0, "mode" to "smooth"),
            "select.all" to json(), "select.invert" to json(), "color.clear" to json(), "mesh.setOriginal" to json(), "mesh.removeBase" to json())) vm.go(op.first) { run(op.first, op.first, op.second) }
        vm.go("Löcher") { mode(Mode.EDIT); tool(Tool.HOLES) }
        assertTrue(vm.s.holes != null)
        for (t in listOf(Tool.M_DISTANCE, Tool.M_BOX, Tool.M_SECTION)) vm.go("Messen $t") { mode(Mode.MEASURE); if (s.tool != t) tool(t) }
        vm.go("Schnitt") { measure.runSection() }
        println("  " + vm.s.measure.list.map { it.value + " " + it.details })
        assertTrue(vm.s.measure.list.isNotEmpty())
        val ids = vm.s.items.map { it.id }
        vm.go("Ausrichten öffnen") { items.align(ids.toSet()) }
        vm.go("Von Hand") { align.nudge(Nudge(x = 6f, y = -4f, z = 3f, rz = 8f)); align.applyNudge() }
        vm.go("ICP") { align.icp() }
        println("  ${vm.s.align!!.results}")
        vm.go("Auto") { align.auto() }
        assertTrue(vm.s.align!!.results.values.all { it.ok })
        vm.go("Marker") { align.markers() }
        vm.go("Zusammenführen") { align.merge() }
        assertEquals(3, vm.s.items.size); assertTrue(vm.s.info!!.hasMesh)
        vm.go("Duplizieren") { items.duplicate(vm.s.activeId!!) }
        assertEquals(vm.s.items[2].info!!.faces, vm.s.info!!.faces)
        vm.go("Löschen") { items.delete(vm.s.activeId!!) }
        assertEquals(3, vm.s.items.size)
    }
}
