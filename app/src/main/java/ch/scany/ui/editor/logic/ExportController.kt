package ch.scany.ui.editor.logic

import android.net.Uri
import ch.scany.core.NativeException
import ch.scany.core.ProgressListener
import ch.scany.core.json
import ch.scany.ui.editor.*
import java.io.File
import java.util.zip.ZipEntry
import java.util.zip.ZipOutputStream

class ExportController(private val vm: EditorViewModel) : ExportActions {
    private fun st(f: ExportState.() -> ExportState) = vm.update { copy(export = (export ?: ExportState()).f()) }

    internal fun defaultName(): String = listOf(vm.s.projectName, vm.s.active?.item?.name.orEmpty()).filter { it.isNotBlank() }.distinct().joinToString(" - ").replace(Regex("[\\\\/:*?\"<>|\\n]"), "_").ifBlank { "Scany" }

    override fun open(format: ExportFormat?) {
        val s = vm.s
        val prev = s.export?.options
        val cloud = !s.hasMesh
        val f = format ?: prev?.format?.takeIf { !cloud || it.cloud } ?: if (cloud) ExportFormat.PLY else ExportFormat.STL
        vm.update { copy(exportOpen = true, export = ExportState((prev ?: ExportOptions()).copy(format = f, cloud = cloud || f == ExportFormat.XYZ, name = defaultName()))) }
    }

    override fun close() = vm.update { copy(exportOpen = false) }
    override fun options(o: ExportOptions) = st { copy(options = o, result = null) }

    /** Schreibt nach cache/share (vom FileProvider freigegeben); mehrere Dateien (OBJ + MTL + Textur) werden gezippt. */
    internal fun write(o: ExportOptions, p: ProgressListener): List<File> {
        val dir = File(vm.app.cacheDir, "share").apply { deleteRecursively(); mkdirs() }
        val name = o.name.replace(Regex("[\\\\/:*?\"<>|\\n]"), "_").trim().ifBlank { "Scany" }
        val target = File(dir, "$name.${o.format.ext}")
        val r = vm.activeDoc().run("export", json("path" to target.path, "what" to if (o.cloud) "cloud" else "mesh", "scale" to o.unit.scale, "zUp" to o.zUp, "ascii" to o.ascii, "colors" to o.colors, "name" to name, "maxFacets" to o.maxFacets), p)
        val files = r.optJSONArray("files")?.let { a -> List(a.length()) { File(a.getString(it)) } }?.filter { it.exists() }?.ifEmpty { null } ?: listOf(target)
        val out = if (o.format == ExportFormat.OBJ) listOf(zip(File(dir, "$name.zip"), files)) else files
        if (!out.first().exists()) throw NativeException("Die Datei konnte nicht geschrieben werden")
        val counts = listOf("planes" to "Ebenen", "cylinders" to "Zylinder", "cones" to "Kegel", "spheres" to "Kugeln", "facets" to "Facetten").filter { r.optInt(it.first) > 0 }.map { it.second to r.optInt(it.first) }
        st { copy(result = ExportResult(out.first().name, out.first().length(), counts, if (o.format == ExportFormat.STEP) r.optBoolean("solid") else null, r.optString("note").swiss())) }
        return out
    }

    private fun zip(out: File, files: List<File>): File {
        ZipOutputStream(out.outputStream().buffered()).use { z -> files.forEach { f -> z.putNextEntry(ZipEntry(f.name)); f.inputStream().use { it.copyTo(z) }; z.closeEntry() } }
        return out
    }

    override fun save() {
        val o = vm.s.export?.options ?: return
        // Neutraler Typ, damit das System die Endung nicht verändert
        val zip = o.format == ExportFormat.OBJ
        vm.requests.tryEmit(UiRequest.PickSaveLocation("${o.name}.${if (zip) "zip" else o.format.ext}", if (zip) "application/zip" else "application/octet-stream"))
    }

    /** Vom System gewählter Speicherort. */
    fun saveTo(uri: Uri) {
        val o = vm.s.export?.options ?: return
        vm.launchOp("Export ${o.format.label}") { p ->
            val f = write(o, p).first()
            (vm.app.contentResolver.openOutputStream(uri, "wt") ?: throw NativeException("Der gewählte Speicherort ist nicht beschreibbar")).use { out -> f.inputStream().use { it.copyTo(out) } }
            vm.say("Gespeichert: ${f.name}")
        }
    }

    override fun share() {
        val o = vm.s.export?.options ?: return
        vm.launchOp("Export ${o.format.label}") { p -> vm.requests.tryEmit(UiRequest.Share(write(o, p), o.format.mime)) }
    }
}
