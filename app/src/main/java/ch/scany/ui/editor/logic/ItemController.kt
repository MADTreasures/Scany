package ch.scany.ui.editor.logic

import android.net.Uri
import android.provider.OpenableColumns
import ch.scany.core.Doc
import ch.scany.core.NativeException
import ch.scany.core.json
import ch.scany.data.ItemKind
import ch.scany.data.ProjectItem
import ch.scany.ui.editor.*
import java.io.File

class ItemController(private val vm: EditorViewModel) : ItemActions {
    private fun edit(id: String, f: (ProjectItem) -> ProjectItem) = vm.editProject { q -> q.copy(items = q.items.map { if (it.id == id) f(it) else it }) }

    override fun open(show: Boolean) = vm.update { copy(itemsOpen = show, checked = if (show) checked else emptySet()) }

    override fun activate(id: String) {
        if (id == vm.s.activeId && vm.s.item(id)?.loaded == true) return
        vm.launchOp("Objekt wird geöffnet", quick = true, wait = true) { p -> vm.load(id, p); activateNow(id) }
    }

    internal fun activateNow(id: String) {
        vm.load(id)
        vm.update {
            val it = item(id)
            copy(activeId = id, redo = emptyList(), holes = null, holeSelected = -1, cad = CadState(add = cad.add, showColors = cad.showColors), measure = MeasureState(snap = measure.snap), compare = compare.copy(stats = null),
                print = print.copy(report = null, orientations = null, chosen = -1), select = select.copy(), mode = if (it?.unprocessed == true) Mode.PROCESS else mode,
                tool = if (it?.unprocessed == true) Tool.ONE_TAP else if (tool == Tool.ONE_TAP) null else tool)
        }
        vm.s.info?.let { vm.cad.refresh(it) }
        vm.afterTool()
    }

    override fun visible(id: String, on: Boolean) {
        edit(id) { it.copy(visible = on) }
        if (on && vm.s.item(id)?.loaded == false) vm.launchOp("Objekt wird geöffnet", quick = true, wait = true) { vm.load(id, it) }
    }
    override fun rename(id: String, name: String) { if (name.isNotBlank()) edit(id) { it.copy(name = name.trim()) } }
    override fun color(id: String, argb: Int) = edit(id) { it.copy(color = argb) }
    override fun check(id: String, on: Boolean) = vm.update { copy(checked = if (on) checked + id else checked - id) }
    override fun newScan() { vm.requests.tryEmit(UiRequest.NewScan) }

    override fun delete(id: String) {
        vm.launchOp("Objekt wird gelöscht", quick = true) {
            val open = vm.detach(id)
            val wasActive = vm.s.activeId == id
            vm.editProject { q -> vm.store.deleteItem(q, id) }
            open.forEach { vm.sync.releaseAfterScene(it) }
            if (wasActive) vm.s.activeId?.let { activateNow(it) }
        }
    }

    override fun duplicate(id: String) {
        val src = vm.s.item(id) ?: return
        vm.launchOp("Objekt wird dupliziert") { p ->
            val store = vm.store; val new = store.newItemId(); val pid = vm.projectId
            vm.saveDirty()
            // Aufzeichnung mitkopieren, damit auch das Duplikat neu fusioniert und texturiert werden kann
            val scan = store.scanDir(pid, id)
            if (scan.exists()) scan.copyRecursively(store.scanDir(pid, new), overwrite = true)
            // nach dem Speichern gilt die Datei, nicht der Stand von vorhin (frisch Importiertes war bis eben ungespeichert)
            store.docFile(pid, id).takeIf { it.exists() }?.copyTo(store.docFile(pid, new), overwrite = true)
            vm.editProject { q -> q.copy(items = q.items + (q.items.first { it.id == id }).copy(id = new, name = "${src.item.name} (Kopie)")) }
            vm.load(new, p)
            activateNow(new)
        }
    }

    override fun import(uris: List<Uri>) {
        if (uris.isEmpty()) return
        vm.launchOp("Import") { p ->
            val dir = File(vm.app.cacheDir, "import").apply { deleteRecursively(); mkdirs() }
            // Alle Dateien zuerst kopieren: OBJ findet MTL und Textur dann im selben Ordner
            val files = uris.map { u ->
                val name = vm.app.contentResolver.query(u, arrayOf(OpenableColumns.DISPLAY_NAME), null, null, null)?.use { c -> if (c.moveToFirst()) c.getString(0) else null } ?: u.lastPathSegment?.substringAfterLast('/') ?: "Import"
                val f = File(dir, name.replace(Regex("[\\\\/:]"), "_"))
                (vm.app.contentResolver.openInputStream(u) ?: throw NativeException("Die Datei „$name“ ist nicht lesbar")).use { i -> f.outputStream().use { i.copyTo(it) } }
                f
            }
            val models = files.filter { it.extension.lowercase() in setOf("stl", "obj", "ply", "3mf", "xyz") }
            if (models.isEmpty()) throw NativeException("Unterstützt werden STL, OBJ, PLY, 3MF und XYZ")
            for (f in models) {
                val doc = Doc()
                val info = try { DocInfo.from(doc.run("import", json("path" to f.path), p)) } catch (e: Throwable) { doc.close(); throw e }
                val id = vm.store.newItemId()
                vm.docs[id] = doc
                vm.editProject { q -> q.copy(items = q.items + ProjectItem(id, f.nameWithoutExtension, ItemKind.MODEL, points = info.points, faces = info.faces)) }
                vm.setInfo(id, info)
                vm.markDirty(id)
                activateNow(id)
            }
            dir.deleteRecursively()
            vm.sync.fit()
        }
    }

    override fun align(ids: Set<String>) {
        val list = vm.s.items.map { it.id }.filter { it in ids }
        if (list.size < 2) return
        vm.launchOp("Objekte werden geöffnet", quick = true) { p ->
            list.forEach { vm.load(it, p) }
            val open = list.filter { vm.docs[it] == null }
            if (open.isNotEmpty()) throw NativeException("Zuerst verarbeiten: ${open.joinToString { vm.s.item(it)?.item?.name.orEmpty() }}")
            vm.align.start(list)
        }
    }

    override fun merge(ids: Set<String>) = vm.align.mergeItems(vm.s.items.map { it.id }.filter { it in ids }, mesh = true)
}
