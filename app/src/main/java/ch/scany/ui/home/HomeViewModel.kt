package ch.scany.ui.home

import android.app.Application
import android.graphics.BitmapFactory
import android.net.Uri
import android.provider.OpenableColumns
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.asImageBitmap
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import ch.scany.core.CancelledException
import ch.scany.core.Doc
import ch.scany.core.ProgressListener
import ch.scany.core.json
import ch.scany.data.ItemKind
import ch.scany.data.Project
import ch.scany.data.ProjectItem
import ch.scany.scany
import ch.scany.ui.components.Busy
import ch.scany.usb.AppLog
import ch.scany.usb.userMessage
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import java.io.File
import java.util.concurrent.atomic.AtomicBoolean

data class ProjectEntry(val project: Project, val size: Long, val thumb: ImageBitmap? = null)

data class HomeUiState(val loading: Boolean = true, val projects: List<ProjectEntry> = emptyList(), val busy: Busy? = null, val error: String? = null, val openProject: String? = null)

class HomeViewModel(app: Application) : AndroidViewModel(app) {
    private val store = app.scany.store
    private val _ui = MutableStateFlow(HomeUiState())
    val ui: StateFlow<HomeUiState> = _ui.asStateFlow()
    private val thumbs = HashMap<String, Pair<Long, ImageBitmap?>>()

    fun reload() = viewModelScope.launch(Dispatchers.IO) {
        val list = store.list().map { ProjectEntry(it, store.size(it.id), thumb(it.id)) }
        _ui.update { it.copy(loading = false, projects = list) }
    }

    @Synchronized private fun thumb(id: String): ImageBitmap? {
        val f = store.thumb(id); val t = f.lastModified()
        if (t == 0L) return null
        thumbs[id]?.let { if (it.first == t) return it.second }
        val o = BitmapFactory.Options().apply { inJustDecodeBounds = true }
        BitmapFactory.decodeFile(f.path, o)
        o.inSampleSize = generateSequence(1) { it * 2 }.first { o.outWidth / (it * 2) < 480 }; o.inJustDecodeBounds = false
        return runCatching { BitmapFactory.decodeFile(f.path, o)?.asImageBitmap() }.getOrNull().also { thumbs[id] = t to it }
    }

    private fun edit(block: () -> Unit) = viewModelScope.launch(Dispatchers.IO) {
        runCatching(block).onFailure { t -> AppLog.add("Projekt konnte nicht geändert werden", t); _ui.update { it.copy(error = userMessage(t)) } }
        reload()
    }

    fun create(name: String) = edit { val p = store.create(name.trim()); _ui.update { it.copy(openProject = p.id) } }
    fun rename(id: String, name: String) = edit { store.save(store.load(id).copy(name = name.trim())) }
    fun delete(id: String) = edit { store.delete(id) }
    fun opened() = _ui.update { it.copy(openProject = null) }
    fun errorShown() = _ui.update { it.copy(error = null) }

    /** Datei in den Cache kopieren, im Kern einlesen und als neues Projekt ablegen. */
    fun import(uri: Uri) = viewModelScope.launch(Dispatchers.IO) {
        if (_ui.value.busy != null) return@launch
        val stop = AtomicBoolean(false)
        fun busy(stage: String, f: Float) = _ui.update { it.copy(busy = Busy("Datei wird importiert", stage, f) { stop.set(true) }) }
        var tmp: File? = null; var projectId: String? = null
        try {
            busy("Kopieren", -1f)
            val cr = getApplication<Application>().contentResolver
            var name = "Modell"; var length = -1L
            cr.query(uri, arrayOf(OpenableColumns.DISPLAY_NAME, OpenableColumns.SIZE), null, null, null)?.use { if (it.moveToFirst()) { name = it.getString(0) ?: name; if (!it.isNull(1)) length = it.getLong(1) } }
            val ext = name.substringAfterLast('.', "").lowercase()
            require(ext in EXTENSIONS) { "«$name» kann nicht importiert werden. Unterstützt werden STL, OBJ, PLY, 3MF und XYZ." }
            val file = File(getApplication<Application>().cacheDir, "import/import.$ext").apply { parentFile?.mkdirs() }; tmp = file
            (cr.openInputStream(uri) ?: error("Die Datei konnte nicht geöffnet werden.")).use { i -> file.outputStream().use { o ->
                val b = ByteArray(1 shl 18); var done = 0L
                while (true) { val n = i.read(b); if (n < 0) break; if (stop.get()) throw CancelledException(); o.write(b, 0, n); done += n; if (length > 0) busy("Kopieren", (done.toFloat() / length).coerceIn(0f, 1f) * .2f) }
            } }
            val title = name.substringBeforeLast('.').ifBlank { "Modell" }
            withContext(Dispatchers.Default) {
                Doc().use { doc ->
                    val info = doc.run("import", json("path" to file.path), ProgressListener { f, s -> busy(s.ifEmpty { "Einlesen" }, .2f + f.coerceIn(0f, 1f) * .65f); !stop.get() })
                    val p = store.create(title); projectId = p.id
                    val id = store.newItemId()
                    doc.run("save", json("path" to store.docFile(p.id, id).path), ProgressListener { f, _ -> busy("Speichern", .85f + f.coerceIn(0f, 1f) * .15f); !stop.get() })
                    store.save(p.copy(items = listOf(ProjectItem(id = id, name = title, kind = ItemKind.MODEL, points = info.optLong("points"), faces = info.optLong("faces"), fused = true))))
                }
            }
            _ui.update { it.copy(busy = null, openProject = projectId) }
        } catch (t: Throwable) {
            projectId?.let(store::delete)
            val cancelled = t is CancelledException || stop.get()
            if (!cancelled) AppLog.add("Import fehlgeschlagen", t)
            _ui.update { it.copy(busy = null, error = if (cancelled) null else userMessage(t)) }
        } finally { tmp?.delete(); reload() }
    }

    companion object { val EXTENSIONS = setOf("stl", "obj", "ply", "3mf", "xyz") }
}
