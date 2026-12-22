package ch.scany.data

import android.content.Context
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.util.UUID

enum class ItemKind { SCAN, MODEL }

/** Ein Objekt im Projekt: aufgezeichneter Scan (Ordner mit Schlüsselbildern) und/oder bearbeitetes Dokument (.scany). */
data class ProjectItem(
    val id: String,
    val name: String,
    val kind: ItemKind,
    val visible: Boolean = true,
    val pose: List<Float> = IDENTITY,
    val color: Int = 0,
    val frames: Int = 0,
    val points: Long = 0,
    val faces: Long = 0,
    val fused: Boolean = false,   // Dokumentdatei vorhanden
) {
    companion object { val IDENTITY = listOf(1f, 0f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 0f, 1f) }
}

data class Project(
    val id: String,
    val name: String,
    val created: Long,
    val modified: Long,
    val items: List<ProjectItem> = emptyList(),
)

/** Projekte liegen als Ordner im privaten App-Speicher: projects/<id>/project.json, scans/<item>/, docs/<item>.scany, thumb.png */
class ProjectStore(context: Context) {
    val root = File(context.getExternalFilesDir(null) ?: context.filesDir, "projects").apply { mkdirs() }

    fun dir(projectId: String) = File(root, projectId)
    fun scanDir(projectId: String, itemId: String) = File(dir(projectId), "scans/$itemId")
    fun docFile(projectId: String, itemId: String) = File(dir(projectId), "docs/$itemId.scany").apply { parentFile?.mkdirs() }
    fun thumb(projectId: String) = File(dir(projectId), "thumb.png")

    fun list(): List<Project> = (root.listFiles() ?: emptyArray()).mapNotNull { runCatching { load(it.name) }.getOrNull() }.sortedByDescending { it.modified }

    fun create(name: String): Project {
        val now = System.currentTimeMillis()
        return Project(UUID.randomUUID().toString(), name, now, now).also { dir(it.id).mkdirs(); save(it) }
    }
    fun load(id: String): Project {
        val o = JSONObject(File(dir(id), "project.json").readText())
        val a = o.optJSONArray("items") ?: JSONArray()
        return Project(id, o.getString("name"), o.getLong("created"), o.getLong("modified"), List(a.length()) { i ->
            val j = a.getJSONObject(i); val p = j.optJSONArray("pose")
            ProjectItem(j.getString("id"), j.getString("name"), ItemKind.valueOf(j.optString("kind", "MODEL")), j.optBoolean("visible", true),
                if (p != null && p.length() == 16) List(16) { k -> p.getDouble(k).toFloat() } else ProjectItem.IDENTITY,
                j.optInt("color"), j.optInt("frames"), j.optLong("points"), j.optLong("faces"), j.optBoolean("fused"))
        })
    }
    /** Schreibt atomar (temporäre Datei + Umbenennen), damit ein Absturz nie ein Projekt zerstört. */
    fun save(p: Project): Project {
        val q = p.copy(modified = System.currentTimeMillis())
        val o = JSONObject().put("name", q.name).put("created", q.created).put("modified", q.modified).put("items", JSONArray().apply {
            q.items.forEach { i ->
                put(JSONObject().put("id", i.id).put("name", i.name).put("kind", i.kind.name).put("visible", i.visible)
                    .put("pose", JSONArray().apply { i.pose.forEach { put(it.toDouble()) } }).put("color", i.color)
                    .put("frames", i.frames).put("points", i.points).put("faces", i.faces).put("fused", i.fused))
            }
        })
        val f = File(dir(q.id).apply { mkdirs() }, "project.json"); val t = File(f.path + ".tmp")
        t.writeText(o.toString(1))
        if (!t.renameTo(f)) { f.delete(); t.renameTo(f) }
        return q
    }
    fun delete(id: String) { dir(id).deleteRecursively() }
    fun deleteItem(p: Project, itemId: String): Project {
        scanDir(p.id, itemId).deleteRecursively(); docFile(p.id, itemId).delete()
        return save(p.copy(items = p.items.filter { it.id != itemId }))
    }
    fun size(id: String): Long = dir(id).walkBottomUp().filter { it.isFile }.sumOf { it.length() }
    fun newItemId(): String = UUID.randomUUID().toString().take(8)
}
