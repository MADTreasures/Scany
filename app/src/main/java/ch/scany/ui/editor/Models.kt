package ch.scany.ui.editor

import androidx.compose.runtime.Immutable
import org.json.JSONArray
import org.json.JSONObject
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

// ---- Geometrie ----------------------------------------------------------------------------------

@Immutable
data class Vec3(val x: Double, val y: Double, val z: Double) {
    operator fun plus(o: Vec3) = Vec3(x + o.x, y + o.y, z + o.z)
    operator fun minus(o: Vec3) = Vec3(x - o.x, y - o.y, z - o.z)
    operator fun times(s: Double) = Vec3(x * s, y * s, z * s)
    operator fun unaryMinus() = Vec3(-x, -y, -z)
    fun dot(o: Vec3) = x * o.x + y * o.y + z * o.z
    fun cross(o: Vec3) = Vec3(y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x)
    val length: Double get() = sqrt(dot(this))
    fun normalized(): Vec3 = length.let { if (it < 1e-12) Vec3(0.0, 0.0, 1.0) else this * (1 / it) }
    val maxSide: Double get() = maxOf(x, y, z)
    fun json(): JSONArray = JSONArray().put(x).put(y).put(z)
    companion object {
        val ZERO = Vec3(0.0, 0.0, 0.0); val X = Vec3(1.0, 0.0, 0.0); val Y = Vec3(0.0, 1.0, 0.0); val Z = Vec3(0.0, 0.0, 1.0)
        fun from(a: JSONArray?): Vec3 = if (a == null || a.length() < 3) ZERO else Vec3(a.num(0), a.num(1), a.num(2))
    }
}

internal fun JSONArray.num(i: Int): Double = optDouble(i, 0.0).let { if (it.isFinite()) it else 0.0 }
internal fun JSONObject.num(k: String, def: Double = 0.0): Double = optDouble(k, def).let { if (it.isFinite()) it else def }
internal inline fun <T> JSONArray?.mapObjects(f: (JSONObject) -> T): List<T> = if (this == null) emptyList() else (0 until length()).mapNotNull { optJSONObject(it) }.map(f)

/** Starre Lage als zeilenweise 4x4-Matrix (Dokument -> Welt). */
@Immutable
class Pose(val m: List<Double>) {
    fun point(p: Vec3) = Vec3(m[0] * p.x + m[1] * p.y + m[2] * p.z + m[3], m[4] * p.x + m[5] * p.y + m[6] * p.z + m[7], m[8] * p.x + m[9] * p.y + m[10] * p.z + m[11])
    fun dir(d: Vec3) = Vec3(m[0] * d.x + m[1] * d.y + m[2] * d.z, m[4] * d.x + m[5] * d.y + m[6] * d.z, m[8] * d.x + m[9] * d.y + m[10] * d.z)
    operator fun times(o: Pose) = Pose(List(16) { i -> (0..3).sumOf { k -> m[i / 4 * 4 + k] * o.m[k * 4 + i % 4] } })
    /** Umkehrung einer starren Bewegung: Rᵀ, −Rᵀt */
    fun inverse(): Pose {
        val t = Vec3(m[3], m[7], m[11])
        val r = Pose(listOf(m[0], m[4], m[8], 0.0, m[1], m[5], m[9], 0.0, m[2], m[6], m[10], 0.0, 0.0, 0.0, 0.0, 1.0))
        val q = r.dir(t)
        return Pose(r.m.toMutableList().also { it[3] = -q.x; it[7] = -q.y; it[11] = -q.z })
    }
    /** Ebene n·x + d in das andere System übertragen. */
    fun plane(n: Vec3, d: Double): Pair<Vec3, Double> { val q = dir(n); return q to (d - q.dot(Vec3(m[3], m[7], m[11]))) }
    fun json(): JSONArray = JSONArray().apply { m.forEach { put(it) } }
    fun floats(): List<Float> = m.map { it.toFloat() }
    val isIdentity: Boolean get() = m.indices.all { abs(m[it] - IDENTITY.m[it]) < 1e-9 }
    override fun equals(other: Any?) = other is Pose && other.m == m
    override fun hashCode() = m.hashCode()

    companion object {
        val IDENTITY = Pose(listOf(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0))
        fun of(f: List<Float>) = if (f.size == 16) Pose(f.map { it.toDouble() }) else IDENTITY
        fun from(a: JSONArray?) = if (a != null && a.length() == 16) Pose(List(16) { a.num(it) }) else IDENTITY
        fun translation(t: Vec3) = Pose(listOf(1.0, 0.0, 0.0, t.x, 0.0, 1.0, 0.0, t.y, 0.0, 0.0, 1.0, t.z, 0.0, 0.0, 0.0, 1.0))
        /** Drehung um x, dann y, dann z (Grad). */
        fun rotation(rx: Double, ry: Double, rz: Double): Pose {
            val (a, b, c) = listOf(rx, ry, rz).map { it * PI / 180 }
            val x = Pose(listOf(1.0, 0.0, 0.0, 0.0, 0.0, cos(a), -sin(a), 0.0, 0.0, sin(a), cos(a), 0.0, 0.0, 0.0, 0.0, 1.0))
            val y = Pose(listOf(cos(b), 0.0, sin(b), 0.0, 0.0, 1.0, 0.0, 0.0, -sin(b), 0.0, cos(b), 0.0, 0.0, 0.0, 0.0, 1.0))
            val z = Pose(listOf(cos(c), -sin(c), 0.0, 0.0, sin(c), cos(c), 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0))
            return z * y * x
        }
    }
}

// ---- Rückgaben des Kerns ------------------------------------------------------------------------

@Immutable
data class DocInfo(
    val hasCloud: Boolean = false, val hasMesh: Boolean = false, val points: Long = 0, val vertices: Long = 0, val faces: Long = 0,
    val closed: Boolean = false, val holes: Int = 0, val components: Int = 0, val area: Double = 0.0, val volume: Double = 0.0,
    val size: Vec3 = Vec3.ZERO, val center: Vec3 = Vec3.ZERO, val hasColor: Boolean = false, val hasTexture: Boolean = false,
    val hasOriginal: Boolean = false, val selected: Long = 0, val features: Int = 0, val canUndo: Boolean = false, val canRedo: Boolean = false,
    val undoName: String = "", val up: String = "z",
) {
    val diagonal: Double get() = size.length
    /** Bezeichnungen der drei Achsen; frisch gescannte Teile haben Y oben, fürs Drucken aufgestellte Z. */
    val axisNames: List<String> get() = if (up == "y") listOf("Breite X", "Höhe Y", "Tiefe Z") else listOf("Breite X", "Tiefe Y", "Höhe Z")
    companion object {
        fun from(o: JSONObject) = DocInfo(
            o.optBoolean("hasCloud"), o.optBoolean("hasMesh"), o.optLong("points"), o.optLong("vertices"), o.optLong("faces"),
            o.optBoolean("closed"), o.optInt("holes"), o.optInt("components"), o.num("area"), o.num("volume"),
            Vec3.from(o.optJSONArray("size")), Vec3.from(o.optJSONArray("center")), o.optBoolean("hasColor"), o.optBoolean("hasTexture"),
            o.optBoolean("hasOriginal"), o.optLong("selected"), o.optInt("features"), o.optBoolean("canUndo"), o.optBoolean("canRedo"),
            o.optString("undoName"), o.optString("up").ifEmpty { "z" },
        )
    }
}

@Immutable
data class Hole(val index: Int, val perimeter: Double, val diameter: Double, val center: Vec3, val normal: Vec3) {
    companion object {
        fun list(o: JSONObject) = o.optJSONArray("holes").mapObjects { Hole(it.optInt("index"), it.num("perimeter"), it.num("diameter"), Vec3.from(it.optJSONArray("center")), Vec3.from(it.optJSONArray("normal"))) }
            .sortedByDescending { it.perimeter }
    }
}

enum class FeatureType(val key: String, val label: String, val plural: String) {
    BORE("bore", "Bohrung", "Bohrungen"), SHAFT("shaft", "Welle", "Wellen"), PLANE("plane", "Ebene", "Ebenen"), SPHERE("sphere", "Kugel", "Kugeln"),
    CONE("cone", "Kegel", "Kegel"), FILLET("fillet", "Rundung", "Rundungen"), CIRCLE("circle", "Kreis", "Kreise"), RECTANGLE("rectangle", "Rechteck", "Rechtecke"),
    SLOT("slot", "Langloch", "Langlöcher"), EDGE("edge", "Kante", "Kanten"), FREEFORM("freeform", "Freiform", "Freiformflächen");
    val isAxial: Boolean get() = this == BORE || this == SHAFT || this == CONE || this == CIRCLE
    companion object { fun of(k: String) = entries.firstOrNull { it.key == k } ?: FREEFORM }
}

@Immutable
data class Feature(
    val id: Int, val type: FeatureType, val p: Vec3 = Vec3.ZERO, val axis: Vec3 = Vec3.Z, val u: Vec3 = Vec3.X, val diameter: Double = 0.0, val radius: Double = diameter / 2,
    val length: Double = 0.0, val width: Double = 0.0, val angle: Double = 0.0, val concave: Boolean = false, val through: Boolean = false,
    val a: Int = -1, val b: Int = -1, val rms: Double = 0.0, val maxDev: Double = 0.0, val coverage: Double = 0.0, val area: Double = 0.0,
    val confidence: Double = 0.0, val exact: Boolean = false, val neighbors: List<Int> = emptyList(), val suggested: Double = 0.0,
) {
    /** Punkt, an dem Beschriftungen und Hinweise sitzen. */
    val anchor: Vec3 get() = when (type) {
        FeatureType.EDGE -> p + axis * (length / 2)
        else -> p
    }
    companion object {
        fun from(o: JSONObject): Feature {
            val r = o.num("radius")
            return Feature(o.optInt("id", -1), FeatureType.of(o.optString("type")), Vec3.from(o.optJSONArray("p")), Vec3.from(o.optJSONArray("axis")), Vec3.from(o.optJSONArray("u")),
                o.num("diameter", 2 * r), r, o.num("length"), o.num("width"), o.num("angle"), o.optBoolean("concave"), o.optBoolean("through"),
                o.optInt("a", -1), o.optInt("b", -1), o.num("rms"), o.num("maxDev"), o.num("coverage"), o.num("area"), o.num("confidence"), o.optBoolean("exact"),
                o.optJSONArray("neighbors").let { n -> if (n == null) emptyList() else List(n.length()) { n.optInt(it) } }, o.num("suggested"))
        }
    }
}

@Immutable
data class Relation(val type: String, val a: Int, val b: Int, val value: Double, val target: Double) {
    companion object {
        fun list(o: JSONObject) = o.optJSONArray("relations").mapObjects { Relation(it.optString("type"), it.optInt("a"), it.optInt("b"), it.num("value"), it.num("target")) }
    }
}

@Immutable
data class CompareStats(
    val mean: Double, val meanAbs: Double, val rms: Double, val maxPos: Double, val maxNeg: Double, val p95: Double, val count: Long,
    val histogram: List<Int>, val histLo: Double, val histHi: Double,
) {
    companion object {
        fun from(o: JSONObject): CompareStats {
            val h = o.optJSONArray("histogram")
            return CompareStats(o.num("mean"), o.num("meanAbs"), o.num("rms"), o.num("maxPos"), o.num("maxNeg"), o.num("p95"), o.optLong("count"),
                if (h == null) emptyList() else List(h.length()) { h.optInt(it) }, o.num("histLo"), o.num("histHi"))
        }
    }
}

@Immutable
data class PrintReport(
    val closed: Boolean, val holes: Int, val nonManifold: Int, val components: Int, val volume: Double, val area: Double, val size: Vec3,
    val overhangArea: Double, val contactArea: Double, val minThickness: Double, val thinFraction: Double, val weightGrams: Double, val hints: List<String>,
) {
    companion object {
        fun from(o: JSONObject): PrintReport {
            val h = o.optJSONArray("hints")
            return PrintReport(o.optBoolean("closed"), o.optInt("holes"), o.optInt("nonManifold"), o.optInt("components"), o.num("volume"), o.num("area"), Vec3.from(o.optJSONArray("size")),
                o.num("overhangArea"), o.num("contactArea"), o.num("minThickness"), o.num("thinFraction"), o.num("weightGrams"),
                if (h == null) emptyList() else List(h.length()) { h.optString(it).swiss() })
        }
    }
}

@Immutable
data class Orientation(val index: Int, val overhangArea: Double, val contactArea: Double, val height: Double, val score: Double) {
    companion object {
        fun list(o: JSONObject) = o.optJSONArray("orientations").mapObjects { Orientation(it.optInt("index"), it.num("overhangArea"), it.num("contactArea"), it.num("height"), it.num("score")) }
    }
}

@Immutable
data class Pick(val hit: Boolean, val doc: Int, val face: Int, val p: Vec3, val n: Vec3, val feature: Int, val snap: Vec3?) {
    companion object {
        fun from(o: JSONObject) = Pick(o.optBoolean("hit"), o.optInt("doc", -1), o.optInt("face", -1), Vec3.from(o.optJSONArray("p")), Vec3.from(o.optJSONArray("n")), o.optInt("feature", -1),
            o.optJSONArray("snap")?.takeIf { it.length() >= 3 }?.let { Vec3.from(it) })
    }
}

// ---- Hilfsgeometrie in der Ansicht --------------------------------------------------------------

/** Ein Eintrag des `overlay`-Befehls, in Weltkoordinaten. */
@Immutable
data class Geo(val t: String, val pts: List<Vec3>, val n: Vec3 = Vec3.Z, val r: Double = 0.0, val color: String = Accent, val closed: Boolean = false) {
    fun json(): JSONObject = JSONObject().put("t", t).put("color", color).apply {
        when (t) {
            "line" -> put("a", pts[0].json()).put("b", pts[1].json())
            "point" -> put("p", pts[0].json())
            "polyline" -> put("points", JSONArray().apply { pts.forEach { put(it.json()) } }).put("closed", closed)
            "circle" -> put("c", pts[0].json()).put("n", n.json()).put("r", r)
            "plane" -> put("p", pts[0].json()).put("n", n.json()).put("size", r)
            "axis" -> put("p", pts[0].json()).put("d", n.json()).put("len", r)
        }
    }
    fun moved(pose: Pose) = if (pose.isIdentity) this else copy(pts = pts.map(pose::point), n = pose.dir(n))
    companion object {
        const val Accent = "#2ED3B7"; const val Warn = "#FFB545"; const val Info = "#5AB0FF"; const val PlaneFill = "#552ED3B7"
        fun line(a: Vec3, b: Vec3, color: String = Accent) = Geo("line", listOf(a, b), color = color)
        fun point(p: Vec3, color: String = Accent) = Geo("point", listOf(p), color = color)
        fun polyline(p: List<Vec3>, closed: Boolean = false, color: String = Accent) = Geo("polyline", p, closed = closed, color = color)
        fun circle(c: Vec3, n: Vec3, r: Double, color: String = Accent) = Geo("circle", listOf(c), n, r, color)
        fun plane(p: Vec3, n: Vec3, size: Double, color: String = PlaneFill) = Geo("plane", listOf(p), n, size, color)
        fun axis(p: Vec3, d: Vec3, len: Double, color: String = Warn) = Geo("axis", listOf(p), d, len, color)
    }
}
