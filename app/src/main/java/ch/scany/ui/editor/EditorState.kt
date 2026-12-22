package ch.scany.ui.editor

import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.*
import androidx.compose.material.icons.rounded.*
import androidx.compose.runtime.Immutable
import androidx.compose.ui.graphics.vector.ImageVector
import ch.scany.data.ItemKind
import ch.scany.data.ProjectItem
import ch.scany.ui.components.Busy

enum class Mode(val label: String, val icon: ImageVector) {
    PROCESS("Verarbeiten", Icons.Rounded.AutoFixHigh), EDIT("Bearbeiten", Icons.Rounded.Brush), CAD("CAD", Icons.Rounded.Architecture),
    MEASURE("Messen", Icons.Rounded.Straighten), COMPARE("Vergleich", Icons.Rounded.Compare), PRINT("Druck", Icons.Rounded.Print),
}

enum class Tool(val mode: Mode, val label: String, val icon: ImageVector) {
    ONE_TAP(Mode.PROCESS, "Ein Klick", Icons.Rounded.AutoAwesome),
    FUSE(Mode.PROCESS, "Fusion", Icons.Rounded.Layers),
    CLOUD(Mode.PROCESS, "Punktwolke", Icons.Rounded.Grain),
    MESH(Mode.PROCESS, "Netz erzeugen", Icons.Rounded.Hub),
    MESH_OPT(Mode.PROCESS, "Netz optimieren", Icons.Rounded.AutoFixHigh),
    TEXTURE(Mode.PROCESS, "Textur", Icons.Rounded.Texture),
    COLOR(Mode.PROCESS, "Farbe", Icons.Rounded.Palette),

    SELECT(Mode.EDIT, "Auswählen", Icons.Rounded.HighlightAlt),
    CUT(Mode.EDIT, "Schneiden", Icons.Rounded.ContentCut),
    HOLES(Mode.EDIT, "Löcher", Icons.Rounded.FormatColorFill),
    SMOOTH(Mode.EDIT, "Glätten", Icons.Rounded.BlurOn),
    SIMPLIFY(Mode.EDIT, "Vereinfachen", Icons.Rounded.Compress),
    BASE(Mode.EDIT, "Boden weg", Icons.Rounded.VerticalAlignBottom),
    ISLANDS(Mode.EDIT, "Inseln", Icons.Rounded.BubbleChart),
    SPIKES(Mode.EDIT, "Stacheln", Icons.Rounded.Grass),
    SHARPEN(Mode.EDIT, "Schärfen", Icons.Rounded.Deblur),
    REMESH(Mode.EDIT, "Neu vernetzen", Icons.Rounded.GridOn),
    REPAIR(Mode.EDIT, "Reparieren", Icons.Rounded.Build),

    CAD_DETECT(Mode.CAD, "Erkennen", Icons.Rounded.CenterFocusStrong),
    CAD_FEATURES(Mode.CAD, "Merkmale", Icons.Rounded.Category),
    CAD_CORRECT(Mode.CAD, "Korrigieren", Icons.Rounded.AutoFixHigh),
    CAD_ADD(Mode.CAD, "Neu", Icons.Rounded.AddCircleOutline),
    CAD_FIT(Mode.CAD, "Auswahl als …", Icons.Rounded.HighlightAlt),
    CAD_STEP(Mode.CAD, "STEP", Icons.Rounded.IosShare),

    M_DISTANCE(Mode.MEASURE, "Abstand", Icons.Rounded.Straighten),
    M_DIAMETER(Mode.MEASURE, "Durchmesser", Icons.Rounded.RadioButtonChecked),
    M_CIRCLE(Mode.MEASURE, "3-Punkt-Kreis", Icons.Rounded.Lens),
    M_ANGLE(Mode.MEASURE, "Winkel", Icons.Rounded.SquareFoot),
    M_THICKNESS(Mode.MEASURE, "Wandstärke", Icons.Rounded.LineWeight),
    M_SURFACE(Mode.MEASURE, "Oberfläche", Icons.Rounded.Timeline),
    M_SECTION(Mode.MEASURE, "Schnitt", Icons.Rounded.ContentCut),
    M_BOX(Mode.MEASURE, "Aussenmass", Icons.Rounded.ViewInAr),

    CMP_MAP(Mode.COMPARE, "Abweichung", Icons.Rounded.Thermostat),
    CMP_OVERLAY(Mode.COMPARE, "Überlagert", Icons.Rounded.Layers),
    CMP_SPLIT(Mode.COMPARE, "Teilung", Icons.Rounded.VerticalSplit),

    P_CHECK(Mode.PRINT, "Prüfen", Icons.AutoMirrored.Rounded.FactCheck),
    P_PREPARE(Mode.PRINT, "Vorbereiten", Icons.Rounded.AutoFixHigh),
    P_ORIENT(Mode.PRINT, "Aufstellung", Icons.Rounded.ScreenRotationAlt),
    P_FACE(Mode.PRINT, "Auf Fläche legen", Icons.Rounded.VerticalAlignBottom),
    P_SCALE(Mode.PRINT, "Skalieren", Icons.Rounded.AspectRatio),
    P_HOLLOW(Mode.PRINT, "Aushöhlen", Icons.Rounded.CheckBoxOutlineBlank),
    P_EXPORT(Mode.PRINT, "Zum Slicer", Icons.AutoMirrored.Rounded.OpenInNew);

    companion object { fun of(mode: Mode) = entries.filter { it.mode == mode } }
}

@Immutable
data class EditorItem(val item: ProjectItem, val info: DocInfo? = null, val loaded: Boolean = false, val preview: Boolean = false, val hasFrames: Boolean = false) {
    val id: String get() = item.id
    val pose: Pose get() = Pose.of(item.pose)
    val unprocessed: Boolean get() = item.kind == ItemKind.SCAN && !item.fused
}

enum class Shade(val key: String, val label: String) { SHADED("shaded", "Schattiert"), COLOR("color", "Farbe"), XRAY("xray", "Durchsichtig") }
enum class CutAxis(val label: String) { X("X"), Y("Y"), Z("Z"), POINTS("3 Punkte") }

/** Ebene für Schneiden, Schnittansicht und Schnittmessung (Dokument-Koordinaten); behalten wird n·x + d ≥ 0. */
@Immutable
data class CutPlane(val axis: CutAxis = CutAxis.Z, val fraction: Float = .5f, val flip: Boolean = false, val points: List<Vec3> = emptyList(), val shift: Float = 0f) {
    val complete: Boolean get() = axis != CutAxis.POINTS || points.size == 3
    private fun base(): Vec3 = when (axis) {
        CutAxis.X -> Vec3.X; CutAxis.Y -> Vec3.Y; CutAxis.Z -> Vec3.Z
        CutAxis.POINTS -> if (points.size == 3) (points[1] - points[0]).cross(points[2] - points[0]).normalized() else Vec3.Z
    }
    val normal: Vec3 get() = if (flip) -base() else base()
    fun origin(info: DocInfo): Vec3 = if (axis == CutAxis.POINTS && points.size == 3) {
        val n = base(); val c = info.center; val q = points[0] + n * shift.toDouble()
        c - n * (c - q).dot(n)
    } else {
        val n = base(); val half = kotlin.math.abs(info.size.dot(n)) / 2
        info.center + n * ((fraction - .5) * 2 * half * 1.001)
    }
    fun d(info: DocInfo): Double = -normal.dot(origin(info))
    /** Lage entlang der Achse, für die Anzeige. */
    fun position(info: DocInfo): Double = if (axis == CutAxis.POINTS) shift.toDouble() else origin(info).dot(base())
}

@Immutable
data class ViewState(
    val shade: Shade = Shade.SHADED, val wire: Boolean = false, val points: Boolean = false, val pointSize: Float = 2f, val grid: Boolean = true, val axes: Boolean = true,
    val ortho: Boolean = false, val clip: Boolean = false, val clipPlane: CutPlane = CutPlane(),
)

enum class DrawKind(val key: String, val label: String) { LASSO("lasso", "Lasso"), RECT("rect", "Rechteck"), BRUSH("brush", "Pinsel"), NONE("", "Ansicht drehen") }
@Immutable
data class SelectState(val kind: DrawKind = DrawKind.LASSO, val subtract: Boolean = false, val through: Boolean = false, val radiusDp: Float = 28f)

@Immutable
data class CutState(val plane: CutPlane = CutPlane(), val cap: Boolean = true)

// ---- CAD ----
enum class PickRole(val text: String) {
    PARALLEL("Fläche oder Achse antippen, zu der parallel ausgerichtet wird"), PERPENDICULAR("Fläche antippen, zu der rechtwinklig ausgerichtet wird"),
    COAXIAL("Bohrung oder Welle mit der Zielachse antippen"), DISTANCE("Zweites Merkmal für den Abstand antippen"),
}
enum class NewShape(val label: String) { BORE("Bohrung"), SHAFT("Zapfen"), BOX("Quader"), POCKET("Tasche") }
@Immutable
data class NewFeature(
    val shape: NewShape = NewShape.BORE, val point: Vec3? = null, val normal: Vec3 = Vec3.Z, val onFeature: Int = -1, val diameter: Double = 8.0, val depth: Double = 10.0, val through: Boolean = true,
    val length: Double = 20.0, val width: Double = 10.0, val rotation: Double = 0.0,
)
@Immutable
data class DistanceEdit(val a: Int, val b: Int, val value: Double, val axisDistance: Boolean)
@Immutable
data class CadState(
    val analyzed: Boolean = false, val noise: Double = 0.0, val tolerance: Double = 0.0, val features: List<Feature> = emptyList(), val filter: FeatureType? = null,
    val selected: Int = -1, val role: PickRole? = null, val distance: DistanceEdit? = null, val relations: List<Relation>? = null, val add: NewFeature = NewFeature(),
    val showColors: Boolean = true,
) {
    /** "Bohrung 3": fortlaufend je Art, damit Liste und Beschriftung übereinstimmen. */
    val names: Map<Int, String> = buildMap {
        val n = HashMap<FeatureType, Int>()
        features.forEach { f -> val k = (n[f.type] ?: 0) + 1; n[f.type] = k; put(f.id, "${f.type.label} $k") }
    }
    val counts: List<Pair<FeatureType, Int>> = FeatureType.entries.mapNotNull { t -> features.count { it.type == t }.takeIf { it > 0 }?.let { t to it } }
    fun find(id: Int): Feature? = features.firstOrNull { it.id == id }
    fun name(id: Int): String = names[id] ?: "Fläche $id"
    val shown: List<Feature> get() = if (filter == null) features else features.filter { it.type == filter }
}

// ---- Messen ----
/** Eine Messung; Geometrie in Weltkoordinaten. */
@Immutable
data class Measurement(val id: Int, val tool: Tool, val value: String, val details: List<Pair<String, String>> = emptyList(), val anchor: Vec3, val geos: List<Geo> = emptyList())
@Immutable
data class MeasureState(
    val list: List<Measurement> = emptyList(), val selected: Int = -1, val pending: List<Pick> = emptyList(), val snap: Boolean = true, val outdated: Boolean = false,
    val section: CutPlane = CutPlane(),
)

// ---- Vergleich ----
@Immutable
data class CompareState(val stats: CompareStats? = null, val range: Float = .5f, val split: Float = .5f, val onlyOriginal: Boolean = false)

// ---- Druck ----
enum class Material(val label: String, val density: Double) { PLA("PLA", 1.24), PETG("PETG", 1.27), ABS("ABS", 1.04), TPU("TPU", 1.21) }
@Immutable
data class PrepareOptions(val repair: Boolean = true, val closeHoles: Boolean = true, val autoOrient: Boolean = true, val flatBase: Boolean = true, val flatBaseCut: Double = .2, val dropToBed: Boolean = true)
@Immutable
data class PrintState(
    val report: PrintReport? = null, val material: Material = Material.PLA, val minWall: Double = .8, val overhang: Double = 45.0, val prepare: PrepareOptions = PrepareOptions(),
    val orientations: List<Orientation>? = null, val chosen: Int = -1,
)

// ---- Ausrichten ----
enum class AlignMode(val label: String) { AUTO("Auto"), POINTS("Punkte"), MARKERS("Marker"), MANUAL("Von Hand") }
enum class AlignShow(val label: String) { SOURCE("Beweglich"), BOTH("Beide"), TARGET("Fest") }
@Immutable
data class AlignResult(val ok: Boolean, val fitness: Double, val rmse: Double)
@Immutable
data class Nudge(val x: Float = 0f, val y: Float = 0f, val z: Float = 0f, val rx: Float = 0f, val ry: Float = 0f, val rz: Float = 0f)
@Immutable
data class AlignState(
    val ids: List<String>, val target: String, val source: String, val mode: AlignMode = AlignMode.AUTO, val show: AlignShow = AlignShow.BOTH,
    val sourcePts: List<Vec3> = emptyList(), val targetPts: List<Vec3> = emptyList(), val results: Map<String, AlignResult> = emptyMap(), val nudge: Nudge = Nudge(),
    val icpDist: Float = 5f, val mergeMesh: Boolean = true, val startPoses: Map<String, Pose> = emptyMap(),
)

// ---- Export ----
enum class ExportFormat(val ext: String, val label: String, val mime: String, val hint: String, val colors: Boolean, val cloud: Boolean) {
    STL("stl", "STL", "model/stl", "Standard für den 3D-Druck, nur Form", false, false),
    MF3("3mf", "3MF", "model/3mf", "Moderner Druckstandard mit Einheit und Farbe", true, false),
    OBJ("obj", "OBJ", "application/zip", "Mit Textur, für Blender, Rendering und Spiele (ZIP)", true, true),
    PLY("ply", "PLY", "application/octet-stream", "Netz oder Punktwolke mit Punktfarben", true, true),
    STEP("step", "STEP", "application/step", "CAD-Volumenkörper mit echten Flächen und Bohrungen", false, false),
    XYZ("xyz", "XYZ", "text/plain", "Reine Punktliste als Text", true, true),
}
enum class LengthUnit(val label: String, val scale: Double) { MM("mm", 1.0), CM("cm", .1), INCH("Zoll", 1 / 25.4) }
@Immutable
data class ExportOptions(
    val format: ExportFormat = ExportFormat.STL, val cloud: Boolean = false, val ascii: Boolean = false, val colors: Boolean = true, val zUp: Boolean = false,
    val unit: LengthUnit = LengthUnit.MM, val name: String = "Scany", val maxFacets: Int = 20000,
)
@Immutable
data class ExportResult(val fileName: String, val bytes: Long, val lines: List<Pair<String, Int>> = emptyList(), val solid: Boolean? = null, val note: String = "")
@Immutable
data class ExportState(val options: ExportOptions = ExportOptions(), val result: ExportResult? = null)

@Immutable
data class EditorState(
    val loading: Boolean = true, val projectId: String = "", val projectName: String = "", val items: List<EditorItem> = emptyList(), val activeId: String? = null, val redo: List<String> = emptyList(),
    val mode: Mode = Mode.PROCESS, val tool: Tool? = Tool.ONE_TAP, val panelOpen: Boolean = true, val busy: Busy? = null, val itemsOpen: Boolean = false, val checked: Set<String> = emptySet(),
    val view: ViewState = ViewState(), val select: SelectState = SelectState(), val cut: CutState = CutState(), val holes: List<Hole>? = null, val holeSelected: Int = -1,
    val cad: CadState = CadState(), val measure: MeasureState = MeasureState(), val compare: CompareState = CompareState(), val print: PrintState = PrintState(),
    val align: AlignState? = null, val export: ExportState? = null, val exportOpen: Boolean = false,
) {
    val active: EditorItem? get() = items.firstOrNull { it.id == activeId }
    val info: DocInfo? get() = active?.takeIf { !it.preview }?.info
    val hasMesh: Boolean get() = info?.hasMesh == true
    val hasCloud: Boolean get() = info?.hasCloud == true
    val idle: Boolean get() = busy == null
    fun item(id: String?) = items.firstOrNull { it.id == id }
}

/** Beschriftung an einem Punkt im Raum. */
@Immutable
data class Label3D(val id: String, val p: Vec3, val text: String, val selected: Boolean = false, val color: LabelColor = LabelColor.DEFAULT)
enum class LabelColor { DEFAULT, INFO, WARN }
@Immutable
data class ScreenLabel(val label: Label3D, val x: Float, val y: Float, val visible: Boolean)
/** Laufende Zeichnung (Lasso, Rechteck, Pinsel) in Pixeln der Ansicht. */
@Immutable
data class Stroke2D(val kind: DrawKind, val points: List<Float>, val radius: Float, val subtract: Boolean)
