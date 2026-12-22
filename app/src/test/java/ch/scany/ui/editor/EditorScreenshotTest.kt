package ch.scany.ui.editor

import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.material3.Surface
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.layout.onSizeChanged
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onRoot
import androidx.compose.ui.unit.IntSize
import ch.scany.data.ItemKind
import ch.scany.data.ProjectItem
import ch.scany.ui.components.Busy
import ch.scany.ui.editor.logic.labelsOf
import ch.scany.ui.theme.ScanyColors
import ch.scany.ui.theme.ScanyTheme
import com.github.takahirom.roborazzi.ExperimentalRoborazziApi
import com.github.takahirom.roborazzi.captureRoboImage
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config

private const val SMALL = "w360dp-h700dp-port-xhdpi"
private const val PORT = "w384dp-h832dp-port-xhdpi"
private const val LAND = "w832dp-h384dp-land-xhdpi"
private const val TABLET = "w1180dp-h760dp-land-hdpi"

/** Bilder der zustandslosen Editor-Oberfläche. Alle Zustände sind Testdaten und existieren nur in src/test. */
@OptIn(ExperimentalRoborazziApi::class)
@RunWith(RobolectricTestRunner::class)
@Config(qualifiers = PORT)
class EditorScreenshotTest {
    @get:Rule val rule = createComposeRule()

    private fun shot(name: String, s: EditorState, look: Look = Look.GREY, stroke: Stroke2D? = null) {
        rule.setContent {
            ScanyTheme {
                Surface(Modifier.fillMaxSize(), color = ScanyColors.bg) {
                    var size by remember { mutableStateOf(IntSize(1, 1)) }
                    EditorContent(s, object : EditorActions {}, {
                        val iso = Iso(size.width.toFloat(), size.height.toFloat(), minOf(size.width / 92f, size.height / 74f))
                        labelsOf(s).map { l -> iso.at(l.p).let { ScreenLabel(l, it.x, it.y, true) } }
                    }, { stroke }) { m -> Box(m.onSizeChanged { size = it }) { StagePlaceholder(look, Modifier.fillMaxSize()) } }
                }
            }
        }
        rule.waitForIdle()
        rule.onRoot().captureRoboImage("src/test/screenshots/editor_$name.png")
    }

    private val info = DocInfo(hasCloud = true, hasMesh = true, points = 1_284_000, vertices = 143_200, faces = 286_400, closed = false, holes = 4, components = 1, area = 9_840.0, volume = 24_630.0,
        size = Vec3(62.04, 40.11, 24.02), center = Vec3(0.0, 0.0, 12.0), hasColor = true, hasTexture = true, hasOriginal = true, features = 14, canUndo = true, canRedo = false, undoName = "Glätten")
    private val scan = ProjectItem("a", "Scan 1", ItemKind.SCAN, frames = 412, points = 1_284_000, faces = 286_400, fused = true)
    private val base = EditorState(loading = false, projectName = "Halterung Pumpe", items = listOf(EditorItem(scan, info, loaded = true, hasFrames = true)), activeId = "a", tool = null)

    private val features = listOf(
        Feature(1, FeatureType.PLANE, Vec3(0.0, 0.0, 10.0), Vec3.Z, area = 2130.0, rms = .018, confidence = .99),
        Feature(2, FeatureType.PLANE, Vec3(31.0, 0.0, 5.0), Vec3.X, area = 398.0, rms = .021, confidence = .97),
        Feature(3, FeatureType.PLANE, Vec3(0.0, 20.0, 5.0), Vec3.Y, area = 610.0, rms = .024, confidence = .97),
        Feature(4, FeatureType.BORE, Vec3(-23.0, 12.0, 10.0), -Vec3.Z, diameter = 7.94, length = 10.02, through = true, rms = .021, maxDev = .064, coverage = 348.0, confidence = .97, suggested = 8.0),
        Feature(5, FeatureType.BORE, Vec3(23.0, -12.0, 10.0), -Vec3.Z, diameter = 7.96, length = 10.01, through = true, rms = .019, maxDev = .058, coverage = 351.0, confidence = .96, suggested = 8.0),
        Feature(6, FeatureType.BORE, Vec3(23.0, 12.0, 10.0), -Vec3.Z, diameter = 7.91, length = 10.03, through = true, rms = .024, maxDev = .071, coverage = 340.0, confidence = .95, suggested = 8.0),
        Feature(7, FeatureType.BORE, Vec3(0.0, 0.0, 24.0), -Vec3.Z, diameter = 11.98, length = 24.0, through = true, rms = .016, maxDev = .049, coverage = 356.0, confidence = .99, suggested = 12.0),
        Feature(8, FeatureType.SHAFT, Vec3(0.0, 0.0, 10.0), Vec3.Z, diameter = 20.03, length = 14.0, rms = .02, maxDev = .05, coverage = 360.0, confidence = .98, suggested = 20.0),
        Feature(9, FeatureType.FILLET, Vec3(31.0, 20.0, 0.0), Vec3.Z, diameter = 5.0, length = 10.0, angle = 90.0, rms = .03, confidence = .9),
        Feature(10, FeatureType.EDGE, Vec3(-31.0, 20.0, 10.0), Vec3.X, length = 62.0, angle = 89.6, a = 1, b = 3, confidence = .95),
        Feature(11, FeatureType.EDGE, Vec3(31.0, -20.0, 10.0), Vec3.Y, length = 40.0, angle = 90.3, a = 1, b = 2, confidence = .95),
    )
    private val cad = CadState(true, .022, .066, features)

    @Test fun unprocessed() = shot("unverarbeitet", base.copy(items = listOf(EditorItem(scan.copy(fused = false, faces = 0), DocInfo(hasCloud = true, points = 48_200, size = Vec3(64.1, 42.3, 26.8)), loaded = true, preview = true, hasFrames = true)), tool = Tool.ONE_TAP), Look.CLOUD)
    @Test fun busy() = shot("fortschritt", base.copy(tool = Tool.CLOUD, busy = Busy("Netz wird erzeugt", "Oberfläche berechnen", .42f) {}), Look.CLOUD)
    @Test fun holes() = shot("loecher", base.copy(mode = Mode.EDIT, tool = Tool.HOLES, holeSelected = 1, holes = listOf(Hole(1, 38.6, 12.1, Vec3(8.0, 20.0, 5.0), Vec3.Y), Hole(2, 21.4, 6.7, Vec3(-15.0, -4.0, 10.0), Vec3.Z), Hole(3, 9.8, 3.1, Vec3(31.0, 4.0, 5.0), Vec3.X), Hole(4, 4.4, 1.4, Vec3(12.0, -14.0, 10.0), Vec3.Z))))
    @Test fun select() = shot("auswahl", base.copy(mode = Mode.EDIT, tool = Tool.SELECT, items = listOf(EditorItem(scan, info.copy(selected = 12_480), true, hasFrames = true))),
        stroke = Stroke2D(DrawKind.LASSO, (0..40).flatMap { val a = it * .14; listOf((380 + 210 * kotlin.math.cos(a) + 30 * kotlin.math.sin(3 * a)).toFloat(), (560 + 130 * kotlin.math.sin(a)).toFloat()) }, 0f, false))
    @Test fun cut() = shot("schneiden", base.copy(mode = Mode.EDIT, tool = Tool.CUT))
    @Test fun cadList() = shot("cad_liste", base.copy(mode = Mode.CAD, tool = Tool.CAD_FEATURES, cad = cad), Look.FEATURES)
    @Test fun cadBore() = shot("cad_bohrung", base.copy(mode = Mode.CAD, tool = Tool.CAD_FEATURES, cad = cad.copy(selected = 4)), Look.FEATURES)
    @Test fun cadCorrect() = shot("cad_korrigieren", base.copy(mode = Mode.CAD, tool = Tool.CAD_CORRECT, cad = cad.copy(relations = listOf(Relation("perpendicular", 3, 1, 89.6, 90.0), Relation("perpendicular", 2, 1, 90.3, 90.0), Relation("coaxial", 7, 8, .042, 0.0), Relation("parallel", 4, 5, .21, 0.0)))), Look.FEATURES)
    @Test fun cadNew() = shot("cad_neu", base.copy(mode = Mode.CAD, tool = Tool.CAD_ADD, cad = cad.copy(add = NewFeature(point = Vec3(-8.0, 14.0, 10.0), onFeature = 1, diameter = 6.6))), Look.FEATURES)
    @Test fun cadPlane() = shot("cad_ebene", base.copy(mode = Mode.CAD, tool = Tool.CAD_FEATURES, view = ViewState(clip = true), cad = cad.copy(selected = 1, role = PickRole.DISTANCE)), Look.FEATURES)
    @Test fun cadDetect() = shot("cad_erkennen", base.copy(mode = Mode.CAD, tool = Tool.CAD_DETECT))
    @Test fun section() = shot("messen_schnitt", base.copy(mode = Mode.MEASURE, tool = Tool.M_SECTION))
    @Test fun orientations() = shot("druck_aufstellung", base.copy(mode = Mode.PRINT, tool = Tool.P_ORIENT, print = PrintState(orientations = listOf(Orientation(0, 412.0, 2180.0, 24.0, .92), Orientation(1, 960.0, 610.0, 40.1, .61), Orientation(2, 1130.0, 398.0, 62.0, .44)), chosen = 0)))
    @Test fun scale() = shot("druck_skalieren", base.copy(mode = Mode.PRINT, tool = Tool.P_SCALE))
    @Test fun empty() = shot("leer", EditorState(loading = false, projectName = "Neues Projekt", tool = null), Look.NONE)
    @Test fun measure() = shot("messen", measureState())
    @Test fun compare() = shot("vergleich", compareState(), Look.HEAT)
    @Test fun print() = shot("druck", base.copy(mode = Mode.PRINT, tool = Tool.P_CHECK, print = PrintState(PrintReport(false, 4, 0, 1, 24_630.0, 9_840.0, info.size, 412.0, 2_180.0, .92, .004, 30.5, listOf("Vier Löcher im Netz lassen sich automatisch schliessen.")))))
    @Test fun export() = shot("export", base.copy(export = ExportState(ExportOptions(ExportFormat.STEP, name = "Halterung Pumpe - Scan 1"), ExportResult("Halterung Pumpe - Scan 1.step", 1_842_000, listOf("Ebenen" to 11, "Zylinder" to 6), true, "Alle Flächen wurden als exakte Geometrie geschrieben.")), exportOpen = true))
    @Test fun items() = shot("objekte", base.copy(items = base.items + EditorItem(scan.copy(id = "b", name = "Scan 2 Unterseite", frames = 288, fused = false, faces = 0), hasFrames = true) + EditorItem(ProjectItem("c", "Modell 1", ItemKind.MODEL, faces = 512_000, color = 0xFF5AB0FF.toInt(), visible = false)), itemsOpen = true, checked = setOf("a", "b")))
    @Test fun align() = shot("ausrichten", base.copy(items = base.items + EditorItem(scan.copy(id = "b", name = "Scan 2"), info, true), align = AlignState(listOf("a", "b"), "a", "b", AlignMode.POINTS, AlignShow.BOTH, listOf(Vec3(-23.0, 12.0, 10.0), Vec3(23.0, 12.0, 10.0)), listOf(Vec3(-28.0, 8.0, 10.0), Vec3(18.0, 8.0, 10.0)))))

    @Test @Config(qualifiers = LAND) fun landscapeCad() = shot("quer_cad", base.copy(mode = Mode.CAD, tool = Tool.CAD_FEATURES, cad = cad.copy(selected = 4)), Look.FEATURES)
    @Test @Config(qualifiers = SMALL, fontScale = 1.3f) fun smallCad() = shot("klein_cad", base.copy(mode = Mode.CAD, tool = Tool.CAD_FEATURES, cad = cad.copy(selected = 4)), Look.FEATURES)
    @Test @Config(qualifiers = SMALL, fontScale = 1.3f) fun smallSelect() = shot("klein_auswahl", base.copy(mode = Mode.EDIT, tool = Tool.SELECT))
    @Test @Config(qualifiers = SMALL, fontScale = 1.3f) fun smallExport() = shot("klein_export", base.copy(exportOpen = true, export = ExportState(ExportOptions(format = ExportFormat.STL, name = "Halterung Pumpe - Scan 1"))))
    @Test @Config(qualifiers = TABLET) fun tablet() = shot("tablet_vergleich", compareState(), Look.HEAT)

    private fun compareState() = base.copy(mode = Mode.COMPARE, tool = Tool.CMP_MAP, compare = CompareState(CompareStats(.004, .031, .046, .182, -.147, .092, 143_200,
        List(41) { i -> val x = (i - 20) / 6.0; (9000 * kotlin.math.exp(-x * x / 2) + (if (i in 27..31) 420 else 0)).toInt() }, -.25, .25), range = .2f))
    private fun measureState(): EditorState {
        val a = Vec3(-23.0, 12.0, 10.0); val b = Vec3(23.0, 12.0, 10.0)
        return base.copy(mode = Mode.MEASURE, tool = Tool.M_DISTANCE, measure = MeasureState(listOf(
            Measurement(1, Tool.M_DISTANCE, "46,02 mm", listOf("Δx" to "46,02 mm", "Δy" to "0,04 mm", "Δz" to "0,01 mm"), (a + b) * .5),
            Measurement(2, Tool.M_DIAMETER, "⌀ 19,98 mm", listOf("Form" to "Welle", "Radius" to "9,99 mm", "Abweichung" to "± 0,021 mm"), Vec3(4.0, -4.0, 24.0)),
            Measurement(3, Tool.M_ANGLE, "89,6°", listOf("Ergänzung" to "90,4°"), Vec3(31.0, -8.0, 7.0)),
        ), selected = 3).let { it.copy(list = it.list.reversed().map { m -> m }, selected = 1) })
    }
}
