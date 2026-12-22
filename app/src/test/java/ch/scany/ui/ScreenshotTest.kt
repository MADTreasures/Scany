package ch.scany.ui

import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.LinearGradient
import android.graphics.Paint
import android.graphics.Shader
import androidx.activity.ComponentActivity
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.material3.Surface
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.test.junit4.createAndroidComposeRule
import androidx.compose.ui.test.onRoot
import ch.scany.data.AppPrefs
import ch.scany.data.ItemKind
import ch.scany.data.Project
import ch.scany.data.ProjectItem
import ch.scany.data.ScanConfig
import ch.scany.ui.components.Busy
import ch.scany.ui.home.HomeActions
import ch.scany.ui.home.HomeScreenContent
import ch.scany.ui.home.HomeUiState
import ch.scany.ui.home.ProjectEntry
import ch.scany.ui.scan.PreviewFrames
import ch.scany.ui.scan.PreviewKind
import ch.scany.ui.scan.ScanActions
import ch.scany.ui.scan.ScanScreenContent
import ch.scany.ui.scan.ScanUiState
import ch.scany.ui.scan.SetupScreenContent
import ch.scany.ui.settings.AboutInfo
import ch.scany.ui.settings.BoardOutcome
import ch.scany.ui.settings.BoardProgress
import ch.scany.ui.settings.BoardSaved
import ch.scany.ui.settings.CalibrationScreenContent
import ch.scany.ui.settings.CalibrationUiState
import ch.scany.ui.settings.DiagnosisScreenContent
import ch.scany.ui.settings.DiagnosisUiState
import ch.scany.ui.settings.HelpScreenContent
import ch.scany.ui.settings.PlaneResult
import ch.scany.ui.settings.SettingsScreenContent
import ch.scany.ui.theme.ScanyColors
import ch.scany.ui.theme.ScanyTheme
import ch.scany.usb.ConnectionState
import ch.scany.usb.PowerState
import ch.scany.usb.ScanStatus
import ch.scany.usb.ScannerControl
import ch.scany.usb.ScannerInfo
import ch.scany.usb.UsbSummary
import com.github.takahirom.roborazzi.captureRoboImage
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config

private const val PORT = "w384dp-h832dp-port-xhdpi"
private const val LAND = "w832dp-h384dp-land-xhdpi"
private const val TALL = "w384dp-h2100dp-port-xhdpi"

/** Bildschirmtests der zustandslosen Oberflächen. Die Zustände hier sind Testdaten und existieren nur in src/test. */
@RunWith(RobolectricTestRunner::class)
@Config(qualifiers = PORT)
class ScreenshotTest {
    // Die Compose-Testregel hält endlose Animationen an (ohne sie würde das Zeichnen nie zur Ruhe kommen).
    @get:Rule val rule = createAndroidComposeRule<ComponentActivity>()

    private fun shot(name: String, content: @Composable () -> Unit) {
        rule.setContent { ScanyTheme { Surface(Modifier.fillMaxSize(), color = ScanyColors.bg) { content() } } }
        rule.waitForIdle()
        rule.onRoot().captureRoboImage("src/test/screenshots/$name.png")
    }

    private val powered = PowerState(external = true, charging = true, source = "Netzteil / PD", level = 78, currentMa = 1240, temperature = 33.4f)
    private val battery = PowerState(level = 61, currentMa = -1890, temperature = 36.1f)
    private val controls = listOf(
        ScannerControl("irAuto", "Belichtung automatisch", 0f, 0f, 1f, 1f, 1f), ScannerControl("irExposure", "Infrarot-Belichtung", 42f, 0f, 100f, 1f, 50f), ScannerControl("irGain", "Infrarot-Verstärkung", 16f, 1f, 64f, 1f, 16f),
        ScannerControl("colorAuto", "Belichtung automatisch", 1f, 0f, 1f, 1f, 1f), ScannerControl("colorExposure", "Farbbelichtung", 80f, 1f, 300f, 1f, 100f),
        ScannerControl("wbAuto", "Weissabgleich automatisch", 1f, 0f, 1f, 1f, 1f), ScannerControl("fillLight", "Fülllicht", 0f, 0f, 1f, 1f, 0f),
    )
    private val info = ScannerInfo("CR-Scan Otter", "OT24A0831", "1.3.6", 0x06DA, "USB 3.0", listOf("object", "face", "body"), listOf("Tiefe 640 × 400", "Infrarot", "Farbe"), controls, listOf("baseline" to "49.982", "fx" to "612.4"), imu = true)
    private val connected = ConnectionState.Connected(1, info)
    private val scanning = ScanUiState(connected, ScanStatus(state = "scanning", fpsDepth = 30f, fpsTrack = 28f, distance = 232f, distanceState = 0, rangeMin = 160f, rangeMax = 320f, tracking = "good",
        keyframes = 214, frames = 1890, points = 1_243_000, size = listOf(124f, 83f, 61f), memoryMb = 812f), ScanConfig(), powered, controls, recording = true)

    private fun frames() = PreviewFrames().apply {
        val c = mapOf(PreviewKind.Color to intArrayOf(0xFF8A6B52.toInt(), 0xFF2C3A46.toInt()), PreviewKind.Infrared to intArrayOf(0xFFB9BDC2.toInt(), 0xFF1A1D20.toInt()), PreviewKind.Depth to intArrayOf(0xFF2BD96B.toInt(), 0xFF2A4DE0.toInt()))
        c.forEach { (k, v) -> val b = Bitmap.createBitmap(320, 200, Bitmap.Config.ARGB_8888); Canvas(b).drawPaint(Paint().apply { shader = LinearGradient(0f, 0f, 320f, 200f, v, null, Shader.TileMode.CLAMP) }); images.getValue(k).value = b.asImageBitmap() }
    }

    @Test fun home_empty() = shot("home_leer") { HomeScreenContent(HomeUiState(loading = false), ConnectionState.NoDevice, battery, true, HomeActions()) }

    private val projects = listOf("Kettenrad hinten" to 2, "Griffschale Stichsäge" to 1, "Büste Anna" to 4, "Lüfterhalter" to 1).mapIndexed { i, (n, k) ->
        ProjectEntry(Project("$i", n, 1_700_000_000_000, 1_700_000_000_000 + i * 86_400_000L, List(k) { ProjectItem("$it", "Scan ${it + 1}", ItemKind.SCAN) }), 48_000_000L * (i + 1))
    }
    @Test fun home_projects() = shot("home_projekte") { HomeScreenContent(HomeUiState(false, projects), connected, battery, true, HomeActions()) }
    @Test @Config(qualifiers = LAND) fun home_land() = shot("home_quer") { HomeScreenContent(HomeUiState(false, projects, Busy("Datei wird importiert", "Dreiecke einlesen", .42f) {}), connected, powered, true, HomeActions()) }
    @Test fun home_permission() = shot("home_berechtigung") { HomeScreenContent(HomeUiState(false, projects), ConnectionState.NeedCameraPermission("CR-Scan Otter"), battery, true, HomeActions()) }

    @Test @Config(qualifiers = "w384dp-h1640dp-port-xhdpi") fun setup() = shot("setup") { SetupScreenContent(ScanConfig(), false, {}, {}, {}, initialAdvanced = true) }
    @Test @Config(qualifiers = LAND) fun setup_land() = shot("setup_quer") { SetupScreenContent(ScanConfig(mode = "object", accuracy = "high", voxel = .3f), true, {}, {}, {}) }

    @Test fun scan_good() = shot("scan_gut") { ScanScreenContent(scanning, ScanActions(), frames()) }
    @Test @Config(qualifiers = LAND) fun scan_good_land() = shot("scan_gut_quer") { ScanScreenContent(scanning, ScanActions(), frames()) }
    @Test fun scan_lost() = shot("scan_verloren") { ScanScreenContent(scanning.copy(status = scanning.status.copy(tracking = "lost", distance = 340f, distanceState = 1), power = battery), ScanActions(), frames()) }
    @Test @Config(qualifiers = LAND) fun scan_lost_land() = shot("scan_verloren_quer") { ScanScreenContent(scanning.copy(status = scanning.status.copy(tracking = "lost", distance = 340f, distanceState = 1), power = battery), ScanActions(), frames(), initialPreview = PreviewKind.Infrared) }
    @Test fun scan_close() = shot("scan_zu_nah") { ScanScreenContent(scanning.copy(status = scanning.status.copy(distance = 96f, distanceState = -2, warnings = listOf("Infrarotbild überbelichtet"))), ScanActions(), frames(), initialPreview = PreviewKind.Depth) }
    @Test @Config(qualifiers = LAND) fun scan_preview_land() = shot("scan_vorschau_quer") { ScanScreenContent(scanning.copy(recording = false, status = ScanStatus(state = "preview", fpsDepth = 30f, distance = 205f, rangeMin = 160f, rangeMax = 320f)), ScanActions(), frames()) }
    @Test fun scan_panel() = shot("scan_regler") { ScanScreenContent(scanning, ScanActions(), frames(), initialPanel = true) }
    @Test @Config(qualifiers = LAND) fun scan_panel_land() = shot("scan_regler_quer") { ScanScreenContent(scanning, ScanActions(), frames(), initialPanel = true) }
    @Test fun scan_device_lost() = shot("scan_getrennt") { ScanScreenContent(scanning.copy(connection = ConnectionState.Lost("CR-Scan Otter", true, 11), power = battery), ScanActions(), PreviewFrames()) }
    @Test @Config(qualifiers = LAND) fun scan_none_land() = shot("scan_kein_scanner_quer") { ScanScreenContent(ScanUiState(power = battery), ScanActions(), PreviewFrames()) }

    @Test @Config(qualifiers = TALL) fun help() = shot("hilfe") { HelpScreenContent(powered) {} }
    @Test @Config(qualifiers = "w384dp-h1100dp-port-xhdpi") fun settings() = shot("einstellungen") { SettingsScreenContent(AppPrefs(), AboutInfo("1.0.0", "1.0.0", 8), {}, {}, {}, {}, {}, {}) }
    @Test @Config(qualifiers = "w384dp-h1700dp-port-xhdpi") fun diagnosis() = shot("diagnose") {
        DiagnosisScreenContent(DiagnosisUiState(log = List(9) { "12:04:0$it.210  App: Schnittstelle $it beansprucht" }, plane = PlaneResult(.043, 231.6, "Messung in Ordnung")), connected,
            UsbSummary(0x2BC5, 0x06DA, 0x0310, 0x0100, 896, listOf(UsbSummary.Interface(0, 0, 14, 1, 1, "Video-Steuerung"), UsbSummary.Interface(1, 0, 14, 2, 1, "Video-Datenstrom"))), powered, {}, {}, {}, {})
    }

    @Composable private fun Calib(u: CalibrationUiState) = CalibrationScreenContent(u, frames().images.getValue(PreviewKind.Color), connected, powered, {}, {}, {}, {}, {}, {}, {})
    private val board = BoardProgress(1, 8, 1, 3, "Etwas weiter weg: Abstand 25 cm", "Weiter weg gehen", false, 214.0, 3.2, 117, FloatArray(2 * 117) { val k = it / 2; if (it % 2 == 0) .2f + (k % 13) * .05f else .15f + (k / 13) * .085f }, false)
    @Test @Config(qualifiers = TALL) fun calibration_intro() = shot("kalibrierung_start") { Calib(CalibrationUiState(saved = BoardSaved("22. Dezember 2026", .41, .02, false))) }
    @Test @Config(qualifiers = TALL) fun calibration_capture() = shot("kalibrierung_aufnahme") { Calib(CalibrationUiState(progress = board)) }
    @Test @Config(qualifiers = TALL) fun calibration_evaluate() = shot("kalibrierung_auswerten") { Calib(CalibrationUiState(progress = board.copy(step = 8, done = true))) }
    @Test @Config(qualifiers = TALL) fun calibration_result() = shot("kalibrierung_ergebnis") { Calib(CalibrationUiState(progress = board.copy(step = 8, done = true), outcome = BoardOutcome(true, "", true, 9.041, 9.0, .455, .018, .061, .024))) }
}
