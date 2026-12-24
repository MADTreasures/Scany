package ch.scany.ui.scan

import androidx.compose.animation.AnimatedVisibility
import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.selected
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.compose.ui.platform.LocalConfiguration
import androidx.compose.ui.platform.LocalContext
import ch.scany.data.ScanConfig
import ch.scany.scany
import ch.scany.ui.components.*
import ch.scany.ui.theme.ScanyColors
import kotlin.math.ln
import kotlin.math.pow
import kotlin.math.roundToInt

@Composable
fun SetupScreen(onBack: () -> Unit, onContinue: () -> Unit) {
    val app = LocalContext.current.scany
    val cfg by app.settings.scan.collectAsStateWithLifecycle()
    val power by app.power.state.collectAsStateWithLifecycle()
    SetupScreenContent(cfg, power.external, app.settings::updateScan, onBack, onContinue)
}

private val modeInfo = mapOf(
    "object" to "Gegenstände, Bauteile, Figuren. Der Scanner wird um das Objekt geführt oder das Objekt gedreht.",
    "face" to "Kopf und Gesicht. Die Person sitzt still, hält die Augen geschlossen und schaut nicht direkt in die Lichtquellen des Scanners.",
    "body" to "Oberkörper oder ganze Person aus grösserem Abstand. Die Person bleibt möglichst unbewegt.",
)
private val sizeInfo = mapOf("small" to "Bis etwa 10 cm. Feinste Auflösung, geringer Abstand.", "medium" to "Etwa 10–50 cm. Gute Wahl für die meisten Teile.", "large" to "Über 50 cm. Gröbere Auflösung, grösserer Abstand.")
private val trackInfo = mapOf(
    "geometry" to "Nutzt die Form. Ideal für Objekte mit Kanten und Rundungen.",
    "texture" to "Nutzt Muster und Farben. Für flache, bedruckte oder gemusterte Flächen.",
    "marker" to "Nutzt aufgeklebte Marker. Für glatte, gleichförmige oder grosse Teile.",
    "hybrid" to "Form und Textur zusammen. Robuster, braucht mehr Rechenleistung.",
)

@Composable
fun SetupScreenContent(c: ScanConfig, externalPower: Boolean, onChange: (ScanConfig) -> Unit, onBack: () -> Unit, onContinue: () -> Unit, initialAdvanced: Boolean = false) {
    var advanced by rememberSaveable { mutableStateOf(initialAdvanced) }
    // Im Querformat ist die Höhe knapp: Die Schaltfläche wandert in die Kopfzeile.
    val low = LocalConfiguration.current.screenHeightDp < 480
    Scaffold(containerColor = ScanyColors.bg, topBar = {
        ScanyTopBar("Neuer Scan", onBack) { if (low) PrimaryButton("Weiter zur Vorschau", onContinue, Modifier.padding(end = 12.dp), Icons.Rounded.Videocam) }
    }, bottomBar = {
        if (!low) Surface(color = ScanyColors.bg) {
            Box(Modifier.fillMaxWidth().windowInsetsPadding(WindowInsets.navigationBars.union(WindowInsets.displayCutout).only(WindowInsetsSides.Bottom + WindowInsetsSides.Horizontal)).padding(16.dp), contentAlignment = Alignment.Center) {
                PrimaryButton("Weiter zur Vorschau", onContinue, Modifier.widthIn(max = 520.dp).fillMaxWidth(), Icons.Rounded.Videocam)
            }
        }
    }) { pad ->
        BoxWithConstraints(Modifier.padding(pad).fillMaxSize().windowInsetsPadding(WindowInsets.displayCutout.only(WindowInsetsSides.Horizontal))) {
            val two = maxWidth >= 700.dp
            Row(Modifier.verticalScroll(rememberScrollState()).padding(horizontal = 16.dp).padding(bottom = 16.dp), horizontalArrangement = Arrangement.spacedBy(16.dp)) {
                Column(Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(14.dp)) {
                    What(c, onChange); if (!two) { Quality(c, onChange); Extras(c, onChange); Advanced(c, externalPower, onChange, advanced) { advanced = !advanced } } else Tracking(c, onChange)
                }
                if (two) Column(Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(14.dp)) { Accuracy(c, onChange); Extras(c, onChange); Advanced(c, externalPower, onChange, advanced) { advanced = !advanced } }
            }
        }
    }
}

@Composable
private fun What(c: ScanConfig, set: (ScanConfig) -> Unit) = Panel(Modifier.fillMaxWidth()) {
    SectionTitle("Was scannst du?")
    Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
        ModeCard(Icons.Rounded.ViewInAr, "Objekt", c.mode == "object", Modifier.weight(1f)) { set(c.copy(mode = "object")) }
        ModeCard(Icons.Rounded.Face, "Gesicht", c.mode == "face", Modifier.weight(1f)) { set(c.copy(mode = "face")) }
        ModeCard(Icons.Rounded.Accessibility, "Körper", c.mode == "body", Modifier.weight(1f)) { set(c.copy(mode = "body")) }
    }
    Hint(modeInfo[c.mode].orEmpty(), Modifier.padding(top = 10.dp))
    if (c.mode == "object") {
        Spacer(Modifier.height(18.dp))
        SectionTitle("Grösse")
        Segmented(listOf("small" to "Klein", "medium" to "Mittel", "large" to "Gross"), c.size, { set(c.copy(size = it)) })
        Hint(sizeInfo[c.size].orEmpty(), Modifier.padding(top = 8.dp))
    }
}

@Composable
private fun Quality(c: ScanConfig, set: (ScanConfig) -> Unit) { Tracking(c, set); Accuracy(c, set) }

@Composable
private fun Tracking(c: ScanConfig, set: (ScanConfig) -> Unit) = Panel(Modifier.fillMaxWidth()) {
    SectionTitle("Ausrichtung")
    Segmented(listOf("geometry" to "Geometrie", "texture" to "Textur", "marker" to "Marker", "hybrid" to "Hybrid"), c.track, { set(c.copy(track = it)) })
    Hint(trackInfo[c.track].orEmpty(), Modifier.padding(top = 8.dp))
}

@Composable
private fun Accuracy(c: ScanConfig, set: (ScanConfig) -> Unit) = Panel(Modifier.fillMaxWidth()) {
    SectionTitle("Genauigkeit")
    Segmented(listOf("fast" to "Schnell", "high" to "Hoch"), c.accuracy, { set(c.copy(accuracy = it)) })
    Hint(if (c.accuracy == "high") "Mehr Rechenzeit pro Bild für feinere Details. Langsamer bewegen." else "Flüssige Erfassung, verzeiht schnellere Bewegungen.", Modifier.padding(top = 8.dp))
    Spacer(Modifier.height(18.dp))
    SectionTitle("Auflösung")
    Segmented(listOf(true to "Automatisch", false to "Manuell"), c.voxel <= 0f, { auto -> set(c.copy(voxel = if (auto) 0f else .5f)) })
    if (c.voxel > 0f) {
        // logarithmisch, damit feine Werte gut einstellbar sind: 0,1 … 3 mm
        val span = ln(30f)
        Spacer(Modifier.height(10.dp))
        SliderRow("Punktabstand", ln(c.voxel / .1f) / span, 0f..1f, { t -> val v = .1f * Math.E.pow((t * span).toDouble()).toFloat(); set(c.copy(voxel = (if (v < 1f) (v * 20).roundToInt() / 20f else (v * 10).roundToInt() / 10f).coerceIn(.1f, 3f))) }, text = fmtMm(c.voxel.toDouble()))
        Hint(when { c.voxel < .3f -> "Sehr fein: nur für kleine Teile, braucht viel Speicher."; c.voxel > 1.5f -> "Grob: für grosse Objekte und Personen."; else -> "Ausgewogen zwischen Details und Speicherbedarf." })
    } else Hint("Richtet sich nach Modus und Grösse.", Modifier.padding(top = 8.dp))
}

@Composable
private fun Extras(c: ScanConfig, set: (ScanConfig) -> Unit) = Panel(Modifier.fillMaxWidth()) {
    SwitchRow("Farbe aufnehmen", c.color, { set(c.copy(color = it)) }, hint = "Speichert Farbbilder für die Textur.")
    SwitchRow("Drehteller", c.turntable, { set(c.copy(turntable = it)) }, hint = "Scanner steht still, das Objekt dreht sich.")
    SwitchRow("Grundfläche entfernen", c.removeBase, { set(c.copy(removeBase = it)) }, hint = "Blendet Tisch oder Drehteller aus.")
}

@Composable
private fun Advanced(c: ScanConfig, external: Boolean, set: (ScanConfig) -> Unit, open: Boolean, toggle: () -> Unit) = Panel(Modifier.fillMaxWidth()) {
    Row(Modifier.fillMaxWidth().heightIn(min = 48.dp).clip(MaterialTheme.shapes.small).clickable(role = Role.Button, onClick = toggle), verticalAlignment = Alignment.CenterVertically) {
        Text("Erweitert", Modifier.weight(1f), style = MaterialTheme.typography.titleMedium)
        Icon(if (open) Icons.Rounded.ExpandLess else Icons.Rounded.ExpandMore, if (open) "Zuklappen" else "Aufklappen", tint = ScanyColors.textDim)
    }
    AnimatedVisibility(open) {
        Column {
            Spacer(Modifier.height(8.dp))
            SectionTitle("Tiefenquelle")
            Segmented(listOf("auto" to "Auto", "chip" to "Chip", "stereo" to "Stereo"), c.depthSource, { set(c.copy(depthSource = it)) })
            Hint(when (c.depthSource) { "chip" -> "Tiefe wird im Scanner berechnet. Beim Otter nur eine Ausweichlösung."; "stereo" -> "Tiefe wird auf dem Handy aus den beiden Infrarotkameras berechnet. Beim Otter der übliche Weg."; else -> "Empfohlen. Beim Otter rechnet das Handy die Tiefe aus den beiden Infrarotkameras." }, Modifier.padding(top = 8.dp))
            Spacer(Modifier.height(16.dp))
            SectionTitle("Bildrate")
            Segmented(listOf(0 to "Auto", 15 to "15 Bilder/s", 30 to "30 Bilder/s"), c.fps, { set(c.copy(fps = it)) })
            Hint(if (c.fps == 0) "Zurzeit ${c.effectiveFps(external)} Bilder/s: " + (if (external) "externe Stromversorgung erkannt." else "sparsam, weil das Handy nicht extern versorgt wird.") else if (c.fps == 30 && !external) "Ohne aktiven Hub kann die Verbindung bei 30 Bildern/s abbrechen." else "Feste Bildrate.", Modifier.padding(top = 8.dp))
            Hint("Gilt für die Aufnahme. Vor dem Start wertet Scany höchstens 15 Bilder/s aus, und wenn das Handy warm wird, senkt es die Rate von selbst – das schont Akku und Prozessor.", Modifier.padding(top = 4.dp))
            Spacer(Modifier.height(16.dp))
            SectionTitle("Spiegelung")
            Segmented(listOf("auto" to "Auto", "off" to "Aus", "on" to "Ein"), c.mirror, { set(c.copy(mirror = it)) })
            Hint("Nur ändern, wenn Scans seitenverkehrt erscheinen, zum Beispiel Schrift: «Ein» spiegelt das Ergebnis.", Modifier.padding(top = 8.dp))
        }
    }
}

@Composable
private fun ModeCard(icon: ImageVector, label: String, on: Boolean, modifier: Modifier, onClick: () -> Unit) =
    Surface(onClick, modifier.semantics { selected = on; }, shape = MaterialTheme.shapes.medium, color = if (on) ScanyColors.accentDim else ScanyColors.surfaceHighest,
        border = BorderStroke(if (on) 2.dp else 1.dp, if (on) ScanyColors.accent else ScanyColors.outline.copy(alpha = .4f))) {
        Column(Modifier.padding(vertical = 16.dp, horizontal = 8.dp), horizontalAlignment = Alignment.CenterHorizontally) {
            Icon(icon, null, Modifier.size(34.dp), tint = if (on) ScanyColors.accent else ScanyColors.text)
            Spacer(Modifier.height(8.dp))
            Text(label, style = MaterialTheme.typography.labelLarge, textAlign = TextAlign.Center, color = if (on) ScanyColors.accent else ScanyColors.text)
        }
    }
