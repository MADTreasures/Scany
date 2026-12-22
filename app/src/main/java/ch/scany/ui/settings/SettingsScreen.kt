package ch.scany.ui.settings

import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.selection.SelectionContainer
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.*
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.unit.dp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import ch.scany.BuildConfig
import ch.scany.core.Native
import ch.scany.data.AppPrefs
import ch.scany.data.ScanConfig
import ch.scany.scany
import ch.scany.ui.components.*
import ch.scany.ui.theme.ScanyColors
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext

data class AboutInfo(val app: String, val core: String, val threads: Int)

@Composable
fun SettingsScreen(onBack: () -> Unit, onDiagnosis: () -> Unit, onHelp: () -> Unit, onLicenses: () -> Unit, onCalibration: () -> Unit = {}) {
    val s = LocalContext.current.scany.settings
    val prefs by s.prefs.collectAsStateWithLifecycle()
    val core by produceState("…") { value = withContext(Dispatchers.Default) { runCatching { Native.version() }.getOrElse { "nicht geladen" } } }
    SettingsScreenContent(prefs, AboutInfo(BuildConfig.VERSION_NAME, core, Runtime.getRuntime().availableProcessors()), { p -> s.update { p } }, { s.updateScan(ScanConfig()) }, onBack, onDiagnosis, onHelp, onLicenses, onCalibration)
}

@Composable
fun SettingsScreenContent(p: AppPrefs, about: AboutInfo, onChange: (AppPrefs) -> Unit, onResetScan: () -> Unit, onBack: () -> Unit, onDiagnosis: () -> Unit, onHelp: () -> Unit, onLicenses: () -> Unit, onCalibration: () -> Unit = {}) {
    var reset by remember { mutableStateOf(false) }
    Page("Einstellungen", onBack) {
        Panel(Modifier.fillMaxWidth()) {
            SectionTitle("Beim Scannen")
            SwitchRow("Vibration", p.haptics, { onChange(p.copy(haptics = it)) }, hint = "Bei Start, Pause und verlorener Position.")
            SwitchRow("Signaltöne", p.sounds, { onChange(p.copy(sounds = it)) }, hint = "Damit du nicht auf das Display schauen musst.")
            SwitchRow("Ansicht folgt dem Scanner", p.followScanner, { onChange(p.copy(followScanner = it)) }, hint = "Die 3D-Ansicht dreht sich mit der Scannerlage mit.")
            Spacer(Modifier.height(12.dp))
            Text("Rückgängig entfernt", style = MaterialTheme.typography.bodyLarge)
            Spacer(Modifier.height(8.dp))
            Segmented(listOf(5 to "5", 15 to "15", 30 to "30", 60 to "60"), p.rewindFrames, { onChange(p.copy(rewindFrames = it)) })
            Hint("Anzahl der letzten Aufnahmen pro Tipp.", Modifier.padding(top = 8.dp))
        }
        Panel(Modifier.fillMaxWidth()) {
            SectionTitle("Allgemein")
            LinkRow(Icons.Rounded.Cable, "Anschluss und Strom", "Hub, Kabel, Samsung-Hinweise, LED-Anzeige", onHelp)
            LinkRow(Icons.Rounded.GridOn, "Kalibrierung", "Mit der mitgelieferten Platte, Schritt für Schritt", onCalibration)
            LinkRow(Icons.Rounded.Troubleshoot, "Diagnose", "Geräteinformationen, Genauigkeit prüfen, Protokoll", onDiagnosis)
            LinkRow(Icons.Rounded.RestartAlt, "Scan-Vorgaben zurücksetzen", "Modus, Auflösung und Bildrate auf Standard", { reset = true })
            LinkRow(Icons.Rounded.Gavel, "Lizenzen", "Verwendete freie Software", onLicenses)
        }
        Panel(Modifier.fillMaxWidth()) {
            SectionTitle("Über Scany")
            StatRow("App", about.app)
            StatRow("Rechenkern", about.core)
            StatRow("Prozessorkerne", about.threads.toString())
            StatRow("Masseinheit", "Millimeter")
            Hint("Scany verarbeitet alles direkt auf dem Handy; es werden keine Scandaten übertragen. Kein Produkt von Creality oder Orbbec.", Modifier.padding(top = 8.dp))
        }
    }
    if (reset) AlertDialog({ reset = false }, title = { Text("Vorgaben zurücksetzen?") }, text = { Text("Die Einstellungen für neue Scans werden auf die Standardwerte gesetzt. Projekte bleiben unverändert.") },
        confirmButton = { TextButton({ reset = false; onResetScan() }) { Text("Zurücksetzen") } }, dismissButton = { TextButton({ reset = false }) { Text("Abbrechen") } }, containerColor = ScanyColors.surfaceHigh)
}

/** Einfache, scrollbare Seite mit begrenzter Lesebreite. */
@Composable
internal fun Page(title: String, onBack: () -> Unit, content: @Composable ColumnScope.() -> Unit) =
    Scaffold(containerColor = ScanyColors.bg, topBar = { ScanyTopBar(title, onBack) }) { pad ->
        Box(Modifier.padding(pad).fillMaxSize().windowInsetsPadding(WindowInsets.displayCutout.only(WindowInsetsSides.Horizontal)), contentAlignment = Alignment.TopCenter) {
            Column(Modifier.widthIn(max = 720.dp).fillMaxWidth().verticalScroll(rememberScrollState()).padding(horizontal = 16.dp).padding(bottom = 24.dp), verticalArrangement = Arrangement.spacedBy(14.dp), content = content)
        }
    }

@Composable
internal fun LinkRow(icon: ImageVector, title: String, text: String, onClick: () -> Unit) =
    Row(Modifier.fillMaxWidth().clip(MaterialTheme.shapes.small).clickable(role = Role.Button, onClick = onClick).heightIn(min = 56.dp).padding(vertical = 8.dp), verticalAlignment = Alignment.CenterVertically) {
        Icon(icon, null, Modifier.size(24.dp), tint = ScanyColors.accent)
        Spacer(Modifier.width(16.dp))
        Column(Modifier.weight(1f)) { Text(title, style = MaterialTheme.typography.bodyLarge); Text(text, style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim) }
        Icon(Icons.AutoMirrored.Rounded.KeyboardArrowRight, null, tint = ScanyColors.textDim)
    }

@Composable
fun LicensesScreen(onBack: () -> Unit) {
    val ctx = LocalContext.current
    val parts by produceState(emptyList<String>()) { value = withContext(Dispatchers.IO) { runCatching { ctx.assets.open("licenses.txt").bufferedReader().readText().split(Regex("(?m)^={5,}\\s*$")).map { it.trim() }.filter { it.isNotEmpty() } }.getOrElse { listOf("Die Lizenztexte konnten nicht gelesen werden.") } } }
    Scaffold(containerColor = ScanyColors.bg, topBar = { ScanyTopBar("Lizenzen", onBack) }) { pad ->
        SelectionContainer(Modifier.padding(pad)) {
            LazyColumn(contentPadding = PaddingValues(16.dp, 0.dp, 16.dp, 24.dp), verticalArrangement = Arrangement.spacedBy(12.dp)) {
                items(parts) { t ->
                    Panel(Modifier.fillMaxWidth()) {
                        Text(t.substringBefore('\n'), style = MaterialTheme.typography.titleMedium)
                        t.substringAfter('\n', "").trim().takeIf { it.isNotEmpty() }?.let { Text(it, Modifier.padding(top = 8.dp), style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim) }
                    }
                }
            }
        }
    }
}
