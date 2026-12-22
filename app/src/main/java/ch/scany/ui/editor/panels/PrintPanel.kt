package ch.scany.ui.editor.panels

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.FactCheck
import androidx.compose.material.icons.automirrored.rounded.OpenInNew
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.*
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.selected
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.dp
import ch.scany.ui.components.*
import ch.scany.ui.editor.*
import ch.scany.ui.theme.NumberStyle
import ch.scany.ui.theme.ScanyColors

@Composable
internal fun PrintPanel(s: EditorState, a: EditorActions, tool: Tool) = when (tool) {
    Tool.P_CHECK -> CheckPanel(s, a)
    Tool.P_PREPARE -> PreparePanel(s, a)
    Tool.P_ORIENT -> OrientPanel(s, a)
    Tool.P_FACE -> PanelColumn { Note("Fläche am Modell antippen, die unten auf dem Druckbett liegen soll.", icon = Icons.Rounded.TouchApp); Hint("Mit „Rückgängig“ geht es zurück zur vorigen Lage.") }
    Tool.P_SCALE -> ScalePanel(s, a)
    Tool.P_HOLLOW -> HollowPanel(s, a)
    Tool.P_EXPORT -> SlicerPanel(s, a)
    else -> Unit
}

internal enum class Light(val color: Color, val icon: ImageVector, val text: String) {
    OK(ScanyColors.ok, Icons.Rounded.CheckCircle, "in Ordnung"), WARN(ScanyColors.warn, Icons.Rounded.WarningAmber, "beachten"), BAD(ScanyColors.error, Icons.Rounded.Error, "beheben"),
}
internal data class CheckLine(val light: Light, val title: String, val value: String)

internal fun checkLines(r: PrintReport, minWall: Double): List<CheckLine> = listOf(
    CheckLine(if (r.closed) Light.OK else Light.BAD, "Hülle geschlossen", if (r.closed) "ja" else if (r.holes == 1) "1 Loch" else "${r.holes} Löcher"),
    CheckLine(if (r.nonManifold == 0) Light.OK else Light.BAD, "Netzfehler", if (r.nonManifold == 0) "keine" else "${r.nonManifold} Kanten"),
    CheckLine(if (r.thinFraction < .002) Light.OK else if (r.thinFraction < .03) Light.WARN else Light.BAD, "Wandstärke ab ${fmtMm(minWall, 1)}", if (r.thinFraction < .002) "min. ${fmtMm(r.minThickness, 1)}" else "${fmt(r.thinFraction * 100, 1)} % zu dünn"),
    CheckLine(if (r.contactArea <= 0) Light.BAD else if (r.contactArea < r.size.x * r.size.y * .05) Light.WARN else Light.OK, "Auflagefläche", "${fmt(r.contactArea / 100, 1)} cm²"),
    CheckLine(if (r.area <= 0 || r.overhangArea / r.area < .02) Light.OK else Light.WARN, "Überhänge", if (r.overhangArea < 1) "keine" else "${fmt(r.overhangArea / 100, 1)} cm² mit Stütze"),
    CheckLine(if (r.components <= 1) Light.OK else Light.WARN, "Einzelteile", "${r.components}"),
)

@Composable
private fun CheckPanel(s: EditorState, a: EditorActions) = PanelColumn {
    val p = s.print; val r = p.report
    if (r == null) { Hint("Prüft Geschlossenheit, Wandstärke, Überhänge und Auflage."); PrimaryButton("Druckbarkeit prüfen", a.print::check, Modifier.fillMaxWidth(), Icons.AutoMirrored.Rounded.FactCheck, s.idle && s.hasMesh); return@PanelColumn }
    val lines = checkLines(r, p.minWall)
    val worst = lines.maxOf { it.light }
    Row(verticalAlignment = Alignment.CenterVertically) {
        Icon(worst.icon, null, Modifier.size(28.dp), tint = worst.color)
        Spacer(Modifier.width(10.dp))
        Text(when (worst) { Light.OK -> "Druckbereit"; Light.WARN -> "Druckbar mit Hinweisen"; Light.BAD -> "Noch nicht druckbar" }, Modifier.weight(1f), style = MaterialTheme.typography.titleMedium)
        Column(horizontalAlignment = Alignment.End) {
            Text("${fmt(r.weightGrams, 1)} g", style = MaterialTheme.typography.titleMedium.merge(NumberStyle))
            Text("${p.material.label} massiv", style = MaterialTheme.typography.labelSmall, color = ScanyColors.textDim)
        }
    }
    if (worst != Light.OK) PrimaryButton("Automatisch vorbereiten", a.print::prepare, Modifier.fillMaxWidth(), Icons.Rounded.AutoFixHigh, s.idle)
    else PrimaryButton("Zum Slicer", { a.tool(Tool.P_EXPORT) }, Modifier.fillMaxWidth(), Icons.AutoMirrored.Rounded.OpenInNew, s.idle)
    Column(Modifier.clip(RoundedCornerShape(14.dp)).background(ScanyColors.surfaceHigh).padding(horizontal = 12.dp, vertical = 6.dp)) {
        lines.forEach { l ->
            Row(Modifier.fillMaxWidth().heightIn(min = 38.dp).semantics(mergeDescendants = true) { contentDescription = "${l.title}: ${l.value}, ${l.light.text}" }, verticalAlignment = Alignment.CenterVertically) {
                Icon(l.light.icon, null, Modifier.size(20.dp), tint = l.light.color)
                Spacer(Modifier.width(12.dp))
                Text(l.title, Modifier.weight(1f), style = MaterialTheme.typography.bodyMedium)
                Text(l.value, style = MaterialTheme.typography.bodyMedium.merge(NumberStyle), color = if (l.light == Light.OK) ScanyColors.textDim else l.light.color)
            }
        }
    }
    r.hints.forEach { Note(it, color = ScanyColors.info, icon = Icons.Rounded.Lightbulb) }
    Text("Material", style = MaterialTheme.typography.titleSmall)
    Segmented(Material.entries.map { it to it.label }, p.material, { a.print.set(p.copy(material = it)) })
    NumberField("Mindest-Wandstärke", p.minWall, { a.print.set(p.copy(minWall = it)) }, step = .1, digits = 1, min = .1, max = 20.0)
    ValueGrid(listOf("Volumen" to "${fmt(r.volume / 1000)} cm³", "Oberfläche" to "${fmt(r.area / 100, 1)} cm²", "Höhe" to fmtMm(r.size.z, 1)))
}

@Composable
private fun PreparePanel(s: EditorState, a: EditorActions) = PanelColumn {
    val p = s.print; val o = p.prepare
    fun set(q: PrepareOptions) = a.print.set(p.copy(prepare = q))
    SwitchRow("Netz reparieren", o.repair, { set(o.copy(repair = it)) })
    SwitchRow("Löcher schliessen", o.closeHoles, { set(o.copy(closeHoles = it)) })
    SwitchRow("Beste Aufstellung wählen", o.autoOrient, { set(o.copy(autoOrient = it)) }, hint = "Wenig Überhang, grosse Auflage, geringe Höhe")
    SwitchRow("Ebene Auflage", o.flatBase, { set(o.copy(flatBase = it)) }, hint = "Schneidet unten höchstens ${fmtMm(o.flatBaseCut, 1)} ab")
    if (o.flatBase) SliderRow("Höchstens abschneiden", o.flatBaseCut.toFloat(), .05f..2f, { set(o.copy(flatBaseCut = it.toDouble())) }, text = fmtMm(o.flatBaseCut))
    SwitchRow("Auf Druckbett setzen", o.dropToBed, { set(o.copy(dropToBed = it)) })
    PrimaryButton("Automatisch vorbereiten", a.print::prepare, Modifier.fillMaxWidth(), Icons.Rounded.AutoFixHigh, s.idle && s.hasMesh)
}

@Composable
private fun OrientPanel(s: EditorState, a: EditorActions) = PanelColumn {
    val list = s.print.orientations
    if (list == null) { PrimaryButton("Aufstellungen suchen", a.print::orientations, Modifier.fillMaxWidth(), Icons.Rounded.ScreenRotationAlt, s.idle && s.hasMesh); return@PanelColumn }
    if (list.isEmpty()) { Note("Keine Aufstellung gefunden. „Auf Fläche legen“ verwenden."); return@PanelColumn }
    Hint("Beste Aufstellung zuerst. Antippen zum Ausprobieren.")
    Row(Modifier.fillMaxWidth().horizontalScroll(rememberScrollState()), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
        list.forEachIndexed { i, o ->
            val on = s.print.chosen == o.index
            Column(
                Modifier.width(156.dp).clip(RoundedCornerShape(16.dp)).background(if (on) ScanyColors.accentDim else ScanyColors.surfaceHigh).border(1.dp, if (on) ScanyColors.accent else ScanyColors.outline.copy(alpha = .4f), RoundedCornerShape(16.dp))
                    .clickable(enabled = s.idle, role = Role.Button) { a.print.orient(o.index) }.semantics { selected = on }.padding(12.dp),
            ) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    Box(Modifier.size(28.dp).clip(CircleShape).background(if (i == 0) ScanyColors.accent else ScanyColors.surfaceHighest), contentAlignment = Alignment.Center) { Text("${i + 1}", style = MaterialTheme.typography.labelLarge, color = if (i == 0) ScanyColors.onAccent else ScanyColors.text) }
                    Spacer(Modifier.width(8.dp))
                    Text(if (i == 0) "Empfohlen" else "Variante", style = MaterialTheme.typography.titleSmall)
                }
                Spacer(Modifier.height(6.dp))
                Small("Überhang", "${fmt(o.overhangArea / 100, 1)} cm²"); Small("Auflage", "${fmt(o.contactArea / 100, 1)} cm²"); Small("Höhe", fmtMm(o.height, 1))
            }
        }
    }
}

@Composable
private fun Small(l: String, v: String) = Row(Modifier.fillMaxWidth().padding(vertical = 1.dp)) {
    Text(l, Modifier.weight(1f), style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim)
    Text(v, style = MaterialTheme.typography.bodySmall.merge(NumberStyle))
}

@Composable
private fun ScalePanel(s: EditorState, a: EditorActions) = PanelColumn {
    var byFactor by rememberSaveable { mutableStateOf(true) }
    val info = s.info ?: return@PanelColumn
    val size = info.size; val (nx, ny, nz) = info.axisNames
    var pct by remember(size) { mutableDoubleStateOf(100.0) }
    var uniform by rememberSaveable { mutableStateOf(true) }
    var t by remember(size) { mutableStateOf(size) }
    Segmented(listOf(true to "Faktor", false to "Zielmass"), byFactor, { byFactor = it })
    if (byFactor) {
        ValueField("Skalierung", pct, { pct = it }, unit = "%", step = 1.0, digits = 1, min = .1, max = 10000.0)
        PillRow { listOf(50.0 to "50 %", 200.0 to "200 %", 100.3 to "Schwund PLA 0,3 %", 100.7 to "Schwund ABS 0,7 %", 2540.0 to "Zoll zu mm").forEach { (v, l) -> Pill(l, { pct = v }, active = pct == v) } }
        val n = size * (pct / 100)
        ValueGrid(listOf(nx to fmtMm(n.x), ny to fmtMm(n.y), nz to fmtMm(n.z)))
        PrimaryButton("Skalieren", { a.print.scale(pct / 100) }, Modifier.fillMaxWidth(), Icons.Rounded.AspectRatio, s.idle && pct != 100.0)
    } else {
        SwitchRow("Seitenverhältnis beibehalten", uniform, { uniform = it })
        fun set(v: Double, old: Double, one: Vec3) { t = if (uniform && old > 0) size * (v / old) else one }
        ValueField(nx, t.x, { set(it, size.x, t.copy(x = it)) }, min = .01)
        ValueField(ny, t.y, { set(it, size.y, t.copy(y = it)) }, min = .01)
        ValueField(nz, t.z, { set(it, size.z, t.copy(z = it)) }, min = .01)
        fun f(n: Double, o: Double) = if (o > 0) n / o else 1.0
        PrimaryButton("Auf Zielmass skalieren", { if (uniform) a.print.scale(f(t.x, size.x)) else a.print.scale(f(t.x, size.x), f(t.y, size.y), f(t.z, size.z)) }, Modifier.fillMaxWidth(), Icons.Rounded.AspectRatio, s.idle && t != size)
    }
}

@Composable
private fun HollowPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var wall by rememberSaveable { mutableDoubleStateOf(2.0) }
    var drainOn by rememberSaveable { mutableStateOf(false) }
    var drain by rememberSaveable { mutableDoubleStateOf(4.0) }
    Hint("Spart Material und Druckzeit. Die Aussenform bleibt unverändert.")
    ValueField("Wandstärke", wall, { wall = it }, step = .2, digits = 1, min = .4, max = 50.0)
    SwitchRow("Ablaufloch", drainOn, { drainOn = it }, hint = "Nötig bei Harz und Pulver")
    if (drainOn) ValueField("Durchmesser Ablaufloch", drain, { drain = it }, step = .5, digits = 1, min = 1.0, max = 50.0)
    if (s.info?.closed == false) Note("Das Netz ist offen. Zuerst „Automatisch vorbereiten“ ausführen.", color = ScanyColors.warn, icon = Icons.Rounded.WarningAmber)
    PrimaryButton("Aushöhlen", { a.print.hollow(wall, if (drainOn) drain else 0.0) }, Modifier.fillMaxWidth(), Icons.Rounded.CheckBoxOutlineBlank, s.idle && s.info?.closed != false)
}

@Composable
private fun SlicerPanel(s: EditorState, a: EditorActions) = PanelColumn {
    Hint("Übergibt das Modell an eine Slicer-App auf diesem Gerät oder speichert die Datei für den Computer.")
    PrimaryButton("3MF in Slicer öffnen", { a.print.openSlicer(false) }, Modifier.fillMaxWidth(), Icons.AutoMirrored.Rounded.OpenInNew, s.idle && s.hasMesh)
    SecondaryButton("STL in Slicer öffnen", { a.print.openSlicer(true) }, Modifier.fillMaxWidth(), Icons.AutoMirrored.Rounded.OpenInNew, s.idle && s.hasMesh)
    SecondaryButton("Als Datei speichern oder teilen", { a.export.open(ExportFormat.MF3) }, Modifier.fillMaxWidth(), Icons.Rounded.IosShare, s.idle && s.hasMesh)
}
