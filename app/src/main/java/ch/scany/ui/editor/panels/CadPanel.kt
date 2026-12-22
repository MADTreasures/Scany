package ch.scany.ui.editor.panels

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.ArrowForward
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
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import ch.scany.ui.components.*
import ch.scany.ui.editor.*
import ch.scany.ui.editor.logic.featureLabel
import ch.scany.ui.theme.NumberStyle
import ch.scany.ui.theme.ScanyColors
import kotlin.math.abs

/** Gleiche Farben wie die Ansicht „features“. */
internal fun featureColor(t: FeatureType): Color = when (t) {
    FeatureType.BORE -> Color(0xFF5AB0FF); FeatureType.SHAFT -> Color(0xFFB68CFF); FeatureType.PLANE -> Color(0xFF6FD08C); FeatureType.SPHERE -> Color(0xFFFF8FB1)
    FeatureType.CONE -> Color(0xFFFFB545); FeatureType.FILLET -> Color(0xFF4FD6D0); FeatureType.FREEFORM -> Color(0xFF7C8896); else -> Color(0xFFEAF0F6)
}
internal fun featureIcon(t: FeatureType): ImageVector = when (t) {
    FeatureType.BORE -> Icons.Rounded.RadioButtonChecked; FeatureType.SHAFT -> Icons.Rounded.Circle; FeatureType.PLANE -> Icons.Rounded.Layers; FeatureType.SPHERE -> Icons.Rounded.Language
    FeatureType.CONE -> Icons.Rounded.ChangeHistory; FeatureType.FILLET -> Icons.Rounded.RoundedCorner; FeatureType.CIRCLE -> Icons.Rounded.RadioButtonUnchecked
    FeatureType.RECTANGLE -> Icons.Rounded.CropSquare; FeatureType.SLOT -> Icons.Rounded.CropLandscape; FeatureType.EDGE -> Icons.Rounded.HorizontalRule; FeatureType.FREEFORM -> Icons.Rounded.Waves
}

@Composable
internal fun CadPanel(s: EditorState, a: EditorActions, tool: Tool) = when (tool) {
    Tool.CAD_DETECT -> DetectPanel(s, a)
    Tool.CAD_FEATURES -> { val f = s.cad.find(s.cad.selected); if (f != null) FeatureSheet(s, a, f) else FeatureList(s, a) }
    Tool.CAD_CORRECT -> CorrectPanel(s, a)
    Tool.CAD_ADD -> AddPanel(s, a)
    Tool.CAD_FIT -> FitPanel(s, a)
    Tool.CAD_STEP -> StepPanel(s, a)
    else -> Unit
}

@Composable
private fun DetectPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var sens by rememberSaveable { mutableFloatStateOf(.5f) }
    var auto by rememberSaveable { mutableStateOf(true) }
    var tol by rememberSaveable { mutableDoubleStateOf(.05) }
    if (s.cad.analyzed) Note("Bereits erkannt: ${s.cad.features.size} Merkmale, Messrauschen ${fmtMm(s.cad.noise, 3)}, Toleranz ${fmtMm(s.cad.tolerance, 3)}.", color = ScanyColors.ok, icon = Icons.Rounded.CheckCircle)
    else Text("Findet Ebenen, Bohrungen, Wellen, Kegel, Kugeln, Rundungen und Kanten im Scan. Danach lassen sich alle Masse exakt setzen.", style = MaterialTheme.typography.bodyMedium, color = ScanyColors.textDim)
    SliderRow("Empfindlichkeit", sens, 0f..1f, { sens = it }, text = when { sens < .34f -> "nur grosse Flächen"; sens < .67f -> "ausgewogen"; else -> "auch kleine Details" })
    SwitchRow("Toleranz automatisch", auto, { auto = it }, hint = "Aus dem Rauschen des Scans geschätzt")
    if (!auto) ValueField("Toleranz", tol, { tol = it }, step = .01, digits = 3, min = .005, max = 2.0)
    PrimaryButton(if (s.cad.analyzed) "Neu erkennen" else "Geometrie erkennen", { a.cad.analyze(sens, if (auto) 0.0 else tol) }, Modifier.fillMaxWidth(), Icons.Rounded.CenterFocusStrong, s.idle)
}

@Composable
private fun FeatureList(s: EditorState, a: EditorActions) = PanelColumn {
    val c = s.cad
    if (!c.analyzed) { Note("Zuerst die Geometrie erkennen."); PrimaryButton("Zur Erkennung", { a.tool(Tool.CAD_DETECT) }, Modifier.fillMaxWidth(), Icons.Rounded.CenterFocusStrong, s.idle); return@PanelColumn }
    PillRow { c.counts.forEach { (t, n) -> Pill(t.plural, { a.cad.filter(t) }, active = c.filter == t, color = featureColor(t), count = n) } }
    Hint("Merkmal am Modell oder in der Liste antippen, um Masse zu sehen und zu ändern.")
    val list = c.shown.filter { c.filter != null || it.type != FeatureType.FREEFORM }.sortedBy { it.type.ordinal }
    Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
        list.take(80).forEach { f ->
            ListRow({ a.cad.select(f.id) }) {
                Icon(featureIcon(f.type), null, Modifier.size(22.dp), tint = featureColor(f.type))
                Spacer(Modifier.width(12.dp))
                Column(Modifier.weight(1f)) {
                    Text(c.name(f.id), style = MaterialTheme.typography.titleSmall, color = ScanyColors.text)
                    Text(if (f.exact) "exakt" else "± ${fmtMm(f.rms, 3)}", style = MaterialTheme.typography.bodySmall, color = if (f.exact) ScanyColors.ok else ScanyColors.textDim)
                }
                Text(featureLabel(f).ifEmpty { if (f.type == FeatureType.PLANE) "${fmt(f.area / 100, 1)} cm²" else "" }, style = MaterialTheme.typography.titleSmall.merge(NumberStyle), color = ScanyColors.text)
                if (needsRounding(f)) { Spacer(Modifier.width(8.dp)); Text("→ ${fmt(f.suggested)}", style = MaterialTheme.typography.titleSmall.merge(NumberStyle), color = ScanyColors.accent) }
            }
        }
        if (list.size > 80) Hint("${list.size - 80} weitere. Über die Auswahl oben eingrenzen.")
    }
}

internal fun needsRounding(f: Feature) = f.suggested > 0 && abs(f.suggested - f.diameter) > .0005 && f.type in setOf(FeatureType.BORE, FeatureType.SHAFT, FeatureType.CIRCLE, FeatureType.SPHERE)

internal fun relationText(r: Relation, c: CadState): Pair<String, String> {
    val a = c.name(r.a); val b = c.name(r.b)
    return when (r.type) {
        "parallel" -> "$a ∥ $b" to "${fmt(r.value, 2)}° → ${fmt(r.target, 0)}°"
        "perpendicular" -> "$a ⟂ $b" to "${fmt(r.value, 2)}° → ${fmt(r.target, 0)}°"
        "coaxial" -> "$a koaxial zu $b" to "${fmt(r.value, 3)} → ${fmt(r.target, 0)} mm"
        "equalRadius" -> "$a gleich gross wie $b" to "${fmt(r.value, 3)} → ${fmt(r.target, 3)} mm"
        "coplanar" -> "$a bündig mit $b" to "${fmt(r.value, 3)} → ${fmt(r.target, 0)} mm"
        else -> "$a zu $b" to "${fmt(r.value, 2)}° → ${fmt(r.target, 1)}°"
    }
}

@Composable
private fun CorrectPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var par by rememberSaveable { mutableStateOf(true) }
    var coax by rememberSaveable { mutableStateOf(true) }
    var round by rememberSaveable { mutableStateOf(false) }
    var tol by rememberSaveable { mutableFloatStateOf(1.5f) }
    val c = s.cad
    if (!c.analyzed) { Note("Zuerst die Geometrie erkennen."); PrimaryButton("Zur Erkennung", { a.tool(Tool.CAD_DETECT) }, Modifier.fillMaxWidth(), Icons.Rounded.CenterFocusStrong, s.idle); return@PanelColumn }
    LaunchedEffect(c.features) { if (c.relations == null) a.cad.relations(tol.toDouble(), .3) }
    PillRow {
        Toggle("Rechtwinklig", par) { par = it }
        Toggle("Koaxial", coax) { coax = it }
        Toggle("Masse runden", round) { round = it }
    }
    SliderRow("Winkel-Fangbereich", tol, .2f..5f, { tol = it }, text = "± ${fmt(tol.toDouble(), 1)}°", onDone = { a.cad.relations(tol.toDouble(), .3) })
    val rel = c.relations?.filter { when (it.type) { "coaxial" -> coax; "equalRadius" -> round; else -> par } }
    val dims = if (round) c.features.filter(::needsRounding) else emptyList()
    val total = (rel?.size ?: 0) + dims.size
    PrimaryButton(if (total == 0) "Automatisch korrigieren" else if (total == 1) "1 Korrektur anwenden" else "$total Korrekturen anwenden", { a.cad.correct(par, coax, round, tol.toDouble(), null) }, Modifier.fillMaxWidth(), Icons.Rounded.AutoFixHigh, s.idle && (par || coax || round))
    if (rel != null) {
        if (total == 0) Hint("Keine Abweichungen innerhalb des Fangbereichs.")
        Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
            dims.take(20).forEach { f -> RelationRow("${c.name(f.id)} runden", "⌀ ${fmt(f.diameter)} → ${fmt(f.suggested)} mm") }
            rel.take(40).forEach { r -> relationText(r, c).let { (l, v) -> RelationRow(l, v) } }
            if (rel.size > 40) Hint("und ${rel.size - 40} weitere")
        }
    }
}

@Composable
private fun RelationRow(label: String, value: String) = Row(Modifier.fillMaxWidth().clip(RoundedCornerShape(12.dp)).background(ScanyColors.surfaceHigh).padding(horizontal = 12.dp, vertical = 10.dp), verticalAlignment = Alignment.CenterVertically) {
    Text(label, Modifier.weight(1f), style = MaterialTheme.typography.bodyMedium, maxLines = 2, overflow = TextOverflow.Ellipsis)
    Spacer(Modifier.width(10.dp))
    Text(value, style = MaterialTheme.typography.bodyMedium.merge(NumberStyle), color = ScanyColors.accent)
}

@Composable
private fun AddPanel(s: EditorState, a: EditorActions) = PanelColumn {
    val n = s.cad.add
    Segmented(NewShape.entries.map { it to it.label }, n.shape, { a.cad.add(n.copy(shape = it)) })
    if (n.point == null) Note("Stelle auf dem Modell antippen, an der ${when (n.shape) { NewShape.BORE -> "die Bohrung"; NewShape.SHAFT -> "der Zapfen"; NewShape.BOX -> "der Quader"; NewShape.POCKET -> "die Tasche" }} entstehen soll.", icon = Icons.Rounded.TouchApp)
    else Note(if (n.onFeature >= 0) "Rechtwinklig auf ${s.cad.name(n.onFeature)} gesetzt. Erneut antippen zum Verschieben." else "Rechtwinklig zur Oberfläche gesetzt. Erneut antippen zum Verschieben.", color = ScanyColors.ok, icon = Icons.Rounded.CheckCircle)
    if (n.shape == NewShape.BORE || n.shape == NewShape.SHAFT) {
        ValueField("Durchmesser", n.diameter, { a.cad.add(n.copy(diameter = it)) }, step = .1, min = .2, max = 500.0)
        if (n.shape == NewShape.BORE) { ScrewPresets(n.diameter) { a.cad.add(n.copy(diameter = it)) }; SwitchRow("Durchgehend", n.through, { a.cad.add(n.copy(through = it)) }) }
    } else {
        ValueField("Länge", n.length, { a.cad.add(n.copy(length = it)) }, step = .5, min = .2, max = 1000.0)
        ValueField("Breite", n.width, { a.cad.add(n.copy(width = it)) }, step = .5, min = .2, max = 1000.0)
        SliderRow("Drehung", n.rotation.toFloat(), -90f..90f, { a.cad.add(n.copy(rotation = Math.round(it).toDouble())) }, text = "${n.rotation.toInt()}°")
    }
    if (n.shape != NewShape.BORE || !n.through) ValueField(if (n.shape == NewShape.BORE || n.shape == NewShape.POCKET) "Tiefe" else "Höhe", n.depth, { a.cad.add(n.copy(depth = it)) }, step = .5, min = .1, max = 1000.0)
    PrimaryButton("${n.shape.label} erstellen", a.cad::applyAdd, Modifier.fillMaxWidth(), Icons.Rounded.Add, s.idle && n.point != null)
}

@Composable
private fun FitPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var type by rememberSaveable { mutableStateOf<FeatureType?>(null) }
    val n = s.info?.selected ?: 0
    if (!s.cad.analyzed) {
        Note("Zuerst die Geometrie erkennen, danach die Dreiecke auswählen.")
        PrimaryButton("Zur Erkennung", { a.tool(Tool.CAD_DETECT) }, Modifier.fillMaxWidth(), Icons.Rounded.CenterFocusStrong, s.idle)
        return@PanelColumn
    }
    if (n <= 0) {
        Note("Markiere zuerst unter „Bearbeiten › Auswählen“ die Dreiecke, die eine bestimmte Form bilden sollen.")
        SecondaryButton("Zum Auswählen", { a.mode(Mode.EDIT); a.tool(Tool.SELECT) }, Modifier.fillMaxWidth(), Icons.AutoMirrored.Rounded.ArrowForward)
        return@PanelColumn
    }
    Text("${fmtCount(n)} Dreiecke ausgewählt. Als welche Form sollen sie behandelt werden?", style = MaterialTheme.typography.bodyMedium, color = ScanyColors.textDim)
    PillRow {
        Pill("Automatisch", { type = null }, active = type == null)
        listOf(FeatureType.PLANE, FeatureType.BORE, FeatureType.SHAFT, FeatureType.CONE, FeatureType.SPHERE).forEach { t -> Pill(t.label, { type = t }, active = type == t, color = featureColor(t)) }
    }
    PrimaryButton("Form einpassen", { a.cad.fitSelection(type) }, Modifier.fillMaxWidth(), Icons.Rounded.CheckCircle, s.idle)
}

@Composable
private fun StepPanel(s: EditorState, a: EditorActions) = PanelColumn {
    val c = s.cad
    Text("Erkannte Ebenen, Zylinder, Kegel und Kugeln werden als echte CAD-Flächen geschrieben, der Rest als Facetten.", style = MaterialTheme.typography.bodyMedium, color = ScanyColors.textDim)
    if (!c.analyzed) Note("Ohne erkannte Geometrie besteht die Datei nur aus Facetten.", color = ScanyColors.warn, icon = Icons.Rounded.WarningAmber)
    if (s.info?.closed == false) Note("Das Netz ist offen. Für einen Volumenkörper zuerst die Löcher schliessen.", color = ScanyColors.warn, icon = Icons.Rounded.WarningAmber)
    if (c.analyzed) {
        val exact = c.features.count { it.exact }
        ValueGrid(listOf("Merkmale" to "${c.features.size}", "davon exakt" to "$exact", "Netz" to if (s.info?.closed == true) "geschlossen" else "offen"))
    }
    PrimaryButton("STEP exportieren", { a.export.open(ExportFormat.STEP) }, Modifier.fillMaxWidth(), Icons.Rounded.IosShare, s.idle)
}
