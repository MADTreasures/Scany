package ch.scany.ui.editor.panels

import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.ArrowBack
import androidx.compose.material.icons.automirrored.rounded.ArrowForward
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.platform.LocalFocusManager
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import ch.scany.core.json
import ch.scany.ui.components.*
import ch.scany.ui.editor.*
import ch.scany.ui.theme.NumberStyle
import ch.scany.ui.theme.ScanyColors
import kotlin.math.abs
import kotlin.math.roundToInt

@Composable
internal fun FeatureSheet(s: EditorState, a: EditorActions, f: Feature) = PanelColumn {
    val c = s.cad
    c.distance?.let { d -> DistanceBox(s, a, d); return@PanelColumn }
    when (f.type) {
        FeatureType.BORE, FeatureType.SHAFT -> {
            DimensionField("Durchmesser", f.diameter, f.suggested.takeIf { needsRounding(f) }, s.idle, key = f) { a.cad.edit(f.id, "Durchmesser wird gesetzt", json("diameter" to it)) }
            if (f.type == FeatureType.BORE) ScrewPresets(f.diameter) { a.cad.edit(f.id, "Durchmesser wird gesetzt", json("diameter" to it)) }
        }
        FeatureType.CIRCLE, FeatureType.SPHERE -> DimensionField("Durchmesser", f.diameter, f.suggested.takeIf { needsRounding(f) }, s.idle, key = f) { a.cad.edit(f.id, "Durchmesser wird gesetzt", json("diameter" to it)) }
        FeatureType.CONE -> {
            DimensionField("Öffnungswinkel", 2 * f.angle, roundOrNull(2 * f.angle, 5.0, 1.5), s.idle, unit = "°", step = 1.0, key = f) { a.cad.edit(f.id, "Kegelwinkel wird gesetzt", json("angle" to it / 2)) }
            PillRow { listOf(60.0, 82.0, 90.0, 118.0, 120.0).forEach { w -> Pill("${w.toInt()}°", { a.cad.edit(f.id, "Kegelwinkel wird gesetzt", json("angle" to w / 2)) }, enabled = s.idle) } }
        }
        FeatureType.EDGE -> {
            DimensionField("Winkel zwischen den Flächen", f.angle, roundOrNull(f.angle, 15.0, 3.0), s.idle, unit = "°", step = .5, key = f) { a.cad.edit(f.id, "Winkel wird gesetzt", json("angle" to it)) }
            if (f.a >= 0 && f.b >= 0) Hint("${c.name(f.b)} wird um die Kante gedreht, ${c.name(f.a)} bleibt fest.")
        }
        FeatureType.FILLET -> {
            DimensionField("Radius", f.radius, roundOrNull(f.radius, .5, .15), s.idle, step = .1, key = f) { a.cad.edit(f.id, "Radius wird gesetzt", json("radius" to it)) }
            SecondaryButton("Scharfe Kante daraus machen", { a.cad.remove(f.id) }, Modifier.fillMaxWidth(), Icons.Rounded.CropSquare, s.idle)
        }
        FeatureType.RECTANGLE, FeatureType.SLOT -> {
            DimensionField("Länge", f.length, roundOrNull(f.length, .5, .15), s.idle, key = f) { a.cad.edit(f.id, "Länge wird gesetzt", json("length" to it)) }
            DimensionField("Breite", f.width, roundOrNull(f.width, .5, .15), s.idle, key = f) { a.cad.edit(f.id, "Breite wird gesetzt", json("width" to it)) }
        }
        FeatureType.PLANE -> DimensionField("Verschieben entlang der Normalen", 0.0, null, s.idle, step = .1, key = f, apply = "Verschieben") { a.cad.edit(f.id, "Fläche wird verschoben", json("offset" to it)) }
        FeatureType.FREEFORM -> Hint("Freiformflächen bleiben unverändert. Über „Auswahl als …“ kann eine Form erzwungen werden.")
    }
    ValueGrid(values(f))
    if (f.type == FeatureType.FREEFORM) return@PanelColumn

    if (f.type == FeatureType.SHAFT || (f.type == FeatureType.BORE && !f.through)) {
        DimensionField(if (f.type == FeatureType.BORE) "Tiefe" else "Höhe", f.length, null, s.idle, key = f) { a.cad.edit(f.id, "Länge wird gesetzt", json("length" to it)) }
    }
    if (f.type.isAxial || f.type == FeatureType.PLANE) {
        Text("Lage", style = MaterialTheme.typography.titleSmall)
        PillRow {
            Pill("Parallel zu …", { a.cad.pick(PickRole.PARALLEL) }, enabled = s.idle, active = c.role == PickRole.PARALLEL)
            Pill("Rechtwinklig zu …", { a.cad.pick(PickRole.PERPENDICULAR) }, enabled = s.idle, active = c.role == PickRole.PERPENDICULAR)
            if (f.type.isAxial) Pill("Koaxial zu …", { a.cad.pick(PickRole.COAXIAL) }, enabled = s.idle, active = c.role == PickRole.COAXIAL)
            Pill("Abstand zu …", { a.cad.pick(PickRole.DISTANCE) }, enabled = s.idle, active = c.role == PickRole.DISTANCE)
        }
    }
    if (f.type == FeatureType.PLANE) {
        // Freie Winkel zwischen zwei Flächen werden an ihrer gemeinsamen Kante gesetzt
        val edges = c.features.filter { it.type == FeatureType.EDGE && (it.a == f.id || it.b == f.id) }
        if (edges.isNotEmpty()) {
            Text("Winkel zu Nachbarflächen", style = MaterialTheme.typography.titleSmall)
            PillRow { edges.sortedByDescending { it.length }.take(12).forEach { e -> Pill("${c.name(if (e.a == f.id) e.b else e.a)}: ${fmt(e.angle, 1)}°", { a.cad.select(e.id) }) } }
        }
    }
    if (f.type != FeatureType.PLANE && f.type != FeatureType.EDGE && f.type != FeatureType.FILLET) MoveBox(s, a, f)
    if (f.type != FeatureType.PLANE && f.type != FeatureType.EDGE && f.type != FeatureType.FILLET) SecondaryButton(if (f.concave || f.type == FeatureType.BORE) "Verschliessen" else "Entfernen", { a.cad.remove(f.id) }, Modifier.fillMaxWidth(), Icons.Rounded.Delete, s.idle)
}

/** Kopfzeile des Blatts bei gewähltem Merkmal: zurück zur Liste, Art, Name, Güte. */
@Composable
internal fun RowScope.FeatureHeader(c: CadState, f: Feature, a: EditorActions) {
    IconTile(Icons.AutoMirrored.Rounded.ArrowBack, "Zurück zur Liste", { a.cad.select(-1) })
    Spacer(Modifier.width(2.dp))
    Icon(featureIcon(f.type), null, Modifier.size(24.dp), tint = featureColor(f.type))
    Spacer(Modifier.width(10.dp))
    Column(Modifier.weight(1f)) {
        Text(c.name(f.id), style = MaterialTheme.typography.titleMedium)
        Text(subtitle(f), style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim, maxLines = 1, overflow = TextOverflow.Ellipsis)
    }
    if (f.exact) StatusChip("exakt", ScanyColors.ok, icon = Icons.Rounded.Check)
}

private fun subtitle(f: Feature): String = when (f.type) {
    FeatureType.BORE -> if (f.through) "durchgehend" else "Sackloch"
    FeatureType.CONE, FeatureType.SPHERE -> if (f.concave) "innen" else "aussen"
    FeatureType.EDGE, FeatureType.FILLET -> if (f.concave) "Innenkante" else "Aussenkante"
    FeatureType.PLANE -> "Fläche ${fmt(f.area / 100)} cm²"
    else -> ""
}.let { listOf(it, if (f.confidence > 0) "Konfidenz ${(f.confidence * 100).roundToInt()} %" else "").filter { t -> t.isNotEmpty() }.joinToString(" · ") }

private fun values(f: Feature): List<Pair<String, String>> = buildList {
    if (f.type == FeatureType.BORE && f.length > 0) add((if (f.through) "Länge" else "Tiefe") to fmtMm(f.length))
    if (f.type == FeatureType.FILLET) { add("Länge" to fmtMm(f.length)); add("Bogen" to "${fmt(f.angle, 1)}°") }
    if (f.type == FeatureType.EDGE) add("Länge" to fmtMm(f.length))
    if (f.type == FeatureType.CONE) { add("⌀ am Anfang" to fmtMm(2 * f.radius)); add("Höhe" to fmtMm(f.length)) }
    if (!f.exact || f.rms > 0) { add("Abweichung" to "± ${fmtMm(f.rms, 3)}"); add("Grösste" to fmtMm(f.maxDev, 3)) }
    if (f.coverage > 0 && f.type != FeatureType.PLANE) add("Abgedeckt" to "${fmt(f.coverage, 0)}° von 360°")
}

/** Rundes Mass in der Nähe des Messwerts, sonst null. */
internal fun roundOrNull(v: Double, step: Double, tol: Double): Double? = (Math.round(v / step) * step).takeIf { it > 0 && abs(it - v) in .0005..tol }

/** Grosses Eingabefeld für ein Mass: Messwert vorbelegt, Vorschlag als Chip, „Setzen“ übernimmt. */
@Composable
internal fun DimensionField(label: String, value: Double, suggested: Double?, enabled: Boolean, unit: String = "mm", step: Double = .1, key: Any? = null, apply: String = "Setzen", onApply: (Double) -> Unit) {
    var text by remember(key, label) { mutableStateOf(fmt(value)) }
    val focus = LocalFocusManager.current
    val v = parseNumber(text)
    val changed = v != null && abs(v - value) > .0005
    fun go(x: Double) { focus.clearFocus(); text = fmt(x); onApply(x) }
    Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            OutlinedTextField(
                text, { text = it }, Modifier.weight(1f), label = { Text(label, maxLines = 1) }, suffix = { Text(unit, style = MaterialTheme.typography.titleMedium, color = ScanyColors.textDim) },
                singleLine = true, isError = v == null, textStyle = MaterialTheme.typography.headlineSmall.merge(NumberStyle), shape = RoundedCornerShape(16.dp),
                keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal, imeAction = ImeAction.Done), keyboardActions = KeyboardActions(onDone = { if (v != null && changed) go(v) else focus.clearFocus() }),
            )
            StepKey(Icons.Rounded.Remove, "$label kleiner") { text = fmt((v ?: value) - step) }
            StepKey(Icons.Rounded.Add, "$label grösser") { text = fmt((v ?: value) + step) }
        }
        if (suggested != null || changed) Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            if (suggested != null) Button({ go(suggested) }, Modifier.weight(1f).heightIn(min = 52.dp).semantics { contentDescription = "Auf ${fmt(suggested)} $unit setzen" }, enabled = enabled, shape = MaterialTheme.shapes.medium) {
                Icon(Icons.AutoMirrored.Rounded.ArrowForward, null, Modifier.size(20.dp)); Spacer(Modifier.width(8.dp)); Text("${fmt(suggested)} $unit", style = MaterialTheme.typography.titleMedium.merge(NumberStyle))
            }
            if (changed) SecondaryButton(apply, { go(v!!) }, Modifier.weight(1f), Icons.Rounded.Check, enabled)
        }
    }
}

/** Metrische Schrauben: Kernloch zum Gewindeschneiden und Durchgang fein/mittel (ISO 273). */
internal enum class Screw(val label: String, val core: Double, val fine: Double, val medium: Double) {
    M3("M3", 2.5, 3.2, 3.4), M4("M4", 3.3, 4.3, 4.5), M5("M5", 4.2, 5.3, 5.5), M6("M6", 5.0, 6.4, 6.6), M8("M8", 6.8, 8.4, 9.0), M10("M10", 8.5, 10.5, 11.0);
    companion object { fun near(d: Double) = entries.minBy { s -> minOf(abs(s.core - d), abs(s.fine - d), abs(s.medium - d)) } }
}

@Composable
internal fun ScrewPresets(diameter: Double, onPick: (Double) -> Unit) = Column(Modifier.fillMaxWidth().clip(RoundedCornerShape(14.dp)).background(ScanyColors.surfaceHigh).padding(start = 12.dp, end = 12.dp, top = 6.dp, bottom = 10.dp)) {
    val near = Screw.near(diameter)
    var screw by rememberSaveable(near) { mutableStateOf(near) }
    Row(verticalAlignment = Alignment.CenterVertically) {
        Row(Modifier.weight(1f)) {
            Screw.entries.forEach { m ->
                Box(Modifier.weight(1f).heightIn(min = 48.dp).clip(RoundedCornerShape(10.dp)).clickable(role = Role.RadioButton) { screw = m }, contentAlignment = Alignment.Center) {
                    Text(m.label, style = MaterialTheme.typography.labelLarge, color = if (m == screw) ScanyColors.accent else ScanyColors.textDim, maxLines = 1, softWrap = false)
                }
            }
        }
    }
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        listOf("Kernloch" to screw.core, "Durchgang fein" to screw.fine, "Durchgang mittel" to screw.medium).forEach { (l, d) ->
            Column(Modifier.weight(1f).heightIn(min = 52.dp).clip(RoundedCornerShape(12.dp)).background(ScanyColors.surfaceHighest).clickable(role = Role.Button) { onPick(d) }.padding(horizontal = 8.dp, vertical = 7.dp), horizontalAlignment = Alignment.CenterHorizontally) {
                Text(fmtMm(d, 1), style = MaterialTheme.typography.titleSmall.merge(NumberStyle), color = if (abs(d - diameter) < .005) ScanyColors.accent else ScanyColors.text)
                Text(l, style = MaterialTheme.typography.labelSmall.copy(letterSpacing = 0.sp, fontSize = 10.5.sp), color = ScanyColors.textDim, maxLines = 2, textAlign = TextAlign.Center)
            }
        }
    }
}

@Composable
private fun DistanceBox(s: EditorState, a: EditorActions, d: DistanceEdit) = Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
    Text("${if (d.axisDistance) "Achsabstand" else "Abstand"} zu ${s.cad.name(d.a)}", style = MaterialTheme.typography.titleSmall)
    DimensionField(if (d.axisDistance) "Achsabstand" else "Abstand", d.value, roundOrNull(d.value, .5, .2), s.idle, key = d) { a.cad.applyDistance(it) }
    Hint("${s.cad.name(d.b)} wird verschoben, ${s.cad.name(d.a)} bleibt fest.")
    SecondaryButton("Schliessen", { a.cad.distance(null) }, Modifier.fillMaxWidth())
}

@Composable
private fun MoveBox(s: EditorState, a: EditorActions, f: Feature) {
    var open by rememberSaveable(f.id) { mutableStateOf(false) }
    var m by remember(f) { mutableStateOf(Vec3.ZERO) }
    Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
        Pill(if (open) "Verschieben ausblenden" else "Verschieben um x / y / z", { open = !open }, icon = Icons.Rounded.OpenWith, active = open)
        if (open) {
            ValueField("X", m.x, { m = m.copy(x = it) })
            ValueField("Y", m.y, { m = m.copy(y = it) })
            ValueField("Z", m.z, { m = m.copy(z = it) })
            PrimaryButton("Verschieben", { a.cad.edit(f.id, "Merkmal wird verschoben", json("move" to m.json())) }, Modifier.fillMaxWidth(), enabled = s.idle && m.length > 1e-6)
        }
    }
}
