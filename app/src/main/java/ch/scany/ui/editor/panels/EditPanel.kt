package ch.scany.ui.editor.panels

import androidx.compose.foundation.layout.*
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.*
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.unit.dp
import ch.scany.core.json
import ch.scany.ui.components.*
import ch.scany.ui.editor.*
import ch.scany.ui.theme.NumberStyle
import ch.scany.ui.theme.ScanyColors
import kotlin.math.roundToInt
import kotlin.math.roundToLong

@Composable
internal fun EditPanel(s: EditorState, a: EditorActions, tool: Tool) = when (tool) {
    Tool.SELECT -> SelectPanel(s, a)
    Tool.CUT -> CutPanel(s, a)
    Tool.HOLES -> HolesPanel(s, a)
    Tool.SMOOTH -> SmoothPanel(s, a)
    Tool.SIMPLIFY -> SimplifyPanel(s, a)
    Tool.BASE -> Simple("Erkennt Tisch, Drehteller oder Standfläche und entfernt sie samt Resten.", "Boden entfernen", Icons.Rounded.VerticalAlignBottom, s) { a.run("Boden wird entfernt", "mesh.removeBase") }
    Tool.ISLANDS -> IslandsPanel(s, a)
    Tool.SPIKES -> SpikesPanel(s, a)
    Tool.SHARPEN -> SharpenPanel(s, a)
    Tool.REMESH -> RemeshPanel(s, a)
    Tool.REPAIR -> Simple("Behebt doppelte und entartete Dreiecke, Überschneidungen an Kanten und falsch orientierte Flächen. Die Form bleibt gleich.", "Netz reparieren", Icons.Rounded.Build, s) { a.run("Netz wird repariert", "mesh.repair") }
    else -> Unit
}

@Composable
private fun Simple(text: String, button: String, icon: androidx.compose.ui.graphics.vector.ImageVector, s: EditorState, onClick: () -> Unit) = PanelColumn {
    Text(text, style = MaterialTheme.typography.bodyMedium, color = ScanyColors.textDim)
    PrimaryButton(button, onClick, Modifier.fillMaxWidth(), icon, s.idle)
}

@Composable
private fun SelectPanel(s: EditorState, a: EditorActions) = PanelColumn {
    val sel = s.select
    val n = s.info?.selected ?: 0
    PillRow {
        listOf(DrawKind.LASSO to Icons.Rounded.Gesture, DrawKind.RECT to Icons.Rounded.CropSquare, DrawKind.BRUSH to Icons.Rounded.Brush, DrawKind.NONE to Icons.Rounded.ScreenRotationAlt)
            .forEach { (k, i) -> Pill(k.label, { a.select(sel.copy(kind = k)) }, active = sel.kind == k, icon = i) }
    }
    if (sel.kind != DrawKind.NONE) {
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
            Segmented(listOf(false to "Hinzufügen", true to "Abziehen"), sel.subtract, { a.select(sel.copy(subtract = it)) }, Modifier.weight(1f))
            Toggle("Verdeckte", sel.through) { a.select(sel.copy(through = it)) }
        }
        if (sel.kind == DrawKind.BRUSH) SliderRow("Pinselgrösse", sel.radiusDp, 8f..90f, { a.select(sel.copy(radiusDp = it)) }, text = "${sel.radiusDp.roundToInt()}")
        else if (n == 0L) Hint("Mit einem Finger zeichnen, mit zwei Fingern die Ansicht drehen und zoomen.")
    }
    if (n > 0) Text("${fmtCount(n)} Dreiecke ausgewählt", style = MaterialTheme.typography.titleSmall.merge(NumberStyle), color = ScanyColors.accent)
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        PrimaryButton("Löschen", { a.run("Auswahl löschen", "select.delete") }, Modifier.weight(1f), Icons.Rounded.Delete, s.idle && n > 0)
        SecondaryButton("Behalten", { a.run("Auswahl behalten", "select.keep") }, Modifier.weight(1f), Icons.Rounded.Crop, s.idle && n > 0)
    }
    PillRow {
        listOf("Verbundene" to "select.connected", "Grösser" to "select.grow", "Kleiner" to "select.shrink", "Umkehren" to "select.invert", "Alles" to "select.all", "Nichts" to "select.clear").forEach { (l, op) ->
            Pill(l, { a.run("Auswahl", op) }, enabled = s.idle && (n > 0 || op == "select.all" || op == "select.invert"))
        }
    }
}

/** Achse, Lage und Seite einer Ebene; gemeinsam für Schneiden, Schnittansicht und Schnittmessung. */
@Composable
internal fun PlaneControls(plane: CutPlane, info: DocInfo?, onChange: (CutPlane) -> Unit, withPoints: Boolean, extra: @Composable RowScope.() -> Unit = {}) = PanelColumn {
    Segmented(CutAxis.entries.filter { withPoints || it != CutAxis.POINTS }.map { it to it.label }, plane.axis, { onChange(plane.copy(axis = it, fraction = .5f, shift = 0f, points = emptyList())) })
    if (info != null) {
        if (plane.axis == CutAxis.POINTS) {
            if (plane.points.size < 3) Note("Drei Punkte auf dem Modell antippen (${plane.points.size} von 3).")
            else (info.diagonal / 2).toFloat().coerceAtLeast(.1f).let { r -> SliderRow("Verschiebung", plane.shift, -r..r, { onChange(plane.copy(shift = it)) }, text = fmtMm(plane.shift.toDouble())) }
        } else SliderRow("Position", plane.fraction, 0f..1f, { onChange(plane.copy(fraction = it)) }, text = "${plane.axis.label} = ${fmtMm(plane.position(info), 1)}")
    }
    PillRow { Pill("Seite wechseln", { onChange(plane.copy(flip = !plane.flip)) }, icon = Icons.Rounded.SwapHoriz); extra() }
}

@Composable
private fun CutPanel(s: EditorState, a: EditorActions) = PanelColumn {
    val c = s.cut
    PlaneControls(c.plane, s.info, { a.cut(c.copy(plane = it)) }, withPoints = true) { Toggle("Schnitt schliessen", c.cap) { a.cut(c.copy(cap = it)) } }
    PrimaryButton("Schneiden", a::applyCut, Modifier.fillMaxWidth(), Icons.Rounded.ContentCut, s.idle && c.plane.complete)
}

@Composable
private fun HolesPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var flat by rememberSaveable { mutableStateOf(false) }
    val holes = s.holes
    when {
        holes == null -> Hint("Löcher werden gesucht …")
        holes.isEmpty() -> Note("Das Netz hat keine Löcher.", color = ScanyColors.ok, icon = Icons.Rounded.CheckCircle)
        else -> {
            Segmented(listOf(false to "Gewölbt", true to "Flach"), flat, { flat = it })
            PrimaryButton(if (holes.size == 1) "Loch schliessen" else "Alle ${holes.size} Löcher schliessen", { a.run("Löcher werden geschlossen", "mesh.fillHoles", json("maxPerimeter" to 0, "mode" to if (flat) "flat" else "smooth")) }, Modifier.fillMaxWidth(), Icons.Rounded.FormatColorFill, s.idle)
            Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                holes.take(60).forEach { h ->
                    ListRow({ a.selectHole(h.index) }, active = h.index == s.holeSelected) {
                        Column(Modifier.weight(1f)) {
                            Text("⌀ ${fmtMm(h.diameter, 1)}", style = MaterialTheme.typography.titleSmall.merge(NumberStyle), color = ScanyColors.text)
                            Text("Umfang ${fmtMm(h.perimeter, 1)}", style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim)
                        }
                        Pill("Schliessen", { a.fillHole(h.index, flat) }, enabled = s.idle, active = h.index == s.holeSelected)
                    }
                }
                if (holes.size > 60) Hint("und ${holes.size - 60} weitere kleine Löcher")
            }
        }
    }
}

@Composable
private fun SmoothPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var feature by rememberSaveable { mutableStateOf(true) }
    var strength by rememberSaveable { mutableFloatStateOf(.4f) }
    var it by rememberSaveable { mutableIntStateOf(5) }
    var only by rememberSaveable { mutableStateOf(false) }
    val sel = (s.info?.selected ?: 0) > 0
    Segmented(listOf(true to "Kantenerhaltend", false to "Gleichmässig"), feature, { feature = it })
    SliderRow("Stärke", strength, .05f..1f, { v -> strength = v }, text = "${(strength * 100).roundToInt()} %")
    SliderRow("Durchgänge", it.toFloat(), 1f..30f, { v -> it = v.roundToInt() }, text = "$it")
    if (sel) SwitchRow("Nur Auswahl glätten", only, { v -> only = v })
    PrimaryButton("Glätten", { a.run("Glätten", "mesh.smooth", json("type" to if (feature) "feature" else "taubin", "iterations" to it, "strength" to strength.toDouble(), "selection" to (only && sel))) }, Modifier.fillMaxWidth(), Icons.Rounded.BlurOn, s.idle)
}

@Composable
private fun SimplifyPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var pct by rememberSaveable { mutableFloatStateOf(50f) }
    val faces = s.info?.faces ?: 0
    SliderRow("Dreiecke behalten", pct, 1f..99f, { pct = it }, text = "${pct.roundToInt()} %")
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        ValueTile("Vorher", fmtCount(faces), Modifier.weight(1f))
        ValueTile("Nachher", "ca. " + fmtCount((faces * pct.roundToInt() / 100.0).roundToLong()), Modifier.weight(1f), ScanyColors.accent)
    }
    Hint("Flache Bereiche werden stärker zusammengefasst, Kanten und Details bleiben erhalten.")
    PrimaryButton("Vereinfachen", { a.run("Vereinfachen", "mesh.simplify", json("percent" to pct.roundToInt())) }, Modifier.fillMaxWidth(), Icons.Rounded.Compress, s.idle)
}

@Composable
private fun IslandsPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var largest by rememberSaveable { mutableStateOf(false) }
    var part by rememberSaveable { mutableFloatStateOf(2f) }
    val n = s.info?.components ?: 0
    if (n > 0) Hint(if (n == 1) "Das Netz besteht aus einem Teil." else "Das Netz besteht aus $n getrennten Teilen.")
    SwitchRow("Nur das grösste Teil behalten", largest, { largest = it })
    if (!largest) SliderRow("Teile entfernen kleiner als", part, .1f..30f, { part = it }, text = "${fmt(part.toDouble(), 1)} %")
    PrimaryButton("Inseln entfernen", { a.run("Inseln entfernen", "mesh.islands", json("minFraction" to part / 100.0, "largestOnly" to largest)) }, Modifier.fillMaxWidth(), Icons.Rounded.BubbleChart, s.idle)
}

@Composable
private fun SpikesPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var v by rememberSaveable { mutableFloatStateOf(.5f) }
    SliderRow("Empfindlichkeit", v, 0f..1f, { v = it }, text = "${(v * 100).roundToInt()} %")
    Hint("Zieht einzelne herausstehende Spitzen zurück auf die Oberfläche.")
    PrimaryButton("Stacheln entfernen", { a.run("Stacheln entfernen", "mesh.spikes", json("sensitivity" to v.toDouble())) }, Modifier.fillMaxWidth(), Icons.Rounded.Grass, s.idle)
}

@Composable
private fun SharpenPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var v by rememberSaveable { mutableFloatStateOf(.3f) }
    SliderRow("Stärke", v, .05f..1f, { v = it }, text = "${(v * 100).roundToInt()} %")
    Hint("Betont Kanten und feine Details. Verstärkt auch Rauschen, daher am besten nach dem Glätten.")
    PrimaryButton("Schärfen", { a.run("Schärfen", "mesh.sharpen", json("amount" to v.toDouble())) }, Modifier.fillMaxWidth(), Icons.Rounded.Deblur, s.idle)
}

@Composable
private fun RemeshPanel(s: EditorState, a: EditorActions) = PanelColumn {
    val i = s.info
    // Heutige mittlere Kantenlänge aus Fläche und Dreieckszahl (gleichseitige Dreiecke)
    val now = if (i != null && i.faces > 0) kotlin.math.sqrt(i.area / i.faces * 4 / kotlin.math.sqrt(3.0)) else 1.0
    var edge by rememberSaveable(i?.faces) { mutableDoubleStateOf((now * 100).roundToInt().coerceAtLeast(1) / 100.0) }
    ValueField("Kantenlänge", edge, { edge = it }, step = .05, min = .02, max = 50.0)
    if (i != null) Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        ValueTile("Heute", fmtMm(now), Modifier.weight(1f))
        ValueTile("Dreiecke danach", "ca. " + fmtCount((i.area / (edge * edge * kotlin.math.sqrt(3.0) / 4)).roundToLong()), Modifier.weight(1f), ScanyColors.accent)
    }
    PrimaryButton("Neu vernetzen", { a.run("Netz wird neu aufgebaut", "mesh.remesh", json("edge" to edge)) }, Modifier.fillMaxWidth(), Icons.Rounded.GridOn, s.idle)
    SecondaryButton("Dreiecke vierteln (feiner)", { a.run("Netz unterteilen", "mesh.subdivide") }, Modifier.fillMaxWidth(), enabled = s.idle && (i?.faces ?: 0) < 2_000_000)
}
