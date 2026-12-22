package ch.scany.ui.editor.panels

import androidx.compose.foundation.layout.*
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.ArrowForward
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.*
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.ui.Modifier
import androidx.compose.ui.unit.dp
import ch.scany.core.json
import ch.scany.ui.components.*
import ch.scany.ui.editor.*
import ch.scany.ui.theme.ScanyColors
import kotlin.math.roundToInt

@Composable
internal fun ProcessPanel(s: EditorState, a: EditorActions, tool: Tool) = when (tool) {
    Tool.ONE_TAP -> OneTapPanel(s, a)
    Tool.FUSE -> FusePanel(s, a)
    Tool.CLOUD -> CloudPanel(s, a)
    Tool.MESH -> MeshPanel(s, a)
    Tool.MESH_OPT -> MeshOptPanel(s, a)
    Tool.TEXTURE -> TexturePanel(s, a)
    Tool.COLOR -> ColorPanel(s, a)
    else -> Unit
}

@Composable
private fun OneTapPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var quality by rememberSaveable { mutableIntStateOf(1) }
    val item = s.active ?: return@PanelColumn
    val ready = item.hasFrames || s.hasCloud
    Text(
        if (item.hasFrames) "Aus ${fmtCount(item.item.frames.toLong())} Aufnahmen entsteht in einem Durchgang ein sauberes Modell mit Textur."
        else "Aus der Punktwolke entsteht in einem Durchgang ein sauberes Modell.",
        style = MaterialTheme.typography.bodyMedium, color = ScanyColors.textDim,
    )
    if (!ready) Note("Zu diesem Objekt gibt es weder Aufnahmen noch eine Punktwolke. Bitte neu scannen oder eine Datei importieren.", color = ScanyColors.warn, icon = Icons.Rounded.WarningAmber)
    Segmented(listOf(0 to "Schnell", 1 to "Normal", 2 to "Fein"), quality, { quality = it })
    Hint(when (quality) { 0 -> "Weniger Dreiecke, gut für eine erste Kontrolle."; 1 -> "Guter Kompromiss für die meisten Teile."; else -> "Höchste Auflösung für feine Details und CAD. Braucht mehr Zeit und Speicher." })
    PrimaryButton("Ein-Klick-Verarbeitung", { a.oneTap(quality) }, Modifier.fillMaxWidth(), Icons.Rounded.AutoAwesome, enabled = ready && s.idle)
    if (item.hasFrames) SecondaryButton("Schritt für Schritt", { a.tool(Tool.FUSE) }, Modifier.fillMaxWidth(), Icons.AutoMirrored.Rounded.ArrowForward, enabled = s.idle)
}

@Composable
private fun FusePanel(s: EditorState, a: EditorActions) = PanelColumn {
    var auto by rememberSaveable { mutableStateOf(true) }
    var voxel by rememberSaveable { mutableDoubleStateOf(.3) }
    var optimize by rememberSaveable { mutableStateOf(true) }
    var base by rememberSaveable { mutableStateOf(true) }
    var color by rememberSaveable { mutableStateOf(true) }
    Hint("Verschmilzt alle Aufnahmen zu einer Punktwolke.")
    SwitchRow("Auflösung automatisch", auto, { auto = it }, hint = "Richtet sich nach Grösse und Abstand")
    if (!auto) ValueField("Punktabstand", voxel, { voxel = it }, step = .05, min = .05, max = 5.0)
    SwitchRow("Lagen global optimieren", optimize, { optimize = it }, hint = "Schliesst Ringe und verhindert Doppelkanten")
    SwitchRow("Untergrund entfernen", base, { base = it })
    SwitchRow("Farbe übernehmen", color, { color = it })
    PrimaryButton("Fusion starten", { a.fuse(if (auto) 0.0 else voxel, optimize, base, color) }, Modifier.fillMaxWidth(), Icons.Rounded.Layers, enabled = s.idle && s.active?.hasFrames == true)
}

private enum class CloudOp(val label: String) { OUTLIER("Ausreisser"), CLUSTER("Isolierte Punkte"), SIMPLIFY("Vereinfachen"), SMOOTH("Glätten") }

@Composable
private fun CloudPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var op by rememberSaveable { mutableStateOf(CloudOp.OUTLIER) }
    var std by rememberSaveable { mutableFloatStateOf(1.5f) }
    var part by rememberSaveable { mutableFloatStateOf(2f) }
    val size = (s.info?.diagonal ?: 100.0).coerceAtLeast(1.0)
    var dist by rememberSaveable { mutableFloatStateOf((size / 100).toFloat()) }
    var voxel by rememberSaveable { mutableFloatStateOf((size / 400).toFloat()) }
    var radius by rememberSaveable { mutableFloatStateOf((size / 200).toFloat()) }
    PillRow { CloudOp.entries.forEach { Pill(it.label, { op = it }, active = op == it) } }
    when (op) {
        CloudOp.OUTLIER -> SliderRow("Strenge", 4f - std, 1f..3.5f, { std = 4f - it }, text = when { std < 1.1f -> "streng"; std < 2.1f -> "mittel"; else -> "schonend" })
        CloudOp.CLUSTER -> {
            SliderRow("Gruppen kleiner als", part, .5f..20f, { part = it }, text = "${fmt(part.toDouble(), 1)} %")
            SliderRow("Lücke zwischen Gruppen", dist, (size / 1000).toFloat()..(size / 20).toFloat(), { dist = it }, text = fmtMm(dist.toDouble()))
        }
        CloudOp.SIMPLIFY -> SliderRow("Punktabstand", voxel, (size / 3000).toFloat()..(size / 50).toFloat(), { voxel = it }, text = fmtMm(voxel.toDouble()))
        CloudOp.SMOOTH -> SliderRow("Radius", radius, (size / 1500).toFloat()..(size / 40).toFloat(), { radius = it }, text = fmtMm(radius.toDouble()))
    }
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        PrimaryButton("Anwenden", {
            when (op) {
                CloudOp.OUTLIER -> a.run("Ausreisser entfernen", "cloud.outliers", json("k" to 16, "std" to std.toDouble()))
                CloudOp.CLUSTER -> a.run("Isolierte Punkte entfernen", "cloud.clusters", json("dist" to dist.toDouble(), "minFraction" to part / 100.0))
                CloudOp.SIMPLIFY -> a.run("Punktwolke vereinfachen", "cloud.simplify", json("voxel" to voxel.toDouble()))
                CloudOp.SMOOTH -> a.run("Punktwolke glätten", "cloud.smooth", json("radius" to radius.toDouble()))
            }
        }, Modifier.weight(1f), enabled = s.idle)
        SecondaryButton("Weiter: Netz", { a.tool(Tool.MESH) }, Modifier.weight(1f), Icons.AutoMirrored.Rounded.ArrowForward, enabled = s.idle)
    }
}

private enum class MeshKind(val label: String, val hint: String) {
    DETAIL("Detailgetreu", "Direkt aus den Messdaten. Nicht gescannte Stellen bleiben offen."),
    SMOOTH("Glatt", "Gleichmässige Oberfläche, grosse Lücken bleiben offen."),
    TIGHT("Wasserdicht", "Vollständig geschlossen, ideal für den 3D-Druck."),
}

@Composable
private fun MeshPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var kind by rememberSaveable { mutableStateOf(MeshKind.DETAIL) }
    var depth by rememberSaveable { mutableIntStateOf(9) }
    var faces by rememberSaveable { mutableLongStateOf(0L) }
    Segmented(MeshKind.entries.map { it to it.label }, kind, { kind = it })
    Hint(kind.hint)
    if (kind != MeshKind.DETAIL) SliderRow("Detailstufe", depth.toFloat(), 8f..11f, { depth = it.roundToInt() }, steps = 2, text = listOf("grob", "mittel", "fein", "sehr fein")[depth - 8])
    Text("Dreiecke begrenzen", style = MaterialTheme.typography.bodyMedium)
    PillRow { listOf(0L to "Alle", 1_000_000L to "1 Mio.", 500_000L to "500 Tsd.", 200_000L to "200 Tsd.", 100_000L to "100 Tsd.").forEach { (n, l) -> Pill(l, { faces = n }, active = faces == n) } }
    PrimaryButton("Netz erzeugen", { a.createMesh(kind == MeshKind.DETAIL, depth, kind == MeshKind.TIGHT, faces) }, Modifier.fillMaxWidth(), Icons.Rounded.Hub, enabled = s.idle && s.hasCloud)
}

@Composable
private fun MeshOptPanel(s: EditorState, a: EditorActions) = PanelColumn {
    val i = s.info
    Hint("Häufige Schritte mit bewährten Einstellungen. Feinere Kontrolle gibt es unter „Bearbeiten“.")
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        SecondaryButton("Reparieren", { a.run("Netz wird repariert", "mesh.repair") }, Modifier.weight(1f), Icons.Rounded.Build, s.idle)
        SecondaryButton("Inseln weg", { a.run("Inseln entfernen", "mesh.islands", json("minFraction" to .02, "largestOnly" to false)) }, Modifier.weight(1f), Icons.Rounded.BubbleChart, s.idle)
    }
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        SecondaryButton("Löcher zu", { a.run("Löcher schliessen", "mesh.fillHoles", json("maxPerimeter" to 0, "mode" to "smooth")) }, Modifier.weight(1f), Icons.Rounded.FormatColorFill, s.idle && i?.closed != true)
        SecondaryButton("Glätten", { a.run("Glätten", "mesh.smooth", json("type" to "feature", "iterations" to 5, "strength" to .4, "selection" to false)) }, Modifier.weight(1f), Icons.Rounded.BlurOn, s.idle)
    }
    SecondaryButton("Auf die Hälfte vereinfachen${i?.let { " (${fmtCount(it.faces / 2)})" } ?: ""}", { a.run("Vereinfachen", "mesh.simplify", json("percent" to 50)) }, Modifier.fillMaxWidth(), Icons.Rounded.Compress, s.idle)
    if (s.active?.hasFrames == true) PrimaryButton("Weiter: Textur", { a.tool(Tool.TEXTURE) }, Modifier.fillMaxWidth(), Icons.AutoMirrored.Rounded.ArrowForward, s.idle)
}


@Composable
private fun TexturePanel(s: EditorState, a: EditorActions) = PanelColumn {
    var size by rememberSaveable { mutableIntStateOf(4096) }
    var corr by rememberSaveable { mutableStateOf(true) }
    val frames = s.active?.hasFrames == true
    if (!frames) Note("Für eine Textur werden die Farbaufnahmen des Scans gebraucht. Dieses Objekt hat keine.", color = ScanyColors.warn, icon = Icons.Rounded.WarningAmber)
    else {
        Segmented(listOf(2048 to "2K", 4096 to "4K", 8192 to "8K"), size, { size = it })
        SwitchRow("Helligkeit angleichen", corr, { corr = it }, hint = "Gleicht Farbsprünge zwischen den Aufnahmen aus")
        PrimaryButton(if (s.info?.hasTexture == true) "Textur neu berechnen" else "Textur berechnen", { a.buildTexture(size, corr) }, Modifier.fillMaxWidth(), Icons.Rounded.Texture, s.idle)
    }
    if (s.info?.hasTexture == true || s.info?.hasColor == true) Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        SecondaryButton("In Punktfarben", { a.run("Textur umwandeln", "color.fromTexture") }, Modifier.weight(1f), enabled = s.idle && s.info?.hasTexture == true)
        SecondaryButton("Farbe entfernen", { a.run("Farbe entfernen", "color.clear") }, Modifier.weight(1f), enabled = s.idle)
    }
}

@Composable
private fun ColorPanel(s: EditorState, a: EditorActions) = PanelColumn {
    var b by rememberSaveable { mutableFloatStateOf(0f) }
    var c by rememberSaveable { mutableFloatStateOf(0f) }
    var sat by rememberSaveable { mutableFloatStateOf(0f) }
    var t by rememberSaveable { mutableFloatStateOf(0f) }
    var g by rememberSaveable { mutableFloatStateOf(1f) }
    fun pct(v: Float) = (if (v > 0) "+" else "") + "${(v * 100).roundToInt()} %"
    SliderRow("Helligkeit", b, -1f..1f, { b = it }, text = pct(b))
    SliderRow("Kontrast", c, -1f..1f, { c = it }, text = pct(c))
    SliderRow("Sättigung", sat, -1f..1f, { sat = it }, text = pct(sat))
    SliderRow("Farbtemperatur", t, -1f..1f, { t = it }, text = if (t < -.02f) "kühler" else if (t > .02f) "wärmer" else "neutral")
    SliderRow("Gamma", g, .4f..2.5f, { g = it }, text = fmt(g.toDouble()))
    val zero = { b = 0f; c = 0f; sat = 0f; t = 0f; g = 1f }
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        SecondaryButton("Zurücksetzen", zero, Modifier.weight(1f), enabled = s.idle)
        PrimaryButton("Anwenden", { a.run("Farbe anpassen", "color.adjust", json("brightness" to b.toDouble(), "contrast" to 1.0 + c, "saturation" to 1.0 + sat, "temperature" to t.toDouble(), "gamma" to g.toDouble())); zero() }, Modifier.weight(1f), enabled = s.idle)
    }
}
