package ch.scany.ui.editor.overlays

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.StrokeJoin
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.layout.layout
import androidx.compose.ui.unit.dp
import ch.scany.ui.components.*
import ch.scany.ui.editor.*
import ch.scany.ui.editor.panels.MenuItem
import ch.scany.ui.theme.NumberStyle
import ch.scany.ui.theme.ScanyColors
import kotlin.math.roundToInt

/** Beschriftungen an 3D-Punkten; liest die Lagen erst beim Platzieren, damit Kamerabewegungen nichts neu aufbauen. */
@Composable
internal fun LabelLayer(labels: List<ScreenLabel>, onClick: (String) -> Unit, modifier: Modifier = Modifier) = Box(modifier.fillMaxSize()) {
    labels.forEach { l -> key(l.label.id) { if (l.visible || l.label.selected) LabelChip(l, onClick) } }
}

@Composable
private fun LabelChip(l: ScreenLabel, onClick: (String) -> Unit) {
    val sel = l.label.selected
    val c = when (l.label.color) { LabelColor.INFO -> ScanyColors.info; LabelColor.WARN -> ScanyColors.warn; else -> if (sel) ScanyColors.accent else ScanyColors.text }
    Box(
        Modifier.layout { m, cs ->
            val p = m.measure(cs.copy(minWidth = 0, minHeight = 0))
            // mittig über dem Punkt, mit etwas Abstand
            layout(p.width, p.height) { p.place((l.x - p.width / 2f).roundToInt(), (l.y - p.height - 2.dp.toPx()).roundToInt()) }
        }.clip(CircleShape).clickable { onClick(l.label.id) }.padding(vertical = 8.dp)
            .clip(CircleShape).background(if (sel) ScanyColors.accent else ScanyColors.bg.copy(alpha = .86f)).border(1.dp, c.copy(alpha = if (sel) 1f else .45f), CircleShape).padding(horizontal = 11.dp, vertical = 5.dp),
    ) { Text(l.label.text, color = if (sel) ScanyColors.onAccent else c, style = MaterialTheme.typography.labelLarge.merge(NumberStyle), maxLines = 1) }
}

/** Laufendes Lasso, Rechteck oder Pinselspur. */
@Composable
internal fun StrokeLayer(stroke: Stroke2D, modifier: Modifier = Modifier) = Canvas(modifier.fillMaxSize()) {
    val p = stroke.points
    if (p.size < 2) return@Canvas
    val c = if (stroke.subtract) ScanyColors.error else ScanyColors.accent
    when (stroke.kind) {
        DrawKind.RECT -> if (p.size >= 4) {
            val o = Offset(minOf(p[0], p[2]), minOf(p[1], p[3])); val z = Size(kotlin.math.abs(p[2] - p[0]), kotlin.math.abs(p[3] - p[1]))
            drawRect(c.copy(alpha = .16f), o, z); drawRect(c, o, z, style = Stroke(2.dp.toPx(), pathEffect = PathEffect.dashPathEffect(floatArrayOf(18f, 12f))))
        }
        DrawKind.LASSO -> {
            val path = Path().apply { moveTo(p[0], p[1]); for (i in 2 until p.size - 1 step 2) lineTo(p[i], p[i + 1]) }
            drawPath(Path().apply { addPath(path); close() }, c.copy(alpha = .16f))
            drawPath(path, c, style = Stroke(2.5.dp.toPx(), cap = StrokeCap.Round, join = StrokeJoin.Round))
            drawLine(c.copy(alpha = .6f), Offset(p[p.size - 2], p[p.size - 1]), Offset(p[0], p[1]), 1.5.dp.toPx(), pathEffect = PathEffect.dashPathEffect(floatArrayOf(12f, 12f)))
        }
        else -> {
            val path = Path().apply { moveTo(p[0], p[1]); for (i in 2 until p.size - 1 step 2) lineTo(p[i], p[i + 1]) }
            drawPath(path, c.copy(alpha = .25f), style = Stroke(stroke.radius * 2, cap = StrokeCap.Round, join = StrokeJoin.Round))
            drawCircle(c, stroke.radius, Offset(p[p.size - 2], p[p.size - 1]), style = Stroke(2.dp.toPx()))
        }
    }
}

/** Kennzahlen des aktiven Objekts; antippen zeigt Einzelheiten. */
@Composable
internal fun InfoOverlay(item: EditorItem, modifier: Modifier = Modifier) {
    val i = item.info ?: return
    var open by remember { mutableStateOf(false) }
    Glass(modifier, 14.dp) {
        Column(Modifier.clickable(onClickLabel = "Einzelheiten") { open = !open }.heightIn(min = 48.dp).padding(horizontal = 12.dp, vertical = 7.dp), verticalArrangement = Arrangement.Center) {
            Text(if (item.preview) "Vorschau, ${fmtCount(i.points)} Punkte" else if (i.hasMesh) "${fmtCount(i.faces)} Dreiecke" else "${fmtCount(i.points)} Punkte", style = MaterialTheme.typography.labelLarge.merge(NumberStyle))
            Text("${fmt(i.size.x, 1)} × ${fmt(i.size.y, 1)} × ${fmt(i.size.z, 1)} mm", style = MaterialTheme.typography.bodySmall.merge(NumberStyle), color = ScanyColors.textDim)
            if (open && !item.preview) Column(Modifier.width(196.dp).padding(top = 6.dp)) {
                HorizontalDivider(color = ScanyColors.outline.copy(alpha = .5f))
                if (i.hasMesh) {
                    StatRow("Eckpunkte", fmtCount(i.vertices))
                    StatRow("Hülle", if (i.closed) "geschlossen" else "${i.holes} Löcher", color = if (i.closed) ScanyColors.ok else ScanyColors.warn)
                    StatRow("Teile", "${i.components}")
                    StatRow("Oberfläche", "${fmt(i.area / 100, 1)} cm²")
                    if (i.closed) StatRow("Volumen", "${fmt(i.volume / 1000)} cm³")
                }
                if (i.hasCloud) StatRow("Punktwolke", fmtCount(i.points))
                StatRow("Farbe", if (i.hasTexture) "Textur" else if (i.hasColor) "Punktfarben" else "keine")
            }
        }
    }
}

/** Darstellung, Einpassen, Standardansichten, Schnittansicht. */
@Composable
internal fun ViewControls(s: EditorState, a: EditorActions, modifier: Modifier = Modifier, horizontal: Boolean = false) = Glass(modifier) {
    var style by remember { mutableStateOf(false) }
    var views by remember { mutableStateOf(false) }
    val v = s.view
    val content = @Composable {
        Box {
            IconTile(Icons.Rounded.Contrast, "Darstellung", { style = true })
            DropdownMenu(style, { style = false }) {
                Shade.entries.forEach { m -> MenuItem(m.label, if (v.shade == m) Icons.Rounded.RadioButtonChecked else Icons.Rounded.RadioButtonUnchecked, m != Shade.COLOR || s.info?.let { it.hasColor || it.hasTexture } == true) { a.view(v.copy(shade = m)); style = false } }
                HorizontalDivider()
                fun box(on: Boolean) = if (on) Icons.Rounded.CheckBox else Icons.Rounded.CheckBoxOutlineBlank
                MenuItem("Drahtgitter", box(v.wire), s.hasMesh) { a.view(v.copy(wire = !v.wire)) }
                MenuItem("Punktwolke zeigen", box(v.points), s.hasCloud && s.hasMesh) { a.view(v.copy(points = !v.points)) }
                if (s.mode == Mode.CAD && s.cad.analyzed) MenuItem("Merkmale einfärben", box(s.cad.showColors)) { a.cad.colors(!s.cad.showColors) }
                MenuItem("Raster", box(v.grid)) { a.view(v.copy(grid = !v.grid)) }
                MenuItem("Achsen", box(v.axes)) { a.view(v.copy(axes = !v.axes)) }
                MenuItem("Parallelprojektion", box(v.ortho)) { a.view(v.copy(ortho = !v.ortho)) }
            }
        }
        IconTile(Icons.Rounded.CenterFocusWeak, "Modell einpassen", { a.camera("fit") })
        Box {
            IconTile(Icons.Rounded.ViewInAr, "Standardansichten", { views = true })
            DropdownMenu(views, { views = false }) {
                listOf("Schräg" to "iso", "Vorne" to "front", "Hinten" to "back", "Links" to "left", "Rechts" to "right", "Oben" to "top", "Unten" to "bottom").forEach { (l, d) -> MenuItem(l, Icons.Rounded.ViewInAr) { a.camera(d); views = false } }
            }
        }
        IconTile(Icons.Rounded.Flip, "Schnittansicht", { a.view(v.copy(clip = !v.clip)) }, active = v.clip, enabled = s.info != null)
    }
    if (horizontal) Row(Modifier.padding(2.dp)) { content() } else Column(Modifier.padding(2.dp)) { content() }
}

/** Regler der Schnittansicht direkt über dem Modell (verändert das Modell nicht). */
@Composable
internal fun ClipStrip(s: EditorState, a: EditorActions, modifier: Modifier = Modifier) {
    val info = s.info ?: return
    val p = s.view.clipPlane
    fun set(q: CutPlane) = a.view(s.view.copy(clipPlane = q))
    Glass(modifier.widthIn(max = 520.dp)) {
        Row(Modifier.padding(horizontal = 6.dp, vertical = 2.dp), verticalAlignment = Alignment.CenterVertically) {
            listOf(CutAxis.X, CutAxis.Y, CutAxis.Z).forEach { ax ->
                Box(Modifier.size(width = 40.dp, height = 48.dp).clip(MaterialTheme.shapes.small).clickable(onClickLabel = "Schnitt quer zu ${ax.label}") { set(p.copy(axis = ax)) }, contentAlignment = Alignment.Center) {
                    Text(ax.label, style = MaterialTheme.typography.titleMedium, color = if (p.axis == ax) ScanyColors.accent else ScanyColors.textDim)
                }
            }
            androidx.compose.material3.Slider(p.fraction, { set(p.copy(fraction = it)) }, Modifier.weight(1f).padding(horizontal = 6.dp))
            Text(fmtMm(p.position(info), 1), Modifier.width(72.dp), style = MaterialTheme.typography.labelLarge.merge(NumberStyle), maxLines = 1, textAlign = androidx.compose.ui.text.style.TextAlign.End)
            IconTile(Icons.Rounded.SwapHoriz, "Schnittseite wechseln", { set(p.copy(flip = !p.flip)) })
        }
    }
}

/** Aufforderung während einer Auswahl am Modell, mit Abbruch. */
@Composable
internal fun PromptBanner(text: String, onCancel: () -> Unit, modifier: Modifier = Modifier) = Glass(modifier.widthIn(max = 460.dp)) {
    Row(Modifier.background(ScanyColors.accentDim.copy(alpha = .6f)).padding(start = 14.dp, end = 4.dp), verticalAlignment = Alignment.CenterVertically) {
        Text(text, Modifier.weight(1f, fill = false).padding(vertical = 10.dp), style = MaterialTheme.typography.bodyMedium, color = Color.White)
        IconTile(Icons.Rounded.Close, "Auswahl abbrechen", onCancel)
    }
}
