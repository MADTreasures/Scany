package ch.scany.ui.editor.panels

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.detectHorizontalDragGestures
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Rect
import androidx.compose.ui.geometry.RoundRect
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.lerp
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import ch.scany.ui.components.*
import ch.scany.ui.editor.*
import ch.scany.ui.theme.NumberStyle
import ch.scany.ui.theme.ScanyColors
import kotlin.math.abs

/** Farbverlauf der Abweichung wie im Kern (Ansicht „heatmap“): −Bereich … +Bereich. */
internal val HeatStops = listOf(Color(0xFF2B4BD8), Color(0xFF22B8E6), Color(0xFFD5DBE1), Color(0xFFF2C438), Color(0xFFE2412E))
internal fun heatColor(t: Float): Color { val x = t.coerceIn(0f, 1f) * (HeatStops.size - 1); val i = x.toInt().coerceAtMost(HeatStops.size - 2); return lerp(HeatStops[i], HeatStops[i + 1], x - i) }

@Composable
internal fun ComparePanel(s: EditorState, a: EditorActions, tool: Tool) = PanelColumn {
    val c = s.compare; val st = c.stats
    if (s.info?.hasOriginal != true) {
        Note("Es ist noch kein Originalscan gemerkt. Er wird beim Erzeugen des Netzes automatisch festgehalten. Alternativ den heutigen Stand als Original verwenden.")
        SecondaryButton("Heutigen Stand als Original merken", { a.run("Original merken", "mesh.setOriginal") }, Modifier.fillMaxWidth(), Icons.Rounded.BookmarkAdded, s.idle)
        return@PanelColumn
    }
    when (tool) {
        Tool.CMP_OVERLAY -> Hint("Das Original liegt durchscheinend über dem bearbeiteten Modell.")
        Tool.CMP_SPLIT -> SliderRow("Links Original, rechts Modell", c.split, 0f..1f, { a.compare(c.copy(split = it)) }, text = "${(c.split * 100).toInt()} %", enabled = !c.onlyOriginal)
        else -> Unit
    }
    if (tool != Tool.CMP_MAP) SwitchRow("Nur Original zeigen", c.onlyOriginal, { a.compare(c.copy(onlyOriginal = it)) })
    if (st == null) { SecondaryButton("Abweichung berechnen", a::runCompare, Modifier.fillMaxWidth(), Icons.Rounded.Refresh, s.idle); return@PanelColumn }
    if (tool == Tool.CMP_MAP) {
        ValueGrid(listOf("95 % innerhalb" to "± ${fmtMm(st.p95)}", "Mittel" to "± ${fmtMm(st.meanAbs, 3)}", "RMS" to fmtMm(st.rms, 3), "Grösstes Plus" to "+${fmtMm(st.maxPos)}", "Grösstes Minus" to "−${fmtMm(abs(st.maxNeg))}", "Verschiebung" to fmtMm(st.mean, 3)))
        if (st.histogram.isNotEmpty()) Histogram(st, c.range)
        val steps = listOf(.02f, .05f, .1f, .2f, .5f, 1f, 2f, 5f, 10f)
        Text("Farbbereich", style = MaterialTheme.typography.bodyMedium)
        PillRow { steps.forEach { r -> Pill("± ${fmt(r.toDouble(), if (r < .1f) 2 else if (r < 1) 1 else 0)}", { a.compare(c.copy(range = r)) }, active = abs(c.range - r) < 1e-4) } }
    }
}

/** Verteilung der Abweichungen, Balken in der Farbe der Ansicht. Antippen oder Ziehen zeigt den genauen Bereich. */
@Composable
private fun Histogram(st: CompareStats, range: Float) = Column(Modifier.fillMaxWidth().clip(RoundedCornerShape(14.dp)).background(ScanyColors.surfaceHigh).padding(12.dp)) {
    val n = st.histogram.size
    val total = st.histogram.sumOf { it.toLong() }.coerceAtLeast(1)
    val peak = st.histogram.max().coerceAtLeast(1)
    var sel by remember(st) { mutableIntStateOf(-1) }
    fun lo(i: Int) = st.histLo + (st.histHi - st.histLo) * i / n
    Row {
        Text("Verteilung", Modifier.weight(1f), style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim)
        if (sel in 0 until n) Text("${fmt(lo(sel))} bis ${fmtMm(lo(sel + 1))}: ${fmt(100.0 * st.histogram[sel] / total, 1)} %", style = MaterialTheme.typography.bodySmall.merge(NumberStyle), color = ScanyColors.text)
    }
    Spacer(Modifier.height(8.dp))
    Canvas(
        Modifier.fillMaxWidth().height(92.dp).semantics { contentDescription = "Verteilung der Abweichung, 95 Prozent innerhalb ${fmtMm(st.p95)}" }
            .pointerInput(n) { detectTapGestures { sel = (it.x / size.width * n).toInt().coerceIn(0, n - 1) } }
            .pointerInput(n) { detectHorizontalDragGestures { ch, _ -> sel = (ch.position.x / size.width * n).toInt().coerceIn(0, n - 1) } },
    ) {
        val bw = size.width / n; val gap = if (bw > 5.dp.toPx()) 2.dp.toPx() else .5f
        val base = size.height - 1.dp.toPx()
        for (i in 0 until n) {
            val h = st.histogram[i].toFloat() / peak * (base - 4.dp.toPx())
            if (st.histogram[i] == 0) continue
            val mid = (lo(i) + lo(i + 1)) / 2
            val r = CornerRadius(minOf(3.dp.toPx(), (bw - gap) / 2))
            val p = Path().apply { addRoundRect(RoundRect(Rect(Offset(i * bw + gap / 2, base - h.coerceAtLeast(1.5f)), Size(bw - gap, h.coerceAtLeast(1.5f))), topLeft = r, topRight = r)) }
            drawPath(p, heatColor((mid / range / 2 + .5).toFloat()).copy(alpha = if (sel < 0 || sel == i) 1f else .45f))
        }
        drawLine(ScanyColors.outline, Offset(0f, base), Offset(size.width, base), 1.dp.toPx())
        if (st.histLo < 0 && st.histHi > 0) { val x = (-st.histLo / (st.histHi - st.histLo) * size.width).toFloat(); drawLine(ScanyColors.textDim.copy(alpha = .6f), Offset(x, 0f), Offset(x, base), 1.dp.toPx()) }
    }
    Spacer(Modifier.height(4.dp))
    Row {
        val t = MaterialTheme.typography.bodySmall.merge(NumberStyle)
        Text("−${fmtMm(abs(st.histLo))}", style = t, color = ScanyColors.textDim); Spacer(Modifier.weight(1f)); Text("0", style = t, color = ScanyColors.textDim); Spacer(Modifier.weight(1f)); Text("+${fmtMm(st.histHi)}", style = t, color = ScanyColors.textDim)
    }
}

/** Senkrechte Farbskala neben dem Modell. */
@Composable
internal fun HeatLegend(range: Float, modifier: Modifier = Modifier, height: Dp = 140.dp) = Glass(modifier.semantics { contentDescription = "Farbskala von minus bis plus ${fmtMm(range.toDouble())}" }, 14.dp) {
    val d = if (range < .1f) 3 else if (range < 1f) 2 else 1
    Column(Modifier.padding(horizontal = 10.dp, vertical = 10.dp)) {
        Text("mm", style = MaterialTheme.typography.labelSmall, color = ScanyColors.textDim)
        Spacer(Modifier.height(6.dp))
        Row(Modifier.height(height)) {
            Box(Modifier.width(12.dp).fillMaxHeight().clip(RoundedCornerShape(6.dp)).background(Brush.verticalGradient(HeatStops.reversed())))
            Spacer(Modifier.width(8.dp))
            Column(Modifier.fillMaxHeight(), verticalArrangement = Arrangement.SpaceBetween, horizontalAlignment = Alignment.End) {
                listOf(range, range / 2, 0f, -range / 2, -range).forEach { v ->
                    Text((if (v > 0) "+" else if (v < 0) "−" else "") + fmt(abs(v).toDouble(), if (v == 0f) 0 else d), style = MaterialTheme.typography.labelSmall.merge(NumberStyle), color = ScanyColors.text)
                }
            }
        }
    }
}
