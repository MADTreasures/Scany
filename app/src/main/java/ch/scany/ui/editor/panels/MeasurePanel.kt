package ch.scany.ui.editor.panels

import androidx.compose.foundation.layout.*
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.Undo
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.unit.dp
import ch.scany.ui.components.*
import ch.scany.ui.editor.*
import ch.scany.ui.theme.NumberStyle
import ch.scany.ui.theme.ScanyColors

private fun guide(t: Tool, n: Int): String = when (t) {
    Tool.M_DISTANCE -> if (n == 0) "Ersten Punkt antippen" else "Zweiten Punkt antippen"
    Tool.M_DIAMETER -> "Bohrung, Welle oder Kugel antippen"
    Tool.M_CIRCLE -> "Punkt ${n + 1} von 3 auf dem Kreis antippen"
    Tool.M_ANGLE -> if (n == 0) "Erste Fläche antippen" else "Zweite Fläche antippen"
    Tool.M_THICKNESS -> "Stelle antippen, gemessen wird bis zur Gegenseite"
    Tool.M_SURFACE -> if (n == 0) "Startpunkt antippen" else "Endpunkt antippen, gemessen wird entlang der Oberfläche"
    else -> ""
}

@Composable
internal fun MeasurePanel(s: EditorState, a: EditorActions, tool: Tool) = PanelColumn {
    val m = s.measure
    if (tool != Tool.M_SECTION && tool != Tool.M_BOX) Row(verticalAlignment = Alignment.CenterVertically) {
        Note(guide(tool, m.pending.size), Modifier.weight(1f), icon = Icons.Rounded.TouchApp)
        if (m.pending.isNotEmpty()) IconTile(Icons.AutoMirrored.Rounded.Undo, "Letzten Punkt zurücknehmen", a.measure::undoPoint)
    }
    if (tool in setOf(Tool.M_DISTANCE, Tool.M_CIRCLE, Tool.M_SURFACE)) SwitchRow("An Ecken und Kanten einrasten", m.snap, a.measure::snap)
    if (tool == Tool.M_SECTION) {
        PlaneControls(m.section, s.info, a.measure::section, withPoints = false)
        PrimaryButton("Schnitt messen", a.measure::runSection, Modifier.fillMaxWidth(), Icons.Rounded.ContentCut, s.idle && s.hasMesh)
    }
    if (m.outdated) Note("Das Modell wurde seit diesen Messungen geändert.", color = ScanyColors.warn, icon = Icons.Rounded.WarningAmber)
    if (m.list.isNotEmpty()) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text("Messungen", Modifier.weight(1f), style = MaterialTheme.typography.titleSmall)
            Pill("Kopieren", a.measure::copyAll, icon = Icons.Rounded.ContentCopy)
            Spacer(Modifier.width(8.dp))
            Pill("Leeren", a.measure::clear, icon = Icons.Rounded.DeleteSweep)
        }
        Column(verticalArrangement = Arrangement.spacedBy(6.dp)) { m.list.asReversed().forEach { MeasurementRow(it, it.id == m.selected, a) } }
    }
}

@Composable
private fun MeasurementRow(m: Measurement, active: Boolean, a: EditorActions) = ListRow({ a.measure.select(m.id) }, active = active) {
    Icon(m.tool.icon, null, Modifier.size(22.dp), tint = if (active) ScanyColors.accent else ScanyColors.textDim)
    Spacer(Modifier.width(12.dp))
    Column(Modifier.weight(1f).padding(vertical = 4.dp)) {
        Text(m.tool.label, style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim)
        Text(m.value, style = MaterialTheme.typography.titleMedium.merge(NumberStyle), color = ScanyColors.text)
        if (m.details.isNotEmpty()) {
            if (m.tool == Tool.M_SECTION || m.tool == Tool.M_BOX) { if (active) m.details.forEach { (l, v) -> Text("$l: $v", style = MaterialTheme.typography.bodySmall.merge(NumberStyle), color = ScanyColors.textDim) } }
            else Text(m.details.joinToString("   ") { "${it.first} ${it.second}" }, style = MaterialTheme.typography.bodySmall.merge(NumberStyle), color = ScanyColors.textDim)
        }
    }
    IconTile(Icons.Rounded.Close, "Messung löschen", { a.measure.delete(m.id) }, tint = ScanyColors.textDim)
}
