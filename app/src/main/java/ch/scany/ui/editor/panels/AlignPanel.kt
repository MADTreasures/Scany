package ch.scany.ui.editor.panels

import androidx.compose.foundation.layout.*
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.Undo
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.unit.dp
import ch.scany.ui.components.*
import ch.scany.ui.editor.*
import ch.scany.ui.editor.logic.ColorSource
import ch.scany.ui.editor.logic.ColorTarget
import ch.scany.ui.theme.ScanyColors

@Composable
internal fun AlignPanel(s: EditorState, a: EditorActions, al: AlignState) = PanelColumn {
    fun name(id: String) = s.item(id)?.item?.name.orEmpty()
    Text("Festes Objekt", style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim)
    PillRow { al.ids.forEach { id -> Pill(name(id), { a.align.set(al.copy(target = id, source = if (al.source == id) al.target else al.source)) }, active = id == al.target, color = if (id == al.target) null else Color(ColorTarget)) } }
    if (al.ids.size > 2) {
        Text("Bewegliches Objekt", style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim)
        PillRow { al.ids.filter { it != al.target }.forEach { id -> Pill(name(id), { a.align.set(al.copy(source = id)) }, active = id == al.source, color = Color(ColorSource)) } }
    }
    Segmented(AlignMode.entries.map { it to it.label }, al.mode, { a.align.set(al.copy(mode = it)) })
    when (al.mode) {
        AlignMode.AUTO -> {
            Hint("Sucht gemeinsame Formen und legt die Objekte übereinander. Es braucht etwa ein Viertel gemeinsame Oberfläche.")
            PrimaryButton("Automatisch ausrichten", a.align::auto, Modifier.fillMaxWidth(), Icons.Rounded.AutoFixHigh, s.idle)
        }
        AlignMode.MARKERS -> {
            Hint("Verwendet die Klebemarker, die auf beiden Scans erkannt wurden. Mindestens drei gemeinsame Marker sind nötig.")
            PrimaryButton("Über Marker ausrichten", a.align::markers, Modifier.fillMaxWidth(), Icons.Rounded.Adjust, s.idle)
        }
        AlignMode.POINTS -> {
            val next = al.sourcePts.size <= al.targetPts.size
            val pairs = minOf(al.sourcePts.size, al.targetPts.size)
            Segmented(AlignShow.entries.map { it to it.label }, al.show, { a.align.set(al.copy(show = it)) })
            Row(verticalAlignment = Alignment.CenterVertically) {
                Note(if (next) "Punkt ${al.sourcePts.size + 1} auf „${name(al.source)}“ antippen" else "Gleichen Punkt ${al.targetPts.size + 1} auf „${name(al.target)}“ antippen", Modifier.weight(1f), if (next) Color(ColorSource) else Color(ColorTarget), Icons.Rounded.TouchApp)
                if (al.sourcePts.isNotEmpty()) IconTile(Icons.AutoMirrored.Rounded.Undo, "Letzten Punkt zurücknehmen", a.align::undoPoint)
            }
            PrimaryButton(if (pairs < 3) "Noch ${3 - pairs} ${if (3 - pairs == 1) "Paar" else "Paare"}" else "Über $pairs Punktpaare ausrichten", a.align::points, Modifier.fillMaxWidth(), Icons.Rounded.Check, s.idle && pairs >= 3)
        }
        AlignMode.MANUAL -> {
            val n = al.nudge
            val r = ((s.item(al.source)?.info?.diagonal ?: 100.0) / 2).toFloat().coerceAtLeast(5f)
            SliderRow("X", n.x, -r..r, { a.align.nudge(n.copy(x = it)) }, text = fmtMm(n.x.toDouble(), 1), onDone = {})
            SliderRow("Y", n.y, -r..r, { a.align.nudge(n.copy(y = it)) }, text = fmtMm(n.y.toDouble(), 1))
            SliderRow("Z", n.z, -r..r, { a.align.nudge(n.copy(z = it)) }, text = fmtMm(n.z.toDouble(), 1))
            SliderRow("Drehen um X", n.rx, -180f..180f, { a.align.nudge(n.copy(rx = it)) }, text = "${fmt(n.rx.toDouble(), 0)}°")
            SliderRow("Drehen um Y", n.ry, -180f..180f, { a.align.nudge(n.copy(ry = it)) }, text = "${fmt(n.ry.toDouble(), 0)}°")
            SliderRow("Drehen um Z", n.rz, -180f..180f, { a.align.nudge(n.copy(rz = it)) }, text = "${fmt(n.rz.toDouble(), 0)}°")
            SecondaryButton("Lage übernehmen", a.align::applyNudge, Modifier.fillMaxWidth(), Icons.Rounded.Check, s.idle && n != Nudge())
        }
    }
    al.results[al.source]?.let { r ->
        if (r.ok) ValueGrid(listOf("Überdeckung" to "${fmt(r.fitness * 100, 0)} %", "Abweichung (RMSE)" to fmtMm(r.rmse, 3)), 2)
        else Note("Keine sichere Übereinstimmung gefunden. Bitte über Punkte ausrichten.", color = ScanyColors.warn, icon = Icons.Rounded.WarningAmber)
    }
    SliderRow("Suchabstand Feinausrichtung", al.icpDist, .5f..20f, { a.align.set(al.copy(icpDist = it)) }, text = fmtMm(al.icpDist.toDouble(), 1))
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        SecondaryButton("Feinausrichten", a.align::icp, Modifier.weight(1f), Icons.Rounded.FilterCenterFocus, s.idle)
        SecondaryButton("Zurücksetzen", a.align::reset, Modifier.weight(1f), Icons.Rounded.RestartAlt, s.idle)
    }
    SwitchRow("Danach sofort vernetzen", al.mergeMesh, { a.align.set(al.copy(mergeMesh = it)) })
    PrimaryButton("${al.ids.size} Objekte zusammenführen", a.align::merge, Modifier.fillMaxWidth(), Icons.Rounded.JoinFull, s.idle)
}
