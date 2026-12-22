package ch.scany.ui.editor.panels

import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.*
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import ch.scany.ui.components.*
import ch.scany.ui.editor.*
import ch.scany.ui.editor.overlays.ModalPanel
import ch.scany.ui.theme.ScanyColors

internal fun fmtBytes(b: Long): String = when { b >= 1_000_000 -> "${fmt(b / 1e6, 1)} MB"; b >= 1000 -> "${fmt(b / 1e3, 0)} KB"; else -> "$b Byte" }

@Composable
internal fun ExportDialog(s: EditorState, a: EditorActions, wide: Boolean) {
    val e = s.export ?: return
    val o = e.options
    fun set(n: ExportOptions) = a.export.options(n)
    ModalPanel("Exportieren", wide, a.export::close, footer = {
        s.busy?.let { BusyCard(it); return@ModalPanel }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            SecondaryButton("Teilen", a.export::share, Modifier.weight(.8f), Icons.Rounded.Share)
            PrimaryButton(if (LocalDensity.current.fontScale > 1.15f) "Speichern" else "Speichern unter …", a.export::save, Modifier.weight(1.2f), Icons.Rounded.SaveAlt)
        }
    }) {
        Column(Modifier.verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(12.dp)) {
            e.result?.let { ResultNote(it) }
            Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                ExportFormat.entries.filter { it != ExportFormat.XYZ || s.hasCloud }.forEach { f ->
                    val usable = if (f == ExportFormat.XYZ) s.hasCloud else s.hasMesh || (f.cloud && s.hasCloud)
                    if (usable) ListRow({ set(o.copy(format = f, cloud = f == ExportFormat.XYZ || !s.hasMesh || (o.cloud && f.cloud))) }, active = o.format == f) {
                        Text(f.label, Modifier.width(58.dp), style = MaterialTheme.typography.titleMedium.copy(fontWeight = FontWeight.Bold), color = if (o.format == f) ScanyColors.accent else ScanyColors.text)
                        Text(f.hint, Modifier.weight(1f), style = MaterialTheme.typography.bodyMedium, color = ScanyColors.textDim)
                        if (o.format == f) Icon(Icons.Rounded.CheckCircle, null, Modifier.padding(start = 8.dp).size(20.dp), tint = ScanyColors.accent)
                    }
                }
            }
            OutlinedTextField(o.name, { set(o.copy(name = it)) }, Modifier.fillMaxWidth(), label = { Text("Dateiname") }, singleLine = true, shape = MaterialTheme.shapes.medium,
                suffix = { Text(".${if (o.format == ExportFormat.OBJ) "zip" else o.format.ext}", color = ScanyColors.textDim) })
            if (o.format == ExportFormat.PLY && s.hasMesh && s.hasCloud) Segmented(listOf(false to "Netz", true to "Punktwolke"), o.cloud, { set(o.copy(cloud = it)) })
            if (o.format == ExportFormat.STEP) {
                if (s.info?.features == 0) Note("Für echte CAD-Flächen zuerst im CAD-Modus die Geometrie erkennen.", color = ScanyColors.warn, icon = Icons.Rounded.WarningAmber)
                SliderRow("Höchstens Facetten für Freiformen", o.maxFacets / 1000f, 2f..100f, { set(o.copy(maxFacets = (it.toInt() * 1000).coerceAtLeast(1000))) }, text = fmtCount(o.maxFacets.toLong()))
            }
            // 3MF und STEP tragen ihre Einheit selbst
            if (o.format != ExportFormat.MF3 && o.format != ExportFormat.STEP) Row(verticalAlignment = Alignment.CenterVertically) {
                Text("Einheit", Modifier.weight(.6f), style = MaterialTheme.typography.bodyLarge)
                Segmented(LengthUnit.entries.map { it to it.label }, o.unit, { set(o.copy(unit = it)) }, Modifier.weight(1.4f))
            }
            if (o.format == ExportFormat.STL || o.format == ExportFormat.PLY) SwitchRow("Als Text (ASCII)", o.ascii, { set(o.copy(ascii = it)) }, hint = "Binär ist etwa fünfmal kleiner und wird überall gelesen")
            if (o.format.colors && (s.info?.hasColor == true || s.info?.hasTexture == true)) SwitchRow("Farben mitspeichern", o.colors, { set(o.copy(colors = it)) })
            SwitchRow("Z-Achse nach oben drehen", o.zUp, { set(o.copy(zUp = it)) }, hint = "Falls das Modell in der Zielsoftware liegt")
        }
    }
}

@Composable
private fun ResultNote(r: ExportResult) = Panel(color = ScanyColors.surfaceHigh) {
    Row(verticalAlignment = Alignment.CenterVertically) {
        Icon(Icons.Rounded.CheckCircle, null, Modifier.size(22.dp), tint = ScanyColors.ok)
        Spacer(Modifier.width(10.dp))
        Text(r.fileName, Modifier.weight(1f), style = MaterialTheme.typography.titleSmall)
        Text(fmtBytes(r.bytes), style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim)
    }
    if (r.solid != null) StatRow("Körper", if (r.solid) "geschlossener Volumenkörper" else "offene Schale", color = if (r.solid) ScanyColors.ok else ScanyColors.warn)
    if (r.lines.isNotEmpty()) StatRow("Flächen", r.lines.joinToString(", ") { "${fmtCount(it.second.toLong())} ${it.first}" })
    if (r.note.isNotEmpty()) Hint(r.note)
}
