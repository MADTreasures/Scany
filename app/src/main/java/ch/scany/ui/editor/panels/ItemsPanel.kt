package ch.scany.ui.editor.panels

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.DriveFileMove
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import ch.scany.data.ItemKind
import ch.scany.ui.components.*
import ch.scany.ui.editor.*
import ch.scany.ui.editor.overlays.ModalPanel
import ch.scany.ui.theme.ScanyColors

private val Palette = listOf(0, 0xFFB9C4CF.toInt(), 0xFF5AB0FF.toInt(), 0xFFFFB545.toInt(), 0xFF6FD08C.toInt(), 0xFFFF8FB1.toInt(), 0xFFB68CFF.toInt(), 0xFFE2725B.toInt())

@Composable
internal fun ItemsPanel(s: EditorState, a: EditorActions, wide: Boolean, onImport: () -> Unit) = ModalPanel(
    "Objekte", wide, { a.items.open(false) },
    footer = {
        val n = s.checked.size
        if (n >= 2) Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            PrimaryButton("Ausrichten", { a.items.align(s.checked) }, Modifier.weight(1f), Icons.Rounded.JoinInner, s.idle)
            SecondaryButton("Zusammenführen", { a.items.merge(s.checked) }, Modifier.weight(1f), enabled = s.idle)
        } else Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            PrimaryButton("Neuer Scan", a.items::newScan, Modifier.weight(1f), Icons.Rounded.Add, s.idle)
            SecondaryButton("Importieren", onImport, Modifier.weight(1f), Icons.AutoMirrored.Rounded.DriveFileMove, s.idle)
        }
    },
) {
    if (s.items.isEmpty()) Hint("Noch keine Objekte. Starte einen Scan oder importiere eine Datei (STL, OBJ, PLY, 3MF, XYZ).", Modifier.padding(vertical = 24.dp, horizontal = 4.dp))
    if (s.items.size > 1) Hint("Zwei oder mehr Objekte ankreuzen, um sie auszurichten oder zusammenzuführen.", Modifier.padding(start = 4.dp, bottom = 10.dp))
    Column(Modifier.verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(8.dp)) { s.items.forEach { key(it.id) { ItemRow(it, s, a) } } }
}

@Composable
private fun ItemRow(e: EditorItem, s: EditorState, a: EditorActions) {
    var menu by remember { mutableStateOf(false) }
    var rename by remember { mutableStateOf(false) }
    var delete by remember { mutableStateOf(false) }
    var colors by remember { mutableStateOf(false) }
    val i = e.item
    Column {
        ListRow({ a.items.activate(e.id); a.items.open(false) }, active = e.id == s.activeId) {
            if (s.items.size > 1) Checkbox(e.id in s.checked, { a.items.check(e.id, it) }, Modifier.semantics { contentDescription = "${i.name} ankreuzen" })
            Box(Modifier.size(36.dp).clip(CircleShape).background(ScanyColors.surfaceHighest), contentAlignment = Alignment.Center) {
                Icon(if (i.kind == ItemKind.SCAN) Icons.Rounded.Sensors else Icons.Rounded.ViewInAr, null, Modifier.size(20.dp), tint = if (i.color != 0) Color(i.color) else ScanyColors.textDim)
            }
            Spacer(Modifier.width(12.dp))
            Column(Modifier.weight(1f)) {
                Text(i.name, style = MaterialTheme.typography.titleSmall, maxLines = 1, overflow = TextOverflow.Ellipsis)
                Text(itemSummary(e), style = MaterialTheme.typography.bodySmall, color = if (e.unprocessed) ScanyColors.warn else ScanyColors.textDim, maxLines = 1, overflow = TextOverflow.Ellipsis)
            }
            IconTile(if (i.visible) Icons.Rounded.Visibility else Icons.Rounded.VisibilityOff, if (i.visible) "${i.name} ausblenden" else "${i.name} einblenden", { a.items.visible(e.id, !i.visible) }, tint = if (i.visible) ScanyColors.text else ScanyColors.textDim)
            Box {
                IconTile(Icons.Rounded.MoreVert, "Weitere Aktionen für ${i.name}", { menu = true })
                DropdownMenu(menu, { menu = false }) {
                    MenuItem("Umbenennen", Icons.Rounded.Edit) { menu = false; rename = true }
                    MenuItem("Farbe wählen", Icons.Rounded.Palette) { menu = false; colors = !colors }
                    MenuItem("Duplizieren", Icons.Rounded.ContentCopy, s.idle) { menu = false; a.items.duplicate(e.id) }
                    MenuItem("Löschen", Icons.Rounded.Delete, s.idle) { menu = false; delete = true }
                }
            }
        }
        if (colors) PillRow(Modifier.padding(top = 6.dp)) {
            Palette.forEach { c ->
                Box(Modifier.size(48.dp).clip(CircleShape).clickable(onClickLabel = "Farbe wählen") { a.items.color(e.id, c); colors = false }.padding(7.dp).clip(CircleShape).background(if (c == 0) ScanyColors.surfaceHighest else Color(c))
                    .border(if (i.color == c) 3.dp else 0.dp, if (i.color == c) ScanyColors.accent else Color.Transparent, CircleShape), contentAlignment = Alignment.Center) { if (c == 0) Icon(Icons.Rounded.FormatColorReset, "Keine Farbe", Modifier.size(18.dp)) }
            }
        }
    }
    if (rename) {
        var name by remember { mutableStateOf(i.name) }
        AlertDialog({ rename = false }, title = { Text("Umbenennen") }, text = { OutlinedTextField(name, { name = it }, singleLine = true, label = { Text("Name") }) },
            confirmButton = { TextButton({ a.items.rename(e.id, name); rename = false }, enabled = name.isNotBlank()) { Text("Speichern") } }, dismissButton = { TextButton({ rename = false }) { Text("Abbrechen") } })
    }
    if (delete) AlertDialog({ delete = false }, title = { Text("„${i.name}“ löschen?") }, text = { Text(if (e.hasFrames) "Das Modell und die Scan-Aufnahmen werden endgültig entfernt." else "Das Modell wird endgültig entfernt.") },
        confirmButton = { TextButton({ a.items.delete(e.id); delete = false }, colors = ButtonDefaults.textButtonColors(contentColor = ScanyColors.error)) { Text("Löschen") } }, dismissButton = { TextButton({ delete = false }) { Text("Abbrechen") } })
}

@Composable
internal fun MenuItem(text: String, icon: androidx.compose.ui.graphics.vector.ImageVector, enabled: Boolean = true, onClick: () -> Unit) =
    DropdownMenuItem({ Text(text) }, onClick, Modifier.heightIn(min = 48.dp), leadingIcon = { Icon(icon, null) }, enabled = enabled)

internal fun itemSummary(e: EditorItem): String {
    val i = e.item
    return when {
        e.unprocessed -> "Unverarbeitet"
        i.faces > 0 -> "${fmtCount(i.faces)} Dreiecke"
        i.points > 0 -> "Punktwolke, ${fmtCount(i.points)} Punkte"
        else -> if (i.kind == ItemKind.SCAN) "Scan" else "Modell"
    }
}
