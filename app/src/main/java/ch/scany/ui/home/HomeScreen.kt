package ch.scany.ui.home

import android.text.format.DateUtils
import android.text.format.Formatter
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.lazy.grid.GridCells
import androidx.compose.foundation.lazy.grid.GridItemSpan
import androidx.compose.foundation.lazy.grid.LazyVerticalGrid
import androidx.compose.foundation.lazy.grid.items
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.*
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.focus.FocusRequester
import androidx.compose.ui.focus.focusRequester
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.res.painterResource
import androidx.compose.ui.text.TextRange
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.input.KeyboardCapitalization
import androidx.compose.ui.text.input.TextFieldValue
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.lifecycle.compose.LifecycleStartEffect
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.lifecycle.viewmodel.compose.viewModel
import ch.scany.R
import ch.scany.data.Project
import ch.scany.scany
import ch.scany.ui.components.*
import ch.scany.ui.theme.ScanyColors
import ch.scany.usb.ConnectionState
import ch.scany.usb.PowerState
import ch.scany.usb.ScannerConnection
import ch.scany.usb.UsbPresence
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

class HomeActions(
    val open: (String) -> Unit = {}, val newScan: () -> Unit = {}, val scanInto: (String) -> Unit = {}, val import: () -> Unit = {},
    val create: (String) -> Unit = {}, val rename: (String, String) -> Unit = { _, _ -> }, val delete: (String) -> Unit = {},
    val settings: () -> Unit = {}, val help: () -> Unit = {}, val dismissPower: () -> Unit = {}, val errorShown: () -> Unit = {},
    val connection: ConnectionActions = ConnectionActions(),
)

@Composable
fun HomeScreen(onOpen: (String) -> Unit, onNewScan: (String?) -> Unit, onSettings: () -> Unit, onHelp: () -> Unit, vm: HomeViewModel = viewModel()) {
    val app = LocalContext.current.scany
    val ui by vm.ui.collectAsStateWithLifecycle()
    val connection by app.connection.state.collectAsStateWithLifecycle()
    val power by app.power.state.collectAsStateWithLifecycle()
    val usb by app.connection.presence.collectAsStateWithLifecycle()
    val prefs by app.settings.prefs.collectAsStateWithLifecycle()
    val camera = rememberCameraRequest { app.connection.connect() }
    // «*/*», weil Dateimanager für STL/3MF/PLY uneinheitliche Typen melden; die Endung wird beim Import geprüft
    val picker = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { it?.let(vm::import) }

    LifecycleStartEffect(vm) { vm.reload(); app.connection.refresh(); onStopOrDispose { } }
    LaunchedEffect(ui.openProject) { ui.openProject?.let { vm.opened(); onOpen(it) } }

    HomeScreenContent(ui, connection, power, showPowerHint = !prefs.powerHintDismissed, usb = usb, a = HomeActions(
        open = onOpen, newScan = { onNewScan(null) }, scanInto = { onNewScan(it) }, import = { picker.launch(arrayOf("*/*")) }, create = { vm.create(it) }, rename = { a, b -> vm.rename(a, b) }, delete = { vm.delete(it) },
        settings = onSettings, help = onHelp, dismissPower = { app.settings.update { it.copy(powerHintDismissed = true) } }, errorShown = { vm.errorShown() },
        connection = ConnectionActions(camera, app.connection::connect, onHelp) { ScannerConnection.restartApp(app) },
    ))
}

@Composable
fun HomeScreenContent(ui: HomeUiState, connection: ConnectionState, power: PowerState, showPowerHint: Boolean, a: HomeActions, usb: UsbPresence = UsbPresence()) {
    var naming by rememberSaveable { mutableStateOf(false) }
    var renameId by rememberSaveable { mutableStateOf<String?>(null) }
    var deleteId by rememberSaveable { mutableStateOf<String?>(null) }

    Box(Modifier.fillMaxSize().background(ScanyColors.bg)) {
        LazyVerticalGrid(
            GridCells.Adaptive(164.dp), Modifier.fillMaxSize(),
            contentPadding = WindowInsets.safeDrawing.asPaddingValues().let { p -> PaddingValues(16.dp, p.calculateTopPadding() + 4.dp, 16.dp, p.calculateBottomPadding() + 24.dp) },
            horizontalArrangement = Arrangement.spacedBy(12.dp), verticalArrangement = Arrangement.spacedBy(12.dp),
        ) {
            val full: androidx.compose.foundation.lazy.grid.LazyGridItemSpanScope.() -> GridItemSpan = { GridItemSpan(maxLineSpan) }
            item(span = full) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    // Das Vordergrundbild hat den Rand des adaptiven Symbols; hier wird er weggelassen
                    Box(Modifier.size(40.dp), contentAlignment = Alignment.Center) { Image(painterResource(R.drawable.ic_launcher_foreground), null, Modifier.requiredSize(80.dp)) }
                    Spacer(Modifier.width(8.dp))
                    Text("Scany", Modifier.weight(1f), style = MaterialTheme.typography.headlineMedium)
                    IconButton(a.help, Modifier.size(48.dp)) { Icon(Icons.AutoMirrored.Rounded.HelpOutline, "Anschluss und Strom") }
                    IconButton(a.settings, Modifier.size(48.dp)) { Icon(Icons.Rounded.Settings, "Einstellungen") }
                }
            }
            item(span = full) { StatusCard(connection, power, usb, a) }
            if (showPowerHint && !power.external && connection is ConnectionState.Connected) item(span = full) { PowerWarning(a.help, a.dismissPower) }
            item(span = full) {
                Row(Modifier.padding(top = 8.dp), verticalAlignment = Alignment.CenterVertically) {
                    Text("Projekte", Modifier.weight(1f), style = MaterialTheme.typography.titleLarge)
                    TextButton({ naming = true }, Modifier.heightIn(min = 48.dp)) { Icon(Icons.Rounded.Add, null, Modifier.size(20.dp)); Spacer(Modifier.width(6.dp)); Text("Neues Projekt") }
                }
            }
            if (ui.projects.isEmpty() && !ui.loading) item(span = full) { EmptyState() }
            items(ui.projects, key = { it.project.id }) { e -> ProjectCard(e, { a.open(e.project.id) }, { a.scanInto(e.project.id) }, { renameId = e.project.id }, { deleteId = e.project.id }) }
        }
        ui.busy?.let { BusyCard(it, Modifier.align(Alignment.BottomCenter).windowInsetsPadding(WindowInsets.safeDrawing).padding(16.dp).widthIn(max = 520.dp)) }
    }

    if (naming) NameDialog("Neues Projekt", "", "Erstellen", { naming = false }) { naming = false; a.create(it) }
    renameId?.let { id -> ui.projects.find { it.project.id == id }?.let { e -> NameDialog("Projekt umbenennen", e.project.name, "Speichern", { renameId = null }) { renameId = null; a.rename(id, it) } } }
    deleteId?.let { id -> ui.projects.find { it.project.id == id }?.let { e ->
        AlertDialog({ deleteId = null }, title = { Text("Projekt löschen?") }, text = { Text("«${e.project.name}» mit allen Scans und Modellen wird endgültig vom Handy gelöscht.") },
            confirmButton = { TextButton({ deleteId = null; a.delete(id) }) { Text("Löschen", color = ScanyColors.error) } }, dismissButton = { TextButton({ deleteId = null }) { Text("Abbrechen") } }, containerColor = ScanyColors.surfaceHigh)
    } }
    ui.error?.let { AlertDialog(a.errorShown, title = { Text("Das hat nicht geklappt") }, text = { Text(it) }, confirmButton = { TextButton(a.errorShown) { Text("OK") } }, containerColor = ScanyColors.surfaceHigh) }
}

@Composable
private fun StatusCard(c: ConnectionState, power: PowerState, usb: UsbPresence, a: HomeActions) {
    val t = describe(c, power, usb)
    Surface(Modifier.fillMaxWidth(), shape = MaterialTheme.shapes.extraLarge, color = ScanyColors.surface, border = BorderStroke(1.dp, if (c is ConnectionState.Connected) ScanyColors.accent.copy(alpha = .35f) else ScanyColors.outline.copy(alpha = .45f))) {
        BoxWithConstraints(Modifier.background(Brush.verticalGradient(listOf(t.color.copy(alpha = .10f), Color.Transparent)))) {
            val wide = maxWidth > 640.dp
            val info: @Composable (Modifier) -> Unit = { m ->
                Row(m) {
                    if (t.busy) Box(Modifier.size(52.dp), contentAlignment = Alignment.Center) { CircularProgressIndicator(Modifier.size(40.dp), color = t.color, strokeWidth = 4.dp) } else IconBadge(t.icon, t.color, size = 52)
                    Spacer(Modifier.width(14.dp))
                    Column(Modifier.weight(1f)) {
                        Text(t.title, style = MaterialTheme.typography.titleLarge)
                        Text(t.text, Modifier.padding(top = 2.dp), style = MaterialTheme.typography.bodyMedium, color = ScanyColors.textDim)
                        if (c is ConnectionState.Connected) Row(Modifier.padding(top = 10.dp), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                            StatusChip("Bereit", ScanyColors.ok)
                            if (power.external) StatusChip("Externer Strom", ScanyColors.ok, icon = Icons.Rounded.Power)
                            else StatusChip("Nur Akku" + if (power.level >= 0) " ${power.level} %" else "", ScanyColors.warn, icon = Icons.Rounded.BatteryAlert)
                        }
                    }
                }
            }
            val buttons: @Composable (Modifier) -> Unit = { m ->
                Column(m, verticalArrangement = Arrangement.spacedBy(10.dp)) {
                    if (t.action != ConnectionText.Action.NONE) PrimaryButton(t.action.label, { a.connection.run(t.action) }, Modifier.fillMaxWidth(), if (t.action == ConnectionText.Action.HELP) Icons.Rounded.Cable else null)
                    else PrimaryButton("Neuer Scan", a.newScan, Modifier.fillMaxWidth(), Icons.Rounded.ViewInAr, enabled = c is ConnectionState.Connected)
                    SecondaryButton("Datei importieren", a.import, Modifier.fillMaxWidth(), Icons.Rounded.FileOpen)
                }
            }
            if (wide) Row(Modifier.padding(20.dp), verticalAlignment = Alignment.CenterVertically) { info(Modifier.weight(1f)); Spacer(Modifier.width(20.dp)); buttons(Modifier.width(240.dp)) }
            else Column(Modifier.padding(20.dp)) { info(Modifier); Spacer(Modifier.height(18.dp)); buttons(Modifier) }
        }
    }
}

@Composable
private fun EmptyState() = Column(Modifier.fillMaxWidth().padding(vertical = 36.dp, horizontal = 24.dp), horizontalAlignment = Alignment.CenterHorizontally) {
    IconBadge(Icons.Rounded.FolderOpen, ScanyColors.textDim, size = 72)
    Spacer(Modifier.height(16.dp))
    Text("Noch keine Projekte", style = MaterialTheme.typography.titleMedium)
    Text("Scans und importierte Dateien (STL, OBJ, PLY, 3MF, XYZ) erscheinen hier.", Modifier.padding(top = 4.dp).widthIn(max = 320.dp), style = MaterialTheme.typography.bodyMedium, color = ScanyColors.textDim, textAlign = TextAlign.Center)
}

@Composable
private fun ProjectCard(e: ProjectEntry, open: () -> Unit, scan: () -> Unit, rename: () -> Unit, delete: () -> Unit) {
    val ctx = LocalContext.current
    var menu by remember { mutableStateOf(false) }
    Surface(open, Modifier.fillMaxWidth(), shape = MaterialTheme.shapes.large, color = ScanyColors.surface, border = BorderStroke(1.dp, ScanyColors.outline.copy(alpha = .4f))) {
        Column {
            Box(Modifier.fillMaxWidth().aspectRatio(4f / 3f).background(Brush.verticalGradient(listOf(ScanyColors.surfaceHighest, ScanyColors.surfaceHigh))), contentAlignment = Alignment.Center) {
                if (e.thumb != null) Image(e.thumb, null, Modifier.fillMaxSize(), contentScale = ContentScale.Crop)
                else Icon(Icons.Rounded.ViewInAr, null, Modifier.size(44.dp), tint = ScanyColors.outline)
                Box(Modifier.align(Alignment.TopEnd)) {
                    IconButton({ menu = true }, Modifier.size(48.dp)) { Icon(Icons.Rounded.MoreVert, "Aktionen für ${e.project.name}", tint = ScanyColors.text) }
                    DropdownMenu(menu, { menu = false }, containerColor = ScanyColors.surfaceHighest) {
                        DropdownMenuItem({ Text("Weiterer Scan") }, { menu = false; scan() }, leadingIcon = { Icon(Icons.Rounded.Add, null) })
                        DropdownMenuItem({ Text("Umbenennen") }, { menu = false; rename() }, leadingIcon = { Icon(Icons.Rounded.Edit, null) })
                        DropdownMenuItem({ Text("Löschen", color = ScanyColors.error) }, { menu = false; delete() }, leadingIcon = { Icon(Icons.Rounded.Delete, null, tint = ScanyColors.error) })
                    }
                }
            }
            Column(Modifier.padding(horizontal = 14.dp, vertical = 12.dp)) {
                    Text(e.project.name, style = MaterialTheme.typography.titleMedium, maxLines = 1, overflow = TextOverflow.Ellipsis)
                    Text(dateText(e.project.modified), style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim, maxLines = 1)
                    Text(countText(e.project) + "  ·  " + Formatter.formatShortFileSize(ctx, e.size), style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim, maxLines = 1, overflow = TextOverflow.Ellipsis)
            }
        }
    }
}

private fun countText(p: Project) = when (val n = p.items.size) { 0 -> "Leer"; 1 -> "1 Objekt"; else -> "$n Objekte" }
private fun dateText(t: Long): String {
    val time = SimpleDateFormat("HH:mm", Locale.GERMANY).format(Date(t))
    return when { DateUtils.isToday(t) -> "Heute, $time"; DateUtils.isToday(t + DateUtils.DAY_IN_MILLIS) -> "Gestern, $time"; else -> SimpleDateFormat("d. MMM yyyy", Locale.GERMANY).format(Date(t)) }
}

@Composable
private fun NameDialog(title: String, initial: String, confirm: String, onDismiss: () -> Unit, onOk: (String) -> Unit) {
    var v by remember { mutableStateOf(TextFieldValue(initial, TextRange(0, initial.length))) }
    val focus = remember { FocusRequester() }
    val ok = v.text.isNotBlank()
    AlertDialog(onDismiss, title = { Text(title) }, containerColor = ScanyColors.surfaceHigh,
        text = { OutlinedTextField(v, { v = it }, Modifier.fillMaxWidth().focusRequester(focus), label = { Text("Name") }, singleLine = true, shape = MaterialTheme.shapes.medium,
            keyboardOptions = KeyboardOptions(capitalization = KeyboardCapitalization.Sentences, imeAction = ImeAction.Done), keyboardActions = KeyboardActions(onDone = { if (ok) onOk(v.text) })) },
        confirmButton = { TextButton({ onOk(v.text) }, enabled = ok) { Text(confirm) } }, dismissButton = { TextButton(onDismiss) { Text("Abbrechen") } })
    LaunchedEffect(Unit) { runCatching { focus.requestFocus() } }
}
