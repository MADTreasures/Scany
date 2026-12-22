package ch.scany.ui.editor

import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.relocation.BringIntoViewRequester
import androidx.compose.foundation.relocation.bringIntoViewRequester
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.ArrowBack
import androidx.compose.material.icons.automirrored.rounded.ArrowForward
import androidx.compose.material.icons.automirrored.rounded.DriveFileMove
import androidx.compose.material.icons.automirrored.rounded.Redo
import androidx.compose.material.icons.automirrored.rounded.Undo
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.layout.onGloballyPositioned
import androidx.compose.ui.layout.positionInRoot
import androidx.compose.ui.layout.onSizeChanged
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.selected
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import ch.scany.data.ItemKind
import ch.scany.ui.components.*
import ch.scany.ui.editor.overlays.*
import ch.scany.ui.editor.panels.*
import ch.scany.ui.theme.ScanyColors

/** Zustandslose Oberfläche des Editors. [viewer] füllt die Bühne (im Test ein Platzhalter ohne nativen Kern). */
@Composable
fun EditorContent(
    s: EditorState, a: EditorActions, labels: () -> List<ScreenLabel> = { emptyList() }, stroke: () -> Stroke2D? = { null }, snackbar: SnackbarHostState = remember { SnackbarHostState() },
    onImport: () -> Unit = {}, viewer: @Composable (Modifier) -> Unit,
) = CompositionLocalProvider(LocalContentColor provides ScanyColors.text) {
    BoxWithConstraints(Modifier.fillMaxSize().background(ScanyColors.bg)) {
        val full = maxWidth
        val wide = maxWidth > maxHeight && maxWidth >= 600.dp
        val low = maxHeight < 480.dp
        if (wide) Row(Modifier.fillMaxSize()) {
            Stage(s, a, labels, stroke, snackbar, onImport, viewer, Modifier.weight(1f), wide = true, low = low)
            if (s.items.isNotEmpty() || s.loading) SidePanel(s, a, Modifier.width(if (full < 900.dp) 384.dp else 460.dp))
        } else {
            val sheetMax = maxHeight * .34f
            val short = maxHeight < 800.dp // kompakte Handys: Ansichtstasten nebeneinander, sonst ragen sie über die Bühne hinaus
            Column(Modifier.fillMaxSize()) {
                Stage(s, a, labels, stroke, snackbar, onImport, viewer, Modifier.weight(1f), wide = false, low = short)
                if (s.items.isNotEmpty() || s.loading) BottomPanel(s, a, sheetMax)
            }
        }
        val modal = s.itemsOpen || s.exportOpen
        if (s.itemsOpen) ItemsPanel(s, a, wide, onImport)
        if (s.exportOpen) ExportDialog(s, a, wide)
        // Meldungen müssen auch über eingeblendeten Blättern sichtbar sein
        if (modal) Messages(snackbar, Modifier.align(Alignment.TopCenter).windowInsetsPadding(WindowInsets.safeDrawing).padding(10.dp))
    }
}

// ---- Bühne --------------------------------------------------------------------------------------

@Composable
private fun Stage(s: EditorState, a: EditorActions, labels: () -> List<ScreenLabel>, stroke: () -> Stroke2D?, snackbar: SnackbarHostState, onImport: () -> Unit, viewer: @Composable (Modifier) -> Unit, modifier: Modifier, wide: Boolean, low: Boolean) = Box(modifier) {
    viewer(Modifier.fillMaxSize().onSizeChanged { a.stageChanged() })
    LabelScope(labels) { a.label(it) }
    StrokeScope(stroke)
    val insets = if (wide) WindowInsets.safeDrawing.only(WindowInsetsSides.Top + WindowInsetsSides.Start + WindowInsetsSides.Bottom) else WindowInsets.safeDrawing.only(WindowInsetsSides.Top + WindowInsetsSides.Horizontal)
    val legend = s.mode == Mode.COMPARE && s.compare.stats != null && s.align == null
    Box(Modifier.fillMaxSize().windowInsetsPadding(insets).padding(10.dp)) {
        Column(Modifier.fillMaxWidth(), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            // Die 3D-Ansicht zentriert unterhalb der Leiste
            Box(Modifier.onGloballyPositioned { a.covered((it.positionInRoot().y + it.size.height).toInt()) }) { TopBar(s, a) }
            Row(Modifier.fillMaxWidth()) {
                Box(Modifier.weight(1f)) { if (legend) HeatLegend(s.compare.range, height = if (low) 104.dp else 140.dp) }
                ViewControls(s, a, horizontal = low)
            }
        }
        if (s.items.isEmpty() && !s.loading) EmptyProject(s, a, onImport, Modifier.align(Alignment.Center))
        Column(Modifier.align(Alignment.BottomCenter).fillMaxWidth(), horizontalAlignment = Alignment.CenterHorizontally, verticalArrangement = Arrangement.spacedBy(8.dp)) {
            val strip = s.view.clip && s.info != null && s.tool != Tool.CUT && s.tool != Tool.M_SECTION && s.cad.role == null
            if (!strip && s.busy == null && s.cad.role == null) s.active?.let { InfoOverlay(it, Modifier.align(if (legend) Alignment.End else Alignment.Start)) }
            if (!s.itemsOpen && !s.exportOpen) Messages(snackbar)
            s.cad.role?.let { r -> PromptBanner(r.text, { a.cad.pick(null) }) }
            if (strip) ClipStrip(s, a)
            if (!s.exportOpen) s.busy?.let { BusyCard(it, Modifier.widthIn(max = 520.dp)) }
        }
    }
}

@Composable
private fun Messages(host: SnackbarHostState, modifier: Modifier = Modifier) = SnackbarHost(host, modifier) {
    Snackbar(it, shape = RoundedCornerShape(16.dp), containerColor = ScanyColors.surfaceHighest, contentColor = ScanyColors.text, dismissActionContentColor = ScanyColors.textDim)
}

@Composable private fun LabelScope(labels: () -> List<ScreenLabel>, onClick: (String) -> Unit) = LabelLayer(labels(), onClick)
@Composable private fun StrokeScope(stroke: () -> Stroke2D?) { stroke()?.let { StrokeLayer(it) } }

@Composable
private fun EmptyProject(s: EditorState, a: EditorActions, onImport: () -> Unit, modifier: Modifier) = Panel(modifier.widthIn(max = 380.dp).padding(16.dp)) {
    Text("Noch nichts gescannt", style = MaterialTheme.typography.titleLarge)
    Hint("Starte einen Scan oder importiere ein vorhandenes Modell (STL, OBJ, PLY, 3MF, XYZ).", Modifier.padding(top = 8.dp, bottom = 16.dp))
    PrimaryButton("Neuer Scan", a.items::newScan, Modifier.fillMaxWidth(), Icons.Rounded.Add, s.idle)
    Spacer(Modifier.height(8.dp))
    SecondaryButton("Datei importieren", onImport, Modifier.fillMaxWidth(), Icons.AutoMirrored.Rounded.DriveFileMove, s.idle)
}

@Composable
private fun TopBar(s: EditorState, a: EditorActions) = Glass(Modifier.fillMaxWidth()) {
    Row(Modifier.heightIn(min = 56.dp).padding(horizontal = 4.dp), verticalAlignment = Alignment.CenterVertically) {
        IconTile(Icons.AutoMirrored.Rounded.ArrowBack, "Zurück zu den Projekten", a::back)
        Column(Modifier.weight(1f).padding(horizontal = 4.dp)) {
            Text(s.projectName, style = MaterialTheme.typography.titleMedium, maxLines = 1, overflow = TextOverflow.Ellipsis)
            s.active?.let { Text(it.item.name, style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim, maxLines = 1, overflow = TextOverflow.Ellipsis) }
        }
        val i = s.info
        StepTile(Icons.AutoMirrored.Rounded.Undo, "Rückgängig", i?.undoName.orEmpty(), i?.canUndo == true && s.idle, a::undo)
        // Wiederholen nur zeigen, wenn es etwas zu wiederholen gibt: mehr Platz für den Projektnamen
        if (i?.canRedo == true) StepTile(Icons.AutoMirrored.Rounded.Redo, "Wiederholen", s.redo.lastOrNull().orEmpty(), s.idle, a::redo)
        Box {
            IconTile(Icons.Rounded.Inventory2, "Objekte, ${s.items.size} im Projekt", { a.items.open(true) })
            if (s.items.size > 1) Box(Modifier.align(Alignment.TopEnd).padding(5.dp).size(17.dp).clip(CircleShape).background(ScanyColors.accent), contentAlignment = Alignment.Center) { Text("${s.items.size}", fontSize = 10.sp, lineHeight = 10.sp, color = ScanyColors.onAccent) }
        }
        IconTile(Icons.Rounded.IosShare, "Exportieren und teilen", { a.export.open(null) }, enabled = s.info != null && s.idle)
    }
}

/** Rückgängig/Wiederholen mit dem Namen des Schritts darunter. */
@Composable
private fun StepTile(icon: ImageVector, action: String, name: String, enabled: Boolean, onClick: () -> Unit) =
    Column(
        Modifier.width(56.dp).heightIn(min = 48.dp).clip(RoundedCornerShape(14.dp)).clickable(enabled = enabled, role = Role.Button, onClick = onClick).semantics { contentDescription = if (name.isEmpty()) action else "$action: $name" },
        horizontalAlignment = Alignment.CenterHorizontally, verticalArrangement = Arrangement.Center,
    ) {
            Icon(icon, null, Modifier.size(22.dp), tint = if (enabled) ScanyColors.text else ScanyColors.textDim.copy(alpha = .35f))
        if (enabled && name.isNotEmpty()) Text(name, Modifier.padding(horizontal = 2.dp), fontSize = 9.5.sp, lineHeight = 11.sp, color = ScanyColors.textDim, maxLines = 1, overflow = TextOverflow.Ellipsis)
    }

// ---- Werkzeugbereich ----------------------------------------------------------------------------

@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun BottomPanel(s: EditorState, a: EditorActions, sheetMax: Dp) =
    Surface(Modifier.fillMaxWidth(), shape = RoundedCornerShape(topStart = 24.dp, topEnd = 24.dp), color = ScanyColors.surface, shadowElevation = 16.dp) {
        Column(Modifier.windowInsetsPadding(WindowInsets.safeDrawing.only(WindowInsetsSides.Bottom + WindowInsetsSides.Horizontal))) {
            val title = sheetTitle(s)
            if (title != null) {
                SheetHeader(title, s, a, collapsible = true)
                if (s.panelOpen) {
                    // Je Werkzeug eigener Rollzustand, damit jedes Blatt oben beginnt
                    key(s.tool, s.align == null, s.cad.selected) {
                        Column(Modifier.fillMaxWidth().heightIn(max = sheetMax).verticalScroll(rememberScrollState()).padding(start = 16.dp, end = 16.dp, bottom = 14.dp)) { SheetContent(s, a) }
                    }
                    HorizontalDivider(color = ScanyColors.outline.copy(alpha = .35f))
                }
            } else Spacer(Modifier.height(6.dp))
            // Beim Tippen zählt der Platz für Eingabefeld und Modell
            if (s.align == null && !WindowInsets.isImeVisible) { ToolRow(s, a); ModeTabs(s, a) }
        }
    }

/** Querformat: Betriebsarten als Leiste am Rand, daneben Werkzeuge und Einstellungen. */
@Composable
private fun SidePanel(s: EditorState, a: EditorActions, modifier: Modifier) =
    Surface(modifier.fillMaxHeight(), color = ScanyColors.surface) {
        Row(Modifier.windowInsetsPadding(WindowInsets.safeDrawing.only(WindowInsetsSides.Vertical + WindowInsetsSides.End))) {
            if (s.align == null) {
                Column(Modifier.width(76.dp).fillMaxHeight().background(ScanyColors.bg.copy(alpha = .45f)).verticalScroll(rememberScrollState()).padding(vertical = 6.dp), horizontalAlignment = Alignment.CenterHorizontally, verticalArrangement = Arrangement.spacedBy(4.dp)) {
                    Mode.entries.forEach { m -> ModeTab(m, m == s.mode, s.idle || m == s.mode, { a.mode(m) }, Modifier.width(72.dp)) }
                }
            }
            Column(Modifier.weight(1f)) {
                if (s.align == null) { ToolRow(s, a); HorizontalDivider(color = ScanyColors.outline.copy(alpha = .35f)) }
                val title = sheetTitle(s)
                if (title != null) {
                    SheetHeader(title, s, a, collapsible = false)
                    key(s.tool, s.align == null, s.cad.selected) { Column(Modifier.weight(1f).fillMaxWidth().verticalScroll(rememberScrollState()).padding(start = 16.dp, end = 16.dp, bottom = 14.dp)) { SheetContent(s, a) } }
                } else Hint("Werkzeug wählen, um die Einstellungen zu sehen.", Modifier.padding(16.dp))
            }
        }
    }

private fun needsMesh(s: EditorState) = s.mode != Mode.PROCESS && !s.hasMesh && !(s.mode == Mode.EDIT && s.tool == Tool.BASE && s.hasCloud)

private fun sheetTitle(s: EditorState): String? = when {
    s.loading || s.active == null -> null
    s.align != null -> "Ausrichten"
    needsMesh(s) -> s.mode.label
    s.tool == Tool.ONE_TAP && s.active?.unprocessed == true -> "Scan verarbeiten"
    s.tool == Tool.CAD_FEATURES && s.cad.selected >= 0 -> "Merkmal bearbeiten"
    else -> when (s.tool) {
        null -> null
        Tool.ONE_TAP -> "Ein-Klick-Verarbeitung"; Tool.CUT -> "Mit Ebene schneiden"; Tool.HOLES -> "Löcher schliessen"; Tool.CLOUD -> "Punktwolke optimieren"; Tool.CAD_DETECT -> "Geometrie erkennen"; Tool.CAD_CORRECT -> "Automatisch korrigieren"
        Tool.CAD_ADD -> "Neue Form"; Tool.CAD_FIT -> "Auswahl als Form"; Tool.CAD_STEP -> "STEP-Export"; Tool.P_CHECK -> "Druckprüfung"; Tool.P_EXPORT -> "Zum Slicer"; Tool.BASE -> "Boden entfernen"; Tool.ISLANDS -> "Inseln entfernen"; Tool.SPIKES -> "Stacheln entfernen"
        Tool.M_SECTION -> "Schnitt messen"; Tool.CMP_MAP -> "Abweichung zum Original"; Tool.CMP_OVERLAY -> "Original überlagert"; Tool.CMP_SPLIT -> "Geteilte Ansicht"
        else -> s.tool.label
    }
}

@Composable
private fun SheetHeader(title: String, s: EditorState, a: EditorActions, collapsible: Boolean) =
    Row(
        Modifier.fillMaxWidth().then(if (collapsible) Modifier.clickable(onClickLabel = if (s.panelOpen) "Einklappen" else "Ausklappen") { a.panel(!s.panelOpen) } else Modifier).heightIn(min = 52.dp).padding(start = 4.dp, end = 6.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        val f = if (s.align == null && s.tool == Tool.CAD_FEATURES && s.hasMesh) s.cad.find(s.cad.selected) else null
        if (f != null) FeatureHeader(s.cad, f, a) else Text(title, Modifier.weight(1f).padding(start = 14.dp), style = MaterialTheme.typography.titleMedium)
        if (s.align != null) TextButton(a.align::close) { Text("Fertig") }
        if (collapsible) IconTile(if (s.panelOpen) Icons.Rounded.KeyboardArrowDown else Icons.Rounded.KeyboardArrowUp, if (s.panelOpen) "Einklappen" else "Ausklappen", { a.panel(!s.panelOpen) }, tint = ScanyColors.textDim)
    }

@Composable
private fun SheetContent(s: EditorState, a: EditorActions) {
    val t = s.tool
    val al = s.align
    when {
        al != null -> AlignPanel(s, a, al)
        needsMesh(s) -> PanelColumn {
            Note(if (s.active?.unprocessed == true) "Dieser Scan ist noch nicht verarbeitet. Danach stehen hier alle Werkzeuge bereit." else "Dafür wird ein Netz benötigt.")
            PrimaryButton(if (s.active?.unprocessed == true) "Scan verarbeiten" else "Netz erzeugen", { a.mode(Mode.PROCESS); if (s.hasCloud) a.tool(Tool.MESH) }, Modifier.fillMaxWidth(), Icons.AutoMirrored.Rounded.ArrowForward, s.idle)
        }
        t == null -> Unit
        else -> when (s.mode) {
            Mode.PROCESS -> ProcessPanel(s, a, t)
            Mode.EDIT -> EditPanel(s, a, t)
            Mode.CAD -> CadPanel(s, a, t)
            Mode.MEASURE -> MeasurePanel(s, a, t)
            Mode.COMPARE -> ComparePanel(s, a, t)
            Mode.PRINT -> PrintPanel(s, a, t)
        }
    }
}

internal fun toolEnabled(s: EditorState, t: Tool): Boolean {
    val e = s.active ?: return false
    val i = s.info
    return when (t) {
        Tool.ONE_TAP -> e.hasFrames || s.hasCloud || e.unprocessed
        Tool.FUSE -> e.hasFrames
        Tool.CLOUD, Tool.MESH -> s.hasCloud
        Tool.TEXTURE -> s.hasMesh
        Tool.COLOR -> i?.hasColor == true || i?.hasTexture == true
        Tool.BASE -> s.hasMesh || s.hasCloud
        Tool.CAD_FEATURES, Tool.CAD_CORRECT -> s.hasMesh && s.cad.analyzed
        Tool.CMP_MAP, Tool.CMP_OVERLAY, Tool.CMP_SPLIT -> s.hasMesh && i?.hasOriginal == true
        else -> s.hasMesh
    }
}

@Composable
private fun ToolRow(s: EditorState, a: EditorActions) =
    Row(Modifier.fillMaxWidth().horizontalScroll(rememberScrollState()).padding(horizontal = 8.dp, vertical = 6.dp), horizontalArrangement = Arrangement.spacedBy(2.dp)) {
        val scan = s.active?.item?.kind == ItemKind.SCAN
        Tool.of(s.mode).forEach { t ->
            if (t == Tool.FUSE && !scan) return@forEach
            val step = if (s.mode == Mode.PROCESS && scan) listOf(Tool.FUSE, Tool.CLOUD, Tool.MESH, Tool.MESH_OPT, Tool.TEXTURE).indexOf(t) + 1 else 0
            val done = when (t) { Tool.FUSE -> s.hasCloud; Tool.CLOUD, Tool.MESH -> s.hasMesh; Tool.TEXTURE -> s.info?.hasTexture == true; else -> false }
            val view = remember { BringIntoViewRequester() }
            if (s.tool == t) LaunchedEffect(t) { view.bringIntoView() }
            Box(Modifier.bringIntoViewRequester(view)) { ToolTile(t.icon, t.label, { a.tool(t) }, s.tool == t, s.idle && toolEnabled(s, t), step, done) }
        }
    }

@Composable
private fun ModeTabs(s: EditorState, a: EditorActions) = BoxWithConstraints(Modifier.fillMaxWidth()) {
    val width = maxWidth
    Row(Modifier.horizontalScroll(rememberScrollState()).widthIn(min = width).padding(horizontal = 4.dp, vertical = 3.dp), horizontalArrangement = Arrangement.SpaceBetween) {
        Mode.entries.forEach { m ->
            val view = remember { BringIntoViewRequester() }
            if (m == s.mode) LaunchedEffect(m) { view.bringIntoView() }
            ModeTab(m, m == s.mode, s.idle || m == s.mode, { a.mode(m) }, Modifier.bringIntoViewRequester(view))
        }
    }
}
