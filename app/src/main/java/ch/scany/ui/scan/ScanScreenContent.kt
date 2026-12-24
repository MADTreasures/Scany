package ch.scany.ui.scan

import androidx.compose.animation.AnimatedVisibility
import androidx.compose.animation.fadeIn
import androidx.compose.animation.fadeOut
import androidx.compose.animation.slideInVertically
import androidx.compose.animation.slideOutVertically
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.*
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.*
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.unit.dp
import ch.scany.ui.components.*
import ch.scany.ui.theme.ScanyColors
import ch.scany.usb.ConnectionState
import kotlinx.coroutines.delay

/**
 * Zustandsloser Scan-Bildschirm. [viewer] zeichnet die 3D-Ansicht in den Hintergrund; ohne native Bibliothek
 * (Bildschirmtests) bleibt dort nur der dunkle Grund.
 */
@Composable
fun ScanScreenContent(
    s: ScanUiState, a: ScanActions, frames: PreviewFrames, modifier: Modifier = Modifier,
    initialPanel: Boolean = false, initialPreview: PreviewKind? = null, viewer: @Composable (Modifier) -> Unit = {},
) {
    var panel by rememberSaveable { mutableStateOf(initialPanel) }
    var large by rememberSaveable { mutableStateOf(initialPreview) }
    var confirm by rememberSaveable { mutableStateOf(false) }
    val leave = { if (s.recording) confirm = true else a.back() }
    androidx.activity.compose.BackHandler(enabled = panel || large != null || s.recording) { if (panel) panel = false else if (large != null) large = null else confirm = true }

    BoxWithConstraints(modifier.fillMaxSize().background(Brush.radialGradient(listOf(Color(0xFF17202B), ScanyColors.bg), radius = 1500f))) {
        viewer(Modifier.fillMaxSize())
        val landscape = maxWidth > maxHeight; val roomy = maxWidth > 920.dp
        Box(Modifier.fillMaxSize().windowInsetsPadding(WindowInsets.safeDrawing).padding(if (landscape) 12.dp else 10.dp)) {
            if (landscape) Landscape(s, a, frames, large, { large = it }, panel, { panel = it }, leave, roomy) else Portrait(s, a, frames, large, { large = it }, panel, { panel = it }, leave)
        }
    }

    if (confirm) AlertDialog(
        onDismissRequest = { confirm = false },
        title = { Text("Scan beenden?") },
        text = { Text("Du hast ${fmtCount(s.status.keyframes.toLong())} Aufnahmen. Fertigstellen speichert sie im Projekt, Verwerfen löscht sie endgültig.") },
        confirmButton = { TextButton({ confirm = false; a.finish() }, enabled = s.status.keyframes > 0) { Text("Fertigstellen") } },
        dismissButton = {
            Row {
                TextButton({ confirm = false; a.discard() }) { Text("Verwerfen", color = ScanyColors.error) }
                TextButton({ confirm = false }) { Text("Weiter scannen") }
            }
        },
        containerColor = ScanyColors.surfaceHigh,
    )
}

private val ScanPhase.live get() = this == ScanPhase.Preview || this == ScanPhase.Scanning || this == ScanPhase.Paused

@Composable
private fun BoxScope.Portrait(s: ScanUiState, a: ScanActions, frames: PreviewFrames, large: PreviewKind?, onLarge: (PreviewKind?) -> Unit, panel: Boolean, onPanel: (Boolean) -> Unit, leave: () -> Unit) {
    Column(Modifier.fillMaxSize()) {
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
            GlassIconButton(Icons.AutoMirrored.Rounded.ArrowBack, "Zurück", leave, size = 48.dp)
            PhaseChip(s.phase)
            Spacer(Modifier.weight(1f))
            PowerChip(s.power, a.help)
        }
        if (s.phase.live) {
            Spacer(Modifier.height(8.dp))
            StatsBar(s.status, s.recording, Modifier.fillMaxWidth())
            Spacer(Modifier.height(8.dp))
            Row(Modifier.weight(1f).fillMaxWidth()) {
                Column(Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    if (large != null) PreviewImage(large, frames.images.getValue(large), { onLarge(null) }, Modifier.fillMaxWidth(), large = true)
                    Previews(frames, large, onLarge, vertical = large == null)
                    scanWarnings(s).take(2).forEach { WarningPill(it) }
                }
                Spacer(Modifier.width(8.dp))
                DistanceBar(s.status, Modifier.align(Alignment.CenterVertically).fillMaxHeight(.82f).heightIn(max = 380.dp))
            }
        } else Spacer(Modifier.weight(1f))
        Bottom(s, a, panel, onPanel)
    }
    CenterOverlay(s, a, false, Modifier.align(Alignment.Center).padding(horizontal = 6.dp))
    Message(s, a, Modifier.align(Alignment.BottomCenter).padding(bottom = 230.dp))
    // Start/Pause bleibt unter dem Regler-Feld erreichbar
    SlidePanel(panel, Modifier.align(Alignment.BottomCenter).padding(bottom = 124.dp)) {
        ControlsPanel(s.controls, a.setControl, a.resetControls, { onPanel(false) }, Modifier.fillMaxWidth().heightIn(max = 440.dp))
    }
}

@Composable
private fun Bottom(s: ScanUiState, a: ScanActions, panel: Boolean, onPanel: (Boolean) -> Unit) {
    guidance(s)?.let { GuidanceBanner(it, Modifier.fillMaxWidth()); Spacer(Modifier.height(14.dp)) }
    Row(Modifier.fillMaxWidth().padding(bottom = 6.dp), horizontalArrangement = Arrangement.SpaceBetween, verticalAlignment = Alignment.CenterVertically) {
        RoundAction(Icons.Rounded.Tune, "Regler", { onPanel(!panel) }, active = panel, enabled = s.phase.live)
        RoundAction(Icons.Rounded.Replay, "Rückgängig", a.rewind, enabled = s.recording && s.phase.live && s.status.keyframes > 0)
        RecordButton(s.phase, s.phase.live, a.toggle)
        RoundAction(Icons.Rounded.Check, "Fertig", a.finish, active = s.phase == ScanPhase.Paused, enabled = canFinish(s))
        FollowAction(s, a)
    }
}

@Composable
private fun FollowAction(s: ScanUiState, a: ScanActions) =
    RoundAction(if (s.follow) Icons.Rounded.GpsFixed else Icons.Rounded.GpsNotFixed, if (s.follow) "Folgt" else "Frei", { a.setFollow(!s.follow) }, active = s.follow, enabled = s.phase.live)

private fun canFinish(s: ScanUiState) = s.recording && s.status.keyframes > 0 && s.phase != ScanPhase.Finishing

@Composable
private fun BoxScope.Landscape(s: ScanUiState, a: ScanActions, frames: PreviewFrames, large: PreviewKind?, onLarge: (PreviewKind?) -> Unit, panel: Boolean, onPanel: (Boolean) -> Unit, leave: () -> Unit, roomy: Boolean) {
    Row(Modifier.fillMaxSize(), horizontalArrangement = Arrangement.spacedBy(12.dp)) {
        Column(Modifier.weight(1f).fillMaxHeight()) {
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
                GlassIconButton(Icons.AutoMirrored.Rounded.ArrowBack, "Zurück", leave, size = 48.dp)
                PhaseChip(s.phase)
                if (s.phase.live) StatsBar(s.status, s.recording, Modifier.weight(1f, fill = false), wide = true, showSize = roomy)
                if (!s.phase.live) Spacer(Modifier.weight(1f))
                PowerChip(s.power, a.help)
            }
            if (s.phase.live) Row(Modifier.weight(1f).padding(top = 10.dp), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                Previews(frames, large, onLarge, vertical = true)
                Column(Modifier.weight(1f).fillMaxHeight(), horizontalAlignment = Alignment.Start) {
                    if (large != null) PreviewImage(large, frames.images.getValue(large), { onLarge(null) }, Modifier.weight(1f, fill = false).widthIn(max = 340.dp), large = true)
                    scanWarnings(s).take(2).forEach { WarningPill(it, Modifier.padding(top = if (large != null) 6.dp else 0.dp, bottom = 6.dp)) }
                    if (large == null) Spacer(Modifier.weight(1f))
                    guidance(s)?.let { GuidanceBanner(it, Modifier.align(Alignment.CenterHorizontally).padding(top = 6.dp).widthIn(max = 520.dp)) }
                }
                DistanceBar(s.status, Modifier.fillMaxHeight())
            }
        }
        Row(Modifier.fillMaxHeight(), verticalAlignment = Alignment.CenterVertically) {
            Column(Modifier.fillMaxHeight(), verticalArrangement = Arrangement.SpaceEvenly, horizontalAlignment = Alignment.CenterHorizontally) {
                RoundAction(Icons.Rounded.Tune, "Regler", { onPanel(!panel) }, active = panel, enabled = s.phase.live)
                FollowAction(s, a)
                RoundAction(Icons.Rounded.Replay, "Rückgängig", a.rewind, enabled = s.recording && s.phase.live && s.status.keyframes > 0)
            }
            Spacer(Modifier.width(6.dp))
            Column(Modifier.fillMaxHeight(), verticalArrangement = Arrangement.Center, horizontalAlignment = Alignment.CenterHorizontally) {
                RecordButton(s.phase, s.phase.live, a.toggle)
                Spacer(Modifier.height(22.dp))
                RoundAction(Icons.Rounded.Check, "Fertig", a.finish, active = s.phase == ScanPhase.Paused, enabled = canFinish(s))
            }
        }
    }
    CenterOverlay(s, a, true, Modifier.align(Alignment.Center).padding(top = 60.dp, end = 170.dp))
    Message(s, a, Modifier.align(Alignment.BottomCenter).padding(bottom = 84.dp))
    SlidePanel(panel, Modifier.align(Alignment.CenterEnd).padding(end = 166.dp)) {
        ControlsPanel(s.controls, a.setControl, a.resetControls, { onPanel(false) }, Modifier.width(380.dp).fillMaxHeight())
    }
}

@Composable
private fun SlidePanel(visible: Boolean, modifier: Modifier, content: @Composable () -> Unit) =
    AnimatedVisibility(visible, modifier, enter = fadeIn() + slideInVertically { it / 3 }, exit = fadeOut() + slideOutVertically { it / 3 }) { content() }

@Composable
private fun Previews(frames: PreviewFrames, large: PreviewKind?, onLarge: (PreviewKind?) -> Unit, vertical: Boolean) {
    val items: @Composable () -> Unit = {
        PreviewKind.entries.filter { it != large }.forEach { k -> PreviewImage(k, frames.images.getValue(k), { onLarge(k) }, Modifier.width(112.dp)) }
    }
    if (vertical) Column(verticalArrangement = Arrangement.spacedBy(8.dp)) { items() } else Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) { items() }
}

@Composable
private fun CenterOverlay(s: ScanUiState, a: ScanActions, flat: Boolean, modifier: Modifier) {
    val act = ConnectionActions(a.requestCamera, a.connect, a.help, a.restartApp)
    val finish = a.finish.takeIf { s.recording && s.status.keyframes > 0 }
    val fault = s.phase == ScanPhase.Error && s.connection !is ConnectionState.Error
    val text = when (s.phase) {
        ScanPhase.NoScanner, ScanPhase.DeviceLost -> describe(if (s.connection is ConnectionState.Connected) ConnectionState.Lost(s.connection.info.model, s.recording, 15) else s.connection, s.power, s.usb)
        ScanPhase.Connecting -> when {
            s.recording -> ConnectionText("Verbindung wird wiederhergestellt …", "Der Scan bleibt erhalten und geht gleich weiter.", Icons.Rounded.Usb, ScanyColors.info, busy = true)
            s.connection is ConnectionState.Connected -> ConnectionText("Kameras werden gestartet …", "Scanner ruhig halten und das USB-Kabel nicht bewegen.", Icons.Rounded.Videocam, ScanyColors.info, busy = true)
            else -> describe(s.connection, s.power, s.usb)
        }
        ScanPhase.Error -> if (fault) ConnectionText("Der Scanner meldet einen Fehler", s.fault ?: s.status.error.ifEmpty { "Unbekannter Fehler." }, Icons.Rounded.ErrorOutline, ScanyColors.error) else describe(s.connection, s.power, s.usb)
        ScanPhase.Finishing -> ConnectionText("Scan wird gespeichert …", "Aufnahmen werden abgeschlossen. Danach öffnet sich die Bearbeitung.", Icons.Rounded.Save, ScanyColors.accent, busy = true)
        else -> return
    }
    ConnectionOverlay(text, act, modifier, flat, finish.takeIf { s.phase != ScanPhase.Finishing && s.phase != ScanPhase.Connecting }, a.restartPreview.takeIf { fault })
}

@Composable
private fun Message(s: ScanUiState, a: ScanActions, modifier: Modifier) {
    val m = s.message ?: return
    LaunchedEffect(m) { delay(3200); a.messageShown() }
    GlassPanel(modifier, radius = 14.dp) { Text(m, Modifier.padding(horizontal = 16.dp, vertical = 10.dp), style = MaterialTheme.typography.bodyMedium) }
}
