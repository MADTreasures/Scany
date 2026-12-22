package ch.scany.ui.scan

import androidx.compose.animation.animateColorAsState
import androidx.compose.animation.core.RepeatMode
import androidx.compose.animation.core.animateFloat
import androidx.compose.animation.core.animateFloatAsState
import androidx.compose.animation.core.infiniteRepeatable
import androidx.compose.animation.core.rememberInfiniteTransition
import androidx.compose.animation.core.tween
import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.rounded.*
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.draw.clip
import androidx.compose.ui.draw.drawBehind
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.selected
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.semantics.stateDescription
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.IntOffset
import androidx.compose.ui.unit.IntSize
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import ch.scany.ui.components.*
import ch.scany.ui.theme.NumberStyle
import ch.scany.ui.theme.ScanyColors
import ch.scany.usb.PowerState
import ch.scany.usb.ScanStatus
import ch.scany.usb.ScannerControl
import kotlin.math.exp
import kotlin.math.ln
import kotlin.math.roundToInt

private val Glass = Color(0xD9121820)
private val GlassLine = Color(0x59516274)
/** Farbe für «zu weit» – bewusst anders als «zu nah», damit die Richtung auf einen Blick klar ist. */
private val Far = Color(0xFF4C8DFF)

internal fun Tone.color() = when (this) { Tone.Neutral -> ScanyColors.info; Tone.Good -> ScanyColors.ok; Tone.Warn -> ScanyColors.warn; Tone.Bad -> ScanyColors.error }

@Composable
internal fun GlassPanel(modifier: Modifier = Modifier, radius: Dp = 18.dp, content: @Composable BoxScope.() -> Unit) =
    Box(modifier.clip(RoundedCornerShape(radius)).background(Glass).border(1.dp, GlassLine, RoundedCornerShape(radius)), content = content)

@Composable
internal fun GlassIconButton(icon: ImageVector, label: String, onClick: () -> Unit, modifier: Modifier = Modifier, active: Boolean = false, enabled: Boolean = true, size: Dp = 52.dp) =
    Box(
        modifier.size(size).alpha(if (enabled) 1f else .45f).clip(CircleShape).background(if (active) ScanyColors.accentDim else Glass)
            .border(1.dp, if (active) ScanyColors.accent.copy(alpha = .6f) else GlassLine, CircleShape)
            .clickable(enabled = enabled, role = Role.Button, onClickLabel = label, onClick = onClick).semantics { contentDescription = label; selected = active },
        contentAlignment = Alignment.Center,
    ) { Icon(icon, null, Modifier.size(24.dp), tint = if (active) ScanyColors.accent else ScanyColors.text) }

/** Runde Taste mit Beschriftung darunter. */
@Composable
internal fun RoundAction(icon: ImageVector, label: String, onClick: () -> Unit, modifier: Modifier = Modifier, active: Boolean = false, enabled: Boolean = true) =
    Column(modifier.width(64.dp), horizontalAlignment = Alignment.CenterHorizontally) {
        GlassIconButton(icon, label, onClick, active = active, enabled = enabled)
        Spacer(Modifier.height(4.dp))
        Text(label, fontSize = 12.sp, lineHeight = 14.sp, letterSpacing = 0.sp, maxLines = 1, softWrap = false, overflow = TextOverflow.Visible, color = if (enabled) ScanyColors.text else ScanyColors.textDim)
    }

@Composable
internal fun RecordButton(phase: ScanPhase, enabled: Boolean, onClick: () -> Unit, modifier: Modifier = Modifier) {
    val scanning = phase == ScanPhase.Scanning
    val label = when (phase) { ScanPhase.Scanning -> "Pause"; ScanPhase.Paused, ScanPhase.DeviceLost -> "Weiter"; else -> "Start" }
    val ring by animateColorAsState(when { !enabled -> ScanyColors.outline; scanning -> ScanyColors.error; else -> ScanyColors.accent }, label = "ring")
    Column(modifier, horizontalAlignment = Alignment.CenterHorizontally) {
        Box(
            Modifier.size(84.dp).clip(CircleShape).background(Glass).border(3.dp, ring, CircleShape)
                .clickable(enabled = enabled, role = Role.Button, onClickLabel = label, onClick = onClick).semantics { contentDescription = "Scan: $label" }.padding(9.dp),
            contentAlignment = Alignment.Center,
        ) {
            Box(Modifier.fillMaxSize().clip(CircleShape).background(when { !enabled -> ScanyColors.surfaceHighest; scanning -> ScanyColors.text; else -> ScanyColors.accent }), contentAlignment = Alignment.Center) {
                Icon(if (scanning) Icons.Rounded.Pause else Icons.Rounded.PlayArrow, null, Modifier.size(38.dp),
                    tint = when { !enabled -> ScanyColors.textDim; scanning -> ScanyColors.bg; else -> ScanyColors.onAccent })
            }
        }
        Spacer(Modifier.height(4.dp))
        Text(label, style = MaterialTheme.typography.labelLarge, color = if (enabled) ScanyColors.text else ScanyColors.textDim)
    }
}

@Composable
internal fun PhaseChip(phase: ScanPhase, modifier: Modifier = Modifier) {
    val (text, color) = when (phase) {
        ScanPhase.NoScanner -> "Kein Scanner" to ScanyColors.textDim
        ScanPhase.Connecting -> "Verbindet" to ScanyColors.info
        ScanPhase.Preview -> "Vorschau" to ScanyColors.info
        ScanPhase.Scanning -> "Aufnahme" to ScanyColors.error
        ScanPhase.Paused -> "Pausiert" to ScanyColors.warn
        ScanPhase.DeviceLost -> "Getrennt" to ScanyColors.warn
        ScanPhase.Finishing -> "Speichert" to ScanyColors.accent
        ScanPhase.Error -> "Fehler" to ScanyColors.error
    }
    val pulse = if (phase == ScanPhase.Scanning) rememberInfiniteTransition(label = "rec").animateFloat(1f, .25f, infiniteRepeatable(tween(750), RepeatMode.Reverse), label = "rec").value else 1f
    Row(modifier.height(48.dp).clip(CircleShape).background(Glass).border(1.dp, GlassLine, CircleShape).padding(horizontal = 14.dp), verticalAlignment = Alignment.CenterVertically) {
        Box(Modifier.size(10.dp).alpha(pulse).clip(CircleShape).background(color))
        Spacer(Modifier.width(8.dp))
        Text(text, style = MaterialTheme.typography.labelLarge, color = ScanyColors.text, maxLines = 1)
    }
}

@Composable
internal fun PowerChip(p: PowerState, onClick: () -> Unit, modifier: Modifier = Modifier) {
    val color = when { p.hot -> ScanyColors.error; !p.external -> ScanyColors.warn; else -> ScanyColors.ok }
    val icon = when { p.hot -> Icons.Rounded.Thermostat; p.external -> Icons.Rounded.BatteryChargingFull; p.level in 0..20 -> Icons.Rounded.BatteryAlert; else -> Icons.Rounded.Battery5Bar }
    Row(
        modifier.height(48.dp).clip(CircleShape).background(Glass).border(1.dp, GlassLine, CircleShape).clickable(role = Role.Button, onClickLabel = "Anschluss und Strom", onClick = onClick)
            .semantics { contentDescription = "Akku ${p.level} Prozent, " + if (p.external) "externe Stromversorgung" else "ohne Zusatzstrom" }.padding(horizontal = 12.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Icon(icon, null, Modifier.size(20.dp), tint = color)
        if (p.level >= 0) { Spacer(Modifier.width(4.dp)); Text("${p.level} %", style = MaterialTheme.typography.labelLarge.merge(NumberStyle)) }
    }
}

@Composable
internal fun StatsBar(st: ScanStatus, recording: Boolean, modifier: Modifier = Modifier, wide: Boolean = false, showSize: Boolean = false) {
    val fps = if (recording) st.fpsTrack else st.fpsDepth
    val items = buildList {
        add("Bilder/s" to fmt(fps.toDouble(), 0))
        add("Aufnahmen" to fmtCount(st.keyframes.toLong()))
        add("Punkte" to fmtCount(st.points))
        add("Speicher" to if (st.memoryMb >= 1000) fmt(st.memoryMb / 1024.0, 1) + " GB" else fmt(st.memoryMb.toDouble(), 0) + " MB")
        if (showSize && st.size.any { it > 0 }) add("Grösse mm" to st.size.joinToString(" × ") { fmt(it.toDouble(), 0) })
    }
    val cells: @Composable () -> Unit = {
        items.forEach { (l, v) ->
            Column(Modifier.height(48.dp), verticalArrangement = Arrangement.Center) {
                Text(v, style = MaterialTheme.typography.labelLarge.merge(NumberStyle), letterSpacing = 0.sp, maxLines = 1)
                Text(l, fontSize = 11.sp, lineHeight = 13.sp, letterSpacing = 0.sp, color = ScanyColors.textDim, maxLines = 1)
            }
        }
    }
    GlassPanel(modifier, radius = 16.dp) {
        // Im Querformat fallen Werte, die nicht mehr passen, ganz weg statt abgeschnitten zu werden
        if (wide) FlowRow(Modifier.padding(horizontal = 14.dp).height(48.dp), horizontalArrangement = Arrangement.spacedBy(14.dp), maxLines = 1) { cells() }
        else Row(Modifier.padding(horizontal = 14.dp).fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) { cells() }
    }
}

@Composable
internal fun GuidanceBanner(g: Guidance, modifier: Modifier = Modifier) {
    val c by animateColorAsState(g.tone.color(), label = "tone")
    val icon = when (g.tone) { Tone.Good -> Icons.Rounded.CheckCircle; Tone.Neutral -> Icons.Rounded.Info; Tone.Warn -> Icons.Rounded.Warning; Tone.Bad -> Icons.Rounded.Error }
    Row(
        modifier.clip(RoundedCornerShape(18.dp)).background(Color(0xF0121820)).background(c.copy(alpha = if (g.tone == Tone.Bad) .22f else .10f))
            .border(if (g.tone == Tone.Bad) 2.dp else 1.dp, c.copy(alpha = if (g.tone == Tone.Bad) .9f else .45f), RoundedCornerShape(18.dp)).padding(horizontal = 14.dp, vertical = 10.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Icon(icon, null, Modifier.size(26.dp), tint = c)
        Spacer(Modifier.width(12.dp))
        Column {
            Text(g.title, style = MaterialTheme.typography.titleMedium, color = c)
            Text(g.text, style = MaterialTheme.typography.bodyMedium, color = ScanyColors.text)
        }
    }
}

@Composable
internal fun WarningPill(text: String, modifier: Modifier = Modifier) =
    Row(modifier.clip(RoundedCornerShape(12.dp)).background(Glass).border(1.dp, ScanyColors.warn.copy(alpha = .4f), RoundedCornerShape(12.dp)).padding(horizontal = 10.dp, vertical = 6.dp), verticalAlignment = Alignment.CenterVertically) {
        Icon(Icons.Rounded.Warning, null, Modifier.size(16.dp), tint = ScanyColors.warn)
        Spacer(Modifier.width(8.dp))
        Text(text, style = MaterialTheme.typography.bodySmall, color = ScanyColors.text)
    }

/** Senkrechte Abstandsanzeige: unten zu nah, Mitte optimal, oben zu weit. */
@Composable
internal fun DistanceBar(st: ScanStatus, modifier: Modifier = Modifier) {
    val f = distanceFraction(st.distance, st.rangeMin, st.rangeMax)
    val pos by animateFloatAsState(f ?: .5f, tween(140), label = "dist")
    val color = when { f == null -> ScanyColors.textDim; st.distanceState == 0 -> ScanyColors.ok; st.distanceState > 0 -> Far; st.distanceState == -1 -> ScanyColors.warn; else -> ScanyColors.error }
    val word = when { f == null -> "Kein Messwert"; st.distanceState == 0 -> "Optimal"; st.distanceState < 0 -> "Zu nah"; else -> "Zu weit" }
    BoxWithConstraints(modifier.width(104.dp).semantics(mergeDescendants = true) { contentDescription = "Abstand"; stateDescription = if (f == null) word else "$word, ${fmt(st.distance.toDouble(), 0)} Millimeter" }) {
        val h = maxHeight; val top = 24.dp; val bar = h - 48.dp
        Text("Zu weit", Modifier.align(Alignment.TopEnd), fontSize = 12.sp, color = if (st.distanceState > 0 && f != null) color else ScanyColors.textDim)
        Text("Zu nah", Modifier.align(Alignment.BottomEnd), fontSize = 12.sp, color = if (st.distanceState < 0 && f != null) color else ScanyColors.textDim)
        Canvas(Modifier.align(Alignment.TopEnd).padding(top = top, end = 8.dp).width(14.dp).height(bar)) {
            val r = CornerRadius(size.width / 2)
            drawRoundRect(Color(0xB3121820), Offset(-3.dp.toPx(), -3.dp.toPx()), Size(size.width + 6.dp.toPx(), size.height + 6.dp.toPx()), CornerRadius(size.width / 2 + 3.dp.toPx()))
            drawRoundRect(Brush.verticalGradient(0f to Far, .18f to Far, .30f to ScanyColors.ok, .70f to ScanyColors.ok, .82f to ScanyColors.warn, .92f to ScanyColors.error, 1f to ScanyColors.error), cornerRadius = r, alpha = if (f == null) .35f else 1f)
            // Grenzen des optimalen Bereichs
            for (y in listOf(.3f, .7f)) drawLine(Color(0xCC0B0E13), Offset(0f, size.height * y), Offset(size.width, size.height * y), 2.dp.toPx())
        }
        if (f != null) Row(Modifier.align(Alignment.TopEnd).offset(y = top + bar * (1f - pos) - 16.dp), verticalAlignment = Alignment.CenterVertically) {
            Text(fmt(st.distance.toDouble(), 0) + " mm", Modifier.clip(RoundedCornerShape(9.dp)).background(color).padding(horizontal = 8.dp, vertical = 6.dp),
                color = ScanyColors.bg, style = MaterialTheme.typography.labelLarge.merge(NumberStyle), lineHeight = 18.sp, maxLines = 1)
            Box(Modifier.width(30.dp).height(32.dp).drawBehind {
                drawRoundRect(Color.White, Offset(2.dp.toPx(), center.y - 3.dp.toPx()), Size(size.width - 2.dp.toPx(), 6.dp.toPx()), CornerRadius(3.dp.toPx()))
                drawRoundRect(Color(0xFF0B0E13), Offset(2.dp.toPx(), center.y - 3.dp.toPx()), Size(size.width - 2.dp.toPx(), 6.dp.toPx()), CornerRadius(3.dp.toPx()), style = Stroke(1.dp.toPx()))
            })
        }
    }
}

@Composable
internal fun PreviewImage(kind: PreviewKind, image: State<ImageBitmap?>, onClick: () -> Unit, modifier: Modifier = Modifier, large: Boolean = false) =
    Box(modifier.aspectRatio(1.6f).clip(RoundedCornerShape(if (large) 18.dp else 12.dp)).background(Color(0xFF070A0E)).border(1.dp, if (large) ScanyColors.accent.copy(alpha = .7f) else GlassLine, RoundedCornerShape(if (large) 18.dp else 12.dp))
        .clickable(role = Role.Button, onClickLabel = if (large) "Verkleinern" else "Vergrössern", onClick = onClick).semantics { contentDescription = "Vorschau ${kind.label}" }) {
        val has by remember(image) { derivedStateOf { image.value != null } }
        if (has) Canvas(Modifier.fillMaxSize()) { image.value?.let { drawImage(it, dstOffset = IntOffset.Zero, dstSize = IntSize(size.width.roundToInt(), size.height.roundToInt())) } }
        else Icon(Icons.Rounded.VideocamOff, null, Modifier.align(Alignment.Center).size(if (large) 32.dp else 20.dp), tint = ScanyColors.outline)
        Text(kind.label, Modifier.align(Alignment.BottomStart).padding(4.dp).clip(RoundedCornerShape(6.dp)).background(Color(0xB3070A0E)).padding(horizontal = 6.dp, vertical = 1.dp), fontSize = 11.sp, color = ScanyColors.text)
        if (large) Icon(Icons.Rounded.CloseFullscreen, null, Modifier.align(Alignment.TopEnd).padding(8.dp).size(20.dp), tint = ScanyColors.text)
    }

/** Schnelleinstellungen, vollständig aus `info.controls` aufgebaut. */
@Composable
internal fun ControlsPanel(controls: List<ScannerControl>, onSet: (String, Float) -> Unit, onReset: () -> Unit, onClose: () -> Unit, modifier: Modifier = Modifier) =
    Surface(modifier, shape = RoundedCornerShape(24.dp), color = ScanyColors.surface, border = BorderStroke(1.dp, ScanyColors.outline.copy(alpha = .6f)), shadowElevation = 16.dp) {
        Column {
            Row(Modifier.padding(start = 20.dp, end = 8.dp, top = 8.dp), verticalAlignment = Alignment.CenterVertically) {
                Text("Kamera und Licht", Modifier.weight(1f), style = MaterialTheme.typography.titleLarge)
                if (controls.isNotEmpty()) TextButton(onReset, Modifier.heightIn(min = 48.dp)) { Text("Standard") }
                IconButton(onClose) { Icon(Icons.Rounded.Close, "Schliessen") }
            }
            Column(Modifier.verticalScroll(rememberScrollState()).padding(start = 20.dp, end = 20.dp, bottom = 20.dp)) {
                if (controls.isEmpty()) Text("Der Scanner bietet derzeit keine Regler an. Sie erscheinen, sobald er verbunden ist.", color = ScanyColors.textDim, style = MaterialTheme.typography.bodyMedium)
                val groups = listOf("Infrarot" to listOf("irAuto", "irExposure", "irGain"), "Farbe" to listOf("colorAuto", "colorExposure", "colorGain", "wbAuto", "wb", "colorBrightness", "colorContrast"), "Licht" to listOf("fillLight", "irFlood", "led"))
                val known = groups.flatMap { it.second }.toSet()
                (groups.map { (t, k) -> t to k.mapNotNull { key -> controls.find { it.key == key } } } + ("Weitere" to controls.filter { it.key !in known })).filter { it.second.isNotEmpty() }.forEach { (title, list) ->
                    Text(title, Modifier.padding(top = 12.dp, bottom = 4.dp), style = MaterialTheme.typography.labelLarge, color = ScanyColors.accent)
                    list.forEach { c -> ControlRow(c, autoOn(c.key, controls), onSet) }
                }
            }
        }
    }

private fun autoOn(key: String, all: List<ScannerControl>): Boolean {
    val auto = when (key) { "irExposure", "irGain" -> "irAuto"; "colorExposure", "colorGain" -> "colorAuto"; "wb" -> "wbAuto"; else -> return false }
    return (all.find { it.key == auto }?.value ?: 0f) >= .5f
}

@Composable
private fun ControlRow(c: ScannerControl, auto: Boolean, onSet: (String, Float) -> Unit) {
    if (c.isSwitch) { SwitchRow(c.label, c.value >= .5f, { onSet(c.key, if (it) 1f else 0f) }, Modifier.heightIn(min = 48.dp)); return }
    var v by remember(c.key, c.value) { mutableFloatStateOf(c.value) }
    val digits = if (c.step >= 1f || c.max - c.min > 50f) 0 else 2
    fun snap(x: Float) = (if (c.step > 0f) c.min + ((x - c.min) / c.step).roundToInt() * c.step else x).coerceIn(c.min, c.max)
    val text = if (auto) "Automatisch  " + fmt(c.value.toDouble(), digits) else fmt(v.toDouble(), digits)
    // Belichtungszeiten reichen über mehrere Grössenordnungen: logarithmisch, damit auch kurze Zeiten fein einstellbar sind
    val lo = maxOf(c.min, 1f)
    if (c.key.endsWith("Exposure") && c.max / lo > 50f) {
        val span = ln(c.max / lo)
        SliderRow(c.label, ln(maxOf(v, lo) / lo) / span, 0f..1f, { v = snap(lo * exp(it * span)) }, text = text, enabled = !auto, onDone = { onSet(c.key, v) })
    } else {
        val steps = if (c.step > 0f) ((c.max - c.min) / c.step).roundToInt() - 1 else 0
        SliderRow(c.label, v, c.min..c.max, { v = it }, text = text, enabled = !auto, steps = if (steps in 1..20) steps else 0, onDone = { onSet(c.key, snap(v)) })
    }
}

/** Karte in der Bildmitte, wenn keine Vorschau möglich ist (kein Scanner, Verbindungsaufbau, Fehler, Trennung). [flat] = niedrige Form fürs Querformat. */
@Composable
internal fun ConnectionOverlay(t: ConnectionText, actions: ConnectionActions, modifier: Modifier = Modifier, flat: Boolean = false, finish: (() -> Unit)? = null, restart: (() -> Unit)? = null) {
    val badge: @Composable () -> Unit = { if (t.busy) CircularProgressIndicator(Modifier.size(48.dp), color = t.color, strokeWidth = 4.dp) else IconBadge(t.icon, t.color, size = 56) }
    val align = if (flat) TextAlign.Start else TextAlign.Center
    val texts: @Composable () -> Unit = {
        Text(t.title, style = MaterialTheme.typography.titleLarge, textAlign = align)
        Spacer(Modifier.height(8.dp))
        Text(t.text, style = MaterialTheme.typography.bodyMedium, color = ScanyColors.textDim, textAlign = align)
    }
    val buttons: List<@Composable (Modifier) -> Unit> = buildList {
        if (t.action != ConnectionText.Action.NONE) add { m -> PrimaryButton(t.action.label, { actions.run(t.action) }, m) }
        if (restart != null) add { m -> PrimaryButton("Kameras neu starten", restart, m) }
        if (finish != null) add { m -> SecondaryButton("Scan fertigstellen", finish, m, Icons.Rounded.Check) }
    }
    Surface(modifier.widthIn(max = if (flat) 600.dp else 460.dp), shape = RoundedCornerShape(24.dp), color = Color(0xF5131820), contentColor = ScanyColors.text, border = BorderStroke(1.dp, ScanyColors.outline.copy(alpha = .6f)), shadowElevation = 16.dp) {
        if (flat) Row(Modifier.verticalScroll(rememberScrollState()).padding(24.dp)) {
            badge(); Spacer(Modifier.width(20.dp))
            Column(Modifier.weight(1f)) {
                texts()
                if (buttons.isNotEmpty()) { Spacer(Modifier.height(18.dp)); Row(horizontalArrangement = Arrangement.spacedBy(12.dp)) { buttons.forEach { it(Modifier.weight(1f, fill = buttons.size > 1)) } } }
            }
        } else Column(Modifier.verticalScroll(rememberScrollState()).padding(24.dp), horizontalAlignment = Alignment.CenterHorizontally) {
            badge(); Spacer(Modifier.height(16.dp)); texts()
            if (buttons.isNotEmpty()) { Spacer(Modifier.height(20.dp)); Column(verticalArrangement = Arrangement.spacedBy(10.dp)) { buttons.forEach { it(Modifier.fillMaxWidth()) } } }
        }
    }
}
