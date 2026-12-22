package ch.scany.ui.editor

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.rounded.Add
import androidx.compose.material.icons.rounded.Check
import androidx.compose.material.icons.rounded.Info
import androidx.compose.material.icons.rounded.Remove
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.platform.LocalFocusManager
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.selected
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import ch.scany.ui.components.fmt
import ch.scany.ui.components.parseNumber
import ch.scany.ui.theme.NumberStyle
import ch.scany.ui.theme.ScanyColors
import kotlin.math.abs
import kotlin.math.pow

/** Halbtransparente Fläche für Bedienelemente über dem Modell. */
@Composable
internal fun Glass(modifier: Modifier = Modifier, radius: Dp = 18.dp, content: @Composable () -> Unit) =
    Surface(modifier, shape = RoundedCornerShape(radius), color = ScanyColors.surface.copy(alpha = .95f), border = BorderStroke(1.dp, ScanyColors.outline.copy(alpha = .5f)), content = content)

/** Symboltaste 48 dp mit Beschreibung für Vorlesehilfen. */
@Composable
internal fun IconTile(icon: ImageVector, description: String, onClick: () -> Unit, modifier: Modifier = Modifier, active: Boolean = false, enabled: Boolean = true, tint: Color? = null) =
    Box(
        modifier.size(48.dp).clip(RoundedCornerShape(14.dp)).background(if (active) ScanyColors.accentDim else Color.Transparent)
            .clickable(enabled = enabled, role = Role.Button, onClick = onClick).semantics { contentDescription = description; selected = active },
        contentAlignment = Alignment.Center,
    ) { Icon(icon, null, Modifier.size(24.dp), tint = when { !enabled -> ScanyColors.textDim.copy(alpha = .35f); tint != null -> tint; active -> ScanyColors.accent; else -> ScanyColors.text }) }

/** Werkzeug in der Werkzeugleiste; [step] zeigt die Reihenfolge der Verarbeitung, [done] den Haken. */
@Composable
internal fun ToolTile(icon: ImageVector, label: String, onClick: () -> Unit, active: Boolean, enabled: Boolean, step: Int = 0, done: Boolean = false) =
    Column(
        Modifier.widthIn(min = 74.dp, max = 112.dp).heightIn(min = 70.dp).clip(RoundedCornerShape(16.dp)).background(if (active) ScanyColors.accentDim else Color.Transparent)
            .clickable(enabled = enabled, role = Role.Button, onClick = onClick).semantics { selected = active }.padding(horizontal = 7.dp, vertical = 7.dp),
        horizontalAlignment = Alignment.CenterHorizontally,
    ) {
        val c = when { !enabled -> ScanyColors.textDim.copy(alpha = .4f); active -> ScanyColors.accent; else -> ScanyColors.text }
        Box {
            Icon(icon, null, Modifier.padding(horizontal = 10.dp).size(24.dp), tint = c)
            if (step > 0) Box(Modifier.align(Alignment.TopEnd).offset(x = 4.dp, y = (-4).dp).size(16.dp).clip(CircleShape).background(if (done) ScanyColors.ok else ScanyColors.surfaceHighest), contentAlignment = Alignment.Center) {
                if (done) Icon(Icons.Rounded.Check, "erledigt", Modifier.size(12.dp), tint = Color(0xFF04210C)) else Text("$step", fontSize = 10.sp, lineHeight = 10.sp, color = ScanyColors.textDim)
            }
        }
        Spacer(Modifier.height(5.dp))
        Text(twoLines(label), color = c, fontSize = 11.5.sp, lineHeight = 13.5.sp, letterSpacing = 0.sp, maxLines = 2, textAlign = TextAlign.Center, overflow = TextOverflow.Ellipsis)
    }

/** Mehrteilige Bezeichnungen in der Mitte umbrechen, damit Kacheln schmal bleiben und Wörter nie zerfallen. */
private fun twoLines(s: String): String {
    if (s.length < 10) return s
    val i = s.indices.filter { s[it] == ' ' }.minByOrNull { kotlin.math.abs(it - s.length / 2) } ?: return s
    return s.substring(0, i) + "\n" + s.substring(i + 1)
}

/** Betriebsart: Symbol über Text, als Leiste unten oder seitlich. */
@Composable
internal fun ModeTab(m: Mode, on: Boolean, enabled: Boolean, onClick: () -> Unit, modifier: Modifier = Modifier) =
    Column(
        modifier.widthIn(min = 54.dp).heightIn(min = 58.dp).clip(RoundedCornerShape(16.dp)).clickable(enabled = enabled, role = Role.Tab, onClick = onClick).semantics { selected = on }.padding(horizontal = 3.dp, vertical = 4.dp),
        horizontalAlignment = Alignment.CenterHorizontally, verticalArrangement = Arrangement.Center,
    ) {
        Box(Modifier.size(width = 52.dp, height = 30.dp).clip(CircleShape).background(if (on) ScanyColors.accent else Color.Transparent), contentAlignment = Alignment.Center) {
            Icon(m.icon, null, Modifier.size(22.dp), tint = if (on) ScanyColors.onAccent else ScanyColors.textDim)
        }
        Spacer(Modifier.height(3.dp))
        Text(m.label, color = if (on) ScanyColors.accent else ScanyColors.textDim, fontSize = 11.sp, lineHeight = 13.sp, letterSpacing = 0.sp, fontWeight = if (on) FontWeight.SemiBold else FontWeight.Medium, maxLines = 1, softWrap = false)
    }

/** Auswahlchip, 48 dp Tippfläche bei 40 dp sichtbarer Höhe. */
@Composable
internal fun Pill(text: String, onClick: () -> Unit, modifier: Modifier = Modifier, active: Boolean = false, enabled: Boolean = true, icon: ImageVector? = null, color: Color? = null, count: Int? = null) =
    Row(
        modifier.heightIn(min = 48.dp).clip(CircleShape).clickable(enabled = enabled, role = Role.Button, onClick = onClick).semantics { selected = active }.padding(vertical = 4.dp)
            .clip(CircleShape).background(if (active) ScanyColors.accent else ScanyColors.surfaceHighest).heightIn(min = 40.dp).padding(horizontal = 14.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        val c = when { active -> ScanyColors.onAccent; !enabled -> ScanyColors.textDim.copy(alpha = .5f); else -> ScanyColors.text }
        if (color != null) { Box(Modifier.size(10.dp).clip(CircleShape).background(color)); Spacer(Modifier.width(8.dp)) }
        if (icon != null) { Icon(icon, null, Modifier.size(18.dp), tint = c); Spacer(Modifier.width(8.dp)) }
        Text(text, color = c, style = MaterialTheme.typography.labelLarge, maxLines = 1)
        if (count != null) { Spacer(Modifier.width(7.dp)); Text("$count", color = if (active) c.copy(alpha = .75f) else ScanyColors.textDim, style = MaterialTheme.typography.labelLarge.merge(NumberStyle)) }
    }

/** Umschalter in Chipform. */
@Composable
internal fun Toggle(text: String, on: Boolean, onChange: (Boolean) -> Unit) = Pill(text, { onChange(!on) }, active = on, icon = if (on) Icons.Rounded.Check else Icons.Rounded.Add)

@Composable
internal fun PillRow(modifier: Modifier = Modifier, content: @Composable RowScope.() -> Unit) =
    Row(modifier.fillMaxWidth().horizontalScroll(rememberScrollState()), horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically, content = content)

/** Kompakter Messwert: kleine Beschriftung, grosse Zahl. */
@Composable
internal fun ValueTile(label: String, value: String, modifier: Modifier = Modifier, color: Color = ScanyColors.text) =
    Column(modifier.clip(RoundedCornerShape(12.dp)).background(ScanyColors.surfaceHigh).padding(horizontal = 12.dp, vertical = 9.dp)) {
        Text(label, color = ScanyColors.textDim, fontSize = 11.sp, lineHeight = 14.sp, maxLines = 1, overflow = TextOverflow.Ellipsis)
        Text(value, color = color, style = MaterialTheme.typography.titleSmall.merge(NumberStyle), maxLines = 1, overflow = TextOverflow.Ellipsis)
    }

@Composable
internal fun ValueGrid(values: List<Pair<String, String>>, columns: Int = 3, modifier: Modifier = Modifier) =
    Column(modifier.fillMaxWidth(), verticalArrangement = Arrangement.spacedBy(8.dp)) {
        values.chunked(columns).forEach { row ->
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                row.forEach { (l, v) -> ValueTile(l, v, Modifier.weight(1f)) }
                repeat(columns - row.size) { Spacer(Modifier.weight(1f)) }
            }
        }
    }

/** Zahlenfeld für Werkzeug-Einstellungen: meldet jede gültige Eingabe sofort, damit nie ein alter Wert angewandt wird. */
@Composable
internal fun ValueField(label: String, value: Double, onChange: (Double) -> Unit, modifier: Modifier = Modifier, unit: String = "mm", step: Double = .1, digits: Int = 2, min: Double = -1e6, max: Double = 1e6) {
    var text by remember { mutableStateOf(fmt(value, digits)) }
    val parsed = parseNumber(text)?.takeIf { it in min..max }
    LaunchedEffect(value) { if (parseNumber(text)?.let { abs(it - value) < .5 * 10.0.pow(-digits) } != true) text = fmt(value, digits) }
    val focus = LocalFocusManager.current
    fun nudge(d: Double) = ((parsed ?: value) + d).coerceIn(min, max).let { text = fmt(it, digits); onChange(parseNumber(text) ?: it) }
    Row(modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        OutlinedTextField(
            text, { t -> text = t; parseNumber(t)?.takeIf { it in min..max }?.let(onChange) }, Modifier.weight(1f), label = { Text(label, maxLines = 1, overflow = TextOverflow.Ellipsis) }, suffix = { Text(unit, color = ScanyColors.textDim) }, singleLine = true, isError = parsed == null,
            textStyle = MaterialTheme.typography.titleMedium.merge(NumberStyle), shape = RoundedCornerShape(16.dp),
            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal, imeAction = ImeAction.Done), keyboardActions = KeyboardActions(onDone = { focus.clearFocus() }),
        )
        StepKey(Icons.Rounded.Remove, "$label kleiner") { nudge(-step) }
        StepKey(Icons.Rounded.Add, "$label grösser") { nudge(step) }
    }
}

@Composable
internal fun StepKey(icon: ImageVector, description: String, onClick: () -> Unit) =
    Box(Modifier.padding(top = 6.dp).size(width = 48.dp, height = 56.dp).clip(RoundedCornerShape(14.dp)).background(ScanyColors.surfaceHighest).clickable(role = Role.Button, onClick = onClick).semantics { contentDescription = description }, contentAlignment = Alignment.Center) {
        Icon(icon, null, Modifier.size(22.dp))
    }

/** Hinweisbalken mit Symbol. */
@Composable
internal fun Note(text: String, modifier: Modifier = Modifier, color: Color = ScanyColors.info, icon: ImageVector = Icons.Rounded.Info) =
    Row(modifier.fillMaxWidth().clip(RoundedCornerShape(12.dp)).background(color.copy(alpha = .12f)).padding(horizontal = 12.dp, vertical = 10.dp), verticalAlignment = Alignment.CenterVertically) {
        Icon(icon, null, Modifier.size(20.dp), tint = color)
        Spacer(Modifier.width(10.dp))
        Text(text, color = ScanyColors.text, style = MaterialTheme.typography.bodySmall)
    }

/** Listenzeile mit Trennabstand, mind. 56 dp. */
@Composable
internal fun ListRow(onClick: () -> Unit, modifier: Modifier = Modifier, active: Boolean = false, content: @Composable RowScope.() -> Unit) =
    Row(
        modifier.fillMaxWidth().heightIn(min = 56.dp).clip(RoundedCornerShape(14.dp)).background(if (active) ScanyColors.accentDim.copy(alpha = .55f) else ScanyColors.surfaceHigh)
            .then(if (active) Modifier.border(1.dp, ScanyColors.accent.copy(alpha = .6f), RoundedCornerShape(14.dp)) else Modifier)
            .clickable(role = Role.Button, onClick = onClick).semantics { selected = active }.padding(horizontal = 12.dp, vertical = 6.dp),
        verticalAlignment = Alignment.CenterVertically, content = content,
    )

internal val Gap = 12.dp
@Composable
internal fun PanelColumn(content: @Composable ColumnScope.() -> Unit) = Column(Modifier.fillMaxWidth(), verticalArrangement = Arrangement.spacedBy(Gap), content = content)
