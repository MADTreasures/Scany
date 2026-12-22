package ch.scany.ui.components

import androidx.compose.animation.animateContentSize
import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.text.TextAutoSize
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.platform.LocalFocusManager
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.role
import androidx.compose.ui.semantics.selected
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import ch.scany.ui.theme.NumberStyle
import ch.scany.ui.theme.ScanyColors
import java.text.DecimalFormat
import java.text.DecimalFormatSymbols
import java.util.Locale
import kotlin.math.roundToInt

private val de = DecimalFormatSymbols(Locale.GERMANY)
fun fmt(v: Double, digits: Int = 2): String = DecimalFormat(if (digits <= 0) "#,##0" else "#,##0." + "0".repeat(digits), de).format(v)
fun fmtCount(n: Long): String = when {
    n >= 1_000_000 -> fmt(n / 1e6, 2) + " Mio."
    n >= 10_000 -> fmt(n / 1e3, 0) + " Tsd."
    else -> fmt(n.toDouble(), 0)
}
fun fmtMm(v: Double, digits: Int = 2) = fmt(v, digits) + " mm"
/** Deutsche und englische Schreibweise zulassen. */
fun parseNumber(s: String): Double? = s.trim().replace(" ", "").let { if (it.contains(',')) it.replace(".", "").replace(',', '.') else it }.toDoubleOrNull()

@Composable
fun Panel(modifier: Modifier = Modifier, color: Color = ScanyColors.surface, content: @Composable ColumnScope.() -> Unit) =
    Surface(modifier, shape = MaterialTheme.shapes.large, color = color, border = BorderStroke(1.dp, ScanyColors.outline.copy(alpha = .45f))) {
        Column(Modifier.padding(16.dp).animateContentSize(), content = content)
    }

@Composable
fun PrimaryButton(text: String, onClick: () -> Unit, modifier: Modifier = Modifier, icon: ImageVector? = null, enabled: Boolean = true) =
    Button(onClick, modifier.heightIn(min = 52.dp), enabled = enabled, shape = MaterialTheme.shapes.medium, contentPadding = PaddingValues(horizontal = 20.dp, vertical = 12.dp)) {
        if (icon != null) { Icon(icon, null, Modifier.size(20.dp)); Spacer(Modifier.width(10.dp)) }
        Text(text, maxLines = 1, overflow = TextOverflow.Ellipsis)
    }

@Composable
fun SecondaryButton(text: String, onClick: () -> Unit, modifier: Modifier = Modifier, icon: ImageVector? = null, enabled: Boolean = true) =
    FilledTonalButton(onClick, modifier.heightIn(min = 52.dp), enabled = enabled, shape = MaterialTheme.shapes.medium, contentPadding = PaddingValues(horizontal = 16.dp, vertical = 12.dp)) {
        if (icon != null) { Icon(icon, null, Modifier.size(20.dp)); Spacer(Modifier.width(8.dp)) }
        Text(text, maxLines = 1, overflow = TextOverflow.Ellipsis)
    }

/** Werkzeug-Kachel: Symbol + kurzer Text, mind. 64 dp Ziel. */
@Composable
fun ToolButton(icon: ImageVector, label: String, onClick: () -> Unit, modifier: Modifier = Modifier, active: Boolean = false, enabled: Boolean = true) =
    Column(
        modifier.widthIn(min = 68.dp).clip(MaterialTheme.shapes.medium)
            .background(if (active) ScanyColors.accentDim else Color.Transparent)
            .clickable(enabled = enabled, role = Role.Button, onClick = onClick)
            .semantics { selected = active }
            .padding(horizontal = 6.dp, vertical = 8.dp),
        horizontalAlignment = Alignment.CenterHorizontally,
    ) {
        val c = when { !enabled -> ScanyColors.textDim.copy(alpha = .4f); active -> ScanyColors.accent; else -> ScanyColors.text }
        Icon(icon, null, Modifier.size(24.dp), tint = c)
        Spacer(Modifier.height(4.dp))
        Text(label, color = c, fontSize = 11.sp, lineHeight = 13.sp, maxLines = 2, textAlign = TextAlign.Center, overflow = TextOverflow.Ellipsis)
    }

@Composable
fun <T> Segmented(options: List<Pair<T, String>>, value: T, onChange: (T) -> Unit, modifier: Modifier = Modifier) =
    Row(modifier.fillMaxWidth().clip(MaterialTheme.shapes.medium).background(ScanyColors.surfaceHighest).padding(4.dp), horizontalArrangement = Arrangement.spacedBy(4.dp)) {
        options.forEach { (v, l) ->
            val on = v == value
            Box(
                Modifier.weight(1f).heightIn(min = 44.dp).clip(MaterialTheme.shapes.small).background(if (on) ScanyColors.accent else Color.Transparent)
                    .clickable(role = Role.RadioButton) { onChange(v) }.semantics { selected = on }.padding(horizontal = 3.dp, vertical = 8.dp),
                contentAlignment = Alignment.Center,
            ) {
                // Einzelne Wörter schrumpfen lieber etwas, als mitten im Wort umzubrechen
                Text(l, color = if (on) ScanyColors.onAccent else ScanyColors.text, style = MaterialTheme.typography.labelLarge.copy(letterSpacing = 0.sp), textAlign = TextAlign.Center,
                    maxLines = if (l.contains(' ')) 2 else 1, overflow = TextOverflow.Ellipsis, autoSize = TextAutoSize.StepBased(minFontSize = 10.sp, maxFontSize = 14.sp, stepSize = .5.sp))
            }
        }
    }

@Composable
fun SliderRow(label: String, value: Float, range: ClosedFloatingPointRange<Float>, onChange: (Float) -> Unit, modifier: Modifier = Modifier,
              steps: Int = 0, text: String = fmt(value.toDouble(), 2), enabled: Boolean = true, onDone: () -> Unit = {}) =
    Column(modifier.fillMaxWidth()) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text(label, Modifier.weight(1f), style = MaterialTheme.typography.bodyMedium, color = if (enabled) ScanyColors.text else ScanyColors.textDim)
            Text(text, style = MaterialTheme.typography.bodyMedium.merge(NumberStyle), color = ScanyColors.accent)
        }
        Slider(value.coerceIn(range.start, range.endInclusive), onChange, valueRange = range, steps = steps, enabled = enabled, onValueChangeFinished = onDone)
    }

@Composable
fun SwitchRow(label: String, checked: Boolean, onChange: (Boolean) -> Unit, modifier: Modifier = Modifier, hint: String? = null, enabled: Boolean = true) =
    Row(modifier.fillMaxWidth().clip(MaterialTheme.shapes.small).clickable(enabled = enabled, role = Role.Switch) { onChange(!checked) }.padding(vertical = 6.dp), verticalAlignment = Alignment.CenterVertically) {
        Column(Modifier.weight(1f).padding(end = 12.dp)) {
            Text(label, style = MaterialTheme.typography.bodyLarge, color = if (enabled) ScanyColors.text else ScanyColors.textDim)
            if (hint != null) Text(hint, style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim)
        }
        Switch(checked, null, enabled = enabled, colors = SwitchDefaults.colors(uncheckedThumbColor = ScanyColors.textDim, uncheckedBorderColor = ScanyColors.outline))
    }

/** Zahleneingabe mit Einheit und Plus/Minus; übernimmt beim Bestätigen oder über die Tasten. */
@Composable
fun NumberField(label: String, value: Double, onCommit: (Double) -> Unit, modifier: Modifier = Modifier, unit: String = "mm", step: Double = 0.1, digits: Int = 2,
                min: Double = -1e6, max: Double = 1e6) {
    var text by remember(value) { mutableStateOf(fmt(value, digits)) }
    val focus = LocalFocusManager.current
    val parsed = parseNumber(text)?.takeIf { it in min..max }
    Row(modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        FilledTonalIconButton({ onCommit(((parsed ?: value) - step).coerceIn(min, max)) }, Modifier.size(48.dp)) { Text("−", fontSize = 22.sp) }
        OutlinedTextField(text, { text = it }, Modifier.weight(1f), label = { Text(label, maxLines = 1) }, suffix = { Text(unit) }, singleLine = true, isError = parsed == null,
            textStyle = MaterialTheme.typography.titleMedium.merge(NumberStyle),
            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal, imeAction = ImeAction.Done),
            keyboardActions = KeyboardActions(onDone = { parsed?.let { onCommit(it); focus.clearFocus() } }), shape = MaterialTheme.shapes.medium)
        FilledTonalIconButton({ onCommit(((parsed ?: value) + step).coerceIn(min, max)) }, Modifier.size(48.dp)) { Text("+", fontSize = 22.sp) }
    }
}

@Composable
fun StatusChip(text: String, color: Color, modifier: Modifier = Modifier, icon: ImageVector? = null) =
    Row(modifier.clip(CircleShape).background(color.copy(alpha = .16f)).border(1.dp, color.copy(alpha = .4f), CircleShape).padding(horizontal = 12.dp, vertical = 6.dp), verticalAlignment = Alignment.CenterVertically) {
        if (icon != null) Icon(icon, null, Modifier.size(16.dp), tint = color) else Box(Modifier.size(8.dp).clip(CircleShape).background(color))
        Spacer(Modifier.width(8.dp))
        Text(text, color = color, style = MaterialTheme.typography.labelLarge, maxLines = 1, overflow = TextOverflow.Ellipsis)
    }

@Composable
fun StatRow(label: String, value: String, modifier: Modifier = Modifier, color: Color = ScanyColors.text) =
    Row(modifier.fillMaxWidth().padding(vertical = 4.dp), verticalAlignment = Alignment.CenterVertically) {
        Text(label, Modifier.weight(1f), color = ScanyColors.textDim, style = MaterialTheme.typography.bodyMedium)
        Text(value, color = color, style = MaterialTheme.typography.bodyMedium.merge(NumberStyle), textAlign = TextAlign.End)
    }

@Composable
fun SectionTitle(text: String, modifier: Modifier = Modifier) = Text(text, modifier.padding(bottom = 8.dp), style = MaterialTheme.typography.titleMedium, color = ScanyColors.text)

@Composable
fun Hint(text: String, modifier: Modifier = Modifier, color: Color = ScanyColors.textDim) = Text(text, modifier, style = MaterialTheme.typography.bodySmall, color = color)

data class Busy(val title: String, val stage: String = "", val fraction: Float = -1f, val cancel: (() -> Unit)? = null)

/** Fortschrittskarte für lange Berechnungen, unten eingeblendet; blockiert die Ansicht nicht optisch. */
@Composable
fun BusyCard(b: Busy, modifier: Modifier = Modifier) =
    Surface(modifier.fillMaxWidth(), shape = RoundedCornerShape(20.dp), color = ScanyColors.surfaceHigh, contentColor = ScanyColors.text, shadowElevation = 12.dp, border = BorderStroke(1.dp, ScanyColors.outline)) {
        Column(Modifier.padding(16.dp)) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Column(Modifier.weight(1f)) {
                    Text(b.title, style = MaterialTheme.typography.titleMedium)
                    if (b.stage.isNotEmpty()) Text(b.stage, color = ScanyColors.textDim, style = MaterialTheme.typography.bodySmall)
                }
                if (b.fraction >= 0) Text("${(b.fraction * 100).roundToInt()} %", style = MaterialTheme.typography.titleMedium.merge(NumberStyle), color = ScanyColors.accent)
                b.cancel?.let { c -> TextButton(c) { Text("Abbrechen") } }
            }
            Spacer(Modifier.height(10.dp))
            if (b.fraction >= 0) LinearProgressIndicator({ b.fraction }, Modifier.fillMaxWidth()) else LinearProgressIndicator(Modifier.fillMaxWidth())
        }
    }
