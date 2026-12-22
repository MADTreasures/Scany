package ch.scany.ui.theme

import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Shapes
import androidx.compose.material3.Typography
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

/** Farbwelt: tiefes Blauschwarz, ein kräftiges Türkis als einzige Aktionsfarbe, warme Signalfarben nur für Zustände. */
object ScanyColors {
    val bg = Color(0xFF0B0E13)
    val surface = Color(0xFF131820)
    val surfaceHigh = Color(0xFF1B222C)
    val surfaceHighest = Color(0xFF252E3A)
    val outline = Color(0xFF334050)
    val text = Color(0xFFEAF0F6)
    val textDim = Color(0xFF93A1B2)
    val accent = Color(0xFF2ED3B7)
    val accentDim = Color(0xFF134A43)
    val onAccent = Color(0xFF00201B)
    val ok = Color(0xFF52D273)
    val warn = Color(0xFFFFB545)
    val error = Color(0xFFFF6B63)
    val info = Color(0xFF5AB0FF)
}

private val scheme = darkColorScheme(
    primary = ScanyColors.accent, onPrimary = ScanyColors.onAccent,
    primaryContainer = ScanyColors.accentDim, onPrimaryContainer = Color(0xFFA9F5E6),
    secondary = Color(0xFF9FB4C9), onSecondary = Color(0xFF0D1B2A),
    secondaryContainer = ScanyColors.surfaceHighest, onSecondaryContainer = ScanyColors.text,
    tertiary = ScanyColors.info, onTertiary = Color(0xFF00213D),
    background = ScanyColors.bg, onBackground = ScanyColors.text,
    surface = ScanyColors.surface, onSurface = ScanyColors.text,
    surfaceVariant = ScanyColors.surfaceHigh, onSurfaceVariant = ScanyColors.textDim,
    surfaceContainerLowest = ScanyColors.bg, surfaceContainerLow = ScanyColors.surface,
    surfaceContainer = ScanyColors.surface, surfaceContainerHigh = ScanyColors.surfaceHigh, surfaceContainerHighest = ScanyColors.surfaceHighest,
    outline = ScanyColors.outline, outlineVariant = Color(0xFF26303C),
    error = ScanyColors.error, onError = Color(0xFF2B0300),
)
private val shapes = Shapes(
    extraSmall = RoundedCornerShape(8.dp), small = RoundedCornerShape(12.dp), medium = RoundedCornerShape(16.dp),
    large = RoundedCornerShape(20.dp), extraLarge = RoundedCornerShape(28.dp),
)
private val base = Typography()
private val type = Typography(
    displaySmall = base.displaySmall.copy(fontWeight = FontWeight.SemiBold, letterSpacing = (-0.5).sp),
    headlineMedium = base.headlineMedium.copy(fontWeight = FontWeight.SemiBold, letterSpacing = (-0.3).sp),
    headlineSmall = base.headlineSmall.copy(fontWeight = FontWeight.SemiBold),
    titleLarge = base.titleLarge.copy(fontWeight = FontWeight.SemiBold),
    titleMedium = base.titleMedium.copy(fontWeight = FontWeight.SemiBold),
    labelLarge = base.labelLarge.copy(fontWeight = FontWeight.SemiBold),
)
/** Messwerte: gleich breite Ziffern, damit Zahlen beim Aktualisieren nicht springen. */
val NumberStyle = TextStyle(fontFeatureSettings = "tnum", fontWeight = FontWeight.SemiBold)

@Composable
fun ScanyTheme(content: @Composable () -> Unit) = MaterialTheme(colorScheme = scheme, shapes = shapes, typography = type, content = content)
