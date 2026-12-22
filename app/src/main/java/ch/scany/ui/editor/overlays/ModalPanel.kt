package ch.scany.ui.editor.overlays

import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.interaction.MutableInteractionSource
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.rounded.Close
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.remember
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.unit.dp
import ch.scany.ui.editor.IconTile
import ch.scany.ui.theme.ScanyColors

/** Eingeblendetes Blatt: im Hochformat von unten, im Querformat rechts. */
@Composable
internal fun ModalPanel(title: String, wide: Boolean, onClose: () -> Unit, footer: @Composable ColumnScope.() -> Unit = {}, content: @Composable ColumnScope.() -> Unit) =
    Box(Modifier.fillMaxSize().background(Color.Black.copy(alpha = .55f)).clickable(remember { MutableInteractionSource() }, null, onClickLabel = "Schliessen", onClick = onClose)) {
        BoxWithConstraints(Modifier.fillMaxSize()) {
            val shape = if (wide) RoundedCornerShape(topStart = 26.dp, bottomStart = 26.dp) else RoundedCornerShape(topStart = 26.dp, topEnd = 26.dp)
            Surface(
                Modifier.align(if (wide) Alignment.CenterEnd else Alignment.BottomCenter)
                    .then(if (wide) Modifier.width(minOf(460.dp, maxWidth * .9f)).fillMaxHeight() else Modifier.fillMaxWidth().heightIn(max = maxHeight * .9f))
                    .clickable(remember { MutableInteractionSource() }, null) {},
                shape = shape, color = ScanyColors.surface,
            ) {
                Column(Modifier.windowInsetsPadding(if (wide) WindowInsets.safeDrawing.only(WindowInsetsSides.Vertical + WindowInsetsSides.End) else WindowInsets.safeDrawing.only(WindowInsetsSides.Bottom + WindowInsetsSides.Horizontal))) {
                    Row(Modifier.padding(start = 20.dp, end = 8.dp, top = 12.dp, bottom = 8.dp), verticalAlignment = Alignment.CenterVertically) {
                        Text(title, Modifier.weight(1f), style = MaterialTheme.typography.titleLarge)
                        IconTile(Icons.Rounded.Close, "Schliessen", onClose)
                    }
                    Column(Modifier.weight(1f, fill = wide).padding(horizontal = 16.dp), content = content)
                    Column(Modifier.padding(horizontal = 16.dp, vertical = 12.dp), content = footer)
                }
            }
        }
    }
