package ch.scany.ui.editor

import androidx.compose.foundation.Canvas
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import ch.scany.ui.editor.panels.heatColor

/** Nur für Tests: gezeichneter Halter anstelle der nativen 3D-Ansicht, damit die Bedienflächen über einem Modell beurteilt werden können. */
internal enum class Look { NONE, GREY, CLOUD, FEATURES, HEAT }

internal class Iso(val w: Float, val h: Float, val scale: Float = w / 92f, val cy: Float = h * .56f) {
    fun at(x: Double, y: Double, z: Double) = Offset(w / 2 + ((x - y) * .8 * scale).toFloat(), cy + (((x + y) * .4 - z * .95) * scale).toFloat())
    fun at(v: Vec3) = at(v.x, v.y, v.z)
}

@Composable
internal fun StagePlaceholder(look: Look, modifier: Modifier = Modifier) = Canvas(modifier) {
    drawRect(Brush.radialGradient(listOf(Color(0xFF26303C), Color(0xFF0D1117)), Offset(size.width / 2, size.height * .5f), size.maxDimension * .7f))
    val iso = Iso(size.width, size.height, minOf(size.width / 92f, size.height / 74f))
    for (i in -6..6) {
        drawLine(Color.White.copy(alpha = .06f), iso.at(i * 10.0, -60.0, 0.0), iso.at(i * 10.0, 60.0, 0.0))
        drawLine(Color.White.copy(alpha = .06f), iso.at(-60.0, i * 10.0, 0.0), iso.at(60.0, i * 10.0, 0.0))
    }
    if (look == Look.NONE) return@Canvas
    val top = when (look) { Look.FEATURES -> Color(0xFF6FD08C); Look.HEAT -> heatColor(.56f); else -> Color(0xFFC3CCD6) }
    val left = when (look) { Look.FEATURES -> Color(0xFF4E9E67); Look.HEAT -> heatColor(.3f); else -> Color(0xFF7F8B98) }
    val right = when (look) { Look.FEATURES -> Color(0xFF3F8455); Look.HEAT -> heatColor(.72f); else -> Color(0xFF99A5B2) }
    val alpha = if (look == Look.CLOUD) .35f else 1f
    box(iso, -31.0, -20.0, 31.0, 20.0, 0.0, 10.0, top.copy(alpha = alpha), left.copy(alpha = alpha), right.copy(alpha = alpha), if (look == Look.HEAT) Brush.linearGradient(listOf(heatColor(.2f), heatColor(.5f), heatColor(.85f)), iso.at(-31.0, 20.0, 10.0), iso.at(31.0, -20.0, 10.0)) else null)
    val shaft = if (look == Look.FEATURES) Color(0xFFB68CFF) else top
    cylinder(iso, 0.0, 0.0, 10.0, 24.0, 10.0, shaft.copy(alpha = alpha))
    val bore = if (look == Look.FEATURES) Color(0xFF5AB0FF) else Color(0xFF39434F)
    hole(iso, 0.0, 0.0, 24.0, 6.0, bore); hole(iso, -23.0, 12.0, 10.0, 4.0, bore); hole(iso, 23.0, -12.0, 10.0, 4.0, bore); hole(iso, 23.0, 12.0, 10.0, 4.0, bore); hole(iso, -23.0, -12.0, 10.0, 4.0, bore)
    if (look == Look.CLOUD) { val r = java.util.Random(7); repeat(2600) { val x = r.nextDouble() * 62 - 31; val y = r.nextDouble() * 40 - 20; drawCircle(Color(0xFFB9C7D6).copy(alpha = .75f), 1.6f, iso.at(x, y, 10 + r.nextGaussian() * .6)) } }
}

private fun DrawScope.poly(p: List<Offset>, color: Color, brush: Brush? = null) {
    val q = Path().apply { moveTo(p[0].x, p[0].y); p.drop(1).forEach { lineTo(it.x, it.y) }; close() }
    if (brush != null) drawPath(q, brush) else drawPath(q, color)
    drawPath(q, Color.Black.copy(alpha = .25f), style = Stroke(1.5f))
}
private fun DrawScope.box(i: Iso, x0: Double, y0: Double, x1: Double, y1: Double, z0: Double, z1: Double, t: Color, l: Color, r: Color, tb: Brush?) {
    poly(listOf(i.at(x0, y1, z0), i.at(x1, y1, z0), i.at(x1, y1, z1), i.at(x0, y1, z1)), color = l)
    poly(listOf(i.at(x1, y0, z0), i.at(x1, y1, z0), i.at(x1, y1, z1), i.at(x1, y0, z1)), color = r)
    poly(listOf(i.at(x0, y0, z1), i.at(x1, y0, z1), i.at(x1, y1, z1), i.at(x0, y1, z1)), color = t, brush = tb)
}
private fun DrawScope.hole(i: Iso, x: Double, y: Double, z: Double, r: Double, c: Color) {
    val o = i.at(x, y, z); val rx = (r * .8 * 1.414 * i.scale).toFloat(); val ry = rx / 2
    drawOval(c, Offset(o.x - rx, o.y - ry), Size(rx * 2, ry * 2)); drawOval(Color.Black.copy(alpha = .35f), Offset(o.x - rx, o.y - ry), Size(rx * 2, ry * 2), style = Stroke(2f))
}
private fun DrawScope.cylinder(i: Iso, x: Double, y: Double, z0: Double, z1: Double, r: Double, c: Color) {
    val a = i.at(x, y, z0); val b = i.at(x, y, z1); val rx = (r * .8 * 1.414 * i.scale).toFloat(); val ry = rx / 2
    val dark = Color(c.red * .62f, c.green * .62f, c.blue * .62f, c.alpha)
    drawRect(Brush.horizontalGradient(listOf(dark, c, dark), a.x - rx, a.x + rx), Offset(a.x - rx, b.y), Size(rx * 2, a.y - b.y)); drawOval(dark, Offset(a.x - rx, a.y - ry), Size(rx * 2, ry * 2)); drawRect(Brush.horizontalGradient(listOf(dark, c, dark), a.x - rx, a.x + rx), Offset(a.x - rx, b.y), Size(rx * 2, a.y - b.y))
    drawOval(c, Offset(b.x - rx, b.y - ry), Size(rx * 2, ry * 2))
}
