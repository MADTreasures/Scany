package ch.scany.ui.settings

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.StrokeJoin
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.TextMeasurer
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.drawText
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.rememberTextMeasurer
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import ch.scany.scany
import ch.scany.ui.components.*
import ch.scany.ui.theme.ScanyColors
import ch.scany.usb.PowerState

@Composable
fun HelpScreen(onBack: () -> Unit) {
    val power by LocalContext.current.scany.power.state.collectAsStateWithLifecycle()
    HelpScreenContent(power, onBack)
}

@Composable
fun HelpScreenContent(power: PowerState, onBack: () -> Unit) = Page("Anschluss und Strom", onBack) {
    Panel(Modifier.fillMaxWidth()) {
        WiringDiagram(Modifier.fillMaxWidth().aspectRatio(1.22f))
        Spacer(Modifier.height(8.dp))
        Row(horizontalArrangement = Arrangement.spacedBy(20.dp)) { Legend(ScanyColors.accent, "Daten (USB 3)"); Legend(ScanyColors.warn, "Strom (USB-PD)") }
    }
    Panel(Modifier.fillMaxWidth()) {
        SectionTitle("So schliesst du an")
        Step(1, "Netzteil oder Powerbank an den Hub", "Mindestens 30 W, an den PD-Eingang des Hubs (oft mit «PD» oder «100 W» beschriftet).")
        Step(2, "Hub ans Handy", "Aktiver USB-C-Hub mit USB 3 (5 Gbit/s). Das Handy lädt jetzt – daran erkennst du, dass die Versorgung stimmt.")
        Step(3, "Scanner an den Hub", "Mit einem USB-3-Datenkabel. Reine Ladekabel übertragen keine oder nur langsame Daten.")
        Step(4, "Zugriff erlauben", "Kamera-Berechtigung und USB-Zugriff bestätigen. Wähle «Immer mit Scany öffnen», dann verbindet sich der Scanner nach einem Unterbruch ohne Nachfrage.")
    }
    Panel(Modifier.fillMaxWidth()) {
        SectionTitle("Mit dem Y-Kabel des Scanners")
        Body("Das Kabel mit Stromeingang versorgt nur den Scanner. Das Handy wird dabei nicht geladen.")
        Spacer(Modifier.height(8.dp))
        Step(1, "Scanner und Handy verbinden", "Noch ohne Netzteil am Kabel. Warten, bis die Startseite den Scanner als verbunden zeigt.")
        Step(2, "Netzteil dazustecken", "Erst jetzt den Stromeingang des Kabels versorgen.")
        Body("Zeigt die Startseite «Handy lädt – kein Scanner am Anschluss», sieht das Handy nur das Netzteil: alles abziehen und in dieser Reihenfolge neu verbinden.")
    }
    Panel(Modifier.fillMaxWidth()) {
        SectionTitle("Wenn der Scanner nicht erkannt wird")
        Bullet("Die Startseite sagt, was das Handy sieht", "«Kein Scanner am Anschluss» heisst: Das Handy selbst hat den Scanner nicht angemeldet, dann kann ihn keine App sehen. Das liegt an Kabel, Stecker oder Strom. Stecker ziehen, drei Sekunden warten, fest einstecken.")
        Bullet("Diagnosepaket", "Einstellungen → Diagnose. Das Paket enthält den Verlauf aller Anmeldeversuche, auch über Neustarts der App hinweg.")
    }
    Panel(Modifier.fillMaxWidth()) {
        SectionTitle("Stromversorgung jetzt")
        StatRow("Quelle", if (power.external) power.source else "Nur Akku", color = if (power.external) ScanyColors.ok else ScanyColors.warn)
        if (power.level >= 0) StatRow("Akku", "${power.level} %")
        power.currentMa?.let { StatRow(if (it >= 0) "Ladestrom" else "Entladestrom", "${fmt(kotlin.math.abs(it).toDouble(), 0)} mA") }
        power.temperature?.let { StatRow("Akkutemperatur", "${fmt(it.toDouble(), 1)} °C") }
        StatRow("Wärmezustand", power.thermalText, color = if (power.hot) ScanyColors.warn else ScanyColors.text)
    }
    Panel(Modifier.fillMaxWidth()) {
        SectionTitle("Warum ein aktiver Hub?")
        Body("Der Scanner braucht im Betrieb rund 1 A und kurzzeitig bis zu 2,7 A bei 5 V. Ein Handy liefert am USB-C-Anschluss meist nur 500–900 mA. Bei einer Lastspitze sinkt die Spannung, der Scanner startet neu und die Verbindung bricht für 3–6 Sekunden ab.")
        Spacer(Modifier.height(8.dp))
        Body("Scany verbindet sich in diesem Fall selbst wieder und behält den laufenden Scan. Dauerhaft hilft nur eine stabile Versorgung über den Hub.")
    }
    Panel(Modifier.fillMaxWidth()) {
        SectionTitle("Samsung Galaxy")
        Bullet("Automatische Sperre ausschalten", "Einstellungen → Sicherheit und Datenschutz → Automatische Sperre. Sie verhindert die Installation von Apps ausserhalb des Stores und kann USB-Verbindungen blockieren.")
        Bullet("USB im gesperrten Zustand", "Das Handy vor dem Einstecken entsperren. Gesperrt werden neue USB-Geräte nicht erkannt.")
        Bullet("Kamerazugriff", "In den Schnelleinstellungen muss «Kamerazugriff» eingeschaltet sein, sonst gibt Android den Scanner nicht frei.")
        Bullet("Energiesparmodus ausschalten", "Er drosselt den Prozessor und damit die Bildrate beim Scannen.")
    }
    Panel(Modifier.fillMaxWidth()) {
        SectionTitle("Leuchtring am Scanner")
        Led(ScanyColors.ok, "Grün pulsierend", "Eingeschaltet, noch nicht mit Scany verbunden")
        Led(Color(0xFF3D6BFF), "Blau", "Verbunden und bereit, Vorschau läuft")
        Led(Color(0xFF7CC8FF), "Hellblau", "Scan ist pausiert")
        Led(ScanyColors.ok, "Grün", "Scan läuft, gute Erfassung")
        Led(Color(0xFFFFD84A), "Gelb", "Erfassung unsicher, langsamer bewegen")
        Led(ScanyColors.error, "Rot blinkend", "Position verloren oder Störung")
        Hint("Solange Scany verbunden ist, steuert die App den Leuchtring. Nicht jedes Modell und jede Firmware unterstützt das.", Modifier.padding(top = 8.dp))
    }
    Panel(Modifier.fillMaxWidth()) {
        SectionTitle("Scanner wird nicht erkannt")
        Body("1. Kabel am Scanner und am Hub aus- und wieder einstecken, Stecker einmal wenden.\n2. Anderes USB-3-Datenkabel verwenden, möglichst kurz (bis 1 m).\n3. Hub zuerst mit Strom versorgen, dann den Scanner einstecken.\n4. Handy neu starten.\n5. Unter Einstellungen → Diagnose ein Diagnosepaket erstellen.")
    }
}

@Composable private fun Body(t: String) = Text(t, style = MaterialTheme.typography.bodyMedium, color = ScanyColors.textDim)
@Composable private fun Legend(c: Color, t: String) = Row(verticalAlignment = Alignment.CenterVertically) { Box(Modifier.width(22.dp).height(4.dp).clip(CircleShape).background(c)); Spacer(Modifier.width(8.dp)); Text(t, style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim) }
@Composable private fun Step(n: Int, t: String, d: String) = Row(Modifier.padding(vertical = 8.dp)) {
    Box(Modifier.size(30.dp).clip(CircleShape).background(ScanyColors.accentDim), contentAlignment = Alignment.Center) { Text("$n", color = ScanyColors.accent, style = MaterialTheme.typography.labelLarge) }
    Spacer(Modifier.width(14.dp))
    Column { Text(t, style = MaterialTheme.typography.titleMedium); Body(d) }
}
@Composable private fun Bullet(t: String, d: String) = Column(Modifier.padding(vertical = 6.dp)) { Text(t, style = MaterialTheme.typography.bodyLarge, fontWeight = FontWeight.Medium); Body(d) }
@Composable private fun Led(c: Color, t: String, d: String) = Row(Modifier.padding(vertical = 7.dp), verticalAlignment = Alignment.CenterVertically) {
    Box(Modifier.size(24.dp), contentAlignment = Alignment.Center) { Canvas(Modifier.size(22.dp)) { drawCircle(c.copy(alpha = .25f)); drawCircle(c, size.minDimension / 2 - 3.dp.toPx(), style = Stroke(3.dp.toPx())) } }
    Spacer(Modifier.width(14.dp))
    Column { Text(t, style = MaterialTheme.typography.bodyLarge); Text(d, style = MaterialTheme.typography.bodySmall, color = ScanyColors.textDim) }
}

/** Verkabelung: Handy ⇄ Hub ⇄ Scanner, darunter Netzteil/Powerbank → Hub. Gezeichnet in einem 360 × 295-Raster. */
@Composable
fun WiringDiagram(modifier: Modifier = Modifier) {
    val tm = rememberTextMeasurer()
    Canvas(modifier.semantics { contentDescription = "Anschlussplan: Handy und Scanner sind mit dem aktiven USB-C-Hub verbunden, die Powerbank oder das Netzteil speist den Hub." }) {
        val k = minOf(size.width / 360f, size.height / 295f)
        val ox = (size.width - 360f * k) / 2; val oy = (size.height - 295f * k) / 2
        fun p(x: Float, y: Float) = Offset(ox + x * k, oy + y * k)
        fun box(x: Float, y: Float, w: Float, h: Float, r: Float, fill: Brush, line: Color, lw: Float = 1.6f) {
            drawRoundRect(fill, p(x, y), Size(w * k, h * k), CornerRadius(r * k)); drawRoundRect(line, p(x, y), Size(w * k, h * k), CornerRadius(r * k), style = Stroke(lw * k))
        }
        fun cable(c: Color, pts: List<Offset>) {
            val path = Path().apply { moveTo(pts[0].x, pts[0].y); cubicTo(pts[1].x, pts[1].y, pts[2].x, pts[2].y, pts[3].x, pts[3].y) }
            drawPath(path, c.copy(alpha = .20f), style = Stroke(11f * k, cap = StrokeCap.Round))
            drawPath(path, c, style = Stroke(4f * k, cap = StrokeCap.Round))
        }
        fun plug(x: Float, y: Float, horizontal: Boolean, c: Color) {
            val w = if (horizontal) 15f else 11f; val h = if (horizontal) 11f else 15f
            drawRoundRect(ScanyColors.surfaceHighest, p(x - w / 2, y - h / 2), Size(w * k, h * k), CornerRadius(3f * k)); drawRoundRect(c, p(x - w / 2, y - h / 2), Size(w * k, h * k), CornerRadius(3f * k), style = Stroke(1.6f * k))
        }
        val body = Brush.linearGradient(listOf(Color(0xFF2B3644), Color(0xFF1B232E)), p(0f, 0f), p(360f, 295f)); val line = Color(0xFF5A6C80)

        // Kabel zuerst, Geräte darüber
        cable(ScanyColors.accent, listOf(p(84f, 104f), p(106f, 104f), p(110f, 104f), p(132f, 104f)))
        cable(ScanyColors.accent, listOf(p(228f, 104f), p(256f, 104f), p(256f, 142f), p(287f, 142f)))
        cable(ScanyColors.warn, listOf(p(180f, 214f), p(180f, 190f), p(180f, 160f), p(180f, 130f)))

        // Handy
        box(18f, 26f, 66f, 134f, 13f, body, line, 2f)
        box(23f, 32f, 56f, 122f, 8f, Brush.verticalGradient(listOf(Color(0xFF123B3A), Color(0xFF0B1418)), p(0f, 32f).y, p(0f, 154f).y), Color(0xFF24504C), 1f)
        cube(p(51f, 90f), 17f * k)
        // Hub
        box(132f, 78f, 96f, 52f, 12f, body, line, 2f)
        for (i in 0..2) box(150f + i * 22f, 99f, 14f, 7f, 2.5f, Brush.verticalGradient(listOf(Color(0xFF0B0E13), Color(0xFF0B0E13))), line, 1f)
        drawCircle(ScanyColors.ok, 2.8f * k, p(217f, 88f))
        // Scanner: stehendes Gehäuse mit Kameras und Leuchtring
        box(287f, 26f, 54f, 134f, 22f, body, line, 2f)
        for ((y, r) in listOf(48f to 9f, 74f to 6f, 100f to 9f)) { drawCircle(Color(0xFF0B0E13), r * k, p(314f, y)); drawCircle(line, r * k, p(314f, y), style = Stroke(1.6f * k)); drawCircle(ScanyColors.accent.copy(alpha = .75f), r * .38f * k, p(314f, y)) }
        drawCircle(ScanyColors.ok, 7f * k, p(314f, 130f), style = Stroke(2.6f * k))
        // Powerbank / Netzteil
        box(132f, 214f, 96f, 44f, 10f, body, line, 2f)
        bolt(p(180f, 236f), 13f * k)

        plug(91f, 104f, true, ScanyColors.accent); plug(125f, 104f, true, ScanyColors.accent)
        plug(235f, 104f, true, ScanyColors.accent); plug(280f, 142f, true, ScanyColors.accent)
        plug(180f, 137f, false, ScanyColors.warn); plug(180f, 207f, false, ScanyColors.warn)
        // Flussrichtung Strom
        val a = Path().apply { val c = p(180f, 168f); moveTo(c.x - 6f * k, c.y + 5f * k); lineTo(c.x, c.y - 4f * k); lineTo(c.x + 6f * k, c.y + 5f * k) }
        drawPath(a, ScanyColors.bg, style = Stroke(7f * k, cap = StrokeCap.Round, join = StrokeJoin.Round)); drawPath(a, ScanyColors.warn, style = Stroke(3.4f * k, cap = StrokeCap.Round, join = StrokeJoin.Round))

        label(tm, "Handy", null, p(51f, 168f), k); label(tm, "Aktiver Hub", null, p(180f, 40f), k); label(tm, "USB 3, 5 Gbit/s", ScanyColors.textDim, p(180f, 57f), k, 11f)
        label(tm, "Scanner", null, p(314f, 168f), k); label(tm, "Netzteil oder Powerbank", null, p(180f, 262f), k); label(tm, "USB-PD, ab 30 W", ScanyColors.textDim, p(180f, 279f), k, 11f)
        label(tm, "PD", ScanyColors.warn, p(203f, 134f), k, 12f)
    }
}

private fun DrawScope.label(tm: TextMeasurer, t: String, c: Color?, top: Offset, k: Float, size: Float = 13f) {
    val l = tm.measure(t, TextStyle(color = c ?: ScanyColors.text, fontSize = (size * k / density / fontScale).sp, fontWeight = if (c == null) FontWeight.SemiBold else FontWeight.Normal))
    drawText(l, topLeft = Offset(top.x - l.size.width / 2f, top.y))
}

private fun DrawScope.cube(c: Offset, r: Float) {
    val q = listOf(-90, -30, 30, 90, 150, 210).map { val a = Math.toRadians(it.toDouble()); Offset(c.x + r * kotlin.math.cos(a).toFloat(), c.y + r * kotlin.math.sin(a).toFloat()) }
    fun face(col: Color, v: List<Offset>) = drawPath(Path().apply { moveTo(v[0].x, v[0].y); v.drop(1).forEach { lineTo(it.x, it.y) }; close() }, col)
    face(Color(0xFF7DF2DE), listOf(q[0], q[1], c, q[5])); face(Color(0xFF1FA892), listOf(q[5], c, q[3], q[4])); face(Color(0xFF167565), listOf(q[1], q[2], q[3], c))
}

private fun DrawScope.bolt(c: Offset, r: Float) = drawPath(Path().apply {
    moveTo(c.x + r * .25f, c.y - r); lineTo(c.x - r * .6f, c.y + r * .15f); lineTo(c.x - r * .05f, c.y + r * .15f); lineTo(c.x - r * .25f, c.y + r); lineTo(c.x + r * .6f, c.y - r * .15f); lineTo(c.x + r * .05f, c.y - r * .15f); close()
}, ScanyColors.warn)

