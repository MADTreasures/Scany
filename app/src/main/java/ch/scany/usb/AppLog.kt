package ch.scany.usb

import android.util.Log
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/** Kleines Ringprotokoll der App-Seite (USB, Berechtigungen, Dienst); ergänzt das native Protokoll in der Diagnose. */
object AppLog {
    private const val MAX = 500
    private val lines = ArrayDeque<String>()
    private val time = SimpleDateFormat("HH:mm:ss.SSS", Locale.GERMANY)

    @Synchronized fun add(msg: String, t: Throwable? = null) {
        if (t != null) Log.w("Scany", msg, t) else Log.i("Scany", msg)
        lines.addLast(time.format(Date()) + "  App: " + msg + (t?.let { " (${it.javaClass.simpleName}: ${it.message})" } ?: ""))
        while (lines.size > MAX) lines.removeFirst()
    }
    @Synchronized fun all(): List<String> = lines.toList()
    @Synchronized fun clear() = lines.clear()
}

/** Verständliche Meldung für beliebige Fehler aus App oder nativem Kern. */
fun userMessage(t: Throwable): String = when (t) {
    is LinkageError -> "Der native Kern konnte nicht geladen werden (${t.message ?: t.javaClass.simpleName})."
    is OutOfMemoryError -> "Nicht genug Arbeitsspeicher."
    is SecurityException -> "Android hat den Zugriff verweigert: ${t.message}"
    else -> t.message?.takeIf { it.isNotBlank() } ?: t.javaClass.simpleName
}
