package ch.scany.usb

import android.app.ActivityManager
import android.app.ApplicationExitInfo
import android.content.Context
import android.os.Build
import android.util.Log
import java.io.File
import java.io.FileOutputStream
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit

/**
 * Protokoll der App-Seite (USB, Berechtigungen, Dienst). Die letzten Zeilen liegen im Speicher für die Anzeige;
 * zusätzlich wird alles – samt den Zeilen des nativen Kerns – dauerhaft in eine Datei geschrieben, damit ein
 * Diagnosepaket auch frühere Sitzungen, Abstürze und fehlgeschlagene Anmeldeversuche enthält.
 */
object AppLog {
    private const val MAX = 500
    private const val FILE_MAX = 700_000L
    private val lines = ArrayDeque<String>()
    private val time = SimpleDateFormat("HH:mm:ss.SSS", Locale.GERMANY)
    private val io = Executors.newSingleThreadScheduledExecutor { Thread(it, "scany-log").apply { isDaemon = true } }
    @Volatile private var file: File? = null
    private var out: FileOutputStream? = null     // nur im Thread "scany-log"
    private var written = 0L
    private var nativeNext = 0L
    private var nativeOff = false

    @Synchronized fun add(msg: String, t: Throwable? = null) {
        if (t != null) Log.w("Scany", msg, t) else Log.i("Scany", msg)
        val line = time.format(Date()) + "  App: " + msg + (t?.let { " (${it.javaClass.simpleName}: ${it.message})" } ?: "")
        lines.addLast(line)
        while (lines.size > MAX) lines.removeFirst()
        if (file != null) io.execute { write(line) }
    }
    @Synchronized fun all(): List<String> = lines.toList()
    @Synchronized fun clear() = lines.clear()

    /** Einmal beim Start der App. [nativeLines] liefert neue Zeilen des Kerns ab einer laufenden Nummer; das erste Element ist die nächste Nummer. */
    fun init(context: Context, version: String, nativeLines: (Long) -> Array<String>) {
        if (file != null) return
        val dir = File(context.filesDir, "log").apply { mkdirs() }
        file = File(dir, "scany.log")
        val stamp = SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.GERMANY).format(Date())
        io.execute { write("==== $stamp  Start: Scany $version, ${Build.MANUFACTURER} ${Build.MODEL}, Android ${Build.VERSION.RELEASE} (API ${Build.VERSION.SDK_INT}) ====") }
        exitReasons(context).forEach { add(it) }
        val before = Thread.getDefaultUncaughtExceptionHandler()
        Thread.setDefaultUncaughtExceptionHandler { th, e ->
            // Direkt schreiben: Der Prozess endet gleich
            runCatching { File(dir, "scany.log").appendText(time.format(Date()) + "  App: ABSTURZ in ${th.name}: " + Log.getStackTraceString(e) + "\n") }
            before?.uncaughtException(th, e)
        }
        io.scheduleWithFixedDelay({
            if (nativeOff) return@scheduleWithFixedDelay
            try {
                val a = nativeLines(nativeNext)
                if (a.isNotEmpty()) { nativeNext = a[0].toLongOrNull() ?: nativeNext; for (i in 1 until a.size) write(a[i]) }
                flush()
            } catch (t: Throwable) { nativeOff = true; write(time.format(Date()) + "  App: Kern-Protokoll nicht lesbar (${t.javaClass.simpleName}: ${t.message})"); flush() }
        }, 1, 1, TimeUnit.SECONDS)
    }

    /** Dateien fürs Diagnosepaket: ältere zuerst. */
    fun files(): List<File> = file?.let { f -> listOf(File(f.path + ".1"), f).filter { it.isFile } } ?: emptyList()
    /** Wartet, bis alles Bisherige auf der Platte steht (für das Diagnosepaket). */
    fun sync() { runCatching { io.submit { flush() }.get(2, TimeUnit.SECONDS) } }

    private fun write(line: String) {
        val f = file ?: return
        try {
            if (out == null) { out = FileOutputStream(f, true); written = f.length() }
            val b = (line + "\n").toByteArray()
            out!!.write(b); written += b.size
            if (written > FILE_MAX) {
                out!!.close(); out = null
                val old = File(f.path + ".1"); old.delete(); f.renameTo(old)
            }
        } catch (_: Throwable) { runCatching { out?.close() }; out = null }
    }
    private fun flush() { runCatching { out?.flush() } }

    /** Wie frühere Läufe der App endeten (Absturz, vom System beendet, …) – das erklärt „plötzlich weg“. */
    private fun exitReasons(context: Context): List<String> {
        if (Build.VERSION.SDK_INT < 30) return emptyList()
        return runCatching {
            val am = context.getSystemService(ActivityManager::class.java) ?: return emptyList()
            val fmt = SimpleDateFormat("dd.MM. HH:mm:ss", Locale.GERMANY)
            am.getHistoricalProcessExitReasons(context.packageName, 0, 6).reversed().map { e ->
                val why = when (e.reason) {
                    ApplicationExitInfo.REASON_EXIT_SELF -> "selbst beendet"
                    ApplicationExitInfo.REASON_SIGNALED -> "Signal ${e.status}"
                    ApplicationExitInfo.REASON_LOW_MEMORY -> "zu wenig Arbeitsspeicher"
                    ApplicationExitInfo.REASON_CRASH -> "Absturz (App)"
                    ApplicationExitInfo.REASON_CRASH_NATIVE -> "Absturz (nativer Kern)"
                    ApplicationExitInfo.REASON_ANR -> "reagierte nicht mehr"
                    ApplicationExitInfo.REASON_INITIALIZATION_FAILURE -> "Start fehlgeschlagen"
                    ApplicationExitInfo.REASON_PERMISSION_CHANGE -> "Berechtigung geändert"
                    ApplicationExitInfo.REASON_EXCESSIVE_RESOURCE_USAGE -> "übermässiger Verbrauch"
                    ApplicationExitInfo.REASON_USER_REQUESTED -> "vom Benutzer beendet"
                    ApplicationExitInfo.REASON_USER_STOPPED -> "Benutzer gestoppt"
                    ApplicationExitInfo.REASON_DEPENDENCY_DIED -> "abhängiger Prozess beendet"
                    ApplicationExitInfo.REASON_FREEZER -> "vom System eingefroren"
                    ApplicationExitInfo.REASON_PACKAGE_UPDATED -> "App aktualisiert"
                    else -> "Grund ${e.reason}"
                }
                "Früherer Lauf endete ${fmt.format(Date(e.timestamp))}: $why" + (e.description?.takeIf { it.isNotBlank() }?.let { " – $it" } ?: "")
            }
        }.getOrDefault(emptyList())
    }
}

/** Verständliche Meldung für beliebige Fehler aus App oder nativem Kern. */
fun userMessage(t: Throwable): String = when (t) {
    is LinkageError -> "Der native Kern konnte nicht geladen werden (${t.message ?: t.javaClass.simpleName})."
    is OutOfMemoryError -> "Nicht genug Arbeitsspeicher."
    is SecurityException -> "Android hat den Zugriff verweigert: ${t.message}"
    else -> t.message?.takeIf { it.isNotBlank() } ?: t.javaClass.simpleName
}
