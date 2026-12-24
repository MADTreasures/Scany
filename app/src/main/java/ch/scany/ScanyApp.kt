package ch.scany

import android.app.Application
import android.content.Context
import ch.scany.core.Native
import ch.scany.data.AppSettings
import ch.scany.data.ProjectStore
import ch.scany.usb.AppLog
import ch.scany.usb.PowerMonitor
import ch.scany.usb.ScannerConnection

/** Hält die Dienste, die länger leben als ein Bildschirm: Projekte, Einstellungen, Scanner-Verbindung, Stromüberwachung. */
class ScanyApp : Application() {
    override fun onCreate() {
        super.onCreate()
        AppLog.init(this, "${BuildConfig.VERSION_NAME} (${BuildConfig.VERSION_CODE})") { no -> Native.logDrain(no) }
    }
    val store by lazy { ProjectStore(this) }
    val settings by lazy { AppSettings(this) }
    val power by lazy { PowerMonitor(this) }
    val connection by lazy { ScannerConnection(this) }
}

val Context.scany: ScanyApp get() = applicationContext as ScanyApp
