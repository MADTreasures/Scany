package ch.scany.usb

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.os.Build
import android.os.IBinder
import android.os.PowerManager
import androidx.core.app.NotificationCompat
import androidx.core.app.ServiceCompat
import androidx.core.content.ContextCompat
import ch.scany.MainActivity
import ch.scany.R

/** Vordergrunddienst während eines Scans: verhindert, dass Android App oder USB-Übertragung anhält. */
class ScanService : Service() {
    private var wake: PowerManager.WakeLock? = null

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        val nm = getSystemService(NotificationManager::class.java)
        nm.createNotificationChannel(NotificationChannel(CHANNEL, "Laufender Scan", NotificationManager.IMPORTANCE_LOW).apply { setShowBadge(false) })
        val open = PendingIntent.getActivity(this, 0, Intent(this, MainActivity::class.java).addFlags(Intent.FLAG_ACTIVITY_SINGLE_TOP), PendingIntent.FLAG_IMMUTABLE)
        val n: Notification = NotificationCompat.Builder(this, CHANNEL).setSmallIcon(R.drawable.ic_stat_scan).setContentTitle("Scan läuft")
            .setContentText("Scany hält die Verbindung zum Scanner offen.").setOngoing(true).setContentIntent(open).setColor(0xFF2ED3B7.toInt()).build()
        try {
            ServiceCompat.startForeground(this, 1, n, if (Build.VERSION.SDK_INT >= 29) ServiceInfo.FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE else 0)
        } catch (t: Throwable) {   // Scan läuft trotzdem weiter, solange die App sichtbar ist
            AppLog.add("Vordergrunddienst nicht möglich", t); stopSelf(); return START_NOT_STICKY
        }
        if (wake == null) wake = getSystemService(PowerManager::class.java).newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "scany:scan").apply { setReferenceCounted(false); acquire(2 * 60 * 60 * 1000L) }
        return START_NOT_STICKY
    }

    override fun onDestroy() { runCatching { wake?.release() }; wake = null; super.onDestroy() }

    companion object {
        private const val CHANNEL = "scan"
        fun start(c: Context) { runCatching { ContextCompat.startForegroundService(c, Intent(c, ScanService::class.java)) }.onFailure { AppLog.add("Dienst nicht gestartet", it) } }
        fun stop(c: Context) { runCatching { c.stopService(Intent(c, ScanService::class.java)) } }
    }
}
