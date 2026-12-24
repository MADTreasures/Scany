package ch.scany.usb

import android.Manifest
import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.pm.PackageManager
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbInterface
import android.hardware.usb.UsbManager
import android.os.Build
import android.os.SystemClock
import androidx.core.content.ContextCompat
import androidx.core.content.IntentCompat
import ch.scany.core.Native
import ch.scany.core.json
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.asCoroutineDispatcher
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import org.json.JSONObject
import java.io.File
import java.util.concurrent.CopyOnWriteArraySet
import java.util.concurrent.Executors
import java.util.concurrent.locks.ReentrantReadWriteLock
import kotlin.concurrent.read
import kotlin.concurrent.write

/**
 * Findet den Scanner am USB-Anschluss, holt die Berechtigungen, öffnet ihn und stellt die Verbindung nach
 * einer Trennung selbst wieder her. Sämtliche Zustandswechsel laufen auf einem eigenen Thread nacheinander ab.
 */
class ScannerConnection(private val context: Context, private val retryDelaysMs: LongArray = longArrayOf(700, 1500, 2500, 4000)) {
    private val usb: UsbManager? = context.getSystemService(UsbManager::class.java)
    private val worker = Executors.newSingleThreadExecutor { Thread(it, "scanner-usb") }.asCoroutineDispatcher()
    private val scope = CoroutineScope(SupervisorJob() + worker)
    private val watchdog = Executors.newSingleThreadScheduledExecutor { Thread(it, "scanner-watch").apply { isDaemon = true } }
    /** Lesend: Handle benutzen. Schreibend: Handle wechseln oder schliessen. */
    private val lock = ReentrantReadWriteLock()

    private val _state = MutableStateFlow<ConnectionState>(ConnectionState.NoDevice)
    val state: StateFlow<ConnectionState> = _state.asStateFlow()
    private val _usbInfo = MutableStateFlow<UsbSummary?>(null)
    val usbInfo: StateFlow<UsbSummary?> = _usbInfo.asStateFlow()
    /** Was Android gerade am USB-Anschluss meldet – unabhängig davon, ob ein Scanner dabei ist. */
    private val _presence = MutableStateFlow(UsbPresence())
    val presence: StateFlow<UsbPresence> = _presence.asStateFlow()

    @Volatile private var handle = 0L
    private var device: UsbDevice? = null
    private var link: UsbDeviceConnection? = null
    private var claimed: List<UsbInterface> = emptyList()

    private var asked: String? = null      // Gerät, für das die USB-Freigabe bereits angefragt wurde
    private var denied: String? = null
    private var failed: String? = null     // Gerät, dessen Öffnen auch nach allen Wiederholungen fehlschlug
    private var tries = 0                  // gescheiterte Versuche für [tryName]
    private var tryName: String? = null
    private var retryAt = 0L
    private var seenSignature = ""         // zuletzt protokollierte Geräteliste
    /** Beginn des laufenden Arbeitsschritts (0 = keiner) und sein Name: daran erkennt der Wächter eine hängende Anmeldung. */
    @Volatile private var busySince = 0L
    @Volatile private var busyWhat = ""
    private var lostAt = 0L
    private var lostName = ""
    /** Verbindungen aus gescheiterten Fortsetzungen: Der Kern kann sie noch benutzen, deshalb erst nach dem nächsten Erfolg schliessen. */
    private val stale = ArrayList<UsbDeviceConnection>()
    /** Bis zu diesem Zeitpunkt ist ein Neustart des Scanners normal (Öffnen, Umschalten der Betriebsart). */
    @Volatile private var restartExpectedUntil = 0L

    /** Vom Scan-Bildschirm gesetzt: ein laufender Scan darf beim Trennen nicht verloren gehen. */
    @Volatile private var scanActive = false
    @Volatile private var visible = false

    /** Wird vor dem Schliessen bzw. nach dem Wechsel des Handles gerufen (0 = nichts mehr anzeigen). */
    fun interface HandleListener { fun onHandle(handle: Long) }
    private val listeners = CopyOnWriteArraySet<HandleListener>()
    fun addListener(l: HandleListener) { listeners += l; lock.read { if (handle != 0L) l.onHandle(handle) } }
    fun removeListener(l: HandleListener) { listeners -= l }

    private val receiver = object : BroadcastReceiver() {
        override fun onReceive(c: Context, i: Intent) {
            val dev = IntentCompat.getParcelableExtra(i, UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
            when (i.action) {
                ACTION_PERMISSION -> {
                    val ok = i.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)
                    AppLog.add("USB-Freigabe ${if (ok) "erteilt" else "abgelehnt"}: ${dev?.deviceName}")
                    scope.launch { denied = if (ok) null else dev?.deviceName ?: asked; evaluate(false) }
                }
                UsbManager.ACTION_USB_DEVICE_ATTACHED, UsbManager.ACTION_USB_DEVICE_DETACHED -> {
                    if (dev != null && dev.vendorId != ScannerIds.VENDOR) return
                    AppLog.add((if (i.action == UsbManager.ACTION_USB_DEVICE_ATTACHED) "Gerät angesteckt: " else "Gerät getrennt: ") + dev?.deviceName)
                    scope.launch { evaluate(false) }
                }
            }
        }
    }

    init {
        val f = IntentFilter(ACTION_PERMISSION).apply { addAction(UsbManager.ACTION_USB_DEVICE_ATTACHED); addAction(UsbManager.ACTION_USB_DEVICE_DETACHED) }
        ContextCompat.registerReceiver(context, receiver, f, ContextCompat.RECEIVER_NOT_EXPORTED)
        // Sicherheitsnetz: Bei Videogeräten kommen An-/Absteck-Meldungen nicht auf jedem Gerät zuverlässig an.
        scope.launch {
            while (isActive) {
                if (visible || scanActive || lostAt != 0L || retryAt != 0L) evaluate(false)
                delay(if (lostAt != 0L || retryAt != 0L || _state.value !is ConnectionState.Connected) 350 else 1000)
            }
        }
        // Wächter in einem eigenen Thread: meldet, wenn ein Schritt der Anmeldung nicht zurückkehrt.
        watchdog.scheduleWithFixedDelay({
            val since = busySince
            val hung = since != 0L && SystemClock.elapsedRealtime() - since > STUCK_MS
            if (hung && !_presence.value.stuck) AppLog.add("Anmeldung hängt seit ${(SystemClock.elapsedRealtime() - since) / 1000} s im Schritt «$busyWhat»")
            if (hung != _presence.value.stuck) _presence.value = _presence.value.copy(stuck = hung, stuckStep = if (hung) busyWhat else "")
        }, 2, 2, java.util.concurrent.TimeUnit.SECONDS)
    }
    private inline fun <T> step(what: String, block: () -> T): T {
        busyWhat = what; busySince = SystemClock.elapsedRealtime()
        try { return block() } finally { busySince = 0L }
    }

    // ---- Bedienung durch die Oberfläche -------------------------------------------------------------------

    fun setVisible(v: Boolean) { visible = v; if (v) refresh() }
    fun refresh() { scope.launch { evaluate(false) } }
    /** „Verbinden“/„Erneut versuchen“: fragt auch nach einer Ablehnung noch einmal. */
    fun connect() { scope.launch { failed = null; denied = null; asked = null; tries = 0; retryAt = 0L; evaluate(true) } }

    /** Vor dem Start der Kameras rufen: Der Scanner darf sich dabei kurz ab- und wieder anmelden. */
    fun expectRestart() { restartExpectedUntil = SystemClock.elapsedRealtime() + 10_000 }
    private fun lost(secondsLeft: Int) = ConnectionState.Lost(lostName, scanActive, secondsLeft, !scanActive && lostAt < restartExpectedUntil)

    fun beginScan() { scanActive = true }
    fun endScan() { scanActive = false; scope.launch { if (lostAt != 0L) closeNative(); evaluate(false) } }

    /** Der Kern meldet „lost“, obwohl das Gerät noch in der Liste steht (z. B. Neustart nach Spannungseinbruch). */
    fun reportLost(reported: Long) {
        scope.launch { if (handle == reported && lostAt == 0L) { AppLog.add("Kern meldet verlorene Verbindung"); markLost(); evaluate(false) } }
    }

    /** Führt [block] mit dem gültigen Handle aus; null, wenn kein Scanner offen ist. Nicht im Haupt-Thread aufrufen. */
    fun <T> use(block: (Long) -> T): T? = lock.read { if (handle == 0L) null else block(handle) }
    fun command(cmd: String, args: JSONObject = JSONObject()): JSONObject? =
        use { JSONObject(Native.scannerCommand(it, cmd, args.toString()).ifEmpty { "{}" }) }

    fun hasCameraPermission() = ContextCompat.checkSelfPermission(context, Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED
    fun rawDescriptors(): ByteArray? = runCatching { link?.rawDescriptors }.getOrNull()

    // ---- Zustandsmaschine (nur auf [worker]) --------------------------------------------------------------

    private fun find(): UsbDevice? {
        val list = runCatching { usb?.deviceList?.values?.toList() }.onFailure { AppLog.add("Geräteliste nicht lesbar", it) }.getOrNull() ?: emptyList()
        val all = list.filter { it.vendorId == ScannerIds.VENDOR }
        val dev = all.firstOrNull { it.productId in ScannerIds.names } ?: all.firstOrNull()
        // Jede Änderung dessen, was Android am Anschluss meldet, festhalten: Daran lässt sich später ablesen, ob das Handy
        // den Scanner überhaupt angemeldet hat (sonst liegt es an Kabel oder Strom, nicht an der App).
        val sig = list.sortedBy { it.deviceName }.joinToString { "%04X:%04X %s".format(it.vendorId, it.productId, it.deviceName.substringAfter("/dev/bus/usb/")) }
        if (sig != seenSignature) {
            seenSignature = sig
            AppLog.add(if (list.isEmpty()) "Android meldet kein USB-Gerät am Anschluss" else "Android meldet am USB-Anschluss: $sig")
        }
        val others = list.filter { it.vendorId != ScannerIds.VENDOR }.map { d ->
            val n = runCatching { d.productName }.getOrNull()?.takeIf { it.isNotBlank() } ?: if (d.deviceClass == 9) "USB-Hub" else "USB-Gerät"
            "%s (%04X:%04X)".format(n, d.vendorId, d.productId)
        }
        val p = _presence.value
        if (p.others != others || p.scannerListed != (dev != null)) _presence.value = p.copy(others = others, scannerListed = dev != null)
        return dev
    }

    private fun evaluate(user: Boolean) {
        val dev = find()
        if (handle != 0L && lostAt == 0L) {
            if (dev != null && dev.deviceName == device?.deviceName) return
            markLost()
        }
        if (dev == null) {
            asked = null; denied = null; failed = null; tries = 0; tryName = null; retryAt = 0L
            if (lostAt != 0L) {
                val left = ((RECONNECT_MS - (SystemClock.elapsedRealtime() - lostAt)) / 1000f)
                if (left > 0 || scanActive) { _state.value = lost(left.toInt().coerceAtLeast(0)); return }
                AppLog.add("Scanner kam nicht zurück"); closeNative(); lostAt = 0L
            }
            _usbInfo.value = null
            _state.value = ConnectionState.NoDevice
            return
        }
        val name = ScannerIds.name(dev.productId)
        if (!hasCameraPermission()) { _state.value = ConnectionState.NeedCameraPermission(name); return }
        if (runCatching { usb!!.hasPermission(dev) }.getOrDefault(false).not()) {
            if (denied != dev.deviceName && asked != dev.deviceName && (visible || user)) { asked = dev.deviceName; requestPermission(dev) }
            _state.value = ConnectionState.NeedUsbPermission(name, denied == dev.deviceName)
            return
        }
        if (failed == dev.deviceName && !user) return
        if (tryName != dev.deviceName) { tryName = dev.deviceName; tries = 0; retryAt = 0L }
        if (retryAt != 0L && !user) {
            if (SystemClock.elapsedRealtime() < retryAt) return
            AppLog.add("Öffnen: Versuch ${tries + 1} von ${retryDelaysMs.size + 1}")
        }
        retryAt = 0L
        open(dev, name)
    }

    private fun requestPermission(dev: UsbDevice) {
        AppLog.add("USB-Freigabe anfragen: ${dev.deviceName}")
        val flags = if (Build.VERSION.SDK_INT >= 31) PendingIntent.FLAG_MUTABLE or PendingIntent.FLAG_UPDATE_CURRENT else PendingIntent.FLAG_UPDATE_CURRENT
        val pi = PendingIntent.getBroadcast(context, 0, Intent(ACTION_PERMISSION).setPackage(context.packageName), flags)
        runCatching { usb?.requestPermission(dev, pi) }.onFailure { AppLog.add("Anfrage fehlgeschlagen", it) }
    }

    private fun open(dev: UsbDevice, name: String) {
        val old = if (scanActive) handle else 0L
        _state.value = ConnectionState.Connecting(name, tries + 1)
        expectRestart()
        var con: UsbDeviceConnection? = null
        val itfs = ArrayList<UsbInterface>()
        // Alte Verbindung bleibt offen, bis die neue steht; nur ihre Schnittstellen geben wir vorher frei
        if (old != 0L) { claimed.forEach { runCatching { link?.releaseInterface(it) } }; claimed = emptyList() }
        try {
            con = step("Gerät öffnen") { usb!!.openDevice(dev) } ?: throw IllegalStateException("Android konnte das Gerät nicht öffnen. Bitte das Kabel aus- und wieder einstecken.")
            val ids = HashSet<Int>()
            for (n in 0 until dev.interfaceCount) {
                val itf = dev.getInterface(n)
                if (!ids.add(itf.id)) continue
                if (step("Schnittstelle ${itf.id} beanspruchen") { con.claimInterface(itf, true) }) itfs += itf else AppLog.add("Schnittstelle ${itf.id} (Klasse ${itf.interfaceClass}) liess sich nicht beanspruchen")
            }
            val raw = con.rawDescriptors ?: ByteArray(0)
            val sum = UsbSummary.parse(raw)
            _usbInfo.value = sum
            AppLog.add("Öffne $name ${dev.deviceName}, USB ${sum?.usbVersion}, ${itfs.size}/${ids.size} Schnittstellen" + if (old != 0L) ", Scan fortsetzen" else "")
            val args = json(
                "dir" to File(context.filesDir, "scanner").apply { mkdirs() }.path,
                "speed" to if (sum?.superSpeed == true) "super" else "high",
                "api" to Build.VERSION.SDK_INT,
                "resume" to if (old != 0L) old else null,
                // Letzter selbsttätiger Versuch: Der Kern setzt den Anschluss des Scanners einmal zurück, falls er nicht antwortet
                "reset" to if (tries >= retryDelaysMs.size && tries > 0) true else null,
            )
            val h = step("Scanner abfragen") { Native.scannerOpen(con.fileDescriptor, raw, args.toString()) }
            if (h == 0L) throw IllegalStateException("Der Scanner antwortet nicht.")
            val info = runCatching { ScannerInfo.parse(JSONObject(Native.scannerCommand(h, "info", "{}")), dev.productId) }
                .getOrElse { AppLog.add("Geräteinformationen nicht lesbar", it); ScannerInfo(name, pid = dev.productId) }
            val oldLink = link; val oldClaimed = claimed
            lock.write { handle = h; device = dev; link = con; claimed = itfs }
            release(oldLink, oldClaimed); closeStale()
            lostAt = 0L; failed = null; tries = 0; retryAt = 0L
            step("Anzeige umschalten") { listeners.forEach { it.onHandle(h) } }
            AppLog.add("Verbunden: ${info.model}, Firmware ${info.firmware}")
            _state.value = ConnectionState.Connected(h, info)
        } catch (t: Throwable) {
            AppLog.add("Öffnen fehlgeschlagen", t)
            if (old != 0L && con != null) { itfs.forEach { i -> runCatching { con.releaseInterface(i) } }; stale += con } else release(con, itfs)
            if (find()?.deviceName != dev.deviceName) {   // Gerät hat sich währenddessen neu angemeldet -> weiter warten
                if (lostAt == 0L) { lostAt = SystemClock.elapsedRealtime(); lostName = name }
                _state.value = lost((RECONNECT_MS / 1000).toInt())
            } else if (lostAt != 0L && SystemClock.elapsedRealtime() - lostAt < RECONNECT_MS) {   // direkt nach dem Neustart oft noch nicht bereit
                _state.value = lost(((RECONNECT_MS - (SystemClock.elapsedRealtime() - lostAt)) / 1000).toInt())
            } else if (t !is LinkageError && tries < retryDelaysMs.size) {
                // Direkt nach dem Einstecken ist der Scanner oder der Anschluss manchmal noch nicht so weit: selbst erneut versuchen
                retryAt = SystemClock.elapsedRealtime() + retryDelaysMs[tries]; tries++
                _state.value = ConnectionState.Connecting(name, tries + 1)
            } else { failed = dev.deviceName; tries = 0; retryAt = 0L; _state.value = ConnectionState.Error(userMessage(t)) }
        }
    }

    private fun markLost() {
        lostAt = SystemClock.elapsedRealtime()
        lostName = device?.let { ScannerIds.name(it.productId) } ?: "Scanner"
        AppLog.add("Verbindung verloren ($lostName)" + if (scanActive) ", Scan bleibt erhalten" else "")
        failed = null
        if (!scanActive) closeNative()
        _state.value = lost((RECONNECT_MS / 1000).toInt())
    }

    private fun closeNative() {
        val h = handle
        if (h != 0L) {
            step("Anzeige abmelden") { listeners.forEach { it.onHandle(0L) } }
            step("Scanner schliessen") { lock.write { handle = 0L; runCatching { Native.scannerClose(h) }.onFailure { AppLog.add("Schliessen fehlgeschlagen", it) } } }
        }
        release(link, claimed); closeStale(); link = null; claimed = emptyList(); device = null
    }
    private fun closeStale() { stale.forEach { runCatching { it.close() } }; stale.clear() }

    private fun release(con: UsbDeviceConnection?, itfs: List<UsbInterface>) {
        if (con == null) return
        itfs.forEach { runCatching { con.releaseInterface(it) } }
        runCatching { con.close() }
    }

    companion object {
        /** Beendet den Prozess und startet die App neu: letzter Ausweg, wenn ein Schritt der Anmeldung hängt. */
        fun restartApp(context: Context) {
            AppLog.add("Neustart der App auf Wunsch"); AppLog.sync()
            runCatching {
                val launch = context.packageManager.getLaunchIntentForPackage(context.packageName)
                launch?.component?.let { context.startActivity(Intent.makeRestartActivityTask(it)) }
            }
            Runtime.getRuntime().exit(0)
        }
        const val ACTION_PERMISSION = "ch.scany.USB_PERMISSION"
        const val RECONNECT_MS = 15_000L
        const val STUCK_MS = 12_000L
    }
}
