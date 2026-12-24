package ch.scany.usb

import android.Manifest
import android.app.Application
import android.content.Intent
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbManager
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.Shadows.shadowOf

/** Ablauf ohne echte Hardware: Erkennen, Berechtigungen, Trennen. Das Öffnen selbst braucht den nativen Kern und endet hier mit einer Meldung. */
@RunWith(RobolectricTestRunner::class)
class ScannerConnectionTest {
    private val app: Application = RuntimeEnvironment.getApplication()
    private val usb = app.getSystemService(UsbManager::class.java)

    private fun device(name: String, vid: Int = 0x2BC5, pid: Int = 0x06DA): UsbDevice {
        val cfg = java.lang.reflect.Array.newInstance(Class.forName("android.hardware.usb.UsbConfiguration"), 0)
        val b = Class.forName("android.hardware.usb.UsbDevice\$Builder").constructors.first().newInstance(name, vid, pid, 0xEF, 2, 1, "Orbbec", "Otter", "1.0", cfg, null, false, false, false, false, false)
        val reader = Class.forName("android.hardware.usb.IUsbSerialReader")
        val proxy = java.lang.reflect.Proxy.newProxyInstance(reader.classLoader, arrayOf(reader)) { _, _, _ -> null }
        return b.javaClass.methods.first { it.name == "build" }.invoke(b, proxy) as UsbDevice
    }
    private fun await(c: ScannerConnection, what: String, test: (ConnectionState) -> Boolean): ConnectionState {
        val end = System.currentTimeMillis() + 6000
        while (System.currentTimeMillis() < end) { shadowOf(android.os.Looper.getMainLooper()).idle(); if (test(c.state.value)) return c.state.value; Thread.sleep(20) }
        throw AssertionError("Erwartet: $what, ist: ${c.state.value}")
    }

    @Test fun permissionFlow() {
        val shadow = shadowOf(usb)
        val c = ScannerConnection(app, longArrayOf(60, 60)); c.setVisible(true)
        await(c, "kein Gerät") { it == ConnectionState.NoDevice }
        assertEquals(UsbPresence(), c.presence.value)

        shadow.addOrUpdateUsbDevice(device("/dev/bus/usb/001/001", vid = 0x1234), true)
        c.refresh(); Thread.sleep(100); assertEquals(ConnectionState.NoDevice, c.state.value)
        // Fremde Geräte werden gezeigt, damit klar ist, was das Handy am Anschluss sieht
        assertEquals(1, c.presence.value.others.size); assertTrue(c.presence.value.others[0], "1234" in c.presence.value.others[0]); assertTrue(!c.presence.value.scannerListed)

        val otter = device("/dev/bus/usb/001/002")
        shadow.addOrUpdateUsbDevice(otter, false)
        app.sendBroadcast(Intent(UsbManager.ACTION_USB_DEVICE_ATTACHED).putExtra(UsbManager.EXTRA_DEVICE, otter))
        await(c, "Kamera-Berechtigung") { it == ConnectionState.NeedCameraPermission("CR-Scan Otter") }

        shadowOf(app).grantPermissions(Manifest.permission.CAMERA)
        c.connect()
        await(c, "USB-Freigabe") { it is ConnectionState.NeedUsbPermission && !it.denied }

        app.sendBroadcast(Intent(ScannerConnection.ACTION_PERMISSION).setPackage(app.packageName).putExtra(UsbManager.EXTRA_DEVICE, otter).putExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false))
        await(c, "abgelehnt") { it is ConnectionState.NeedUsbPermission && it.denied }

        shadow.addOrUpdateUsbDevice(otter, true); c.connect()
        assertTrue(c.presence.value.scannerListed)
        // Ohne nativen Kern scheitert das Öffnen: je nach Ursache sofort (Kern fehlt) oder nach den selbsttätigen Wiederholungen
        val seen = HashSet<Int>()
        val e = await(c, "Fehler ohne nativen Kern") { (it as? ConnectionState.Connecting)?.let { x -> seen += x.attempt }; it is ConnectionState.Error } as ConnectionState.Error
        assertTrue(e.message.isNotBlank())
        assertTrue("Versuche: $seen, Protokoll: ${AppLog.all().takeLast(6)}", AppLog.all().any { "Öffnen fehlgeschlagen" in it })
        // Nach dem Fehler bleibt es ruhig, bis der Benutzer es erneut verlangt
        Thread.sleep(300); assertTrue(c.state.value is ConnectionState.Error)

        shadow.removeUsbDevice(otter)
        await(c, "wieder ohne Gerät") { it == ConnectionState.NoDevice }
        c.setVisible(false)
    }
}
