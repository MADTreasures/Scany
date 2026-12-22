package ch.scany.usb

import ch.scany.data.ScanConfig
import ch.scany.ui.scan.ScanPhase
import ch.scany.ui.scan.ScanUiState
import ch.scany.ui.scan.Tone
import ch.scany.ui.scan.distanceFraction
import ch.scany.ui.scan.guidance
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

@RunWith(RobolectricTestRunner::class)
class UsbLogicTest {
    @Test fun descriptorSummary() {
        val dev = byteArrayOf(18, 1, 0x10, 0x03, 0xEF.toByte(), 2, 1, 9, 0xC5.toByte(), 0x2B, 0xDA.toByte(), 0x06, 0, 1, 1, 2, 3, 1)
        val cfg = byteArrayOf(9, 2, 27, 0, 2, 1, 0, 0x80.toByte(), 112)
        val itf = byteArrayOf(9, 4, 0, 0, 1, 0x0E, 1, 0, 0) + byteArrayOf(9, 4, 1, 0, 1, 0x0E, 2, 0, 0)
        val s = UsbSummary.parse(dev + cfg + itf)!!
        assertEquals(0x2BC5, s.vendorId); assertEquals(0x06DA, s.productId)
        assertEquals("3.1", s.usbVersion); assertTrue(s.superSpeed)
        assertEquals(896, s.maxPowerMa)
        assertEquals(listOf("Video-Steuerung", "Video-Datenstrom"), s.interfaces.map { it.name })
        assertNull(UsbSummary.parse(ByteArray(4)))
        // abgeschnittene Deskriptoren dürfen nicht abstürzen
        for (n in 18 until (dev + cfg + itf).size) UsbSummary.parse((dev + cfg + itf).copyOf(n))
    }

    @Test fun buttonsFireOncePerPress() {
        val t = ButtonTracker()
        assertEquals(emptyList<Int>(), t.update(listOf(1 to 4L)))
        assertEquals(emptyList<Int>(), t.update(listOf(1 to 4L)))
        assertEquals(listOf(1), t.update(listOf(1 to 5L)))
        assertEquals(listOf(2, 1), t.update(listOf(1 to 8L, 2 to 7L)))
    }

    @Test fun statusParsing() {
        val s = ScanStatus.parse("""{"state":"scanning","error":null,"fpsTrack":27.5,"distance":212.4,"distanceState":-1,"rangeMin":160,"rangeMax":300,"tracking":"good","keyframes":42,"points":1234567,"size":[12.5,8,3],"buttons":[{"code":1,"seq":3}],"warnings":["zu dunkel"]}""")
        assertEquals("scanning", s.state); assertEquals("", s.error); assertEquals(1234567L, s.points); assertEquals(listOf(1 to 3L), s.buttons); assertEquals(listOf("zu dunkel"), s.warnings)
        assertEquals("connecting", ScanStatus.parse("{}").state)
    }

    @Test fun controlsAcceptBooleans() {
        val i = ScannerInfo.parse(org.json.JSONObject("""{"controls":[{"key":"irAuto","label":"Auto","value":true,"min":0,"max":1,"step":1,"def":1},{"key":"x","min":5,"max":5}]}"""), 0x06DA)
        assertEquals("CR-Scan Otter", i.model); assertEquals(1, i.controls.size); assertTrue(i.controls[0].isSwitch); assertEquals(1f, i.controls[0].value)
    }

    @Test fun guidancePriorities() {
        val con = ConnectionState.Connected(1, ScannerInfo("CR-Scan Otter"))
        fun ui(st: ScanStatus, rec: Boolean = true) = ScanUiState(connection = con, status = st, recording = rec)
        val lost = ui(ScanStatus(state = "scanning", tracking = "lost", distanceState = -2))
        assertEquals("Position verloren", guidance(lost)!!.title)
        assertEquals("Viel zu nah", guidance(ui(ScanStatus(state = "scanning", tracking = "good", distanceState = -2)))!!.title)
        assertEquals(Tone.Good, guidance(ui(ScanStatus(state = "scanning", tracking = "good")))!!.tone)
        assertEquals(ScanPhase.DeviceLost, lost.copy(connection = ConnectionState.Lost("CR-Scan Otter", true, 9)).phase)
        assertEquals(ScanPhase.NoScanner, ScanUiState().phase)
    }

    @Test fun distanceScale() {
        assertNull(distanceFraction(0f, 100f, 200f))
        assertEquals(.3f, distanceFraction(100f, 100f, 200f)!!, 1e-4f)
        assertEquals(.7f, distanceFraction(200f, 100f, 200f)!!, 1e-4f)
        assertEquals(1f, distanceFraction(900f, 100f, 200f)!!, 1e-4f)
    }

    @Test fun configKeepsValues() {
        val c = ScanConfig(mode = "body", voxel = .35f, fps = 30, color = false)
        assertEquals(c, ScanConfig.fromJson(c.toJson()))
        assertEquals(15, ScanConfig().effectiveFps(false)); assertEquals(30, ScanConfig().effectiveFps(true))
    }
}
