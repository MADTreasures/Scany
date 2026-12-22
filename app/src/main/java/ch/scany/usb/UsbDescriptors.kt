package ch.scany.usb

/** Lesbare Zusammenfassung der USB-Rohdeskriptoren (Geräte-, Konfigurations-, Schnittstellen- und Endpunkt-Deskriptoren). */
data class UsbSummary(
    val vendorId: Int, val productId: Int, val bcdUsb: Int, val bcdDevice: Int, val maxPowerMa: Int, val interfaces: List<Interface>,
) {
    data class Interface(val number: Int, val alt: Int, val cls: Int, val sub: Int, val endpoints: Int, val name: String)
    /** Best-effort: Android nennt die Geschwindigkeit nicht; ein SuperSpeed-Gerät meldet an einem USB-2-Kabel bcdUSB 2.1. */
    val superSpeed get() = bcdUsb >= 0x0300
    val usbVersion get() = "%x.%x".format(bcdUsb shr 8, (bcdUsb shr 4) and 0xF)

    companion object {
        fun parse(raw: ByteArray?): UsbSummary? {
            if (raw == null || raw.size < 18 || raw[1].toInt() != 1) return null
            fun u8(i: Int) = raw[i].toInt() and 0xFF
            fun u16(i: Int) = u8(i) or (u8(i + 1) shl 8)
            val bcd = u16(2)
            var power = 0; val itf = ArrayList<Interface>()
            var i = u8(0)
            while (i + 1 < raw.size) {
                val len = u8(i); if (len < 2 || i + len > raw.size) break
                when (u8(i + 1)) {
                    2 -> if (len >= 9 && power == 0) power = u8(i + 8) * if (bcd >= 0x0300) 8 else 2
                    4 -> if (len >= 9) itf += Interface(u8(i + 2), u8(i + 3), u8(i + 5), u8(i + 6), u8(i + 4), className(u8(i + 5), u8(i + 6)))
                }
                i += len
            }
            return UsbSummary(u16(8), u16(10), bcd, u16(12), power, itf)
        }

        private fun className(c: Int, s: Int) = when (c) {
            0x01 -> "Audio"
            0x02 -> "Kommunikation"
            0x03 -> "HID"
            0x08 -> "Massenspeicher"
            0x0A -> "Daten (CDC)"
            0x0E -> if (s == 1) "Video-Steuerung" else "Video-Datenstrom"
            0xEF -> "Kombigerät"
            0xFF -> "Herstellerspezifisch"
            else -> "Klasse %02X".format(c)
        }
    }
}
