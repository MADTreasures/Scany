package ch.scany.usb

import android.content.Context
import android.media.AudioManager
import android.media.ToneGenerator
import android.os.Build
import android.os.VibrationEffect
import android.os.Vibrator
import android.os.VibratorManager
import ch.scany.data.AppSettings

/** Kurze Töne und Vibrationen, damit man beim Scannen nicht auf das Display schauen muss. */
class Feedback(context: Context, private val settings: AppSettings) {
    enum class Cue { START, PAUSE, LOST, FOUND, DONE, ERROR }

    private val vibrator: Vibrator? =
        if (Build.VERSION.SDK_INT >= 31) context.getSystemService(VibratorManager::class.java)?.defaultVibrator
        else @Suppress("DEPRECATION") context.getSystemService(Vibrator::class.java)
    private val tone: ToneGenerator? by lazy { runCatching { ToneGenerator(AudioManager.STREAM_MUSIC, 70) }.getOrNull() }

    fun play(c: Cue) {
        val p = settings.prefs.value
        if (p.sounds) runCatching {
            when (c) {
                Cue.START -> tone?.startTone(ToneGenerator.TONE_PROP_ACK, 160)
                Cue.PAUSE -> tone?.startTone(ToneGenerator.TONE_PROP_BEEP, 90)
                Cue.LOST -> tone?.startTone(ToneGenerator.TONE_PROP_NACK, 260)
                Cue.FOUND -> tone?.startTone(ToneGenerator.TONE_PROP_BEEP, 60)
                Cue.DONE -> tone?.startTone(ToneGenerator.TONE_PROP_ACK, 220)
                Cue.ERROR -> tone?.startTone(ToneGenerator.TONE_SUP_ERROR, 350)
            }
        }
        if (p.haptics) runCatching {
            vibrator?.vibrate(when (c) {
                Cue.START, Cue.FOUND -> VibrationEffect.createOneShot(35, 160)
                Cue.PAUSE -> VibrationEffect.createWaveform(longArrayOf(0, 25, 60, 25), -1)
                Cue.DONE -> VibrationEffect.createWaveform(longArrayOf(0, 30, 70, 60), -1)
                Cue.LOST, Cue.ERROR -> VibrationEffect.createWaveform(longArrayOf(0, 90, 70, 90), -1)
            })
        }
    }
    fun release() { runCatching { tone?.release() } }
}
