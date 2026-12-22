package ch.scany.ui.components

import android.Manifest
import android.app.Activity
import android.content.Context
import android.content.ContextWrapper
import android.content.Intent
import android.net.Uri
import android.provider.Settings
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.*
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.ui.platform.LocalContext
import androidx.core.app.ActivityCompat
import ch.scany.ui.theme.ScanyColors

fun Context.findActivity(): Activity? { var c: Context? = this; while (c is ContextWrapper) { if (c is Activity) return c; c = c.baseContext }; return null }

/** Liefert eine Funktion, die die Kamera-Berechtigung anfragt; bei dauerhafter Ablehnung führt ein Dialog in die App-Einstellungen. */
@Composable
fun rememberCameraRequest(onGranted: () -> Unit): () -> Unit {
    val ctx = LocalContext.current
    var blocked by rememberSaveable { mutableStateOf(false) }
    val done by rememberUpdatedState(onGranted)
    val launcher = rememberLauncherForActivityResult(ActivityResultContracts.RequestPermission()) { ok ->
        if (ok) done()
        else blocked = ctx.findActivity()?.let { !ActivityCompat.shouldShowRequestPermissionRationale(it, Manifest.permission.CAMERA) } ?: false
    }
    if (blocked) AlertDialog(
        onDismissRequest = { blocked = false },
        title = { Text("Berechtigung ist blockiert") },
        text = { Text("Android fragt nicht mehr nach. Öffne die App-Einstellungen, tippe auf «Berechtigungen» → «Kamera» und wähle «Während der Nutzung der App zulassen».") },
        confirmButton = { TextButton({ blocked = false; ctx.startActivity(Intent(Settings.ACTION_APPLICATION_DETAILS_SETTINGS, Uri.fromParts("package", ctx.packageName, null)).addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)) }) { Text("Einstellungen öffnen") } },
        dismissButton = { TextButton({ blocked = false }) { Text("Abbrechen") } },
        containerColor = ScanyColors.surfaceHigh,
    )
    return remember(launcher) { { launcher.launch(Manifest.permission.CAMERA) } }
}
