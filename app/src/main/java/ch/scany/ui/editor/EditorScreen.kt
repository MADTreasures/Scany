package ch.scany.ui.editor

import android.app.Application
import android.content.ActivityNotFoundException
import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.content.Intent
import android.net.Uri
import androidx.activity.compose.BackHandler
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.material3.SnackbarHostState
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalDensity
import androidx.core.content.FileProvider
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.compose.LifecycleEventEffect
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.lifecycle.viewmodel.compose.viewModel
import androidx.lifecycle.viewmodel.initializer
import androidx.lifecycle.viewmodel.viewModelFactory
import ch.scany.core.Viewer3D
import kotlinx.coroutines.flow.collectLatest
import java.io.File

/** Editor eines Projekts: Verarbeiten, Bearbeiten, CAD, Messen, Vergleich, Druck, Export. */
@Composable
fun EditorScreen(projectId: String, startItemId: String?, onBack: () -> Unit, onNewScan: (projectId: String) -> Unit) {
    val context = LocalContext.current
    val app = context.applicationContext as Application
    val vm: EditorViewModel = viewModel(key = "editor:$projectId", factory = viewModelFactory { initializer { EditorViewModel(app, projectId, startItemId) } })
    val state by vm.state.collectAsStateWithLifecycle()
    val labels = vm.sync.labels.collectAsStateWithLifecycle()
    val stroke = vm.sync.stroke.collectAsStateWithLifecycle()
    val snackbar = remember { SnackbarHostState() }
    val back by rememberUpdatedState(onBack)
    val newScan by rememberUpdatedState(onNewScan)
    vm.sync.density = LocalDensity.current.density

    val saveFile = rememberLauncherForActivityResult(ActivityResultContracts.CreateDocument("application/octet-stream")) { it?.let(vm.export::saveTo) }
    val saveZip = rememberLauncherForActivityResult(ActivityResultContracts.CreateDocument("application/zip")) { it?.let(vm.export::saveTo) }
    val openFiles = rememberLauncherForActivityResult(ActivityResultContracts.OpenMultipleDocuments()) { vm.items.import(it) }

    LaunchedEffect(vm) { vm.messages.collectLatest { snackbar.showSnackbar(it, withDismissAction = true) } }
    LaunchedEffect(vm) {
        vm.requests.collect { r ->
            when (r) {
                UiRequest.Back -> back()
                UiRequest.NewScan -> newScan(projectId)
                is UiRequest.PickSaveLocation -> (if (r.mime == "application/zip") saveZip else saveFile).launch(r.fileName)
                is UiRequest.Share -> context.startActivity(Intent.createChooser(shareIntent(context, r.files, r.mime), "Teilen"))
                is UiRequest.OpenWith -> openWith(context, r.file, r.mime)
                is UiRequest.Copy -> context.getSystemService(ClipboardManager::class.java).setPrimaryClip(ClipData.newPlainText("Messwerte", r.text))
            }
        }
    }
    LifecycleEventEffect(Lifecycle.Event.ON_START) { vm.onStart() }
    LifecycleEventEffect(Lifecycle.Event.ON_STOP) { vm.onStop() }

    BackHandler(enabled = state.itemsOpen || state.exportOpen || state.align != null || state.cad.role != null) {
        when {
            state.exportOpen -> vm.export.close()
            state.itemsOpen -> vm.items.open(false)
            state.cad.role != null -> vm.cad.pick(null)
            else -> vm.align.close()
        }
    }

    EditorContent(state, vm, { labels.value }, { stroke.value }, snackbar, onImport = { openFiles.launch(arrayOf("*/*")) }) { m -> Viewer3D(vm.viewer, m) }
}

private fun uris(context: Context, files: List<File>): ArrayList<Uri> = files.mapTo(ArrayList()) { FileProvider.getUriForFile(context, "${context.packageName}.files", it) }

private fun shareIntent(context: Context, files: List<File>, mime: String): Intent {
    val u = uris(context, files)
    val i = if (u.size == 1) Intent(Intent.ACTION_SEND).putExtra(Intent.EXTRA_STREAM, u.first()) else Intent(Intent.ACTION_SEND_MULTIPLE).putParcelableArrayListExtra(Intent.EXTRA_STREAM, u)
    // ClipData, damit die Leseberechtigung auch über den Auswahldialog weitergereicht wird
    return i.setType(mime).addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION).apply { clipData = ClipData.newRawUri("Modell", u.first()).also { c -> u.drop(1).forEach { c.addItem(ClipData.Item(it)) } } }
}

/** Slicer-Apps melden sich teils nur für „Öffnen“, teils nur für „Teilen“: zuerst öffnen, sonst teilen. */
private fun openWith(context: Context, file: File, mime: String) {
    val u = uris(context, listOf(file)).first()
    val view = Intent(Intent.ACTION_VIEW).setDataAndType(u, mime).addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
    val send = shareIntent(context, listOf(file), mime)
    try { context.startActivity(Intent.createChooser(view, "In Slicer öffnen").putExtra(Intent.EXTRA_INITIAL_INTENTS, arrayOf(send))) }
    catch (e: ActivityNotFoundException) { context.startActivity(Intent.createChooser(send, "An Slicer senden")) }
}
