package ch.scany.ui.scan

import android.view.WindowManager
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.ui.layout.onSizeChanged
import androidx.compose.ui.platform.LocalContext
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import androidx.lifecycle.compose.LifecycleStartEffect
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.lifecycle.viewmodel.compose.viewModel
import ch.scany.core.Viewer3D
import ch.scany.ui.components.findActivity
import ch.scany.ui.components.rememberCameraRequest

@Composable
fun ScanScreen(onBack: () -> Unit, onHelp: () -> Unit, onOpenEditor: (projectId: String, itemId: String) -> Unit, vm: ScanViewModel = viewModel()) {
    val ui by vm.ui.collectAsStateWithLifecycle()
    val viewer by vm.viewer.collectAsStateWithLifecycle()
    val camera = rememberCameraRequest(vm::connect)
    val appContext = androidx.compose.ui.platform.LocalContext.current.applicationContext
    val back by rememberUpdatedState(onBack); val open by rememberUpdatedState(onOpenEditor)

    Immersive()
    LifecycleStartEffect(vm) { vm.onStart(); onStopOrDispose { vm.onStop() } }
    LaunchedEffect(vm) { vm.events.collect { when (it) { is ScanEvent.OpenEditor -> open(it.projectId, it.itemId); ScanEvent.Leave -> back() } } }

    val actions = remember(vm, appContext) {
        ScanActions(back = { back() }, toggle = vm::toggle, finish = vm::finish, discard = { vm.discard() }, rewind = { vm.rewind() }, setControl = vm::setControl, resetControls = { vm.resetControls() },
            setFollow = vm::setFollow, connect = vm::connect, requestCamera = { camera() }, help = onHelp, restartPreview = { vm.restartPreview() }, restartApp = { ch.scany.usb.ScannerConnection.restartApp(appContext) }, messageShown = { vm.messageShown() })
    }
    ScanScreenContent(ui, actions, vm.frames) { m ->
        viewer?.let { Viewer3D(it, m.onSizeChanged { s -> vm.viewWidth = s.width; vm.viewHeight = s.height }, continuous = ui.phase == ScanPhase.Scanning || ui.phase == ScanPhase.Preview) }
    }
}

/** Systemleisten ausblenden und Bildschirm eingeschaltet lassen, solange der Scan-Bildschirm offen ist. */
@Composable
private fun Immersive() {
    val ctx = LocalContext.current
    DisposableEffect(Unit) {
        val w = ctx.findActivity()?.window
        val c = w?.let { WindowCompat.getInsetsController(it, it.decorView) }
        w?.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        c?.systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
        c?.hide(WindowInsetsCompat.Type.systemBars())
        onDispose { w?.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON); c?.show(WindowInsetsCompat.Type.systemBars()) }
    }
}
