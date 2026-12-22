package ch.scany

import android.graphics.Color
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.SystemBarStyle
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.compose.animation.fadeIn
import androidx.compose.animation.fadeOut
import androidx.compose.animation.core.tween
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.material3.Surface
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.lifecycle.compose.dropUnlessResumed
import androidx.navigation.NavHostController
import androidx.navigation.NavType
import androidx.navigation.compose.NavHost
import androidx.navigation.compose.composable
import androidx.navigation.compose.rememberNavController
import androidx.navigation.navArgument
import ch.scany.ui.editor.EditorScreen
import ch.scany.ui.home.HomeScreen
import ch.scany.ui.scan.ScanScreen
import ch.scany.ui.scan.SetupScreen
import ch.scany.ui.settings.CalibrationScreen
import ch.scany.ui.settings.DiagnosisScreen
import ch.scany.ui.settings.HelpScreen
import ch.scany.ui.settings.LicensesScreen
import ch.scany.ui.settings.SettingsScreen
import ch.scany.ui.theme.ScanyColors
import ch.scany.ui.theme.ScanyTheme

class MainActivity : ComponentActivity() {
    override fun onCreate(savedInstanceState: Bundle?) {
        setTheme(R.style.Theme_Scany)
        enableEdgeToEdge(SystemBarStyle.dark(Color.TRANSPARENT), SystemBarStyle.dark(Color.TRANSPARENT))
        super.onCreate(savedInstanceState)
        setContent { ScanyTheme { Surface(Modifier.fillMaxSize(), color = ScanyColors.bg) { ScanyNav(rememberNavController()) } } }
    }

    // Start durch Einstecken des Scanners (USB_DEVICE_ATTACHED) landet hier bzw. in onNewIntent (singleTask);
    // in beiden Fällen genügt es, die Geräteliste neu zu prüfen.
    override fun onStart() { super.onStart(); scany.connection.setVisible(true); scany.power.refresh() }
    override fun onNewIntent(intent: android.content.Intent) { super.onNewIntent(intent); setIntent(intent); scany.connection.refresh() }
    override fun onStop() { scany.connection.setVisible(false); super.onStop() }
}

private object Routes {
    fun setup(project: String?) = "setup?project=${project.orEmpty()}"
    fun scan(project: String?) = "scan?project=${project.orEmpty()}"
    fun editor(project: String, item: String?) = "editor/$project?item=${item.orEmpty()}"
}

@Composable
private fun ScanyNav(nav: NavHostController) {
    val project = listOf(navArgument("project") { type = NavType.StringType; defaultValue = "" })
    fun pop() { if (!nav.popBackStack()) nav.navigate("home") { launchSingleTop = true } }
    NavHost(nav, "home", enterTransition = { fadeIn(tween(180)) }, exitTransition = { fadeOut(tween(140)) }) {
        composable("home") { HomeScreen(onOpen = { nav.navigate(Routes.editor(it, null)) { launchSingleTop = true } }, onNewScan = { nav.navigate(Routes.setup(it)) { launchSingleTop = true } },
            onSettings = dropUnlessResumed { nav.navigate("settings") }, onHelp = dropUnlessResumed { nav.navigate("help") }) }
        composable("setup?project={project}", project) { e ->
            val id = e.arguments?.getString("project").orEmpty().ifEmpty { null }
            SetupScreen(onBack = { pop() }, onContinue = dropUnlessResumed { nav.navigate(Routes.scan(id)) })
        }
        composable("scan?project={project}", project) {
            ScanScreen(onBack = { pop() }, onHelp = dropUnlessResumed { nav.navigate("help") }, onOpenEditor = { p, i -> nav.navigate(Routes.editor(p, i)) { popUpTo("home") } })
        }
        composable("editor/{project}?item={item}", listOf(navArgument("project") { type = NavType.StringType }, navArgument("item") { type = NavType.StringType; defaultValue = "" })) { e ->
            EditorScreen(projectId = e.arguments?.getString("project").orEmpty(), startItemId = e.arguments?.getString("item").orEmpty().ifEmpty { null }, onBack = { pop() },
                onNewScan = { nav.navigate(Routes.setup(it)) { popUpTo("home"); launchSingleTop = true } })
        }
        composable("settings") { SettingsScreen(onBack = { pop() }, onDiagnosis = dropUnlessResumed { nav.navigate("diagnosis") }, onHelp = dropUnlessResumed { nav.navigate("help") }, onLicenses = dropUnlessResumed { nav.navigate("licenses") }, onCalibration = dropUnlessResumed { nav.navigate("calibration") }) }
        composable("diagnosis") { DiagnosisScreen(onBack = { pop() }) }
        composable("calibration") { CalibrationScreen(onBack = { pop() }) }
        composable("help") { HelpScreen(onBack = { pop() }) }
        composable("licenses") { LicensesScreen(onBack = { pop() }) }
    }
}
