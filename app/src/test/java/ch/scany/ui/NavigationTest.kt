package ch.scany.ui

import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createEmptyComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.test.core.app.ActivityScenario
import ch.scany.MainActivity
import ch.scany.scany
import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config

/** Startet die echte App ohne native Bibliothek: Kein Bildschirm darf dabei abstürzen. */
@RunWith(RobolectricTestRunner::class)
@Config(qualifiers = "w384dp-h832dp-port-xhdpi")
class NavigationTest {
    @get:Rule val rule = createEmptyComposeRule()
    private val app get() = RuntimeEnvironment.getApplication().scany
    private fun launch() = ActivityScenario.launch(MainActivity::class.java)

    @Test fun settingsHelpDiagnosisLicenses() {
        launch().use {
        rule.onNodeWithText("Kein Scanner angeschlossen").assertIsDisplayed()
        rule.onNodeWithContentDescription("Einstellungen").performClick()
        rule.onNodeWithText("Diagnose").performScrollTo().performClick()
        rule.onNodeWithText("Genauigkeit prüfen").assertExists()
        rule.onNodeWithContentDescription("Zurück").performClick()
        rule.onNodeWithText("Lizenzen").performScrollTo().performClick()
        rule.waitUntil(5000) { rule.onAllNodesWithText("Danksagung").fetchSemanticsNodes().isNotEmpty() }
        rule.onNodeWithContentDescription("Zurück").performClick()
        rule.onNodeWithContentDescription("Zurück").performClick()
        rule.onNodeWithText("Anleitung öffnen").performClick()
        rule.onNodeWithText("So schliesst du an").assertExists()
        }
    }

    @Test fun projectsAndScanWithoutScanner() {
        app.store.create("Testteil")
        launch().use { projects() }
    }

    private fun projects() {
        val store = app.store
        rule.waitUntil(5000) { rule.onAllNodesWithText("Testteil").fetchSemanticsNodes().isNotEmpty() }

        rule.onNodeWithContentDescription("Aktionen für Testteil").performClick()
        rule.onNodeWithText("Weiterer Scan").performClick()
        rule.onNodeWithText("Körper").performClick()
        rule.onNodeWithText("Weiter zur Vorschau").performClick()
        rule.onNodeWithText("Kein Scanner angeschlossen").assertIsDisplayed()
        assertEquals("body", app.settings.scan.value.mode)
        rule.onNodeWithContentDescription("Zurück").performClick()
        rule.onNodeWithContentDescription("Zurück").performClick()

        rule.onNodeWithContentDescription("Aktionen für Testteil").performClick()
        rule.onNodeWithText("Löschen").performClick()
        rule.onNodeWithText("Projekt löschen?").assertIsDisplayed()
        rule.onNodeWithText("Löschen").performClick()
        rule.waitUntil(5000) { store.list().isEmpty() }
    }
}
