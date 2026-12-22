package ch.scany.ui.editor

import ch.scany.ui.editor.logic.featureDistance
import ch.scany.ui.editor.logic.highlightOf
import ch.scany.ui.editor.logic.inPlaneU
import ch.scany.ui.editor.logic.labelsOf
import ch.scany.ui.editor.logic.measurementText
import ch.scany.ui.editor.logic.overlaysOf
import ch.scany.ui.editor.panels.Light
import ch.scany.ui.editor.panels.Screw
import ch.scany.ui.editor.panels.checkLines
import ch.scany.ui.editor.panels.needsRounding
import ch.scany.ui.editor.panels.relationText
import ch.scany.ui.editor.panels.roundOrNull
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

@RunWith(RobolectricTestRunner::class)
class EditorLogicTest {
    private fun near(a: Vec3, b: Vec3, eps: Double = 1e-9) = assertTrue("$a != $b", (a - b).length < eps)
    private val info = DocInfo(hasMesh = true, size = Vec3(60.0, 40.0, 20.0), center = Vec3(5.0, 0.0, 10.0))

    @Test fun poseInverseAndProduct() {
        val p = Pose.translation(Vec3(3.0, -2.0, 7.0)) * Pose.rotation(20.0, -35.0, 80.0)
        val x = Vec3(1.5, 2.5, -4.0)
        near(x, p.inverse().point(p.point(x))); near(x, (p.inverse() * p).point(x))
        assertTrue((p * p.inverse()).m.zip(Pose.IDENTITY.m).all { (a, b) -> kotlin.math.abs(a - b) < 1e-9 })
        near(Vec3(0.0, 1.0, 0.0), Pose.rotation(0.0, 0.0, 90.0).dir(Vec3.X))
    }

    @Test fun planeMovesWithPose() {
        val p = Pose.translation(Vec3(3.0, -2.0, 7.0)) * Pose.rotation(20.0, -35.0, 80.0)
        val n = Vec3(1.0, 2.0, -1.0).normalized(); val d = 4.0
        val x = Vec3(9.0, -3.0, 2.0)
        val (n2, d2) = p.plane(n, d)
        assertEquals(n.dot(x) + d, n2.dot(p.point(x)) + d2, 1e-9)
    }

    @Test fun cutPlaneKeepsPositiveSide() {
        val c = CutPlane(CutAxis.Z, .25f)
        assertEquals(5.0, c.position(info), .02)
        assertTrue(c.normal.dot(Vec3(0.0, 0.0, 18.0)) + c.d(info) > 0)
        assertTrue(c.normal.dot(Vec3(0.0, 0.0, 2.0)) + c.d(info) < 0)
        val f = c.copy(flip = true)
        assertTrue(f.normal.dot(Vec3(0.0, 0.0, 2.0)) + f.d(info) > 0)
        assertEquals(c.position(info), f.position(info), 1e-9)
    }

    @Test fun cutPlaneThroughPoints() {
        val pts = listOf(Vec3(0.0, 0.0, 4.0), Vec3(10.0, 0.0, 4.0), Vec3(0.0, 10.0, 4.0))
        val c = CutPlane(CutAxis.POINTS, points = pts)
        assertTrue(c.complete); assertFalse(c.copy(points = pts.take(2)).complete)
        pts.forEach { assertEquals(0.0, c.normal.dot(it) + c.d(info), 1e-9) }
        val s = c.copy(shift = 3f)
        assertEquals(0.0, s.normal.dot(pts[0] + s.normal * 3.0) + s.d(info), 1e-6)
    }

    @Test fun featureParsingAndNames() {
        val o = JSONObject("""{"features":[{"id":7,"type":"bore","p":[1,2,3],"axis":[0,0,1],"radius":3.97,"diameter":7.94,"suggested":8,"through":true,"neighbors":[1,2]},{"id":9,"type":"bore","radius":2},{"id":3,"type":"neuartig"}]}""")
        val l = o.optJSONArray("features").mapObjects(Feature::from)
        val c = CadState(true, features = l)
        assertEquals("Bohrung 1", c.name(7)); assertEquals("Bohrung 2", c.name(9)); assertEquals(FeatureType.FREEFORM, l[2].type)
        assertEquals(4.0, l[1].diameter, 1e-9)
        assertTrue(needsRounding(l[0])); assertFalse(needsRounding(l[1]))
        assertEquals(listOf(FeatureType.BORE to 2, FeatureType.FREEFORM to 1), c.counts)
    }

    @Test fun distances() {
        val a = Feature(1, FeatureType.BORE, Vec3.ZERO, Vec3.Z); val b = Feature(2, FeatureType.BORE, Vec3(3.0, 4.0, 50.0), Vec3.Z)
        assertEquals(5.0, featureDistance(a, b), 1e-9)
        val e = Feature(3, FeatureType.PLANE, Vec3(10.0, 1.0, 1.0), Vec3.X)
        assertEquals(10.0, featureDistance(e, a), 1e-9); assertEquals(10.0, featureDistance(a, e), 1e-9)
    }

    @Test fun suggestions() {
        assertEquals(5.0, roundOrNull(4.93, .5, .15)!!, 1e-9); assertNull(roundOrNull(4.7, .5, .15)); assertNull(roundOrNull(5.0, .5, .15))
        assertEquals(Screw.M8, Screw.near(8.9)); assertEquals(Screw.M3, Screw.near(2.6))
        assertEquals(.2f, niceRange(.138), 1e-6f); assertEquals(.1f, niceRange(.1), 1e-6f); assertEquals(1f, niceRange(.6), 1e-6f)
    }

    @Test fun relationWording() {
        val c = CadState(true, features = listOf(Feature(3, FeatureType.PLANE), Feature(5, FeatureType.PLANE)))
        assertEquals("Ebene 1 ⟂ Ebene 2" to "89,60° → 90°", relationText(Relation("perpendicular", 3, 5, 89.6, 90.0), c))
    }

    @Test fun printLights() {
        val r = PrintReport(false, 2, 0, 1, 1.0, 1000.0, Vec3(10.0, 10.0, 10.0), 0.0, 90.0, 1.2, 0.0, 3.0, emptyList())
        val l = checkLines(r, .8)
        assertEquals(Light.BAD, l[0].light); assertEquals("2 Löcher", l[0].value); assertEquals(Light.OK, l[3].light); assertEquals(Light.BAD, l.maxOf { it.light })
    }

    @Test fun decorFollowsPose() {
        val pose = Pose.translation(Vec3(100.0, 0.0, 0.0))
        val item = ch.scany.data.ProjectItem("a", "Teil", ch.scany.data.ItemKind.MODEL, pose = pose.floats())
        val s = EditorState(loading = false, items = listOf(EditorItem(item, info, true)), activeId = "a", mode = Mode.CAD, tool = Tool.CAD_FEATURES, cad = CadState(true, features = listOf(Feature(4, FeatureType.BORE, Vec3(1.0, 2.0, 3.0), Vec3.Z, diameter = 8.0, length = 5.0)), selected = 4))
        near(Vec3(101.0, 2.0, 3.0), labelsOf(s).single().p)
        assertEquals("⌀ 8,00", labelsOf(s).single().text)
        val circle = overlaysOf(s).first { it.t == "circle" }
        near(Vec3(101.0, 2.0, 3.0), circle.pts[0]); assertEquals(4.0, circle.r, 1e-9)
        assertEquals(100.0 + 1, circle.json().getJSONArray("c").getDouble(0), 1e-9)
    }

    @Test fun inPlaneDirection() {
        listOf(Vec3.Z, Vec3.X, Vec3(1.0, 1.0, .2).normalized()).forEach { n -> val u = inPlaneU(n, 30.0); assertEquals(0.0, u.dot(n), 1e-9); assertEquals(1.0, u.length, 1e-9) }
    }

    @Test fun clipboardText() {
        val t = measurementText("Projekt", "Scan 1", listOf(Measurement(1, Tool.M_DISTANCE, "46,02 mm", listOf("Δx" to "46,02 mm"), Vec3.ZERO)))
        assertEquals("Projekt – Scan 1\n1. Abstand: 46,02 mm (Δx 46,02 mm)\n", t)
    }

    @Test fun coreInfoFields() {
        val i = DocInfo.from(JSONObject("""{"hasCloud":true,"hasMesh":true,"points":10,"faces":12,"closed":true,"size":[60,24,40],"center":[0,12,0],"canUndo":true,"undoName":"Glätten","up":"y"}"""))
        assertEquals("Höhe Y", i.axisNames[1]); assertEquals("Glätten", i.undoName); assertEquals(24.0, i.size.y, 1e-9)
        assertEquals("Höhe Z", DocInfo.from(JSONObject("{}")).axisNames[2])
        assertEquals("Der Wert ist zu gross.", "Der Wert ist zu groß.".swiss())
    }

    @Test fun highlightUsesSurfaces() {
        val l = listOf(Feature(1, FeatureType.BORE), Feature(2, FeatureType.CIRCLE, a = 9, b = 1), Feature(3, FeatureType.SLOT, neighbors = listOf(5, 6)), Feature(4, FeatureType.EDGE, a = 9, b = 5))
        fun ids(id: Int) = highlightOf(CadState(true, features = l, selected = id))
        assertEquals(listOf(1), ids(1)); assertEquals(listOf(1), ids(2)); assertEquals(listOf(5, 6), ids(3)); assertEquals(listOf(9, 5), ids(4)); assertTrue(ids(-1).isEmpty())
    }
}
