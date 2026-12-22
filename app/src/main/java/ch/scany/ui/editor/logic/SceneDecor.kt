package ch.scany.ui.editor.logic

import ch.scany.ui.components.fmt
import ch.scany.ui.editor.*

/** Reine Ableitungen aus dem Zustand: welche Hilfslinien und Beschriftungen die Ansicht zeigt (Weltkoordinaten). */
internal const val ColorSource = 0xFF5AB0FF.toInt()
internal const val ColorTarget = 0xFFFFB545.toInt()

internal fun featureLabel(f: Feature): String = when (f.type) {
    FeatureType.BORE, FeatureType.SHAFT, FeatureType.CIRCLE, FeatureType.SPHERE -> "⌀ ${fmt(f.diameter)}"
    FeatureType.CONE -> "${fmt(2 * f.angle, 1)}°"
    FeatureType.FILLET -> "R ${fmt(f.radius)}"
    FeatureType.EDGE -> "${fmt(f.angle, 1)}°"
    FeatureType.RECTANGLE, FeatureType.SLOT -> "${fmt(f.length)} × ${fmt(f.width)}"
    else -> ""
}

/** Einfärben lassen sich nur Flächen: Kreis, Rechteck und Langloch heben darum ihre zugehörigen Flächen hervor. */
internal fun highlightOf(c: CadState): List<Int> {
    val f = c.find(c.selected) ?: return emptyList()
    return when (f.type) {
        FeatureType.CIRCLE -> listOf(f.b)
        FeatureType.RECTANGLE, FeatureType.SLOT -> f.neighbors
        FeatureType.EDGE -> listOf(f.a, f.b)
        else -> listOf(f.id)
    }.filter { it >= 0 }
}

internal fun overlaysOf(s: EditorState): List<Geo> {
    val item = s.active ?: return emptyList()
    val pose = item.pose
    val out = ArrayList<Geo>()
    s.align?.let { a ->
        val sp = s.item(a.source)?.pose ?: Pose.IDENTITY; val tp = s.item(a.target)?.pose ?: Pose.IDENTITY
        if (a.mode == AlignMode.POINTS) {
            if (a.show != AlignShow.TARGET) a.sourcePts.forEach { out += Geo.point(sp.point(it), Geo.Info) }
            if (a.show != AlignShow.SOURCE) a.targetPts.forEach { out += Geo.point(tp.point(it), Geo.Warn) }
            if (a.show == AlignShow.BOTH) a.sourcePts.zip(a.targetPts).forEach { (x, y) -> out += Geo.line(sp.point(x), tp.point(y), "#FFFFFF") }
        }
        return out
    }
    val info = s.info ?: return out
    fun plane(c: CutPlane) {
        if (c.axis == CutAxis.POINTS) c.points.forEach { out += Geo.point(pose.point(it), Geo.Warn) }
        if (c.complete) out += Geo.plane(pose.point(c.origin(info)), pose.dir(c.normal), info.diagonal * 1.1)
    }
    when (s.mode) {
        Mode.EDIT -> {
            if (s.tool == Tool.CUT) plane(s.cut.plane)
            if (s.tool == Tool.HOLES) s.holes.orEmpty().take(40).forEach { h ->
                out += Geo.circle(h.center, h.normal, h.diameter / 2, if (h.index == s.holeSelected) Geo.Accent else Geo.Warn).moved(pose)
            }
        }
        Mode.CAD -> {
            s.cad.find(s.cad.selected)?.let { f -> out += featureGeos(f, info).map { it.moved(pose) } }
            val n = s.cad.add
            if (s.tool == Tool.CAD_ADD && n.point != null) out += newFeatureGeos(n).map { it.moved(pose) }
        }
        Mode.MEASURE -> {
            s.measure.list.forEach { m -> out += if (m.id == s.measure.selected) m.geos.map { it.copy(color = Geo.Warn) } else m.geos }
            s.measure.pending.forEach { out += Geo.point(it.p, Geo.Warn) }
            if (s.measure.pending.size == 2) out += Geo.line(s.measure.pending[0].p, s.measure.pending[1].p, Geo.Warn)
            if (s.tool == Tool.M_SECTION) plane(s.measure.section)
        }
        else -> Unit
    }
    return out
}

private fun featureGeos(f: Feature, info: DocInfo): List<Geo> = when (f.type) {
    FeatureType.BORE, FeatureType.SHAFT -> {
        val over = maxOf(f.length * .35, f.radius)
        listOf(Geo.axis(f.p - f.axis * over, f.axis, f.length + 2 * over), Geo.circle(f.p, f.axis, f.radius), Geo.circle(f.p + f.axis * f.length, f.axis, f.radius))
    }
    FeatureType.CONE -> listOf(Geo.axis(f.p - f.axis * f.length * .3, f.axis, f.length * 1.6), Geo.circle(f.p, f.axis, f.radius))
    FeatureType.CIRCLE -> listOf(Geo.circle(f.p, f.axis, f.radius), Geo.axis(f.p - f.axis * f.radius, f.axis, f.radius * 2))
    FeatureType.SPHERE -> listOf(Geo.point(f.p, Geo.Warn), Geo.circle(f.p, Vec3.Z, f.radius), Geo.circle(f.p, Vec3.X, f.radius))
    FeatureType.PLANE -> listOf(Geo.axis(f.p, f.axis, info.diagonal * .15))
    FeatureType.EDGE -> listOf(Geo.line(f.p, f.p + f.axis * f.length))
    FeatureType.RECTANGLE, FeatureType.SLOT -> listOf(rectangle(f.p, f.axis, f.u, f.length, f.width))
    FeatureType.FILLET -> listOf(Geo.axis(f.p, f.axis, f.length))
    FeatureType.FREEFORM -> emptyList()
}

private fun rectangle(c: Vec3, n: Vec3, u: Vec3, l: Double, w: Double): Geo {
    val v = n.cross(u).normalized(); val a = u.normalized() * (l / 2); val b = v * (w / 2)
    return Geo.polyline(listOf(c + a + b, c - a + b, c - a - b, c + a - b), closed = true)
}

/** Längsrichtung für neue Quader/Taschen: in der Fläche liegend, um [deg] gedreht. */
internal fun inPlaneU(n: Vec3, deg: Double): Vec3 {
    val ref = if (kotlin.math.abs(n.z) > .9) Vec3.X else Vec3.Z.cross(n).normalized()
    val u = (ref - n * ref.dot(n)).normalized(); val v = n.cross(u)
    val a = Math.toRadians(deg)
    return u * kotlin.math.cos(a) + v * kotlin.math.sin(a)
}

private fun newFeatureGeos(n: NewFeature): List<Geo> {
    val p = n.point ?: return emptyList()
    val h = when { n.shape == NewShape.BORE && n.through -> maxOf(n.diameter, 5.0); else -> n.depth }
    val end = if (n.shape == NewShape.BORE || n.shape == NewShape.POCKET) p - n.normal * h else p + n.normal * h
    return if (n.shape == NewShape.BORE || n.shape == NewShape.SHAFT) listOf(Geo.circle(p, n.normal, n.diameter / 2), Geo.circle(end, n.normal, n.diameter / 2, Geo.Info), Geo.line(p, end, Geo.Warn))
    else inPlaneU(n.normal, n.rotation).let { u -> listOf(rectangle(p, n.normal, u, n.length, n.width), rectangle(end, n.normal, u, n.length, n.width).copy(color = Geo.Info), Geo.line(p, end, Geo.Warn)) }
}

internal fun labelsOf(s: EditorState): List<Label3D> {
    val pose = s.active?.pose ?: return emptyList()
    s.align?.let { a ->
        if (a.mode != AlignMode.POINTS) return emptyList()
        val sp = s.item(a.source)?.pose ?: Pose.IDENTITY; val tp = s.item(a.target)?.pose ?: Pose.IDENTITY
        return (if (a.show != AlignShow.TARGET) a.sourcePts.mapIndexed { i, p -> Label3D("s:$i", sp.point(p), "${i + 1}", color = LabelColor.INFO) } else emptyList()) +
            (if (a.show != AlignShow.SOURCE) a.targetPts.mapIndexed { i, p -> Label3D("t:$i", tp.point(p), "${i + 1}", color = LabelColor.WARN) } else emptyList())
    }
    return when {
        s.mode == Mode.MEASURE -> s.measure.list.map { Label3D("measure:${it.id}", it.anchor, it.value, it.id == s.measure.selected) } +
            s.measure.pending.mapIndexed { i, p -> Label3D("p:$i", p.p, "${i + 1}", color = LabelColor.WARN) }
        s.mode == Mode.EDIT && s.tool == Tool.HOLES -> s.holes.orEmpty().take(12).map { Label3D("hole:${it.index}", pose.point(it.center), "⌀ ${fmt(it.diameter, 1)}", it.index == s.holeSelected) }
        s.mode == Mode.CAD -> {
            val f = s.cad.features
            val round = (if (s.cad.filter != null) s.cad.shown else f.filter { it.type == FeatureType.BORE || it.type == FeatureType.SHAFT }).filter { featureLabel(it).isNotEmpty() }.sortedByDescending { it.confidence }.take(12)
            val sel = s.cad.find(s.cad.selected)
            (round.filter { it.id != sel?.id } + listOfNotNull(sel)).map { Label3D("feature:${it.id}", pose.point(it.anchor), featureLabel(it).ifEmpty { s.cad.name(it.id) }, it.id == sel?.id) }
        }
        else -> emptyList()
    }
}
