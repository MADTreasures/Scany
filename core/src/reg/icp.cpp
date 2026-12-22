// Punkt-zu-Ebene-ICP mit robusten Gewichten, optionalem Farbterm und Prüfung der Bestimmtheit.
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <mutex>

#include "base/log.h"
#include "reg/reg_internal.h"

namespace scany {
namespace regi {
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat6 = Eigen::Matrix<double, 6, 6>;

static float luma(const Rgba& c) { return (0.299f * c[0] + 0.587f * c[1] + 0.114f * c[2]) / 255.f; }

std::shared_ptr<IcpTarget> prepareTarget(const PointCloud& dst, size_t maxPoints, bool color) {
  auto t = std::make_shared<IcpTarget>();
  thinToCount(dst, maxPoints, t->c);
  t->c = finiteOnly(t->c);
  PointCloud& c = t->c;
  t->orientedNormals = !c.empty() && c.N.size() == c.P.size();
  if (!t->orientedNormals) pcaNormals(c, 14, false);
  t->tree = std::make_unique<KdTree>(c.P);
  t->spacing = medianSpacing(c.P, *t->tree);
  // Normalen leicht glätten (nur ähnliche Nachbarn): weniger Rauschen, Kanten bleiben erhalten
  {
    std::vector<Vec3f> N2(c.N.size());
    t->border.assign(c.N.size(), 0);
    parallelRange(c.N.size(), 512, [&](size_t a, size_t b) {
      uint32_t id[12];
      float d2[12];
      for (size_t i = a; i < b; i++) {
        const int m = t->tree->knn(c.P[i], 12, kInf, id, d2);
        Vec3f s = c.N[i], off = Vec3f::Zero();
        float len = 0;
        for (int j = 0; j < m; j++) {
          Vec3f e = c.P[id[j]] - c.P[i];
          e -= e.dot(c.N[i]) * c.N[i];
          off += e;
          len += e.norm();
          const float d = c.N[id[j]].dot(c.N[i]);
          if (id[j] != i && std::fabs(d) > 0.9f) s += d < 0 ? Vec3f(-c.N[id[j]]) : c.N[id[j]];
        }
        t->border[i] = m >= 8 && off.norm() > 0.6f * len;  // Nachbarn liegen einseitig -> Rand
        N2[i] = s.squaredNorm() > 1e-12f ? Vec3f(s.normalized()) : c.N[i];
      }
    });
    c.N.swap(N2);
    size_t nb = 0;
    for (auto b : t->border) nb += b;
    if (nb * 4 > t->border.size()) t->border.clear();
  }
  if (color && c.C.size() == c.P.size()) {
    const size_t n = c.P.size();
    t->I.resize(n);
    for (size_t i = 0; i < n; i++) t->I[i] = luma(c.C[i]);
    t->gradI.assign(n, Vec3f(Vec3f::Zero()));
    parallelRange(n, 512, [&](size_t a, size_t b) {
      uint32_t id[13];
      float d2[13];
      for (size_t i = a; i < b; i++) {
        const int m = t->tree->knn(c.P[i], 13, kInf, id, d2);
        if (m < 5) continue;
        const Vec3f n0 = c.N[i];
        const Vec3f u = n0.unitOrthogonal(), v = n0.cross(u);
        float a11 = 1e-9f, a12 = 0, a22 = 1e-9f, b1 = 0, b2 = 0, mi = 0;
        for (int j = 0; j < m; j++) mi += t->I[id[j]];
        mi /= m;
        for (int j = 0; j < m; j++) {
          const Vec3f d = c.P[id[j]] - c.P[i];
          const float x = d.dot(u), y = d.dot(v), di = t->I[id[j]] - mi;
          a11 += x * x; a12 += x * y; a22 += y * y; b1 += x * di; b2 += y * di;
        }
        const float det = a11 * a22 - a12 * a12;
        if (det > 1e-6f * a11 * a22) t->gradI[i] = u * ((a22 * b1 - a12 * b2) / det) + v * ((a11 * b2 - a12 * b1) / det);
      }
    });
  }
  return t;
}

namespace {
struct Pair { int s, t; float r, d2, w; };

float medianOf(std::vector<float>& v) {
  if (v.empty()) return 0;
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}

// Stichprobe im Normalenraum: Hälfte gleichmäßig, Hälfte nach Normalenrichtung ausgeglichen
std::vector<uint32_t> sampleIndices(const PointCloud& c, size_t m) {
  const size_t n = c.P.size();
  std::vector<uint32_t> out;
  if (n <= m) {
    out.resize(n);
    for (size_t i = 0; i < n; i++) out[i] = (uint32_t)i;
    return out;
  }
  std::vector<uint8_t> used(n, 0);
  uint64_t s = 0x9E3779B97F4A7C15ull;
  auto rnd = [&] { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; };
  const bool hn = c.N.size() == n;
  const size_t uni = hn ? m / 2 : m;
  const double step = (double)n / uni;
  for (size_t i = 0; i < uni; i++) {
    const size_t j = std::min(n - 1, (size_t)((i + (rnd() & 1023) / 1024.0) * step));
    if (!used[j]) { used[j] = 1; out.push_back((uint32_t)j); }
  }
  if (hn) {
    constexpr int G = 6;
    std::vector<std::vector<uint32_t>> bins(6 * G * G);
    for (size_t i = 0; i < n; i++) {
      if (used[i]) continue;
      const Vec3f& v = c.N[i];
      int ax;
      const float mx = v.cwiseAbs().maxCoeff(&ax);
      if (!(mx > 0)) continue;
      const float a = v[(ax + 1) % 3] / mx, b = v[(ax + 2) % 3] / mx;
      const int ia = std::min(G - 1, (int)((a + 1) * 0.5f * G)), ib = std::min(G - 1, (int)((b + 1) * 0.5f * G));
      bins[(ax * 2 + (v[ax] < 0)) * G * G + ia * G + ib].push_back((uint32_t)i);
    }
    std::vector<std::vector<uint32_t>*> act;
    for (auto& b : bins) if (!b.empty()) act.push_back(&b);
    while (out.size() < m && !act.empty()) {
      for (size_t k = 0; k < act.size() && out.size() < m;) {
        auto& b = *act[k];
        const size_t j = rnd() % b.size();
        out.push_back(b[j]);
        b[j] = b.back();
        b.pop_back();
        if (b.empty()) { act[k] = act.back(); act.pop_back(); } else k++;
      }
    }
  }
  return out;
}
}  // namespace

RegResult icpPrepared(const PointCloud& src0, const IcpTarget& dst, const Pose& init, const IcpOptions& o,
                      IcpDiag* diag, const Progress& p, size_t maxSamples) {
  RegResult res;
  res.T = init;
  if (diag) *diag = IcpDiag();
  const PointCloud& D = dst.c;
  if (src0.size() < 6 || D.size() < 6 || !init.matrix().allFinite()) return res;

  // Quelle: große Wolken erst räumlich ausdünnen, dann Stichprobe im Normalenraum
  PointCloud S;
  if (src0.size() > 6 * maxSamples) thinToCount(src0, 4 * maxSamples, S);
  else S = src0;
  S = finiteOnly(S);
  if (S.size() < 6) return res;
  const bool srcN = S.N.size() == S.P.size();
  const bool oriented = srcN && dst.orientedNormals;
  if (!srcN) pcaNormals(S, 14, false);
  const bool color = o.useColor && !dst.I.empty() && S.C.size() == S.P.size();
  std::vector<uint32_t> idx = sampleIndices(S, maxSamples);
  // zufällige Reihenfolge, damit grobe Stufen einfach den Anfang nehmen können
  {
    uint64_t s = 88172645463325252ull;
    for (size_t i = idx.size(); i > 1; i--) { s ^= s << 13; s ^= s >> 7; s ^= s << 17; std::swap(idx[i - 1], idx[s % i]); }
  }

  const float maxDist = std::max(o.maxDist > 0 ? o.maxDist : 5.f, 1e-4f);
  const float floorDist = std::min(maxDist, 2.5f * dst.spacing);
  const float trim = std::clamp(o.trim, 0.3f, 1.f);
  const int iters = std::max(1, o.iterations);
  Vec3d ctr = Vec3d::Zero();
  for (auto i : idx) ctr += S.P[i].cast<double>();
  ctr /= (double)idx.size();
  double Lc = 0;
  for (auto i : idx) Lc += (S.P[i].cast<double>() - ctr).squaredNorm();
  Lc = std::max(1e-6, std::sqrt(Lc / idx.size()));  // Längenmaßstab der Drehung

  PoseD T = toDouble(init);
  std::vector<Pair> pr;
  std::vector<float> tmp;
  float cur = maxDist, sigma = 0;
  Mat6 H = Mat6::Zero();
  double sumW = 0;

  auto match = [&](size_t cnt, float dmax, float minCos) {
    const Mat3f R = T.linear().cast<float>();
    const Vec3f t = T.translation().cast<float>();
    pr.resize(cnt);
    const float dm2 = dmax * dmax, edge2 = 2.25f * dst.spacing * dst.spacing;
    parallelFor(cnt, 256, [&](size_t k) {
      const uint32_t i = idx[k];
      const Vec3f q = R * S.P[i] + t;
      Pair& a = pr[k];
      a.s = (int)i;
      float d2 = 0;
      a.t = dst.tree->nearest(q, dm2, &d2);
      if (a.t < 0) return;
      const Vec3f n = R * S.N[i];
      float cs = n.dot(D.N[a.t]);
      if (!oriented) cs = std::fabs(cs);
      if (cs < minCos) { a.t = -1; return; }
      a.d2 = d2;
      a.r = D.N[a.t].dot(q - D.P[a.t]);
      // Partner am Rand mit seitlichem Versatz: die Quelle ragt über das Ziel hinaus -> kein echtes Paar
      if (!dst.border.empty() && dst.border[a.t] && d2 - a.r * a.r > edge2) { a.t = -1; return; }
      a.w = 1;
    });
    pr.erase(std::remove_if(pr.begin(), pr.end(), [](const Pair& a) { return a.t < 0; }), pr.end());
  };

  const size_t coarse = std::min<size_t>(idx.size(), std::max<size_t>(2000, idx.size() / 5));
  int it = 0, still = 0;
  Vec6 momentum = Vec6::Zero();
  for (; it < iters; it++) {
    if (p && (it & 3) == 0) report(p, (float)it / iters, "Scans werden ausgerichtet");
    const bool fine = cur <= std::max(floorDist, 0.3f * maxDist) || it > iters / 2;
    match(fine ? idx.size() : coarse, cur, fine ? 0.7f : 0.45f);
    if (pr.size() < 20) {
      if (cur < maxDist) { cur = std::min(maxDist, cur * 2); if (++still > 4) break; continue; }
      break;
    }
    if (trim < 0.999f) {  // schlechteste Paare (nach Abstand) verwerfen
      const size_t keep = std::max<size_t>(20, (size_t)(trim * pr.size()));
      if (keep < pr.size()) {
        std::nth_element(pr.begin(), pr.begin() + keep, pr.end(), [](const Pair& a, const Pair& b) { return a.d2 < b.d2; });
        pr.resize(keep);
      }
    }
    // robuste Skala + Tukey-Gewichte
    tmp.resize(pr.size());
    for (size_t k = 0; k < pr.size(); k++) tmp[k] = o.pointToPlane ? std::fabs(pr[k].r) : std::sqrt(pr[k].d2);
    sigma = std::max(1.4826f * medianOf(tmp), 1e-4f * (float)Lc);
    const float c = 4.685f * sigma, ic2 = 1.f / (c * c);
    for (auto& a : pr) {
      const float r2 = o.pointToPlane ? a.r * a.r : a.d2 * 0.4f;
      const float u = 1 - r2 * ic2;
      a.w = u > 0 ? u * u : 0;
      if (D.conf.size() == D.P.size()) a.w *= std::clamp(D.conf[a.t], 0.05f, 1.f);
    }
    const Mat3d R = T.linear();
    // Farbskala
    float colScale = 0;
    if (color) {
      const Mat3f Rf = R.cast<float>();
      const Vec3f tf = T.translation().cast<float>();
      tmp.clear();
      for (auto& a : pr) {
        const Vec3f q = Rf * S.P[a.s] + tf;
        tmp.push_back(std::fabs(dst.I[a.t] + dst.gradI[a.t].dot(q - D.P[a.t]) - luma(S.C[a.s])));
      }
      const float sc = std::max(1.4826f * medianOf(tmp), 0.01f);
      colScale = 0.5f * sigma / sc;
    }
    struct Acc { Mat6 H = Mat6::Zero(); Vec6 g = Vec6::Zero(); double w = 0; };
    Acc A;
    std::mutex mu;
    const Vec3d cw = T * ctr;  // Drehung um den Schwerpunkt der Quelle -> gut konditioniert
    parallelRange(pr.size(), 1024, [&](size_t a, size_t b) {
      Acc L;
      const Vec3d t = T.translation();
      for (size_t k = a; k < b; k++) {
        const Pair& q = pr[k];
        if (!(q.w > 0)) continue;
        const Vec3d x = R * S.P[q.s].cast<double>() + t;
        const Vec3d y = D.P[q.t].cast<double>();
        const Vec3d arm = (x - cw) / Lc;
        if (o.pointToPlane) {
          const Vec3d n = D.N[q.t].cast<double>();
          Vec6 J;
          J << arm.cross(n), n;
          L.H.selfadjointView<Eigen::Lower>().rankUpdate(J, q.w);
          L.g += (q.w * n.dot(x - y)) * J;
        } else {
          Eigen::Matrix<double, 3, 6> J;
          J.leftCols<3>() << 0, arm.z(), -arm.y(), -arm.z(), 0, arm.x(), arm.y(), -arm.x(), 0;
          J.rightCols<3>().setIdentity();
          L.H.triangularView<Eigen::Lower>() += q.w * J.transpose() * J;
          L.g += q.w * J.transpose() * (x - y);
        }
        if (colScale > 0) {
          const Vec3d gr = dst.gradI[q.t].cast<double>() * colScale;
          const double rc = (dst.I[q.t] - luma(S.C[q.s])) * colScale + gr.dot(x - y);
          const double u = rc / (4.685 * 0.5 * sigma);
          if (std::fabs(u) < 1) {
            const double wc = q.w * (1 - u * u) * (1 - u * u);
            Vec6 J;
            J << arm.cross(gr), gr;
            L.H.selfadjointView<Eigen::Lower>().rankUpdate(J, wc);
            L.g += wc * rc * J;
          }
        }
        L.w += q.w;
      }
      std::lock_guard<std::mutex> l(mu);
      A.H += L.H; A.g += L.g; A.w += L.w;
    });
    if (!(A.w > 0)) break;
    H = A.H.selfadjointView<Eigen::Lower>();
    sumW = A.w;
    Eigen::SelfAdjointEigenSolver<Mat6> es(H);
    if (es.info() != Eigen::Success) break;
    // Unbestimmte Richtungen dämpfen bzw. sperren, damit nichts entlang ebener Flächen wegläuft
    Vec6 y = es.eigenvectors().transpose() * A.g;
    for (int k = 0; k < 6; k++) {
      const double l = es.eigenvalues()[k];
      y[k] = l > 3e-4 * A.w ? y[k] / (l + 1e-5 * A.w) : 0.0;
    }
    Vec6 x = -(es.eigenvectors() * y);
    if (!o.pointToPlane) {  // Punkt-zu-Punkt kriecht entlang glatter Flächen -> Schwung mit Neustart bei Richtungswechsel
      momentum = momentum.dot(x) > 0 ? Vec6(0.85 * momentum + x) : x;
      x = momentum;
    }
    const double rot = x.head<3>().norm() / Lc;
    if (rot > 0.35) x *= 0.35 / rot;
    PoseD dT = PoseD::Identity();
    dT.linear() = expSE3((Vec6() << x.head<3>() / Lc, Vec3d::Zero()).finished()).linear();
    dT.translation() = cw + x.tail<3>() - dT.linear() * cw;
    T = dT * T;
    T.linear() = Eigen::Quaterniond(T.linear()).normalized().toRotationMatrix();

    const double move = x.head<3>().norm() + x.tail<3>().norm();  // mm (Drehung am Trägheitsradius)
    const float want = std::max(floorDist, std::max(3.5f * sigma, 0.05f * maxDist));
    const bool atFloor = cur <= want * 1.02f;
    if (move < 0.25 * cur) cur = std::max(want, cur * (move < 0.05 * cur ? 0.6f : 0.8f));
    if (atFloor && fine && move < std::max(1e-5 * Lc, 2e-3 * (double)sigma)) {
      if (++still >= 2) { it++; break; }
    } else still = 0;
  }

  // ---- Bewertung mit unverzerrter Stichprobe ----
  std::vector<uint32_t> ev;
  {
    const size_t n = S.P.size(), m = std::min<size_t>(n, 20000);
    ev.resize(m);
    for (size_t i = 0; i < m; i++) ev[i] = (uint32_t)(i * n / m);
  }
  idx.swap(ev);
  match(idx.size(), std::max(maxDist, floorDist), 0.5f);
  const size_t total = idx.size();
  res.T = toFloat(T);
  res.fitness = (float)pr.size() / total;
  if (pr.size() < 20) return res;
  std::vector<float> e(pr.size());
  for (size_t k = 0; k < pr.size(); k++) e[k] = o.pointToPlane ? std::fabs(pr[k].r) : std::sqrt(pr[k].d2);
  const size_t keep = std::max<size_t>(10, (size_t)(trim * e.size()));
  if (keep < e.size()) std::nth_element(e.begin(), e.begin() + keep, e.end());
  double s2 = 0;
  for (size_t k = 0; k < std::min(keep, e.size()); k++) s2 += (double)e[k] * e[k];
  res.rmse = (float)std::sqrt(s2 / std::min(keep, e.size()));

  // ---- Bestimmtheit: kleinster Eigenwert der (normierten) Informationsmatrix mit geglätteten Normalen,
  // damit Normalenrauschen auf ebenen Flächen keine Information vortäuscht. ----
  double minEig = 1;
  bool degenerate = false;
  if (!color) {
    const size_t m = std::min<size_t>(pr.size(), 4000), st = pr.size() / m;
    std::vector<Vec6> J(m);
    const Vec3d cw = T * ctr;
    parallelRange(m, 64, [&](size_t a, size_t b) {
      uint32_t id[24];
      float d2[24];
      for (size_t k = a; k < b; k++) {
        const Pair& q = pr[k * st];
        const int c = dst.tree->knn(D.P[q.t], 24, kInf, id, d2);
        Vec3f n = Vec3f::Zero();
        for (int j = 0; j < c; j++) { const Vec3f& v = D.N[id[j]]; n += v.dot(D.N[q.t]) < 0 ? Vec3f(-v) : v; }
        n.normalize();
        const Vec3d arm = (D.P[q.t].cast<double>() - cw) / Lc;
        J[k] << arm.cross(n.cast<double>()), n.cast<double>();
      }
    });
    Mat6 Hn = Mat6::Zero();
    for (auto& j : J) if (j.allFinite()) Hn.selfadjointView<Eigen::Lower>().rankUpdate(j, 1.0 / m);
    Eigen::SelfAdjointEigenSolver<Mat6> es(Hn.selfadjointView<Eigen::Lower>(), Eigen::EigenvaluesOnly);
    minEig = es.eigenvalues()[0];
    degenerate = !(minEig > 3e-4);
  } else if (sumW > 0) {
    Eigen::SelfAdjointEigenSolver<Mat6> es(H / sumW, Eigen::EigenvaluesOnly);
    minEig = es.eigenvalues()[0];
    degenerate = !(minEig > 3e-4);
  }
  if (diag) { diag->degenerate = degenerate; diag->minEig = minEig; diag->overlap = res.fitness; }
  const bool residOk = res.rmse < 0.45f * maxDist || res.rmse < 1.5f * dst.spacing;
  res.ok = !degenerate && pr.size() >= 30 && res.fitness >= 0.10f && residOk;
  if (degenerate)
    LOGW("icp", "Ausrichtung unbestimmt (Fläche zu eben/symmetrisch, Eigenwert %.2g) – mehr Formdetails oder Marker nötig", minEig);
  else if (!res.ok)
    LOGW("icp", "Ausrichtung unsicher: Überlappung %.0f %%, Abweichung %.3f mm", 100 * res.fitness, res.rmse);
  LOGD("icp", "%d Schritte, Überlappung %.2f, rmse %.4f mm, sigma %.4f, Eigenwert %.3g", it, res.fitness, res.rmse, sigma, minEig);
  return res;
}
}  // namespace regi

RegResult icp(const PointCloud& src, const PointCloud& dst, const Pose& init, const IcpOptions& o, const Progress& p) {
  if (src.size() < 6 || dst.size() < 6) {
    RegResult r;
    r.T = init;
    LOGW("icp", "Zu wenige Punkte (%zu/%zu)", src.size(), dst.size());
    return r;
  }
  report(p, 0, "Scans werden ausgerichtet");
  auto t = regi::prepareTarget(dst, 300000, o.useColor);
  RegResult r = regi::icpPrepared(src, *t, init, o, nullptr, p, 30000);
  report(p, 1, "Scans werden ausgerichtet");
  return r;
}

RegResult registerPoints(const std::vector<Vec3f>& src, const std::vector<Vec3f>& dst) {
  RegResult r;
  if (src.size() != dst.size() || src.size() < 3) {
    LOGW("reg", "Punktpaare: mindestens drei Paare nötig (%zu/%zu)", src.size(), dst.size());
    return r;
  }
  PoseD T;
  if (!regi::kabsch(src, dst, nullptr, T)) {
    LOGW("reg", "Punktpaare liegen auf einer Linie oder zusammen – Ausrichtung nicht eindeutig");
    return r;
  }
  double s = 0;
  for (size_t i = 0; i < src.size(); i++) s += (T * src[i].cast<double>() - dst[i].cast<double>()).squaredNorm();
  r.T = regi::toFloat(T);
  r.rmse = (float)std::sqrt(s / src.size());
  r.fitness = 1;
  r.ok = true;
  return r;
}

std::vector<RegResult> refineMulti(const std::vector<const PointCloud*>& clouds, std::vector<Pose>& poses, float maxDist, const Progress& p) {
  const int n = (int)clouds.size();
  if (poses.size() != clouds.size()) throw Error("Ausrichten: Anzahl der Scans und Startpositionen passt nicht zusammen.");
  std::vector<RegResult> out(n);
  for (int i = 0; i < n; i++) out[i].T = poses[i];
  if (n == 0) return out;
  out[0].ok = true;
  out[0].fitness = 1;
  if (n == 1) return out;
  if (!(maxDist > 0)) maxDist = 5;
  std::vector<std::shared_ptr<regi::IcpTarget>> tg(n);
  std::vector<BBox> box(n);
  for (int i = 0; i < n; i++) {
    report(p, 0.1f * i / n, "Scans werden vorbereitet");
    static const PointCloud empty;
    tg[i] = regi::prepareTarget(clouds[i] ? *clouds[i] : empty, 150000, false);
    box[i] = bboxOf(tg[i]->c.P);
  }
  // Anteil der Punkte von b mit Partner in a
  auto overlap = [&](int a, int b, float d) {
    if (tg[a]->c.empty() || tg[b]->c.empty()) return 0.f;
    const Pose T = poses[a].inverse() * poses[b];
    const auto& P = tg[b]->c.P;
    const size_t m = std::min<size_t>(P.size(), 2000);
    std::vector<uint8_t> hit(m, 0);
    const Vec3f lo = box[a].lo - Vec3f::Constant(d), hi = box[a].hi + Vec3f::Constant(d);
    parallelFor(m, 64, [&](size_t i) {
      const size_t j = i * P.size() / m;
      const Vec3f q = T * P[j];
      if ((q.array() < lo.array()).any() || (q.array() > hi.array()).any()) return;
      const int t = tg[a]->tree->nearest(q, d * d, nullptr);
      if (t < 0) return;
      const float cs = tg[a]->c.N[t].dot(T.linear() * tg[b]->c.N[j]);
      hit[i] = (tg[a]->orientedNormals && tg[b]->orientedNormals ? cs : std::fabs(cs)) > 0.4f;
    });
    size_t h = 0;
    for (auto x : hit) h += x;
    return (float)h / m;
  };
  struct Edge { PoseEdge e; RegResult r; };
  std::vector<Edge> ed;
  const int rounds = 3;
  float d = maxDist;
  for (int round = 0; round < rounds; round++) {
    struct Cand { int a, b; float ov; };
    std::vector<Cand> cand;
    for (int a = 0; a < n; a++)
      for (int b = a + 1; b < n; b++) {
        const float dd = std::max(d, 2 * std::max(tg[a]->spacing, tg[b]->spacing));
        const float o1 = overlap(a, b, dd), o2 = overlap(b, a, dd), ov = std::max(o1, o2);
        if (ov > 0.08f) cand.push_back({o1 >= o2 ? a : b, o1 >= o2 ? b : a, ov});
      }
    // Kantenzahl begrenzen: pro Scan die besten 8 Nachbarn
    std::sort(cand.begin(), cand.end(), [](const Cand& x, const Cand& y) { return x.ov > y.ov; });
    std::vector<int> deg(n, 0);
    std::vector<Cand> use;
    for (auto& c : cand) if (deg[c.a] < 8 || deg[c.b] < 8) { use.push_back(c); deg[c.a]++; deg[c.b]++; }
    std::vector<Edge> cur;
    for (size_t k = 0; k < use.size(); k++) {
      report(p, 0.1f + 0.9f * (round + (float)k / use.size()) / rounds, "Scans werden gemeinsam ausgerichtet");
      const auto& c = use[k];
      IcpOptions o;
      o.maxDist = std::max(d, 2 * tg[c.a]->spacing);
      o.iterations = 40;
      regi::IcpDiag dg;
      RegResult r = regi::icpPrepared(tg[c.b]->c, *tg[c.a], poses[c.a].inverse() * poses[c.b], o, &dg, {}, 12000);
      if (!r.ok) continue;
      Edge e;
      e.r = r;
      e.e = {c.a, c.b, r.T, (float)(std::min(1.0, dg.minEig / 0.02) * r.fitness / std::pow(std::max(r.rmse, 0.01f), 2.0)), true};
      cur.push_back(e);
    }
    if (cur.empty()) break;
    ed.swap(cur);
    // Aufspannender Baum der sichersten Kanten zählt als "fest", der Rest als Schleife (robust)
    std::sort(ed.begin(), ed.end(), [](const Edge& x, const Edge& y) { return x.e.weight > y.e.weight; });
    std::vector<int> uf(n);
    for (int i = 0; i < n; i++) uf[i] = i;
    auto find = [&](int i) { while (uf[i] != i) i = uf[i]; return i; };
    float wmax = ed[0].e.weight;
    std::vector<PoseEdge> pe;
    for (auto& e : ed) {
      const int ra = find(e.e.a), rb = find(e.e.b);
      if (ra != rb) { uf[std::max(ra, rb)] = std::min(ra, rb); e.e.loop = false; }
      PoseEdge q = e.e;
      q.weight = std::max(1e-3f, q.weight / wmax);
      pe.push_back(q);
    }
    optimizePoseGraph(poses, pe, 40);
    d = std::max(0.5f * d, 0.15f * maxDist);
  }
  // Ergebnis je Scan: bester Partner; ok nur bei Verbindung zu Scan 0
  std::vector<int> uf(n);
  for (int i = 0; i < n; i++) uf[i] = i;
  auto find = [&](int i) { while (uf[i] != i) i = uf[i]; return i; };
  for (auto& e : ed) {
    const int ra = find(e.e.a), rb = find(e.e.b);
    if (ra != rb) uf[std::max(ra, rb)] = std::min(ra, rb);
    for (int i : {e.e.a, e.e.b}) if (e.r.fitness > out[i].fitness || (i == 0 && out[0].rmse == 0)) {
      out[i].rmse = e.r.rmse;
      if (i) out[i].fitness = e.r.fitness;
    }
  }
  for (int i = 0; i < n; i++) {
    out[i].T = poses[i];
    out[i].ok = i == 0 || find(i) == 0;
    if (!out[i].ok) LOGW("reg", "Scan %d hat zu wenig Überlappung mit den übrigen Scans", i + 1);
  }
  report(p, 1, "Scans werden gemeinsam ausgerichtet");
  return out;
}
}  // namespace scany
