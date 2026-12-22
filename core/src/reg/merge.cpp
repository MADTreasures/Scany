// Ausdünnen, Normalen und Verschmelzen von Punktwolken.
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <queue>

#include "base/log.h"
#include "reg/reg_internal.h"

namespace scany {
namespace regi {

PointCloud finiteOnly(const PointCloud& c) {
  const size_t n = c.P.size();
  const bool hn = c.N.size() == n, hc = c.C.size() == n, hf = c.conf.size() == n;
  PointCloud o;
  o.P.reserve(n);
  for (size_t i = 0; i < n; i++) {
    if (!c.P[i].allFinite()) continue;
    o.P.push_back(c.P[i]);
    if (hn) o.N.push_back(c.N[i].allFinite() ? c.N[i] : Vec3f(Vec3f::Zero()));
    if (hc) o.C.push_back(c.C[i]);
    if (hf) o.conf.push_back(std::isfinite(c.conf[i]) ? std::max(c.conf[i], 0.f) : 0.f);
  }
  return o;
}

namespace {
struct KeyIdx { uint64_t k; uint32_t i; };

// Stabile Radixsortierung (nur benötigte Bits)
void radixSort(std::vector<KeyIdx>& a, int bits) {
  std::vector<KeyIdx> b(a.size());
  for (int sh = 0; sh < bits; sh += 11) {
    std::array<uint32_t, 2049> cnt{};
    for (auto& e : a) cnt[((e.k >> sh) & 2047) + 1]++;
    bool single = false;
    for (int j = 1; j <= 2048; j++) if (cnt[j] == a.size()) { single = true; break; }
    if (single) continue;
    for (int j = 0; j < 2048; j++) cnt[j + 1] += cnt[j];
    for (auto& e : a) b[cnt[(e.k >> sh) & 2047]++] = e;
    a.swap(b);
  }
}
}  // namespace

PointCloud voxelThin(const PointCloud& c, float voxel, std::vector<uint32_t>* srcMask) {
  const size_t n = c.P.size();
  if (!n || !(voxel > 0)) return c;
  const bool hn = c.N.size() == n, hc = c.C.size() == n, hf = c.conf.size() == n;
  const BBox b = bboxOf(c.P);
  const float ext = b.size().maxCoeff();
  voxel = std::max(voxel, ext / 2000000.f);  // Schlüssel passt in 21 Bit je Achse
  const float inv = 1.f / voxel;
  const Vec3f lo = b.lo - Vec3f::Constant(0.5f * voxel);
  int bitsAxis = 1;
  while ((1ll << bitsAxis) < (long long)(ext * inv) + 3) bitsAxis++;
  std::vector<KeyIdx> ki(n);
  parallelFor(n, 8192, [&](size_t i) {
    const Vec3f q = (c.P[i] - lo) * inv;
    ki[i] = {((uint64_t)q.x() << (2 * bitsAxis)) | ((uint64_t)q.y() << bitsAxis) | (uint64_t)q.z(), (uint32_t)i};
  });
  radixSort(ki, 3 * bitsAxis);

  PointCloud o;
  std::vector<uint32_t> mask;
  o.P.reserve(n / 4 + 16);
  struct Acc {
    Vec3d p = Vec3d::Zero(), n = Vec3d::Zero();
    double w = 0, wp = 0, col[4] = {0, 0, 0, 0};
    double conf = 0;
    uint32_t m = 0;
    Vec3f ref = Vec3f::Zero();
    int cnt = 0;
  };
  auto flush = [&](Acc& a) {
    if (!a.cnt) return;
    o.P.push_back((a.p / a.w).cast<float>());
    if (hn) {
      const double l = a.n.norm();
      o.N.push_back(l > 1e-9 ? Vec3f((a.n / l).cast<float>()) : a.ref);
    }
    if (hc) {
      Rgba r;
      for (int k = 0; k < 4; k++) r[k] = (uint8_t)std::clamp(a.col[k] / a.w + 0.5, 0.0, 255.0);
      o.C.push_back(r);
    }
    if (hf) o.conf.push_back((float)a.conf);
    if (srcMask) mask.push_back(a.m);
    a = Acc();
  };
  for (size_t s = 0; s < n;) {
    size_t e = s + 1;
    while (e < n && ki[e].k == ki[s].k) e++;
    Acc g[2];
    for (size_t j = s; j < e; j++) {
      const uint32_t i = ki[j].i;
      int side = 0;
      const Vec3f nn = hn ? c.N[i] : Vec3f(Vec3f::Zero());
      if (hn && g[0].cnt) side = nn.dot(g[0].ref) < 0 ? 1 : 0;
      Acc& a = g[side];
      if (!a.cnt || a.ref.squaredNorm() < 0.5f) a.ref = nn;
      const double w = hf ? std::max(1e-3f, c.conf[i]) : 1.0;
      a.p += w * c.P[i].cast<double>();
      a.n += w * nn.cast<double>();
      if (hc) for (int k = 0; k < 4; k++) a.col[k] += w * c.C[i][k];
      a.w += w;
      a.conf += hf ? c.conf[i] : 0.0;
      if (srcMask && !srcMask->empty()) a.m |= (*srcMask)[i];
      a.cnt++;
    }
    flush(g[0]);
    flush(g[1]);
    s = e;
  }
  if (srcMask) srcMask->swap(mask);
  return o;
}

float thinToCount(const PointCloud& c, size_t target, PointCloud& out) {
  if (c.P.size() <= target) { out = c; return 0; }
  const float diag = std::max(1e-6f, bboxOf(c.P).diag());
  float v = diag / 200;
  out = voxelThin(c, v);
  for (int k = 0; k < 4; k++) {
    const double ratio = (double)out.P.size() / target;
    if (ratio > 0.7 && ratio < 1.15) break;
    const float v2 = v * (float)std::clamp(std::sqrt(ratio), 0.2, 5.0);
    out = voxelThin(c, v2);
    v = v2;
  }
  return v;
}

float medianSpacing(const std::vector<Vec3f>& P, const KdTree& t) {
  const size_t n = P.size();
  if (n < 2) return 0;
  const size_t m = std::min<size_t>(n, 2000), st = n / m;
  std::vector<float> d(m);
  parallelFor(m, 64, [&](size_t i) {
    uint32_t id[2];
    float d2[2] = {0, 0};
    const int k = t.knn(P[i * st], 2, kInf, id, d2);
    d[i] = k > 1 ? std::sqrt(d2[1]) : 0;
  });
  std::nth_element(d.begin(), d.begin() + m / 2, d.end());
  return d[m / 2];
}

void pcaNormals(PointCloud& c, int k, bool orient, float* noise) {
  const size_t n = c.P.size();
  k = std::clamp(k, 4, 48);
  c.N.assign(n, Vec3f(0, 0, 1));
  if (n < 3) { if (noise) *noise = 0; return; }
  KdTree t(c.P);
  std::vector<float> res(noise ? n : 0);
  const int kg = std::min(k, 8);  // Nachbarn für die Orientierung
  std::vector<uint32_t> nb(orient ? n * kg : 0, UINT32_MAX);
  parallelRange(n, 512, [&](size_t a, size_t b) {
    uint32_t id[49];
    float d2[49];
    for (size_t i = a; i < b; i++) {
      const int m = t.knn(c.P[i], k + 1, kInf, id, d2);
      if (m < 3) continue;
      Vec3f mean = Vec3f::Zero();
      for (int j = 0; j < m; j++) mean += c.P[id[j]] - c.P[i];
      mean /= (float)m;
      Mat3f C = Mat3f::Zero();
      for (int j = 0; j < m; j++) { const Vec3f d = c.P[id[j]] - c.P[i] - mean; C.noalias() += d * d.transpose(); }
      const float s = std::max(C.trace(), 1e-20f);
      Eigen::SelfAdjointEigenSolver<Mat3d> es;
      es.computeDirect((C / s).cast<double>());
      c.N[i] = es.eigenvectors().col(0).cast<float>().normalized();
      if (!c.N[i].allFinite()) c.N[i] = Vec3f(0, 0, 1);
      if (noise) res[i] = std::sqrt(std::max(0.f, (float)es.eigenvalues()[0] * s / m));
      if (orient) for (int j = 1, q = 0; j < m && q < kg; j++) if (id[j] != i) nb[i * kg + q++] = id[j];
    }
  });
  if (noise) {
    std::nth_element(res.begin(), res.begin() + n / 2, res.end());
    *noise = res[n / 2];
  }
  if (!orient) return;
  // Spannbaum (Prim) über den Nachbarschaftsgraphen; Kosten = Knick zwischen den Normalen
  std::vector<std::vector<uint32_t>> rev;  // Rückkanten für Verbindung
  std::vector<uint32_t> start(n + 1, 0), radj;
  for (auto j : nb) if (j != UINT32_MAX) start[j + 1]++;
  for (size_t i = 0; i < n; i++) start[i + 1] += start[i];
  radj.resize(start[n]);
  {
    std::vector<uint32_t> pos(start.begin(), start.end() - 1);
    for (size_t i = 0; i < n; i++) for (int q = 0; q < kg; q++) if (nb[i * kg + q] != UINT32_MAX) radj[pos[nb[i * kg + q]]++] = (uint32_t)i;
  }
  std::vector<uint8_t> done(n, 0);
  struct Q { float c; uint32_t i, from; bool operator<(const Q& o) const { return c > o.c; } };
  std::priority_queue<Q> pq;
  const Vec3f ctr = bboxOf(c.P).center();
  std::vector<uint32_t> comp;
  for (size_t s = 0; s < n; s++) {
    if (done[s]) continue;
    comp.clear();
    pq.push({0, (uint32_t)s, (uint32_t)s});
    while (!pq.empty()) {
      const Q q = pq.top();
      pq.pop();
      if (done[q.i]) continue;
      done[q.i] = 1;
      if (c.N[q.i].dot(c.N[q.from]) < 0) c.N[q.i] = -c.N[q.i];
      comp.push_back(q.i);
      auto push = [&](uint32_t j) {
        if (j != UINT32_MAX && !done[j]) pq.push({1 - std::fabs(c.N[q.i].dot(c.N[j])) + 1e-3f * (c.P[q.i] - c.P[j]).norm(), j, q.i});
      };
      for (int k2 = 0; k2 < kg; k2++) push(nb[q.i * kg + k2]);
      for (uint32_t k2 = start[q.i]; k2 < start[q.i + 1]; k2++) push(radj[k2]);
    }
    double vote = 0;
    Vec3d cc = Vec3d::Zero();
    for (auto i : comp) cc += c.P[i].cast<double>();
    cc /= (double)comp.size();
    const Vec3f ref = comp.size() > n / 4 ? Vec3f(cc.cast<float>()) : ctr;
    for (auto i : comp) vote += c.N[i].dot(c.P[i] - ref);
    if (vote < 0) for (auto i : comp) c.N[i] = -c.N[i];
  }
}

bool kabsch(const std::vector<Vec3f>& a, const std::vector<Vec3f>& b, const std::vector<float>* w, PoseD& T) {
  T = PoseD::Identity();
  const size_t n = a.size();
  if (n < 3 || b.size() != n) return false;
  Vec3d ca = Vec3d::Zero(), cb = Vec3d::Zero();
  double sw = 0;
  for (size_t i = 0; i < n; i++) {
    const double wi = w ? (*w)[i] : 1.0;
    ca += wi * a[i].cast<double>();
    cb += wi * b[i].cast<double>();
    sw += wi;
  }
  if (!(sw > 0)) return false;
  ca /= sw; cb /= sw;
  Mat3d H = Mat3d::Zero(), Ca = Mat3d::Zero(), Cb = Mat3d::Zero();
  for (size_t i = 0; i < n; i++) {
    const double wi = w ? (*w)[i] : 1.0;
    const Vec3d da = a[i].cast<double>() - ca, db = b[i].cast<double>() - cb;
    H += wi * da * db.transpose();
    Ca += wi * da * da.transpose();
    Cb += wi * db * db.transpose();
  }
  // Kollineare Punkte bestimmen keine Drehung
  auto collinear = [](const Mat3d& C) {
    Eigen::SelfAdjointEigenSolver<Mat3d> es(C, Eigen::EigenvaluesOnly);
    return !(es.eigenvalues()[1] > 1e-6 * es.eigenvalues()[2]) || !(es.eigenvalues()[2] > 0);
  };
  if (!H.allFinite() || collinear(Ca) || collinear(Cb)) return false;
  Eigen::JacobiSVD<Mat3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Mat3d D = Mat3d::Identity();
  if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0) D(2, 2) = -1;
  T.linear() = svd.matrixV() * D * svd.matrixU().transpose();
  T.translation() = cb - T.linear() * ca;
  return T.matrix().allFinite();
}

}  // namespace regi

PointCloud mergeClouds(const std::vector<const PointCloud*>& clouds, const std::vector<Pose>& poses, float voxel, const Progress& p) {
  if (clouds.size() != poses.size()) throw Error("Zusammenführen: Anzahl der Scans und Positionen passt nicht zusammen.");
  size_t total = 0;
  bool anyN = false, anyC = false, anyF = false;
  for (auto* c : clouds) {
    if (!c) continue;
    total += c->P.size();
    anyN |= !c->P.empty() && c->N.size() == c->P.size();
    anyC |= !c->P.empty() && c->C.size() == c->P.size();
    anyF |= !c->P.empty() && c->conf.size() == c->P.size();
  }
  if (!total) throw Error("Zusammenführen: Es sind keine Punkte vorhanden.");
  PointCloud all;
  all.P.reserve(total);
  if (anyN) all.N.reserve(total);
  if (anyC) all.C.reserve(total);
  if (anyF) all.conf.reserve(total);
  std::vector<uint32_t> mask;
  mask.reserve(total);
  for (size_t k = 0; k < clouds.size(); k++) {
    report(p, 0.3f * k / clouds.size(), "Scans werden zusammengeführt");
    if (!clouds[k] || clouds[k]->empty()) continue;
    const PointCloud& c = *clouds[k];
    const size_t n = c.P.size();
    const PointCloud* src = &c;
    PointCloud tmp;
    if (anyN && c.N.size() != n) {  // fehlende Normalen ergänzen, damit das Ergebnis vollständig ist
      tmp = regi::finiteOnly(c);
      regi::pcaNormals(tmp, 16, true);
      src = &tmp;
    }
    const Mat3f R = poses[k].linear();
    const Vec3f t = poses[k].translation();
    const bool hn = src->N.size() == src->P.size(), hc = src->C.size() == src->P.size(), hf = src->conf.size() == src->P.size();
    for (size_t i = 0; i < src->P.size(); i++) {
      if (!src->P[i].allFinite()) continue;
      all.P.push_back(R * src->P[i] + t);
      if (anyN) all.N.push_back(hn && src->N[i].allFinite() ? Vec3f(R * src->N[i]) : Vec3f(Vec3f::Zero()));
      if (anyC) all.C.push_back(hc ? src->C[i] : Rgba{200, 200, 200, 255});
      if (anyF) all.conf.push_back(hf ? std::max(0.f, src->conf[i]) : 1.f);
      mask.push_back(1u << (k % 32));
    }
  }
  if (!(voxel > 0)) { report(p, 1, "Scans werden zusammengeführt"); return all; }
  report(p, 0.4f, "Überlappungen werden gemittelt");
  PointCloud o = regi::voxelThin(all, voxel, &mask);
  all = PointCloud();
  report(p, 0.6f, "Überlappungen werden gemittelt");
  if (clouds.size() > 1 && anyN && o.size() > 10) {
    // Doppellagen in Überlappungsbereichen: Punkte entlang der Normalen auf die gemeinsame Mittelfläche ziehen
    std::vector<Vec3f> Q(o.P.size());
    {
      regi::KdTree tree(o.P);
      const float rad = 1.8f * voxel, r2 = rad * rad, g = 1.f / (0.8f * voxel * voxel * 2.f);
      parallelRange(o.P.size(), 1024, [&](size_t a, size_t b) {
        uint32_t id[24];
        float d2[24];
        for (size_t i = a; i < b; i++) {
          Q[i] = o.P[i];
          const int m = tree.knn(o.P[i], 24, r2, id, d2);
          uint32_t mk = 0;
          for (int j = 0; j < m; j++) mk |= mask[id[j]];
          if (!(mk & (mk - 1))) continue;  // nur eine Quelle -> nicht glätten
          const Vec3f& n = o.N[i];
          float sw = 0, sd = 0;
          for (int j = 0; j < m; j++) {
            if (o.N[id[j]].dot(n) < 0.5f) continue;
            const float w = std::exp(-d2[j] * g) * (anyF ? std::max(1e-3f, o.conf[id[j]]) : 1.f);
            sd += w * n.dot(o.P[id[j]] - o.P[i]);
            sw += w;
          }
          if (sw > 0) Q[i] += n * (sd / sw);
        }
      });
    }
    o.P.swap(Q);
    report(p, 0.85f, "Überlappungen werden gemittelt");
    o = regi::voxelThin(o, voxel, &mask);
  }
  report(p, 1, "Scans werden zusammengeführt");
  LOGI("merge", "%zu Punkte aus %zu Scans -> %zu Punkte (Raster %.3f mm)", total, clouds.size(), o.size(), voxel);
  return o;
}
}  // namespace scany
