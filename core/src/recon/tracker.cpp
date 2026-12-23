#include "recon/tracker.h"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <mutex>

#include "base/log.h"
#include "base/parallel.h"

namespace scany {
using Mat6 = Eigen::Matrix<double, 6, 6>;
using Vec6 = Eigen::Matrix<double, 6, 1>;

void TrackFrame::build(const ImageF& z0, const RigModel& c0, const ImageU8* g0) {
  smoothDepth(z0, z[0]);
  cam[0] = c0;
  for (int l = 1; l < L; l++) { halveDepth(z[l - 1], z[l]); cam[l] = cam[l - 1].scaled(0.5f); }
  for (int l = 0; l < L; l++) depthNormals(z[l], cam[l], n[l]);
  if (g0 && !g0->empty()) {
    gray[0] = *g0;
    for (int l = 1; l < L; l++) {
      const ImageU8& a = gray[l - 1];
      gray[l] = ImageU8(a.w / 2, a.h / 2);
      for (int y = 0; y < gray[l].h; y++) for (int x = 0; x < gray[l].w; x++) {
        int s = 0, k = 0;
        for (int q : {a.at(2 * x, 2 * y), a.at(2 * x + 1, 2 * y), a.at(2 * x, 2 * y + 1), a.at(2 * x + 1, 2 * y + 1)}) if (q) { s += q; k++; }
        gray[l].at(x, y) = k >= 3 ? (uint8_t)std::max(1, s / k) : 0;
      }
    }
  } else for (auto& g : gray) g = ImageU8();
  valid = 0;
  for (float v : z[0].px) valid += v > 0;
  std::vector<float> c;
  for (int y = z[0].h * 3 / 8; y < z[0].h * 5 / 8; y++) for (int x = z[0].w * 3 / 8; x < z[0].w * 5 / 8; x++) if (z[0].at(x, y) > 0) c.push_back(z[0].at(x, y));
  if (c.size() < 30) { c.clear(); for (float v : z[0].px) if (v > 0) c.push_back(v); }
  centerZ = 0;
  if (!c.empty()) { std::nth_element(c.begin(), c.begin() + c.size() / 2, c.end()); centerZ = c[c.size() / 2]; }
}

namespace {
struct Acc {
  Mat6 H = Mat6::Zero();
  Vec6 b = Vec6::Zero();
  double e2 = 0, w = 0, e2p = 0;
  size_t used = 0, seen = 0, total = 0, photo = 0;
  double sm = 0, sf = 0, smm = 0, sff = 0, smf = 0;
  void add(const Acc& o) { H += o.H; b += o.b; e2 += o.e2; w += o.w; e2p += o.e2p; used += o.used; seen += o.seen; total += o.total; photo += o.photo; sm += o.sm; sf += o.sf; smm += o.smm; sff += o.sff; smf += o.smf; }
  void row(const Eigen::Matrix<float, 6, 1>& J, float r, float w_) {
    // nur unteres Dreieck
    for (int i = 0; i < 6; i++) { float wj = w_ * J[i]; for (int k = 0; k <= i; k++) H(i, k) += wj * J[k]; b[i] -= wj * r; }
  }
};
Mat3f expSO3(const Vec3f& w) { float a = w.norm(); return a < 1e-9f ? Mat3f(Mat3f::Identity()) : Mat3f(Eigen::AngleAxisf(a, w / a)); }
Vec3f logSO3(const Mat3f& R) { Eigen::AngleAxisf a(R); return a.angle() * a.axis(); }
}  // namespace

TrackResult trackFrame(const TrackFrame& f, const ModelView& M, const Pose& init, const TrackOptions& o) {
  TrackResult R;
  R.pose = init;
  const Pose mInv = M.worldFromCam.inverse();
  const RigModel& mc = M.cam;
  // Schwerpunkt der Modellpunkte als Drehpunkt (bessere Kondition)
  Vec3f c0 = Vec3f::Zero(); size_t cn = 0;
  for (int y = 0; y < M.h; y += 4) for (int x = 0; x < M.w; x += 4) if (M.n.at(x, y).squaredNorm() > 0.5f) { c0 += M.v.at(x, y); cn++; }
  if (cn < 20) return R;
  c0 /= (float)cn;
  float spread = 0;
  for (int y = 0; y < M.h; y += 4) for (int x = 0; x < M.w; x += 4) if (M.n.at(x, y).squaredNorm() > 0.5f) spread += (M.v.at(x, y) - c0).squaredNorm();
  spread = std::max(5.f, std::sqrt(spread / cn));
  double gain = 1, bias = 0;
  const int iters[3] = {5, 7, o.coarseIterations};
  Pose T = init;
  Acc A;
  for (int l = TrackFrame::L - 1; l >= 0; l--) {
    const ImageF& z = f.z[l];
    const Image<Vec3f>& n = f.n[l];
    const RigModel& cam = f.cam[l];
    const bool photo = o.photometric && l < 2 && !f.gray[l].empty();
    float dMax = l == 2 ? o.maxDist : l == 1 ? std::max(2.f, o.maxDist * 0.4f) : std::max(1.2f, o.maxDist * 0.2f);
    float kr = l == 2 ? dMax * 0.5f : l == 1 ? dMax * 0.35f : dMax * 0.3f;
    for (int it = 0; it < iters[l]; it++) {
      const int bands = 16;
      std::vector<Acc> acc(bands);
      const Mat3f Rw = T.linear(); const Vec3f tw = T.translation();
      parallelFor(bands, 1, [&](size_t bi) {
        Acc& a = acc[bi];
        for (int y = z.h * (int)bi / bands; y < z.h * ((int)bi + 1) / bands; y++) for (int x = 0; x < z.w; x++) {
          float d = z.at(x, y);
          if (d <= 0) continue;
          a.total++;
          Vec3f pw = Rw * cam.backproject(x, y, d) + tw, q = mInv * pw;
          if (q.z() < 10) continue;
          int u = (int)std::lround(q.x() / q.z() * mc.fx + mc.cx), v = (int)std::lround(q.y() / q.z() * mc.fy + mc.cy);
          if (u < 0 || v < 0 || u >= M.w || v >= M.h) continue;
          const Vec3f& nm = M.n.at(u, v);
          if (nm.squaredNorm() < 0.5f) continue;
          const Vec3f& vm = M.v.at(u, v);
          a.seen++;
          Vec3f e = pw - vm;
          if (e.squaredNorm() > dMax * dMax) continue;
          const Vec3f& nc = n.at(x, y);
          if (nc.squaredNorm() < 0.5f) continue;
          float cosn = (Rw * nc).dot(nm);
          if (cosn < 0.65f) continue;
          float r = nm.dot(e), s = r / kr, w = 1 / (1 + s * s); w *= w * cosn;
          Vec3f jr = (pw - c0).cross(nm);
          Eigen::Matrix<float, 6, 1> J; J << jr, nm;
          a.row(J, r, w);
          a.e2 += w * r * r; a.w += w; a.used++;
        }
      });
      if (photo) {
        const ImageU8& G = f.gray[l];
        const Mat3f Rt = Rw.transpose();
        const float s2 = o.photoWeight * o.photoWeight;
        const int st = l == 0 ? 1 : 2;
        parallelFor(bands, 1, [&](size_t bi) {
          Acc& a = acc[bi];
          for (int y = M.h * (int)bi / bands; y < M.h * ((int)bi + 1) / bands; y += st) for (int x = 0; x < M.w; x += st) {
            int gm = M.gray.at(x, y);
            if (!gm || M.n.at(x, y).squaredNorm() < 0.5f) continue;
            const Vec3f& vm = M.v.at(x, y);
            Vec3f pc = Rt * (vm - tw);
            if (pc.z() < 10) continue;
            float iz = 1 / pc.z(), u = pc.x() * iz * cam.fx + cam.cx, v = pc.y() * iz * cam.fy + cam.cy;
            int ui = (int)u, vv = (int)v;
            if (ui < 1 || vv < 1 || ui >= G.w - 2 || vv >= G.h - 2) continue;
            float dz = z.at((int)(u + .5f), (int)(v + .5f));
            if (dz <= 0 || std::fabs(dz - pc.z()) > dMax) continue;
            float fu = u - ui, fv = v - vv;
            auto g = [&](int i, int j) { return (float)G.at(ui + i, vv + j); };
            if (!G.at(ui - 1, vv) || !G.at(ui, vv - 1) || !G.at(ui, vv) || !G.at(ui + 1, vv) || !G.at(ui, vv + 1) || !G.at(ui + 1, vv + 1) || !G.at(ui + 2, vv) || !G.at(ui, vv + 2)) continue;
            float I = (1 - fv) * ((1 - fu) * g(0, 0) + fu * g(1, 0)) + fv * ((1 - fu) * g(0, 1) + fu * g(1, 1));
            float gx = 0.5f * ((1 - fu) * (g(1, 0) - g(-1, 0)) + fu * (g(2, 0) - g(0, 0))), gy = 0.5f * ((1 - fv) * (g(0, 1) - g(0, -1)) + fv * (g(0, 2) - g(0, 0)));
            a.sm += gm; a.sf += I; a.smm += gm * gm; a.sff += I * I; a.smf += gm * I; a.photo++;
            float mag = std::fabs(gx) + std::fabs(gy);
            if (mag < 3) continue;
            float r = (float)(gain * I + bias) - gm, s = r / 18.f, w = 1 / (1 + s * s); w *= w * s2 * st * st;
            Vec3f dc((float)gain * gx * cam.fx * iz, (float)gain * gy * cam.fy * iz, 0);
            dc.z() = -(dc.x() * pc.x() + dc.y() * pc.y()) * iz;
            Vec3f gw = -(Rw * dc);                               // dI/dτ ; dI/dω = (vm-c0) x gw
            Eigen::Matrix<float, 6, 1> J; J << (vm - c0).cross(gw), gw;
            a.row(J, r, w);
            a.e2p += w * r * r;
          }
        });
      }
      A = Acc();
      for (auto& a : acc) A.add(a);
      if (A.used < 40 && o.markers.size() < 3) return R;
      if (photo && A.photo > 200) {   // Belichtungsunterschied (affin) nachführen
        double k = (double)A.photo, vm = A.smm / k - A.sm * A.sm / k / k, vf = A.sff / k - A.sf * A.sf / k / k;
        gain = vf > 4 && vm > 4 ? std::clamp(std::sqrt(vm / vf), 0.5, 2.0) : 1;
        bias = A.sm / k - gain * A.sf / k;
      }
      // Marker: Punkt-zu-Punkt, zählen wie ein Teil der Fläche
      if (!o.markers.empty()) {
        float wm = std::max<float>(A.used, 500) * 0.25f / o.markers.size();
        for (auto& m : o.markers) {
          Vec3f p = T * m.cam, e = p - m.world;
          float q = e.norm() / 3.f, w = wm / ((1 + q * q) * (1 + q * q));
          for (int k = 0; k < 3; k++) { Vec3f nk = Vec3f::Unit(k); Eigen::Matrix<float, 6, 1> J; J << (p - c0).cross(nk), nk; A.row(J, e[k], w); }
        }
      }
      Mat6 H = A.H.selfadjointView<Eigen::Lower>();
      // Schwache Richtungen (Ebene, Zylinder, Kugel) nur mit der Vorhersage bestimmen
      Vec6 S; S << Eigen::Vector3d::Constant(1. / spread), Eigen::Vector3d::Ones();
      Mat6 Hs = S.asDiagonal() * H * S.asDiagonal();
      Eigen::SelfAdjointEigenSolver<Mat6> es(Hs);
      double N = std::max<double>(A.w, 1);
      R.weakest = (float)(es.eigenvalues()[0] / N);
      Vec3f rp = o.rotPrior ? logSO3(*o.rotPrior * T.linear().transpose()) : logSO3(init.linear() * T.linear().transpose());
      Vec3f tp = init * (init.inverse() * c0) - T * (init.inverse() * c0);
      Vec6 prior; prior << (rp * spread).cast<double>(), tp.cast<double>();
      Vec6 bs = S.asDiagonal() * A.b;
      // Nur eingreifen, wo praktisch keine Form-Information vorliegt (Normalenrauschen allein ergibt ~0.0005..0.001).
      // Ein höherer Wert zieht die Lage zur Vorhersage und lässt sie bei flachen Ansichten wegrutschen.
      const double tau = 0.0015 * N;
      for (int k = 0; k < 6; k++) {
        double lam = es.eigenvalues()[k];
        if (lam >= tau) break;
        Vec6 v = es.eigenvectors().col(k);
        double add = tau - lam;
        Hs += add * v * v.transpose();
        bs += add * v * v.dot(prior);
      }
      if (o.rotPrior) {
        double wr = 0.05 / (o.rotPriorSigma * o.rotPriorSigma) / (spread * spread);
        for (int k = 0; k < 3; k++) { Hs(k, k) += wr; bs[k] += wr * prior[k]; }
      }
      Hs.diagonal().array() += 1e-6 * N;
      Vec6 x = S.asDiagonal() * Vec6(Hs.ldlt().solve(bs));
      Vec3f om = x.head<3>().cast<float>(), ta = x.tail<3>().cast<float>();
      if (!om.allFinite() || !ta.allFinite()) return R;
      if (om.norm() > 0.35f) om *= 0.35f / om.norm();
      Mat3f dR = expSO3(om);
      Pose dT = Pose::Identity();
      dT.linear() = dR;
      dT.translation() = c0 + ta - dR * c0;
      T = dT * T;
      if (om.norm() * spread < 0.004f && ta.norm() < 0.004f) break;
    }
  }
  T.linear() = Eigen::Quaternionf(T.linear()).normalized().toRotationMatrix();
  R.pose = T;
  R.used = A.used;
  R.fitness = A.seen ? (float)A.used / A.seen : 0;
  R.overlap = A.total ? (float)A.seen / A.total : 0;
  R.rmse = A.w > 0 ? (float)std::sqrt(A.e2 / A.w) : 99;
  R.converged = true;
  return R;
}

// ---- Kreiselsensor ----------------------------------------------------------------------------
void GyroAid::add(const usb::ImuSample* s, int n) {
  std::lock_guard<std::mutex> l(mu_);
  for (int i = 0; i < n; i++) {
    if (!buf_.empty() && s[i].t <= buf_.back().t) continue;
    buf_.push_back(s[i]);
    // Nullpunkt nachführen, wenn der Scanner ruhig liegt
    if (buf_.size() > 40) {
      Vec3f m = Vec3f::Zero(), v = Vec3f::Zero();
      for (size_t k = buf_.size() - 40; k < buf_.size(); k++) m += buf_[k].gyro;
      m /= 40;
      if ((m - bias_).norm() < 0.06f && biasN_ % 40 == 0) {
        for (size_t k = buf_.size() - 40; k < buf_.size(); k++) v += (buf_[k].gyro - m).cwiseAbs2();
        if (std::sqrt(v.sum() / 40) < 0.012f) bias_ += (m - bias_) * 0.3f;
      }
      biasN_++;
    }
  }
  while (buf_.size() > 2 && buf_.back().t - buf_.front().t > 6) buf_.pop_front();
}
double GyroAid::lastTime() const { std::lock_guard<std::mutex> l(mu_); return buf_.empty() ? 0 : buf_.back().t; }
float GyroAid::rateDps() const { std::lock_guard<std::mutex> l(mu_); return buf_.empty() ? 0 : (buf_.back().gyro - bias_).norm() * 57.2958f; }

bool GyroAid::rotation(double t0, double t1, Mat3f& R) const {
  std::lock_guard<std::mutex> l(mu_);
  if (buf_.size() < 2 || t1 <= t0 || buf_.front().t > t0 || buf_.back().t < t1 - 0.03) return false;
  auto it = std::lower_bound(buf_.begin(), buf_.end(), t0, [](const usb::ImuSample& s, double t) { return s.t < t; });
  Eigen::Quaternionf q = Eigen::Quaternionf::Identity();
  double t = t0;
  Vec3f prev = it != buf_.end() ? it->gyro : buf_.back().gyro;
  for (; t < t1; ++it) {
    double te = it == buf_.end() ? t1 : std::min(it->t, t1);
    Vec3f g = it == buf_.end() ? prev : it->gyro, w = (0.5f * (g + prev) - bias_) * (float)(te - t);
    float a = w.norm();
    if (a > 1e-9f) q = q * Eigen::Quaternionf(Eigen::AngleAxisf(a, w / a));
    prev = g; t = te;
    if (it == buf_.end()) break;
  }
  R = q.normalized().toRotationMatrix();
  return true;
}
void GyroAid::learn(const Mat3f& camDelta, double t0, double t1) {
  Mat3f Rs;
  if (!rotation(t0, t1, Rs)) return;
  Vec3f a = logSO3(camDelta), b = logSO3(Rs);
  if (a.norm() < 0.008f || b.norm() < 0.008f || a.norm() > 0.5f) return;            // zu wenig Bewegung sagt nichts aus
  if (std::fabs(a.norm() - b.norm()) > 0.35f * std::max(a.norm(), b.norm())) return;  // Ausreisser
  std::lock_guard<std::mutex> l(mu_);
  double w = 1;
  H_ = H_ * 0.998 + w * b.cast<double>() * a.cast<double>().transpose();
  e2_ = e2_ * 0.998 + a.cast<double>().norm() * b.cast<double>().norm();
  wSum_ = wSum_ * 0.998 + w;
  if (wSum_ < 12) return;
  Eigen::JacobiSVD<Mat3d> svd(H_, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Mat3d V = svd.matrixV(), U = svd.matrixU();
  double det = (V * U.transpose()).determinant();
  auto sv = svd.singularValues();
  if (sv[1] < 0.03 * sv[0]) return;                       // Bewegung nur um eine Achse: Lage noch unbestimmt
  Mat3d Cp = V * Vec3d(1, 1, det).asDiagonal() * U.transpose();
  double qp = (sv[0] + sv[1] + det * sv[2]) / e2_;        // Übereinstimmung mit echter Drehung (1 = perfekt)
  // Linkshändige Sensorachsen: Die Drehvektoren hängen über eine Drehspiegelung zusammen (ein gespiegeltes Kamerabild
  // erzeugt das NICHT – Drehvektoren sind Pseudovektoren). Dann gilt Kamera-Drehvektor = -C' * Sensor-Drehvektor mit echter Drehung C'.
  double qm = (sv[0] + sv[1] - det * sv[2]) / e2_;
  const bool left = sv[2] > 0.03 * sv[0] && qm > 0.93 && qm > qp + 0.05;
  if (left) {
    Mat3d Cm = V * Vec3d(1, 1, -det).asDiagonal() * U.transpose();
    C_ = (-Cm).cast<float>();
    if (!ready_ || !mirrored_) LOGI("imu", "Einbaulage des Bewegungssensors bestimmt (linkshändige Achsen, Güte %.3f)", qm);
    mirrored_ = true; ready_ = true;
  } else if (qp > 0.93) {
    C_ = Cp.cast<float>();
    if (!ready_ || mirrored_) LOGI("imu", "Einbaulage des Bewegungssensors bestimmt (Güte %.3f)", qp);
    mirrored_ = false; ready_ = true;
  } else if (std::max(qp, qm) < 0.8) ready_ = false;
}
bool GyroAid::predict(double t0, double t1, Mat3f& R) const {
  if (!ready_) return false;
  Mat3f Rs;
  if (!rotation(t0, t1, Rs)) return false;
  std::lock_guard<std::mutex> l(mu_);
  R = mirrored_ ? Mat3f(C_ * Rs.transpose() * C_.transpose()) : Mat3f(C_ * Rs * C_.transpose());
  return true;
}
}  // namespace scany
