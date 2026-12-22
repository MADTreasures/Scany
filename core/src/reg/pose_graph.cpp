// Posengraph-Optimierung auf SE3: Levenberg-Marquardt mit dünn besetzter Block-Struktur,
// robuster Kern (Cauchy/Geman-McClure, schrittweise verschärft) für Schleifenkanten.
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <cmath>
#include <numeric>

#include "base/log.h"
#include "reg/reg_internal.h"

namespace scany {
namespace regi {

using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat6 = Eigen::Matrix<double, 6, 6>;

static Mat3d skew(const Vec3d& v) {
  Mat3d m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}

PoseD expSE3(const Vec6& x) {
  const Vec3d w = x.head<3>(), t = x.tail<3>();
  const double th = w.norm();
  const Mat3d W = skew(w);
  Mat3d R, V;
  if (th < 1e-6) {
    R = Mat3d::Identity() + W + 0.5 * W * W;
    V = Mat3d::Identity() + 0.5 * W + W * W / 6.0;
  } else {
    const double a = std::sin(th) / th, b = (1 - std::cos(th)) / (th * th), c = (th - std::sin(th)) / (th * th * th);
    R = Mat3d::Identity() + a * W + b * W * W;
    V = Mat3d::Identity() + b * W + c * W * W;
  }
  PoseD T = PoseD::Identity();
  T.linear() = Eigen::Quaterniond(R).normalized().toRotationMatrix();
  T.translation() = V * t;
  return T;
}

Vec6 logSE3(const PoseD& T) {
  Eigen::Quaterniond q(T.linear());
  q.normalize();
  if (q.w() < 0) q.coeffs() = -q.coeffs();
  const double s = q.vec().norm();
  Vec3d w;
  if (s < 1e-9) w = 2.0 * q.vec();
  else w = q.vec() * (2.0 * std::atan2(s, q.w()) / s);
  const double th = w.norm();
  const Mat3d W = skew(w);
  Mat3d Vi;
  if (th < 1e-5) Vi = Mat3d::Identity() - 0.5 * W + W * W / 12.0;
  else {
    const double half = 0.5 * th;
    const double k = (1.0 - half * std::cos(half) / std::sin(half)) / (th * th);
    Vi = Mat3d::Identity() - 0.5 * W + k * W * W;
  }
  Vec6 r;
  r.head<3>() = w;
  r.tail<3>() = Vi * T.translation();
  return r;
}

Pose toFloat(const PoseD& T) {
  Pose P = Pose::Identity();
  P.linear() = Eigen::Quaterniond(T.linear()).normalized().toRotationMatrix().cast<float>();
  P.translation() = T.translation().cast<float>();
  return P;
}
PoseD toDouble(const Pose& T) {
  PoseD P = PoseD::Identity();
  P.linear() = Eigen::Quaterniond(T.linear().cast<double>()).normalized().toRotationMatrix();
  P.translation() = T.translation().cast<double>();
  return P;
}

}  // namespace regi

namespace {
using regi::Vec6;
using regi::Mat6;

// Adjungierte für die Reihenfolge (Drehung, Verschiebung)
Mat6 adjoint(const PoseD& T) {
  Mat6 A = Mat6::Zero();
  const Mat3d R = T.linear();
  A.topLeftCorner<3, 3>() = R;
  A.bottomRightCorner<3, 3>() = R;
  A.bottomLeftCorner<3, 3>() = regi::skew(T.translation()) * R;
  return A;
}
Mat6 adSmall(const Vec6& x) {
  Mat6 A = Mat6::Zero();
  const Mat3d W = regi::skew(x.head<3>());
  A.topLeftCorner<3, 3>() = W;
  A.bottomRightCorner<3, 3>() = W;
  A.bottomLeftCorner<3, 3>() = regi::skew(x.tail<3>());
  return A;
}

struct E {
  int a, b;       // Posen
  int va, vb;     // Variablen (-1 = fest)
  PoseD Tinv;     // T_ab^-1
  double w;
  bool loop;
};

class Ldlt : public Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>, Eigen::Lower> {
 public:
  long factorNnz() const { return (long)m_matrix.nonZeros(); }
};
}  // namespace

void optimizePoseGraph(std::vector<Pose>& poses, const std::vector<PoseEdge>& edges, int iterations) {
  const int n = (int)poses.size();
  if (n < 2 || edges.empty() || iterations <= 0) return;
  std::vector<PoseD> X(n);
  for (int i = 0; i < n; i++) X[i] = regi::toDouble(poses[i]);

  std::vector<E> ed;
  ed.reserve(edges.size());
  std::vector<int> uf(n);
  std::iota(uf.begin(), uf.end(), 0);
  auto find = [&](int i) { while (uf[i] != i) i = uf[i] = uf[uf[i]]; return i; };
  for (auto& e : edges) {
    if (e.a < 0 || e.b < 0 || e.a >= n || e.b >= n || e.a == e.b || !(e.weight > 0) || !std::isfinite(e.weight)) continue;
    if (!e.T_ab.matrix().allFinite()) continue;
    ed.push_back({e.a, e.b, 0, 0, regi::toDouble(e.T_ab).inverse(), e.weight, e.loop});
    const int ra = find(e.a), rb = find(e.b);
    if (ra != rb) uf[std::max(ra, rb)] = std::min(ra, rb);
  }
  if (ed.empty()) return;
  // Pro Zusammenhangskomponente bleibt die erste Pose fest (poses[0] immer).
  std::vector<int> var(n, -1);
  int nv = 0;
  for (int i = 0; i < n; i++) if (find(i) != i) var[i] = nv++;
  if (!nv) return;
  std::vector<int> varPose(nv);
  for (int i = 0; i < n; i++) if (var[i] >= 0) varPose[var[i]] = i;
  for (auto& e : ed) { e.va = var[e.a]; e.vb = var[e.b]; }
  const int m = (int)ed.size();

  // Längenmaßstab, um Drehfehler (rad) in mm umzurechnen
  double L = 0;
  {
    Vec3d c = Vec3d::Zero();
    for (auto& x : X) c += x.translation();
    c /= n;
    for (auto& x : X) L += (x.translation() - c).squaredNorm();
    L = std::clamp(std::sqrt(L / n), 30.0, 1000.0);
  }
  Vec6 S;
  S << L, L, L, 1, 1, 1;

  // Blockmuster (untere Dreiecksmatrix, spaltenweise)
  std::vector<std::pair<int, int>> blk;  // (Spalte, Zeile), Zeile >= Spalte
  blk.reserve(m + nv);
  for (int i = 0; i < nv; i++) blk.push_back({i, i});
  for (auto& e : ed) if (e.va >= 0 && e.vb >= 0) blk.push_back({std::min(e.va, e.vb), std::max(e.va, e.vb)});
  std::sort(blk.begin(), blk.end());
  blk.erase(std::unique(blk.begin(), blk.end()), blk.end());
  const int nb = (int)blk.size();
  std::vector<int> colStart(nv + 1, 0);
  for (auto& b : blk) colStart[b.first + 1]++;
  for (int i = 0; i < nv; i++) colStart[i + 1] += colStart[i];
  auto blockIndex = [&](int col, int row) {
    return (int)(std::lower_bound(blk.begin() + colStart[col], blk.begin() + colStart[col + 1], std::make_pair(col, row)) - blk.begin());
  };
  std::vector<int> eBlk(m, -1);
  for (int k = 0; k < m; k++)
    if (ed[k].va >= 0 && ed[k].vb >= 0) eBlk[k] = blockIndex(std::min(ed[k].va, ed[k].vb), std::max(ed[k].va, ed[k].vb));

  using SpMat = Eigen::SparseMatrix<double>;
  SpMat A(6 * nv, 6 * nv);
  A.resizeNonZeros(36 * nb);
  std::vector<int> blkOff(nb);  // Beginn des Blocks in der ersten Skalarspalte
  {
    int* outer = A.outerIndexPtr();
    int* inner = A.innerIndexPtr();
    int pos = 0;
    for (int j = 0; j < nv; j++) {
      const int cnt = colStart[j + 1] - colStart[j];
      for (int c = 0; c < 6; c++) {
        outer[6 * j + c] = pos;
        for (int k = colStart[j]; k < colStart[j + 1]; k++) {
          if (c == 0) blkOff[k] = pos;
          for (int r = 0; r < 6; r++) inner[pos++] = 6 * blk[k].second + r;
        }
      }
      (void)cnt;
    }
    outer[6 * nv] = pos;
  }
  std::vector<Mat6> B(nb);
  Eigen::VectorXd g(6 * nv), dx(6 * nv);

  std::vector<Vec6> r(m);
  auto residuals = [&](const std::vector<PoseD>& Y, std::vector<Vec6>& out) {
    parallelFor(m, 256, [&](size_t k) {
      const E& e = ed[k];
      out[k] = regi::logSE3(e.Tinv * Y[e.a].inverse() * Y[e.b]);
    });
  };
  auto norm2 = [&](const Vec6& v) { return v.cwiseProduct(S).squaredNorm(); };
  auto quantile = [](std::vector<double>& v, double q) {
    if (v.empty()) return 0.0;
    size_t i = std::min(v.size() - 1, (size_t)(q * v.size()));
    std::nth_element(v.begin(), v.begin() + i, v.end());
    return v[i];
  };
  // Zielskala des robusten Kerns aus den aktuellen Resten
  auto targetScale = [&]() {
    std::vector<double> q, ql;
    for (int k = 0; k < m; k++) (ed[k].loop ? ql : q).push_back(std::sqrt(norm2(r[k])));
    const double a = quantile(q, 0.5), b = quantile(ql, 0.5);
    return std::max(0.3, 4.0 * 1.4826 * std::max(a, std::min(b, std::max(3 * a, 2.0))) / 1.5);
  };
  bool anyLoop = false;
  for (auto& e : ed) anyLoop |= e.loop;
  double c2 = 1e30;  // Kernbreite² (Schleifen)
  // Geman-McClure: rho = c² r²/(c²+r²), Gewicht = (c²/(c²+r²))²
  auto cost = [&](const std::vector<Vec6>& rr) {
    double s = 0;
    for (int k = 0; k < m; k++) {
      const double q = norm2(rr[k]);
      s += ed[k].w * (ed[k].loop ? q * c2 / (c2 + q) : q);
    }
    return s;
  };

  residuals(X, r);
  double cFinal = targetScale();
  if (anyLoop) {
    double mx = 0;
    std::vector<double> ql;
    for (int k = 0; k < m; k++) if (ed[k].loop) ql.push_back(std::sqrt(norm2(r[k])));
    mx = quantile(ql, 0.95);
    const double c = std::max(2.0 * mx, cFinal);
    c2 = c * c;
  }

  Ldlt chol;
  chol.analyzePattern(A);
  // Bei stark vermaschten Graphen wird die Zerlegung zu dicht -> vorkonditionierte konjugierte Gradienten
  const bool direct = chol.factorNnz() < 6000000;
  std::vector<Mat6> pre;

  double lambda = 1e-6, F = cost(r);
  std::vector<PoseD> Y(n);
  std::vector<Vec6> rn(m);
  std::vector<Mat6> Haa(m), Hbb(m), Hab(m);
  std::vector<Vec6> ga(m), gb(m);
  int it = 0;
  for (; it < iterations; it++) {
    parallelFor(m, 128, [&](size_t k) {
      const E& e = ed[k];
      const Mat6 ad = adSmall(r[k]);
      Mat6 Ji = Mat6::Identity() + 0.5 * ad + ad * ad / 12.0;  // inverse rechte Jacobi-Matrix
      const Mat6 Jb = S.asDiagonal() * Ji;
      const Mat6 Ja = -Jb * adjoint(X[e.b].inverse() * X[e.a]);
      const double q = norm2(r[k]);
      double w = e.w;
      if (e.loop) { const double t = c2 / (c2 + q); w *= t * t; }
      const Vec6 rs = S.cwiseProduct(r[k]);
      Haa[k].noalias() = w * Ja.transpose() * Ja;
      Hbb[k].noalias() = w * Jb.transpose() * Jb;
      Hab[k].noalias() = w * Ja.transpose() * Jb;
      ga[k].noalias() = w * Ja.transpose() * rs;
      gb[k].noalias() = w * Jb.transpose() * rs;
    });
    for (auto& b : B) b.setZero();
    g.setZero();
    for (int k = 0; k < m; k++) {
      const E& e = ed[k];
      if (e.va >= 0) { B[colStart[e.va]] += Haa[k]; g.segment<6>(6 * e.va) += ga[k]; }
      if (e.vb >= 0) { B[colStart[e.vb]] += Hbb[k]; g.segment<6>(6 * e.vb) += gb[k]; }
      if (eBlk[k] >= 0) {
        if (e.va < e.vb) B[eBlk[k]] += Hab[k].transpose();  // Zeile vb, Spalte va
        else B[eBlk[k]] += Hab[k];
      }
    }
    bool accepted = false;
    double step = 0;
    for (int tries = 0; tries < 8 && !accepted; tries++) {
      if (direct) {
        double* val = A.valuePtr();
        parallelFor(nv, 64, [&](size_t j) {
          const int stride = 6 * (colStart[j + 1] - colStart[j]);
          for (int k = colStart[j]; k < colStart[j + 1]; k++)
            for (int c = 0; c < 6; c++) {
              double* d = val + blkOff[k] + (size_t)c * stride;
              for (int q = 0; q < 6; q++) d[q] = B[k](q, c);
              if (k == colStart[j]) d[c] += lambda * B[k](c, c) + 1e-9;
            }
        });
        chol.factorize(A);
        if (chol.info() != Eigen::Success) { lambda = std::max(lambda * 10, 1e-6); continue; }
        dx = chol.solve(-g);
      } else {
        // Block-Jacobi-PCG auf der Blockstruktur
        pre.resize(nv);
        parallelFor(nv, 64, [&](size_t j) {
          Mat6 D = B[colStart[j]];
          D.diagonal() *= 1 + lambda;
          D.diagonal().array() += 1e-9;
          pre[j] = D.llt().solve(Mat6::Identity());
        });
        auto mul = [&](const Eigen::VectorXd& v, Eigen::VectorXd& out) {
          out.setZero();
          for (int k = 0; k < nb; k++) {
            const int c = blk[k].first, rr = blk[k].second;
            if (c == rr) {
              out.segment<6>(6 * c).noalias() += B[k] * v.segment<6>(6 * c);
              out.segment<6>(6 * c).array() += (lambda * B[k].diagonal().array() + 1e-9) * v.segment<6>(6 * c).array();
            } else {
              out.segment<6>(6 * rr).noalias() += B[k] * v.segment<6>(6 * c);
              out.segment<6>(6 * c).noalias() += B[k].transpose() * v.segment<6>(6 * rr);
            }
          }
        };
        dx.setZero();
        Eigen::VectorXd res = -g, z(6 * nv), pp(6 * nv), Ap(6 * nv);
        auto applyPre = [&] { for (int j = 0; j < nv; j++) z.segment<6>(6 * j).noalias() = pre[j] * res.segment<6>(6 * j); };
        applyPre();
        pp = z;
        double rz = res.dot(z);
        const double stop = 1e-12 * rz;
        for (int ci = 0; ci < 400 && rz > stop && rz > 0; ci++) {
          mul(pp, Ap);
          const double al = rz / pp.dot(Ap);
          if (!std::isfinite(al)) break;
          dx += al * pp;
          res -= al * Ap;
          applyPre();
          const double rz2 = res.dot(z);
          pp = z + (rz2 / rz) * pp;
          rz = rz2;
        }
      }
      if (!dx.allFinite()) { lambda = std::max(lambda * 10, 1e-6); continue; }
      Y = X;
      for (int j = 0; j < nv; j++) Y[varPose[j]] = X[varPose[j]] * regi::expSE3(dx.segment<6>(6 * j));
      residuals(Y, rn);
      const double Fn = cost(rn);
      if (std::isfinite(Fn) && Fn <= F * (1 + 1e-12)) {
        accepted = true;
        step = (F - Fn) / std::max(F, 1e-12);
        X.swap(Y);
        r.swap(rn);
        F = Fn;
        lambda = std::max(lambda * 0.2, 1e-10);
      } else {
        lambda = std::max(lambda * 10, 1e-7);
      }
    }
    // Kern verschärfen (Schleifen mit großem Fehler verlieren allmählich ihren Einfluss)
    if (anyLoop) {
      const double c = std::sqrt(c2);
      if (c > cFinal * 1.0001 && (step < 0.2 || !accepted)) {
        cFinal = targetScale();
        const double cn = std::max(cFinal, 0.4 * c);
        c2 = cn * cn;
        F = cost(r);
        continue;
      }
      if (c > cFinal * 1.0001) continue;
    }
    if (!accepted || step < 1e-7 || F < 1e-14) break;
  }
  for (int i = 1; i < n; i++) if (var[i] >= 0 && X[i].matrix().allFinite()) poses[i] = regi::toFloat(X[i]);
  int weak = 0;
  for (int k = 0; k < m; k++) if (ed[k].loop && norm2(r[k]) > 4 * c2) weak++;
  LOGD("posegraph", "%d Posen, %d Kanten, %d Schritte, Kosten %.4g, %d Schleifen verworfen (%s)", n, m, it, F, weak, direct ? "LDLT" : "PCG");
}
}  // namespace scany
