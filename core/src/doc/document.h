// Dokument: Punktwolke + Netz + CAD-Merkmale + Original, mit Undo. Alle Operationen laut docs/NATIVE_API.md.
#pragma once
#include <atomic>
#include <mutex>

#include "base/json.h"
#include "cad/cad.h"
#include "geom/mesh_ops.h"
namespace scany {

using CloudPtr = std::shared_ptr<const PointCloud>;
using MeshPtr = std::shared_ptr<const Mesh>;
using PartPtr = std::shared_ptr<const cad::Part>;
using SelPtr = std::shared_ptr<const std::vector<uint8_t>>;

/// Unveränderlicher Stand; die 3D-Ansicht hält Kopien der Zeiger und erkennt Änderungen an der Adresse.
struct DocState {
  CloudPtr cloud;
  MeshPtr mesh;
  MeshPtr raw;          // Oberfläche direkt aus der Fusion (für mesh.create "tsdf")
  MeshPtr original;     // gemerkter Originalscan
  PartPtr part;         // erkannte Merkmale; part->mesh ist dasselbe Netz wie mesh
  SelPtr sel;           // je Dreieck (Netz) bzw. je Punkt (nur Wolke)
  std::shared_ptr<const std::vector<float>> dev;   // Abweichung je Eckpunkt
  std::shared_ptr<const std::vector<Vec3f>> markers;   // Klebemarker des Scans (Dokumentkoordinaten)
  Eigen::Affine3f fromScan = Eigen::Affine3f::Identity();   // Dokument <- Scan (für die Textur nach Lageänderungen)
  char up = 'y';
  std::string name;     // Bezeichnung der Operation, die zu diesem Stand führte
};

class Document {
 public:
  Json run(const std::string& op, const Json& a, const Progress& p = {});
  DocState state() const { std::lock_guard<std::mutex> l(mu_); return cur_; }
  uint64_t version() const { return version_; }
  /// Räumliche Suche zum Netz (wird bei Bedarf gebaut und zwischengespeichert).
  std::shared_ptr<const MeshIndex> index(const MeshPtr& m);
  void setSelection(std::vector<uint8_t> s);        // aus der 3D-Ansicht
  Json info() const;
  void set(DocState s) { commit(std::move(s), false); }

 private:
  Json infoOf(const DocState& s) const;
  void commit(DocState n, bool undoable = true);
  Json cadJson(const DocState& s) const;
  Json doCloud(const std::string& op, const Json& a, const Progress& p);
  Json doMesh(const std::string& op, const Json& a, const Progress& p);
  Json doSelect(const std::string& op);
  Json doCad(const std::string& op, const Json& a, const Progress& p);
  Json doMeasure(const std::string& op, const Json& a, const Progress& p);
  Json doPrint(const std::string& op, const Json& a, const Progress& p);
  Json doExport(const Json& a, const Progress& p);
  void save(const std::string& path, const Progress& p) const;
  DocState load(const std::string& path, const Progress& p) const;
  const Mesh& needMesh() const;

  mutable std::mutex mu_;              // schützt cur_/undo_/redo_
  std::mutex opMu_;                    // Operationen nacheinander
  DocState cur_;
  std::vector<DocState> undo_, redo_;
  std::atomic<uint64_t> version_{1};
  std::mutex idxMu_;
  std::vector<std::pair<MeshPtr, std::shared_ptr<const MeshIndex>>> idx_;
  std::vector<Eigen::Matrix3f> orient_;
  mutable std::weak_ptr<const Mesh> statOf_;
  mutable MeshStats stat_;
  mutable std::mutex statMu_;
};

Json docAlign(Document& src, Document& dst, const Json& a, const Progress& p);
std::unique_ptr<Document> docMerge(const std::vector<Document*>& docs, const Json& a, const Progress& p);
/// Textur aus den Schlüsselbildern eines Scans ; fromScan: Lage des Netzes gegenüber dem Scan.
void textureFromScan(Mesh& m, const Eigen::Affine3f& fromScan, const std::string& dir, int size, bool correction, const Progress& p);
}  // namespace scany
