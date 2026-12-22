// Dünn besetztes TSDF-Volumen (Voxel-Hashing, 8³-Blöcke) mit Farbe: Integration, Raycast, Marching Cubes.
#pragma once
#include <atomic>
#include <mutex>
#include <unordered_map>

#include "base/types.h"
#include "sensor/camera.h"
namespace scany {

struct Voxel { int16_t sdf; uint16_t w; };                      // sdf normiert auf ±32767 = ±Abschneideabstand; w Festkomma 1/16
struct VoxelColor { uint8_t r, g, b, w; };
struct Block {
  Vec3i key;                  // Blockkoordinate
  uint32_t touched = 0;       // Nummer des letzten Bildes, das den Block verändert hat
  Voxel v[512];
  VoxelColor c[512];
};

struct IntegrateInput {
  const ImageF* z = nullptr;             // Tiefe in mm (0 = ungültig)
  const Image<Vec3f>* n = nullptr;       // Normalen im Kamerasystem in gleicher oder kleinerer Auflösung (optional)
  const RigModel* cam = nullptr;         // passend zu z
  const ImageU8* rgb = nullptr;          // auf das Tiefenbild registrierte Farbe (gleiche oder kleinere Auflösung; 0,0,0 = ungültig)
  Pose worldFromCam = Pose::Identity();
  float weight = 1;
  float maxWeight = 128;
};

/// Modellansicht aus dem Raycast (Weltkoordinaten).
struct ModelView {
  int w = 0, h = 0;
  Image<Vec3f> v, n;      // n = 0 -> kein Treffer
  ImageU8 gray;           // 0 = ohne Farbe
  RigModel cam;
  Pose worldFromCam = Pose::Identity();
  size_t hits = 0;
};

class TsdfVolume {
 public:
  explicit TsdfVolume(float voxel, float trunc = 0);
  void clear();
  float voxel() const { return voxel_; }
  float trunc() const { return trunc_; }
  size_t blockCount() const { return blocks_.size(); }
  size_t memoryBytes() const { return blocks_.size() * sizeof(Block) + table_.size() * sizeof(Slot); }
  const std::vector<std::unique_ptr<Block>>& blocks() const { return blocks_; }
  const Block* find(const Vec3i& k) const;
  uint32_t frame() const { return frame_; }

  /// Rückgabe: Anzahl veränderter Blöcke. maxBlocks begrenzt den Speicher.
  size_t integrate(const IntegrateInput& in, size_t maxBlocks = 600000);
  void raycast(const RigModel& cam, const Pose& worldFromCam, float zMin, float zMax, ModelView& out, float minWeight = 1.5f) const;

  /// Interpolierter Abstand (mm) an p; false wenn unbekannt.
  bool sample(const Vec3f& p, float& sdf, float minWeight = 0.5f) const;
  /// Indiziertes Netz (mannigfaltig, evtl. mit Rand). minWeight in Bildern.
  Mesh extractMesh(float minWeight, bool color, const Progress& p = {}) const;
  /// Oberflächenpunkte mit Normalen/Farben (Nulldurchgänge auf Voxelkanten).
  PointCloud extractPoints(float minWeight, bool color, const Progress& p = {}) const;

  static Vec3i blockOf(const Vec3f& p, float inv8) { return {(int)std::floor(p.x() * inv8), (int)std::floor(p.y() * inv8), (int)std::floor(p.z() * inv8)}; }

 private:
  struct Slot { uint64_t key; int32_t idx; };
  static uint64_t pack(const Vec3i& k) { return ((uint64_t)(k.x() + (1 << 20)) << 42 | (uint64_t)(k.y() + (1 << 20)) << 21 | (uint64_t)(k.z() + (1 << 20))) + 1; }
  static size_t hash(uint64_t k) { k ^= k >> 31; k *= 0x9E3779B97F4A7C15ull; return (size_t)(k ^ k >> 29); }
  int32_t lookup(uint64_t k) const { size_t m = table_.size() - 1, i = hash(k) & m; while (table_[i].key) { if (table_[i].key == k) return table_[i].idx; i = (i + 1) & m; } return -1; }
  int32_t insert(const Vec3i& k);
  void rehash(size_t n);
  friend struct Sampler;
  float voxel_, trunc_;
  std::vector<std::unique_ptr<Block>> blocks_;
  std::vector<Slot> table_;
  uint32_t frame_ = 0;
};

/// Live-Netz: Dreieckssuppe je 32³-Voxel-Kachel, wird nur für veränderte Kacheln neu berechnet.
struct LiveVertex { float p[3]; int8_t n[4]; uint8_t c[4]; };
struct LiveChunk { std::vector<LiveVertex> v; uint32_t version = 0; uint32_t built = 0; Vec3f lo{0, 0, 0}, hi{0, 0, 0}; };
class LiveMesh {
 public:
  void clear();
  /// Aktualisiert Kacheln, die sich seit dem letzten Aufruf geändert haben; höchstens budget Stück. Rückgabe: Anzahl.
  int update(const TsdfVolume& vol, float minWeight, int budget);
  /// Für den Zeichen-Thread: ruft fn(Schlüssel, Kachel) unter Sperre für alle Kacheln mit version > since auf.
  uint32_t forChanged(uint32_t since, const std::function<void(uint64_t, const LiveChunk&)>& fn) const;
  size_t triangles() const { return tris_; }
  uint32_t epoch() const { return epoch_; }        // steigt bei clear()
  BBox bounds() const;
 private:
  mutable std::mutex mu_;
  std::unordered_map<uint64_t, LiveChunk> chunks_;
  uint32_t version_ = 0, lastFrame_ = 0;
  std::atomic<uint32_t> epoch_{1};
  std::atomic<size_t> tris_{0};
};
}  // namespace scany
