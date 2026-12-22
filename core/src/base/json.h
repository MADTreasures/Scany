// Kleiner JSON-Wert: Lesen, Schreiben, bequemer Zugriff mit Vorgabewerten.
#pragma once
#include <cstdint>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>
namespace scany {
class Json {
 public:
  enum Type { Null, Bool, Num, Str, Arr, Obj };
  Json() = default;
  Json(bool v) : t_(Bool), n_(v) {}
  template <class T, std::enable_if_t<std::is_arithmetic_v<T> && !std::is_same_v<T, bool>, int> = 0>
  Json(T v) : t_(Num), n_((double)v), int_(std::is_integral_v<T>) {}
  Json(const char* v) : t_(Str), s_(v) {}
  Json(std::string v) : t_(Str), s_(std::move(v)) {}
  static Json object() { Json j; j.t_ = Obj; return j; }
  static Json array() { Json j; j.t_ = Arr; return j; }
  template <class V> static Json vec(const V& v, int n) { Json j = array(); for (int i = 0; i < n; i++) j.push((double)v[i]); return j; }
  static Json parse(const std::string& s);      // wirft scany::Error
  std::string dump() const;
  Type type() const { return t_; }
  bool isNull() const { return t_ == Null; }
  bool has(const std::string& k) const { for (auto& e : o_) if (e.first == k) return !e.second.isNull(); return false; }
  Json& operator[](const std::string& k) { if (t_ == Null) t_ = Obj; for (auto& e : o_) if (e.first == k) return e.second; o_.emplace_back(k, Json()); return o_.back().second; }
  Json& operator[](const char* k) { return (*this)[std::string(k)]; }
  const Json& operator[](const std::string& k) const { for (auto& e : o_) if (e.first == k) return e.second; return nil(); }
  const Json& operator[](const char* k) const { return (*this)[std::string(k)]; }
  const Json& operator[](int i) const { return i >= 0 && i < (int)a_.size() ? a_[i] : nil(); }
  Json& operator[](int i) { return a_.at(i); }
  size_t size() const { return t_ == Arr ? a_.size() : o_.size(); }
  void push(Json v) { if (t_ == Null) t_ = Arr; a_.push_back(std::move(v)); }
  double d(double def = 0) const { return t_ == Num || t_ == Bool ? n_ : def; }
  float f(float def = 0) const { return (float)d(def); }
  int i(int def = 0) const { return t_ == Num || t_ == Bool ? (int)n_ : def; }
  int64_t l(int64_t def = 0) const { return t_ == Num ? (int64_t)n_ : def; }
  bool b(bool def = false) const { return t_ == Bool || t_ == Num ? n_ != 0 : def; }
  std::string s(const std::string& def = "") const { return t_ == Str ? s_ : def; }
  const std::vector<Json>& items() const { return a_; }
  const std::vector<std::pair<std::string, Json>>& fields() const { return o_; }
 private:
  static const Json& nil() { static const Json j; return j; }
  void write(std::string& out) const;
  Type t_ = Null;
  double n_ = 0;
  bool int_ = false;
  std::string s_;
  std::vector<Json> a_;
  std::vector<std::pair<std::string, Json>> o_;
};
}  // namespace scany
