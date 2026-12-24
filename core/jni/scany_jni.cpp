// JNI-Schicht zu ch.scany.core.Native. Griffe sind fortlaufende Nummern in einem Verzeichnis: ein veralteter Griff
// führt zu einer Fehlermeldung statt zu einem Absturz, und laufende Aufrufe halten ihr Objekt am Leben.
#include <android/bitmap.h>
#include <jni.h>
#include <unistd.h>

#include <atomic>
#include <cstring>
#include <map>
#include <thread>

#include "base/log.h"
#include "doc/document.h"
#include "gl/viewer.h"
#include "recon/session.h"
#include "usb/transport.h"

using namespace scany;
namespace {
JavaVM* gVm;
jclass gNative, gCancelled, gString;
jmethodID gNativeInit, gCancelledInit, gProgress;

template <class T> class Registry {
 public:
  jlong add(std::shared_ptr<T> p) { std::lock_guard<std::mutex> l(m_); jlong h = ++next(); map_[h] = std::move(p); return h; }
  std::shared_ptr<T> get(jlong h) { std::lock_guard<std::mutex> l(m_); auto it = map_.find(h); return it == map_.end() ? nullptr : it->second; }
  std::shared_ptr<T> need(jlong h) { auto p = get(h); if (!p) throw Error("Das Objekt ist nicht mehr geöffnet"); return p; }
  std::shared_ptr<T> take(jlong h) { std::lock_guard<std::mutex> l(m_); auto it = map_.find(h); if (it == map_.end()) return nullptr; auto p = std::move(it->second); map_.erase(it); return p; }
 private:
  static std::atomic<jlong>& next() { static std::atomic<jlong> n{0}; return n; }
  std::mutex m_;
  std::map<jlong, std::shared_ptr<T>> map_;
};
Registry<Document> docs;
Registry<Viewer> viewers;
Registry<ScannerSession> scanners;

// Java-Zeichenketten sind UTF-16; NewStringUTF/GetStringUTFChars verwenden ein abweichendes UTF-8 (Emoji in Dateinamen!)
std::string str(JNIEnv* e, jstring s) {
  if (!s) return {};
  const jsize n = e->GetStringLength(s); const jchar* c = e->GetStringChars(s, nullptr);
  std::string o; o.reserve(n + n / 8);
  for (jsize i = 0; i < n; i++) {
    uint32_t u = c[i];
    if (u >= 0xD800 && u < 0xDC00 && i + 1 < n && c[i + 1] >= 0xDC00 && c[i + 1] < 0xE000) u = 0x10000 + ((u - 0xD800) << 10) + (c[++i] - 0xDC00);
    if (u < 0x80) o += (char)u; else if (u < 0x800) { o += (char)(0xC0 | u >> 6); o += (char)(0x80 | (u & 63)); }
    else if (u < 0x10000) { o += (char)(0xE0 | u >> 12); o += (char)(0x80 | (u >> 6 & 63)); o += (char)(0x80 | (u & 63)); }
    else { o += (char)(0xF0 | u >> 18); o += (char)(0x80 | (u >> 12 & 63)); o += (char)(0x80 | (u >> 6 & 63)); o += (char)(0x80 | (u & 63)); }
  }
  e->ReleaseStringChars(s, c);
  return o;
}
jstring jstr(JNIEnv* e, const std::string& s) {
  std::u16string o; o.reserve(s.size());
  for (size_t i = 0; i < s.size();) {
    uint8_t c = s[i]; int n = c < 0x80 ? 0 : c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : c >= 0xC0 ? 1 : -1;
    uint32_t u = n <= 0 ? c : n == 1 ? c & 31 : n == 2 ? c & 15 : c & 7;
    bool ok = n >= 0 && i + n < s.size();
    for (int k = 1; ok && k <= n; k++) { uint8_t q = s[i + k]; if ((q & 0xC0) != 0x80) ok = false; u = u << 6 | (q & 63); }
    if (!ok) { o += u'\uFFFD'; i++; continue; }
    i += n + 1;
    if (u >= 0x10000) { u -= 0x10000; o += (char16_t)(0xD800 + (u >> 10)); o += (char16_t)(0xDC00 + (u & 1023)); } else o += (char16_t)u;
  }
  return e->NewString((const jchar*)o.data(), (jsize)o.size());
}
void raise(JNIEnv* e, const std::string& msg) {
  if (e->ExceptionCheck()) return;
  jstring s = jstr(e, msg);
  if (auto t = (jthrowable)e->NewObject(gNative, gNativeInit, s)) e->Throw(t);
}
/// Führt f aus und übersetzt C++-Ausnahmen.
template <class F> auto guard(JNIEnv* e, F f) -> decltype(f()) {
  using R = decltype(f());
  try { return f(); }
  catch (const Cancelled&) { if (!e->ExceptionCheck()) if (auto t = (jthrowable)e->NewObject(gCancelled, gCancelledInit)) e->Throw(t); }
  catch (const std::bad_alloc&) { raise(e, "Zu wenig Arbeitsspeicher"); }
  catch (const std::exception& x) { LOGW("jni", "%s", x.what()); raise(e, x.what()); }
  if constexpr (!std::is_void_v<R>) return R{};
}
Json parse(const std::string& s) { return s.empty() ? Json::object() : Json::parse(s); }

/// Fortschritt an Java melden – nur aus dem aufrufenden Thread (der Kern meldet auch aus Arbeitsthreads).
struct Reporter {
  JNIEnv* e; jobject l; std::thread::id me = std::this_thread::get_id();
  std::atomic<bool> cancel{false};
  double last = 0; float lastF = -1; std::string stage;
  Reporter(JNIEnv* env, jobject li) : e(env), l(li) {}
  Progress fn() {
    if (!l) return {};
    return [this](float f, const char* s) {
      if (cancel) return false;
      if (std::this_thread::get_id() != me) return true;
      double t = usb::nowSec();
      if (t - last < 0.04 && f < 1 && stage == (s ? s : "")) return true;
      last = t; stage = s ? s : "";
      jstring js = jstr(e, stage);
      jboolean go = e->CallBooleanMethod(l, gProgress, std::clamp(f, 0.f, 1.f), js);
      if (js) e->DeleteLocalRef(js);
      if (e->ExceptionCheck() || !go) { cancel = true; return false; }
      return true;
    };
  }
};
}  // namespace

extern "C" {
JNIEXPORT jint JNICALL JNI_OnLoad(JavaVM* vm, void*) {
  gVm = vm; JNIEnv* e;
  if (vm->GetEnv((void**)&e, JNI_VERSION_1_6) != JNI_OK) return JNI_ERR;
  auto cls = [&](const char* n) { jclass c = e->FindClass(n); return c ? (jclass)e->NewGlobalRef(c) : nullptr; };
  gNative = cls("ch/scany/core/NativeException"); gCancelled = cls("ch/scany/core/CancelledException"); gString = cls("java/lang/String");
  jclass p = e->FindClass("ch/scany/core/ProgressListener");
  if (!gNative || !gCancelled || !gString || !p) return JNI_ERR;
  gNativeInit = e->GetMethodID(gNative, "<init>", "(Ljava/lang/String;)V"); gCancelledInit = e->GetMethodID(gCancelled, "<init>", "()V");
  gProgress = e->GetMethodID(p, "onProgress", "(FLjava/lang/String;)Z");
  return gNativeInit && gCancelledInit && gProgress ? JNI_VERSION_1_6 : JNI_ERR;
}
#define FN(ret, name) JNIEXPORT ret JNICALL Java_ch_scany_core_Native_##name

FN(jlong, docCreate)(JNIEnv*, jobject) { return docs.add(std::make_shared<Document>()); }
FN(void, docFree)(JNIEnv*, jobject, jlong h) { docs.take(h); }
FN(jstring, docRun)(JNIEnv* e, jobject, jlong h, jstring op, jstring args, jobject l) {
  return guard(e, [&] { auto d = docs.need(h); Reporter r(e, l); return jstr(e, d->run(str(e, op), parse(str(e, args)), r.fn()).dump()); });
}
FN(jstring, docAlign)(JNIEnv* e, jobject, jlong s, jlong t, jstring args, jobject l) {
  return guard(e, [&] { auto a = docs.need(s), b = docs.need(t); Reporter r(e, l); return jstr(e, docAlign(*a, *b, parse(str(e, args)), r.fn()).dump()); });
}
FN(jlong, docMerge)(JNIEnv* e, jobject, jlongArray hs, jstring args, jobject l) {
  return guard(e, [&]() -> jlong {
    std::vector<jlong> h(e->GetArrayLength(hs)); e->GetLongArrayRegion(hs, 0, (jsize)h.size(), h.data());
    std::vector<std::shared_ptr<Document>> keep; std::vector<Document*> p;
    for (jlong k : h) { keep.push_back(docs.need(k)); p.push_back(keep.back().get()); }
    Reporter r(e, l);
    return docs.add(std::shared_ptr<Document>(docMerge(p, parse(str(e, args)), r.fn())));
  });
}

FN(jlong, viewerCreate)(JNIEnv*, jobject) { return viewers.add(std::make_shared<Viewer>()); }
FN(void, viewerFree)(JNIEnv*, jobject, jlong h) { viewers.take(h); }
FN(void, viewerInit)(JNIEnv* e, jobject, jlong h) { guard(e, [&] { if (auto v = viewers.get(h)) v->init(); }); }
FN(void, viewerResize)(JNIEnv* e, jobject, jlong h, jint w, jint hh) { guard(e, [&] { if (auto v = viewers.get(h)) v->resize(w, hh); }); }
FN(jboolean, viewerDraw)(JNIEnv* e, jobject, jlong h) {
  // Zeichenfehler dürfen die App nicht beenden
  try { auto v = viewers.get(h); return v && v->draw(); } catch (const std::exception& x) { LOGE("gl", "%s", x.what()); return JNI_FALSE; }
}
FN(void, viewerScene)(JNIEnv* e, jobject, jlong h, jlongArray jd, jfloatArray jp, jintArray jf, jintArray jc) {
  guard(e, [&] {
    auto v = viewers.need(h);
    const jsize n = e->GetArrayLength(jd);
    if (e->GetArrayLength(jp) < n * 16 || e->GetArrayLength(jf) < n || e->GetArrayLength(jc) < n) throw Error("Ungültige Szene");
    std::vector<jlong> d(n); std::vector<jfloat> p(n * 16); std::vector<jint> f(n), c(n);
    e->GetLongArrayRegion(jd, 0, n, d.data()); e->GetFloatArrayRegion(jp, 0, n * 16, p.data()); e->GetIntArrayRegion(jf, 0, n, f.data()); e->GetIntArrayRegion(jc, 0, n, c.data());
    std::vector<ViewItem> it(n);
    for (jsize i = 0; i < n; i++) { it[i].doc = docs.get(d[i]); for (int k = 0; k < 12; k++) it[i].pose.matrix()(k / 4, k % 4) = p[i * 16 + k]; it[i].visible = f[i] & 1; it[i].active = f[i] & 2; it[i].color = (uint32_t)c[i]; }
    v->scene(std::move(it));
  });
}
FN(void, viewerScanner)(JNIEnv* e, jobject, jlong h, jlong s) { guard(e, [&] { if (auto v = viewers.get(h)) v->scanner(s ? scanners.get(s) : nullptr); }); }
FN(jstring, viewerCommand)(JNIEnv* e, jobject, jlong h, jstring cmd, jstring args) { return guard(e, [&] { return jstr(e, viewers.need(h)->command(str(e, cmd), parse(str(e, args))).dump()); }); }
FN(void, viewerGesture)(JNIEnv* e, jobject, jlong h, jint t, jfloat dx, jfloat dy, jfloat s, jfloat fx, jfloat fy) { guard(e, [&] { if (auto v = viewers.get(h)) v->gesture(t, dx, dy, s, fx, fy); }); }

FN(jlong, scannerOpen)(JNIEnv* e, jobject, jint fd, jbyteArray raw, jstring args) {
  return guard(e, [&]() -> jlong {
    Json a = parse(str(e, args));
    std::vector<uint8_t> d(e->GetArrayLength(raw)); e->GetByteArrayRegion(raw, 0, (jsize)d.size(), (jbyte*)d.data());
    auto desc = usb::parseDescriptors(d.data(), d.size());
    jlong old = (jlong)a["resume"].d(0);
    std::shared_ptr<ScannerSession> s = old ? scanners.get(old) : nullptr;
    const bool fresh = !s;
    if (fresh) s = std::make_shared<ScannerSession>(a["dir"].s());
    LOGI("usb", "Scanner öffnen: Geschwindigkeit %d, Android-API %d%s", a["speed"].i(), a["api"].i(), fresh ? "" : ", Sitzung wird fortgesetzt");
    auto t = usb::openUsbFs(fd);
    if (a["reset"].b()) {   // der Scanner hat auf frühere Versuche nicht geantwortet
      int r = t->resetDevice();
      LOGW("usb", "Anschluss des Scanners zurückgesetzt: %s", r == 0 ? "ok" : strerror(-r));
      usleep(400000);
    }
    s->attach(std::move(t), std::move(desc), std::move(d));
    return fresh ? scanners.add(s) : old;
  });
}
FN(void, scannerClose)(JNIEnv* e, jobject, jlong h) { guard(e, [&] { if (auto s = scanners.take(h)) s->detach(); }); }
FN(jstring, scannerCommand)(JNIEnv* e, jobject, jlong h, jstring cmd, jstring args) { return guard(e, [&] { return jstr(e, scanners.need(h)->command(str(e, cmd), parse(str(e, args))).dump()); }); }
FN(jstring, scannerStatus)(JNIEnv* e, jobject, jlong h) { return guard(e, [&] { return jstr(e, scanners.need(h)->status().dump()); }); }
FN(jint, scannerPreview)(JNIEnv* e, jobject, jlong h, jint kind, jobject bmp) {
  return guard(e, [&]() -> jint {
    auto s = scanners.get(h);
    AndroidBitmapInfo i{}; void* px = nullptr;
    if (!s || AndroidBitmap_getInfo(e, bmp, &i) != 0 || i.format != ANDROID_BITMAP_FORMAT_RGBA_8888 || AndroidBitmap_lockPixels(e, bmp, &px) != 0) return -1;
    struct U { JNIEnv* e; jobject b; ~U() { AndroidBitmap_unlockPixels(e, b); } } u{e, bmp};
    return s->preview(kind, (uint32_t*)px, (int)i.width, (int)i.height, (int)(i.stride / 4));
  });
}

FN(jobjectArray, logSince)(JNIEnv* e, jobject, jlong no) {
  uint64_t next = 0; auto v = logLines((uint64_t)std::max<jlong>(0, no), &next);
  jobjectArray a = e->NewObjectArray((jsize)v.size(), gString, nullptr);
  if (!a) return nullptr;
  for (size_t i = 0; i < v.size(); i++) { jstring s = jstr(e, v[i]); e->SetObjectArrayElement(a, (jsize)i, s); e->DeleteLocalRef(s); }
  return a;
}
/// Wie logSince, aber das erste Element ist die nächste laufende Nummer (für lückenloses Mitschreiben in eine Datei).
FN(jobjectArray, logDrain)(JNIEnv* e, jobject, jlong no) {
  uint64_t next = 0; auto v = logLines((uint64_t)std::max<jlong>(0, no), &next);
  jobjectArray a = e->NewObjectArray((jsize)v.size() + 1, gString, nullptr);
  if (!a) return nullptr;
  { jstring s = jstr(e, std::to_string(next)); e->SetObjectArrayElement(a, 0, s); e->DeleteLocalRef(s); }
  for (size_t i = 0; i < v.size(); i++) { jstring s = jstr(e, v[i]); e->SetObjectArrayElement(a, (jsize)i + 1, s); e->DeleteLocalRef(s); }
  return a;
}
FN(void, logClear)(JNIEnv*, jobject) { logClear(); }
FN(jstring, version)(JNIEnv* e, jobject) { return jstr(e, "Scany-Kern 1.0 (" __DATE__ ")"); }
}
