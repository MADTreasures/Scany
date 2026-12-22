// Nur für den Test des JNI-Kerns auf dem PC: gleiche Schnittstelle wie im NDK, ohne Bilder.
#pragma once
#include <jni.h>
#include <stdint.h>
#define ANDROID_BITMAP_FORMAT_RGBA_8888 1
typedef struct { uint32_t width, height, stride; int32_t format; uint32_t flags; } AndroidBitmapInfo;
static inline int AndroidBitmap_getInfo(JNIEnv*, jobject, AndroidBitmapInfo*) { return -1; }
static inline int AndroidBitmap_lockPixels(JNIEnv*, jobject, void**) { return -1; }
static inline int AndroidBitmap_unlockPixels(JNIEnv*, jobject) { return -1; }
