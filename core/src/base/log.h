// Protokoll: Ringpuffer (für die Diagnose-Anzeige/den Export in der App) + logcat bzw. stderr.
#pragma once
#include <cstdint>
#include <string>
#include <vector>
namespace scany {
enum class LogLevel { Debug, Info, Warn, Error };
void logf(LogLevel l, const char* tag, const char* fmt, ...) __attribute__((format(printf, 3, 4)));
/// Alle Zeilen ab laufender Nummer 'since'; next = nächste Nummer.
std::vector<std::string> logLines(uint64_t since, uint64_t* next);
void logClear();
}  // namespace scany
#define LOGD(tag, ...) ::scany::logf(::scany::LogLevel::Debug, tag, __VA_ARGS__)
#define LOGI(tag, ...) ::scany::logf(::scany::LogLevel::Info, tag, __VA_ARGS__)
#define LOGW(tag, ...) ::scany::logf(::scany::LogLevel::Warn, tag, __VA_ARGS__)
#define LOGE(tag, ...) ::scany::logf(::scany::LogLevel::Error, tag, __VA_ARGS__)
