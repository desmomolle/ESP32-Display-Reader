#include "readlog.h"
#include <time.h>

namespace {
struct Entry {
  uint32_t epoch;   // 0 = Uhr nicht gesetzt
  uint32_t uptime;  // s seit Boot
  char kanal[4];
  char wert[4];
  uint8_t flags;    // 1=minus 2=valid 4=alarm
};

constexpr size_t CAP = 800;
Entry ring[CAP];
size_t head = 0;   // nächster Schreibplatz
size_t used = 0;

void copyRaw(char *dst, const String &src) {
  size_t n = src.length() < 3 ? src.length() : 3;
  for (size_t i = 0; i < n; i++) dst[i] = src[i];
  dst[n] = '\0';
}
}  // namespace

void readlogAdd(const String &kanalRaw, const String &wertRaw, bool minus, bool valid, bool alarm) {
  Entry &e = ring[head];
  const time_t now = time(nullptr);
  e.epoch = (now > 1700000000) ? (uint32_t)now : 0;
  e.uptime = millis() / 1000UL;
  copyRaw(e.kanal, kanalRaw);
  copyRaw(e.wert, wertRaw);
  e.flags = (minus ? 1 : 0) | (valid ? 2 : 0) | (alarm ? 4 : 0);
  head = (head + 1) % CAP;
  if (used < CAP) used++;
}

size_t readlogCount() { return used; }

void readlogStream(size_t limit, void (*emit)(const String &, void *), void *ctx) {
  size_t n = used;
  if (limit > 0 && limit < n) n = limit;
  emit("{\"capacity\":" + String((unsigned)CAP) + ",\"count\":" + String((unsigned)used) +
       ",\"entries\":[", ctx);
  for (size_t i = 0; i < n; i++) {
    const size_t idx = (head + CAP - n + i) % CAP;
    const Entry &e = ring[idx];
    String s = (i ? "," : "");
    s += "{\"t\":" + String((unsigned long)e.epoch) + ",\"up\":" + String((unsigned long)e.uptime) +
         ",\"kanal\":\"" + e.kanal + "\",\"wert\":\"" + e.wert + "\",\"minus\":" +
         ((e.flags & 1) ? "true" : "false") + ",\"valid\":" + ((e.flags & 2) ? "true" : "false") +
         ",\"alarm\":" + ((e.flags & 4) ? "true" : "false") + "}";
    emit(s, ctx);
  }
  emit("]}", ctx);
}
