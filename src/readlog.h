#pragma once
#include <Arduino.h>

// Ringpuffer der letzten Rohlesungen (RAM), abrufbar über GET /api/readlog.
void readlogAdd(const String &kanalRaw, const String &wertRaw, bool minus, bool valid, bool alarm);
size_t readlogCount();
// Schreibt die letzten `limit` Einträge (0 = alle) als JSON-Array in einen Callback-Stream.
void readlogStream(size_t limit, void (*emit)(const String &chunk, void *ctx), void *ctx);
