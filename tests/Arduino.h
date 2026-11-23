#pragma once
// ============================================================
// tools/model_tests/Arduino.h — shim minimal pour compiler les
// bibliothèques Fo170 (header-only) sur PC (hôte), sans ESP8266.
// Fournit : constrain(), min/max, math, stdio, types.
// ============================================================
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <stdarg.h>

template <typename T> T constrain(T x, T a, T b) { return x < a ? a : (x > b ? b : x); }

#ifndef max
#define max(a, b) ((a) > (b) ? (a) : (b))
#endif
#ifndef min
#define min(a, b) ((a) < (b) ? (a) : (b))
#endif
// F() : macro Arduino (chaîne en RAM/flash). Sur hôte = identité.
#ifndef F
#define F(s) (s)
#endif

// LCG déterministe (évite <random> qui entre en conflit avec les macros min/max)
static inline float host_urand() {
    static uint32_t s = 424242u;
    s = s * 1664525u + 1013904223u;
    return ((s >> 8) & 0xFFFF) / 65535.0f;
}
static inline float host_noise(float amp) { return (host_urand() * 2.0f - 1.0f) * amp; }

// Horloge hôte (Coulomb.h utilise micros() ; Serial pour printDebug()).
static inline unsigned long micros() { return 0UL; }

// v2.0.0 (lot W) — HORLOGE PILOTABLE.
// `millis()` restait figé à 0, ce qui interdisait de tester les machines à
// états de `BatteryKalman` : les portes temporelles (REST_LONG après 15 min,
// pseudo-repos après 30 s, confirmation d'état après STATE_CONFIRM_MS) ne
// pouvaient JAMAIS s'ouvrir. Le temps devient donc contrôlable par le test.
// ⚠️ La valeur par défaut reste 0 et n'avance que si le test le demande :
//    les suites antérieures se comportent exactement comme avant.
static unsigned long g_host_millis = 0UL;
static inline unsigned long millis() { return g_host_millis; }
static inline void host_set_millis(unsigned long ms) { g_host_millis = ms; }
static inline void host_advance_millis(unsigned long d) { g_host_millis += d; }
static inline void host_reset_millis() { g_host_millis = 0UL; }

// Serial minimal : printDebug() de Coulomb.h n'est jamais appelé par les tests,
// mais le compilateur exige les symboles.

// En hôte, la « flash » est la RAM : PSTR/F sont des identités.
#ifndef PSTR
#define PSTR(s) (s)
#endif
// v5.39 — BatteryLifePredictor (requis par AC-32) déclare ses tables PROGMEM et
// les lit par pgm_read_*. Sur l'hôte, PROGMEM est vide et la lecture est directe.
#ifndef PROGMEM
#define PROGMEM
#endif
#ifndef pgm_read_byte
#define pgm_read_byte(p)  (*(const uint8_t*)(p))
#define pgm_read_word(p)  (*(const uint16_t*)(p))
#define pgm_read_dword(p) (*(const uint32_t*)(p))
#define pgm_read_float(p) (*(const float*)(p))
#endif
class __FlashStringHelper;
#define F(s) ((const __FlashStringHelper*)(s))

struct HostSerial {
    void begin(unsigned long) {}
    void print(const char* s) { fputs(s, stdout); }
    void print(float v)        { printf("%f", v); }
    void print(int v)          { printf("%d", v); }
    void print(unsigned long v){ printf("%lu", v); }
    void println(const char* s) { fputs(s, stdout); fputc('\n', stdout); }
    void println(float v)       { printf("%f\n", v); }
    void println(int v)         { printf("%d\n", v); }
    void println(unsigned long v){ printf("%lu\n", v); }
    void println()              { fputc('\n', stdout); }
    void println(float v, int dec) { printf("%.*f\n", dec, (double)v); }
    void print(float v, int dec)   { printf("%.*f", dec, (double)v); }
    void printf(const char* f, ...) { va_list a; va_start(a, f); vprintf(f, a); va_end(a); }
    // Shim hôte des variantes FLASH du firmware (ESP8266) : en hôte, flash == RAM.
    void printf_P(const char* f, ...) { va_list a; va_start(a, f); vprintf(f, a); va_end(a); }
    void println_P(const char* f, ...) { va_list a; va_start(a, f); vprintf(f, a); va_end(a); fputc('\n', stdout); }
    void print(const __FlashStringHelper* s)   { fputs((const char*)s, stdout); }
    void println(const __FlashStringHelper* s) { fputs((const char*)s, stdout); fputc('\n', stdout); }
};
static HostSerial Serial;
