// Motion sequence, kept free of Arduino calls so tests/cycle_test.cpp can run it on a PC.
// x = position along the wire in mm. Blades at 0, + is downstream.
#pragma once
#include <math.h>

constexpr float X_PARK = -25.0f;     // supply end after a run, still 9 mm past the feed nip
constexpr float X_LOAD = -16.2f;     // fresh wire pushed flush with the shuttle nose
constexpr float NIP_DN = 30.0f;      // blades -> second wheel
constexpr float NIP_MARGIN = 4.0f;   // insulation that must be past the second wheel
constexpr float SLUG_CLEAR = 3.0f;   // the bare end finishes this far clear of the blades
constexpr float STRIP_MIN = 10.0f, STRIP_MAX = 20.0f;

struct Job { int awg; float strip, length; };
struct Gauge { int awg; float strip_deg, bite; };
// V4: optimized 174 deg cam angles & shorter bites (26-16 AWG) for >=2.0x feed-wheel grip margin
constexpr Gauge GAUGES[] = {{26, 113.8f, 10}, {24, 105.8f, 8}, {22, 96.0f, 6}, {20, 85.1f, 5}, {18, 65.9f, 4}, {16, 47.1f, 3}};

inline const Gauge *findGauge(int awg) {
  for (auto &g : GAUGES) if (g.awg == awg) return &g;
  return nullptr;
}
inline float minLength(float strip) { return NIP_DN + 2 * strip + NIP_MARGIN; }
inline bool validJob(const Job &j) {
  return findGauge(j.awg) && j.strip >= STRIP_MIN && j.strip <= STRIP_MAX && j.length >= minLength(j.strip) && j.length <= 2000;
}

// H needs: jawOpen() jawStrip(deg) jawCut() pinch(up,down) feed(upMm,dnMm,mmPerS), each false if stopped.
// supplyX = position of the supply end. Updated as the wire moves so a stop never loses it.
template <class H> bool runCycle(H &h, const Job &j, float &supplyX, float stripSpeed, float feedSpeed) {
  if (!validJob(j)) return false;
  const Gauge &g = *findGauge(j.awg);
  const int n = (int)ceilf(j.strip / g.bite - 0.001f);
  const float bite = j.strip / n;
  auto up = [&](float x, float v) { float d = x - supplyX; if (!h.feed(d, 0, v)) return false; supplyX = x; return true; };

  if (!h.jawOpen() || !h.pinch(true, false)) return false;
  // Leading end. Pull all the way back past the blades each time: stopping one bite + 3 mm back
  // leaves the second slug hanging on the bare conductor.
  for (int k = 1; k <= n; k++) {
    if (!up(k * bite, feedSpeed) || !h.jawStrip(g.strip_deg) || !up(-SLUG_CLEAR, stripSpeed) || !h.jawOpen()) return false;
  }
  // Hand over to the second wheel once insulation, not bare wire, is under it.
  if (!up(NIP_DN + j.strip + NIP_MARGIN, feedSpeed) || !h.pinch(true, true)) return false;
  float d = j.length - supplyX;
  if (!h.feed(d, d, feedSpeed)) return false;
  supplyX = j.length;
  if (!h.jawCut()) return false;
  supplyX = 0;
  if (!h.jawOpen() || !up(X_PARK, feedSpeed)) return false;
  // Trailing end, driven by the second wheel.
  float tail = 0;
  for (int k = 1; k <= n; k++) {
    if (!h.feed(0, -k * bite - tail, feedSpeed) || !h.jawStrip(g.strip_deg)) return false;
    if (!h.feed(0, SLUG_CLEAR + k * bite, stripSpeed) || !h.jawOpen()) return false;
    tail = SLUG_CLEAR;
  }
  return h.feed(0, NIP_DN + 15 - tail, feedSpeed) && h.pinch(true, false);   // eject
}
