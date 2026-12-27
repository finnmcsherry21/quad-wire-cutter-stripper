// PC check of the motion sequence:  g++ -std=c++17 -o /tmp/ct tests/cycle_test.cpp && /tmp/ct
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "../firmware/quad_wire_stripper/cycle.h"
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s (awg %d strip %.1f len %.1f)\n", __LINE__, #c, cur.awg, cur.strip, cur.length); exit(1); } } while (0)
static Job cur;
struct Sim {
  bool pu = false, pd = false, cut = false; int jaw = 0;      // 0 open, 1 strip, 2 cut
  double lead = 0, tail = 0, len = 0;                          // world position of supply end / piece tail end
  double bareLead = 0, bareTail = 0, slug = 0, travel = 0; int closes = 0; long budget = -1;
  bool ok() { return budget < 0 || budget-- > 0; }
  bool jawOpen() { if (!ok()) return false; jaw = 0; return true; }
  bool jawStrip(float) {
    if (!ok()) return false; jaw = 1; closes++;
    if (!cut) { CHECK(lead > bareLead); slug = lead - bareLead; bareLead = lead; }
    else { CHECK(-tail > bareTail); slug = -tail - bareTail; bareTail = -tail; }
    return true;
  }
  bool jawCut() { if (!ok()) return false; CHECK(pu && pd); jaw = 2; closes++; len = lead; cut = true; lead = 0; tail = 0; return true; }
  bool pinch(bool u, bool d) { if (!ok()) return false; pu = u; pd = d; if (u && d) CHECK(lead - bareLead >= NIP_DN); return true; }
  bool feed(float u, float d, float v) {
    if (!ok()) return false; CHECK(v > 0); CHECK(u == 0 || pu); CHECK(d == 0 || pd);
    if (!cut) CHECK(!(pd && u != d)); 
    if (jaw) CHECK(cut ? d > 0 : u < 0);                       // while closed, only ever pull off
    double t = fabs(u) > fabs(d) ? fabs(u) : fabs(d); travel += t; lead += u; if (cut) tail += d;
    if (jaw) { if (!cut) CHECK(lead <= -2.99); else CHECK(tail >= 2.99); }        // slug fully off
    if (cut && tail < 0) CHECK(lead < tail - 4.9);             // supply end stays clear of the backed-up piece
    if (cut && jaw == 0 && tail < 0) CHECK(tail + len - bareLead > NIP_DN);       // second wheel on insulation
    if (pu) CHECK(lead > -34);                                 // never pull the wire out of the feed nip
    return true;
  }
};
int main() {
  int n = 0;
  for (auto &g : GAUGES) for (float s = 10; s <= 20; s += .5f) for (float L : {minLength(s), 100.f, 250.f, 2000.f}) for (float x0 : {X_LOAD, X_PARK}) {
    cur = {g.awg, s, L}; if (!validJob(cur)) continue; Sim m; m.lead = x0; float x = x0;
    bool r = runCycle(m, cur, x, 8, 40); CHECK(r); CHECK(fabs(m.len - L) < .001); CHECK(fabs(m.bareLead - s) < .001); CHECK(fabs(m.bareTail - s) < .001);
    CHECK(fabs(m.lead - X_PARK) < .001 && fabs(x - X_PARK) < .001); CHECK(!m.pd && m.jaw == 0); n++;
  }
  // Stop at every possible point: the tracked position must stay right.
  for (long b = 0; b < 60; b++) { cur = {18, 20, 100}; Sim m; m.lead = X_LOAD; m.budget = b; float x = X_LOAD; if (runCycle(m, cur, x, 8, 40)) break; CHECK(fabs(m.lead - x) < .001); n++; }
  CHECK(!validJob({22, 10, 53.9f})); CHECK(!validJob({14, 10, 100})); CHECK(!validJob({22, 25, 100}));
  printf("PASS %d cases\n", n);
}
