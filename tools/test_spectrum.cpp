// Desk test for firmware/kwp71_m2104_esp32/spectrum.h with known tones:
//   c++ -O2 -o /tmp/test_spectrum tools/test_spectrum.cpp && /tmp/test_spectrum
#include <stdio.h>
#include <stdlib.h>
#include <initializer_list>
#include "../firmware/kwp71_m2104_esp32/spectrum.h"

static int fails = 0;
static void check(bool ok, const char *what) {
  printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
  if (!ok) fails++;
}

// Runs a tone, or two, for some frames; swapped = deliver each sample pair reversed.
static void tone(float hz, float amp, float rate, bool swapped, int frames,
                 float hz2 = 0, float amp2 = 0) {
  static long n = 0;
  uint16_t s[SPEC_HOP];
  for (int f = 0; f < frames; f++) {
    for (int i = 0; i < SPEC_HOP; i++, n++)
      s[swapped ? i ^ 1 : i] = (uint16_t)lrintf(
          1900 + amp * sin(2 * M_PI * hz * n / rate) +
          amp2 * sin(2 * M_PI * hz2 * n / rate) + rand() % 9 - 4);
    specPush(s, SPEC_HOP);
    specFrame();
  }
}
static void reset() {
  memset(specBar, 0, sizeof specBar);
  memset(specPeak, 0, sizeof specPeak);
  specGain = specOrdA = specOrdB = 0;
  specSwap = false;
  specClear();
}
static int loudestBar() {
  int m = 0;
  for (int b = 1; b < SPEC_BANDS; b++) if (specBar[b] > specBar[m]) m = b;
  return m;
}

int main() {
  char msg[120];
  for (float rate : {40000.0f, 33000.0f}) {       // nominal, and a slow clock
    specInit(rate);
    bool ok = true;
    for (int b = 0; b < SPEC_BANDS; b++) ok &= specBin[b + 1] > specBin[b];
    check(ok, "every band has at least one bin");
    for (int b = 0; b < SPEC_BANDS; b++) {
      // Tone in the middle of the bins the band really covers.
      float hz = (specBin[b] + specBin[b + 1] - 1) / 2.0f * rate / SPEC_N;
      reset();
      tone(hz, 1000, rate, false, 30);
      snprintf(msg, sizeof msg, "%.0f Hz sampling: %.0f Hz lights bar %d (got %d)",
               rate, hz, b, loudestBar());
      check(loudestBar() == b, msg);
    }
  }
  specInit(40000);
  reset(); tone(1000, 1890, 40000, false, 3);
  check(fabsf(specHigh) < 1.5f, "full-scale sine reads about 0 dB");
  reset(); tone(1000, 0, 40000, false, 200);
  check(specBar[loudestBar()] == 0 && specGain == 0, "silence stays dark, gain does not climb");
  reset(); tone(1000, 140, 40000, false, 400);     // -23 dB
  check(specBar[loudestBar()] > 0.8f, "a soft tone over the gate is brought up by the auto gain");
  reset(); tone(1000, 45, 40000, false, 400);      // -33 dB
  check(specBar[loudestBar()] == 0 && specGain == 0, "background sound under the gate keeps the bars down");
  tone(1000, 1000, 40000, false, 30);
  tone(1000, 50, 40000, false, 100);               // -32 dB
  check(specOpen(), "once open, slightly quieter music keeps it open");
  tone(1000, 5, 40000, false, 15);
  check(specOpen(), "a short quiet moment does not close it");
  tone(1000, 5, 40000, false, 60);
  check(!specOpen() && specBar[loudestBar()] == 0, "a longer one drops the bars");
  reset(); tone(45, 325, 40000, false, 400, 1000, 7);      // -16 / -49 dB
  check(specBar[loudestBar()] == 0, "an idling engine keeps the bars down");
  reset(); tone(230, 290, 40000, false, 400, 850, 36);     // -17 / -35 dB
  check(specBar[loudestBar()] == 0, "so does an engine at 3000 rpm");
  tone(45, 325, 40000, false, 30, 1000, 180);              // -16 / -21 dB
  check(specOpen() && specBar[10] > 0.5f, "music over an idling engine brings them up");
  tone(45, 325, 40000, false, 90, 1000, 7);
  check(specBar[loudestBar()] == 0, "and they drop when only the engine is left");
  reset(); tone(1000, 95, 40000, false, 400);      // -27 dB
  check(specOpen() && specBar[loudestBar()] < 0.8f, "a sound just over the gate does not fill the screen");
  for (float hz : {200.0f, 5000.0f}) {
    reset(); tone(150, 1000, 40000, true, 10);     // music has bass: settles it
    tone(hz, 1000, 40000, true, 60);
    int hi = 0;                                    // anything mirrored up high?
    for (int b = 0; b < SPEC_BANDS; b++)
      if (specBandHz(b) > hz * 1.5f && specBar[b] > 0.3f) hi++;
    snprintf(msg, sizeof msg, "swapped pairs at %.0f Hz are detected and undone", hz);
    check(specSwap && hi == 0, msg);
    reset(); tone(hz, 1000, 40000, false, 30);
    check(!specSwap, "normal order is left alone");
  }
  reset(); tone(1000, 0, 40000, false, 1);
  check(!specOpen() && specLow < -50 && specHigh < -50, "the first frame after a restart does not flash");
  tone(1000, 1000, 40000, false, 30);
  tone(1000, 0, 40000, false, 120);
  check(specBar[loudestBar()] == 0 && specPeak[loudestBar()] == 0, "bars and peaks fall back");
  printf("%d failure(s)\n", fails);
  return fails != 0;
}
