// Music spectrum: audio samples in, bar heights out. No hardware access, so it
// also compiles on a PC - tools/test_spectrum.cpp feeds it known tones.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

#define SPEC_N        2048     // FFT length: ~20 Hz per bin at 40 kHz
#define SPEC_HOP      1600     // new samples per frame: 40 ms at 40 kHz, so this
                               // page keeps the same frame time as the others
#define SPEC_BANDS    20
#define SPEC_F_LO     40.0f
#define SPEC_F_HI     16000.0f
#define SPEC_RANGE_DB 50.0f    // bottom to top of a bar
#define SPEC_TILT_DB  3.0f     // lift per octave, pivoting on 1 kHz: music falls
                               // off with frequency and the top would look dead
#define SPEC_TOP_DB   -6.0f    // auto gain steers the loudest band to here
#define SPEC_GAIN_MIN -12.0f
#define SPEC_GAIN_MAX 16.0f    // low enough that a sound just over the gate
                               // does not fill the screen
// The bars stay down until there is music. A running engine is as loud as music
// in the low bands but nearly absent higher up, so the two ranges have their own
// gate, and either one opens the page. Loudest levels measured in the car with
// the MAX9814, below / above 800 Hz:
//   idle -16 / -46,  3000 rpm -17 / -35,  idle with music at 70 % -8 / -21
// Higher = needs louder sound. The serial log prints both on the music page.
#define SPEC_GATE_BAND 10      // first band of the upper range: 800 Hz
#define SPEC_GATE_LOW_DB  -9.0f
#define SPEC_GATE_HIGH_DB -30.0f
#define SPEC_GATE_HYST 4.0f    // once open, it takes this much less to stay open
#define SPEC_GATE_HOLD 25      // frames (1 s) under that before the bars drop, so
                               // a short quiet moment does not blank the page
#define SPEC_FALL     0.045f   // bar fall per frame, as a fraction of full height
#define SPEC_PEAK_HOLD 15      // frames a peak waits before it drops
#define SPEC_PEAK_FALL 0.02f

float specIn[SPEC_N];          // the last SPEC_N samples, oldest first
float specRe[SPEC_N], specIm[SPEC_N];
float specCos[SPEC_N / 2], specSin[SPEC_N / 2], specWin[SPEC_N];
int   specBin[SPEC_BANDS + 1]; // first bin of each band; the last entry ends it
float specTilt[SPEC_BANDS];
float specBar[SPEC_BANDS];     // 0..1, what the screen shows
float specPeak[SPEC_BANDS];    // 0..1
int   specHold[SPEC_BANDS];
float specGain = 0;
float specLow = -120, specHigh = -120;   // loudest band below and above
                               // SPEC_GATE_BAND, dB below full scale, before
                               // tilt and gain
int   specQuiet = SPEC_GATE_HOLD;   // frames in a row under the gate
bool  specSwap = false;        // sample pairs arrive swapped, see specPush()
float specOrdA = 0, specOrdB = 0;
bool  specFresh = true;        // sampling (re)started: specIn holds nothing useful

float specBandHz(int b) {      // lower edge of band b
  return SPEC_F_LO * powf(SPEC_F_HI / SPEC_F_LO, (float)b / SPEC_BANDS);
}

void specInit(float rate) {
  for (int i = 0; i < SPEC_N / 2; i++) {
    specCos[i] = cosf(2 * (float)M_PI * i / SPEC_N);
    specSin[i] = sinf(2 * (float)M_PI * i / SPEC_N);
  }
  for (int i = 0; i < SPEC_N; i++)
    specWin[i] = 0.5f - 0.5f * cosf(2 * (float)M_PI * i / SPEC_N);
  // The lowest bands are narrower than one bin, so each is given at least one
  // of its own; from about 100 Hz up they sit where the labels say.
  for (int b = 0; b <= SPEC_BANDS; b++) {
    int k = (int)(specBandHz(b) * SPEC_N / rate + 0.5f);
    if (k < 1) k = 1;
    if (b && k <= specBin[b - 1]) k = specBin[b - 1] + 1;
    if (k > SPEC_N / 2) k = SPEC_N / 2;
    specBin[b] = k;
  }
  for (int b = 0; b < SPEC_BANDS; b++)
    specTilt[b] = SPEC_TILT_DB * log2f(sqrtf(specBandHz(b) * specBandHz(b + 1)) / 1000.0f);
}

bool specOpen() { return specQuiet < SPEC_GATE_HOLD; }

void specClear() { specFresh = true; specQuiet = SPEC_GATE_HOLD; }

// Appends n raw 12-bit samples (n even). The original ESP32's sample DMA can
// deliver each pair the wrong way round, which would mirror treble into the
// wrong bars. Audio is smooth, so the right order is the one with the smaller
// jump from one pair to the next; that is tracked here rather than assumed.
// Only bass-heavy frames get a vote (jumps small next to the signal itself):
// for a lone tone above a quarter of the sample rate the test would invert.
void specPush(const uint16_t *s, int n) {
  float a = 0, b = 0, mean = 0, dev = 0;
  for (int i = 0; i < n; i++) mean += s[i];
  mean /= n;
  for (int i = 0; i < n; i += 2) dev += fabsf(s[i] - mean);
  for (int i = 0; i + 3 < n; i += 2) {
    a += fabsf((float)s[i + 2] - s[i + 1]);
    b += fabsf((float)s[i + 3] - s[i]);
  }
  if (fmaxf(a, b) < dev) {
    specOrdA = specOrdA * 0.9f + a;
    specOrdB = specOrdB * 0.9f + b;
    if (specOrdB < 0.7f * specOrdA) specSwap = true;
    if (specOrdA < 0.7f * specOrdB) specSwap = false;
  }

  // Fill the gap before the first samples with their own average: the step
  // from zero up to the DC bias would light every bar.
  if (specFresh) for (int i = 0; i < SPEC_N; i++) specIn[i] = mean;
  specFresh = false;

  memmove(specIn, specIn + n, (SPEC_N - n) * sizeof(float));
  float *d = specIn + SPEC_N - n;
  for (int i = 0; i < n; i++) d[i] = s[specSwap ? i ^ 1 : i];
}

// In-place radix-2 FFT of specRe/specIm.
void specFft() {
  for (int i = 1, j = 0; i < SPEC_N; i++) {
    int bit = SPEC_N >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) {
      float t = specRe[i]; specRe[i] = specRe[j]; specRe[j] = t;
      t = specIm[i]; specIm[i] = specIm[j]; specIm[j] = t;
    }
  }
  for (int half = 1; half < SPEC_N; half *= 2) {
    int step = SPEC_N / 2 / half;
    for (int k = 0; k < half; k++) {
      float c = specCos[k * step], s = specSin[k * step];
      for (int i = k; i < SPEC_N; i += 2 * half) {
        int j = i + half;
        float re = specRe[j] * c + specIm[j] * s;
        float im = specIm[j] * c - specRe[j] * s;
        specRe[j] = specRe[i] - re; specIm[j] = specIm[i] - im;
        specRe[i] += re;            specIm[i] += im;
      }
    }
  }
}

// One display frame: FFT, bands, auto gain, then the fall of bars and peaks.
void specFrame() {
  float mean = 0;                          // the input sits on a DC bias
  for (int i = 0; i < SPEC_N; i++) mean += specIn[i];
  mean /= SPEC_N;
  for (int i = 0; i < SPEC_N; i++) {
    specRe[i] = (specIn[i] - mean) * specWin[i];
    specIm[i] = 0;
  }
  specFft();

  const float ref = 2048.0f * SPEC_N / 4;  // a full-scale sine, Hann windowed
  float db[SPEC_BANDS], top = -120;
  specLow = specHigh = -120;
  for (int b = 0; b < SPEC_BANDS; b++) {
    float p = 0;
    for (int k = specBin[b]; k < specBin[b + 1]; k++)
      p = fmaxf(p, specRe[k] * specRe[k] + specIm[k] * specIm[k]);
    db[b] = 10 * log10f(p / (ref * ref) + 1e-12f);
    float &range = b < SPEC_GATE_BAND ? specLow : specHigh;
    range = fmaxf(range, db[b]);
    db[b] += specTilt[b];
    top = fmaxf(top, db[b]);
  }
  float less = specOpen() ? SPEC_GATE_HYST : 0;
  bool loud = specLow > SPEC_GATE_LOW_DB - less || specHigh > SPEC_GATE_HIGH_DB - less;
  if (loud) specQuiet = 0;
  else if (specOpen()) specQuiet++;
  if (loud) {                              // down fast, up slowly
    float err = SPEC_TOP_DB - (top + specGain);
    specGain += err * (err < 0 ? 0.2f : 0.01f);
    specGain = fminf(fmaxf(specGain, SPEC_GAIN_MIN), SPEC_GAIN_MAX);
  }
  for (int b = 0; b < SPEC_BANDS; b++) {
    float v = specOpen()
                ? (db[b] + specGain + SPEC_RANGE_DB) / SPEC_RANGE_DB : 0;
    v = fminf(fmaxf(v, 0), 1);
    specBar[b] = fmaxf(v, specBar[b] - SPEC_FALL);
    if (specBar[b] >= specPeak[b]) {
      specPeak[b] = specBar[b];
      specHold[b] = SPEC_PEAK_HOLD;
    } else if (specHold[b] > 0) specHold[b]--;
    else specPeak[b] = fmaxf(specBar[b], specPeak[b] - SPEC_PEAK_FALL);
  }
}
