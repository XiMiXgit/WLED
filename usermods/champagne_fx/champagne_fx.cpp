// Local usermod (own firmware only, not part of any PR): effect "Champagne" (Sektperlen)
//
// Bubbles rise from the bottom (index 0) towards the top (SEGLEN-1), speed up on their way and pop at the liquid
// surface, which ends a bit below the top. There they feed a foam crown that sits on the liquid and grows upwards.
// Most bubbles come in strings from one or two "nucleation sites" in the lower part of the glass, like in a real
// champagne glass.
// Sound reactive (audioreactive usermod, falls back to WLED's sound simulation), evaluated like the "Gravimeter"
// effect: the smoothed, AGC-adjusted volume (volumeSmth) times sensitivity, directly in every frame:
//   - volume  -> more new bubbles, and brighter ones (at birth only: once created, a bubble keeps its size, color,
//               brightness and speed while rising - no pulsing of the whole glass)
//   - beat    -> a burst of bright (mostly big) bubbles on ~85 % of the strips, option o1. Beats are bass onsets
//               (~40-200 Hz) detected with an adaptive threshold (works with any AGC gain); the tempo is learned from
//               the intervals between onsets and only used to ignore bass peaks between two beats.
//               No fixed tempo (~60-200 BPM), in breaks nothing is added.
//   - bass-heavy sound -> more big, slow bubbles; treble -> small, fast ones
// In silence it keeps bubbling calmly. Everything scales with the segment length (reference: 60 LEDs).
//
// Sliders (all centered on the favourite look: 128, c3 = 16): sx = amount of bubbles (silence, music, beat bursts), ix = sound sensitivity, c1 = rising speed, c2 = foam, c3 = big bubbles
// Option:  o1 = beat bursts
// Colors:  1 = bubbles, 2 = big bubbles (black -> color 1), 3 = foam (black -> white-ish bubble color)
// The background is always black: a dim background color would be shown differently on the master's own LEDs
// (video scaling keeps it at least 1, e.g. dark amber turns red) and on DDP receivers (rounded down to black).
#include "wled.h"

namespace {

// ---- tuning ----------------------------------------------------------------------------------------------------
constexpr int      MAX_BUBBLES     = 48;
constexpr int      NUM_SITES       = 2;      // nucleation sites per segment
constexpr float    SITE_SHARE      = 0.7f;   // share of bubbles coming from a nucleation site (rest: from the bottom)
constexpr float    SMALL_SPEED_MIN = 0.9f;   // small bubbles: speed factor range (fast, lively)
constexpr float    SMALL_SPEED_MAX = 1.8f;
constexpr float    BIG_SPEED_MIN   = 0.3f;   // big bubbles: slow and majestic
constexpr float    BIG_SPEED_MAX   = 0.5f;
constexpr float    ACCEL           = 0.6f;   // reach top speed in ~1/ACCEL s (gentle start)
// no fixed tempo: works for roughly 60-200 BPM, best around 100-140 BPM (e.g. 125 BPM = one beat every 480 ms)
constexpr uint32_t BURST_COOLDOWN  = 300;    // ms: at most one burst per beat, no double triggers (< 480 ms)
constexpr float    LEVEL_RELEASE   = 0.25f;  // s: loudness falls back quickly -> brightness/speed follow the beat
constexpr float    KICK_REF_TAU    = 0.08f;  // s: reference for onset detection (catches rises spread over 2-3 frames)
constexpr float    ONSET_FACTOR    = 2.5f;   // onset = bass rise > this x typical rise (adaptive, independent of AGC gain)
constexpr uint32_t PERIOD_MIN      = 300;    // ms, 200 BPM
constexpr uint32_t PERIOD_MAX      = 1000;   // ms, 60 BPM
// time a bubble rests at the surface before popping: widely spread - some pop at once, most rest briefly, a few long
constexpr uint8_t  DWELL_INSTANT_SMALL = 77;   // out of 256: ~30 % of the small bubbles pop (almost) immediately
constexpr uint8_t  DWELL_INSTANT_BIG   = 26;   // ~10 % of the big ones
constexpr float    DWELL_SMALL_MAX     = 3000; // ms
constexpr float    DWELL_BIG_MAX       = 5000; // ms
constexpr float    FOAM_DECAY      = 0.35f;  // foam level lost per second

struct Bubble {
  float   pos;
  float   vel;
  float   vmax;
  uint16_t dwell;  // ms left resting at the surface before popping (0 = still rising)
  uint8_t bri;
  bool    big;
  bool    active;
};

struct State {
  uint32_t lastT;
  uint32_t lastBurst;
  uint32_t lastOnset;          // last detected bass onset
  uint32_t period;             // learned beat interval in ms
  float    fluxAvg;            // typical bass rise (adaptive onset threshold)
  float    spawnAcc;           // fractional bubbles to spawn
  float    foam;               // 0..1
  float    bassAvg;            // long-term average bass level (~6 s), reference for "loud" and "quiet"
  float    bassRef;            // short-term bass reference (~80 ms) for kick detection
  float    level;              // current loudness 0..1 (volume x sensitivity), fast attack, short release
  float    segGain;            // per-segment random sensitivity, so the strips don't react in unison
  float    site[NUM_SITES];    // nucleation site positions
  Bubble   b[MAX_BUBBLES];
};

inline float frand(float a, float b) { return a + (b - a) * (hw_random16() / 65535.0f); }

// anti-aliased dot: spreads a bubble over the two pixels around its fractional position.
// The split is gamma-compensated: with gamma correction (~2.8) a plain linear split would make a bubble visibly
// darker whenever it is between two pixels (e.g. 50 % + 50 % looks like ~30 % of the light), so slowly rising
// bubbles would seem to pulse. Weights w = f^(1/gamma) keep the emitted light constant while moving.
uint8_t aaWeight(float f) {
  static uint8_t lut[33];
  static bool init = false;
  if (!init) {
    const float g = (gammaCorrectCol && gammaCorrectVal > 1.0f) ? gammaCorrectVal : 1.0f;
    for (int i = 0; i <= 32; i++) lut[i] = (uint8_t)(255.0f * powf(i / 32.0f, 1.0f / g) + 0.5f);
    init = true;
  }
  return lut[(int)(f * 32.0f + 0.5f)];
}

void drawDot(float pos, uint32_t col, uint8_t bri) {
  const int len = SEGLEN;
  if (pos < -1.0f || pos >= len) return;
  int i = (int)floorf(pos);
  float f = pos - i;
  if (i >= 0 && i < len)         SEGMENT.setPixelColor(i,     color_blend(SEGMENT.getPixelColor(i),     col, (uint8_t)((bri * aaWeight(1.0f - f)) >> 8)));
  if (i + 1 >= 0 && i + 1 < len) SEGMENT.setPixelColor(i + 1, color_blend(SEGMENT.getPixelColor(i + 1), col, (uint8_t)((bri * aaWeight(f)) >> 8)));
}

// a bubble gets its size, color, brightness and speed at birth and keeps them while rising
// level = loudness at birth (0..1): louder -> brighter bubble
void spawnBubble(State* s, float pos, bool big, float vmax, float level) {
  for (int k = 0; k < MAX_BUBBLES; k++) {
    Bubble& b = s->b[k];
    if (b.active) continue;
    b.pos    = pos;
    b.big    = big;
    b.vmax   = vmax * (big ? frand(BIG_SPEED_MIN, BIG_SPEED_MAX) : frand(SMALL_SPEED_MIN, SMALL_SPEED_MAX));
    b.vel    = b.vmax * 0.1f;
    uint8_t bri = big ? 200 + hw_random8(55) : 80 + hw_random8(130); // small ones vary more (tiny/faint to bright)
    b.bri    = (uint8_t)(bri * (0.7f + 0.3f * level));   // quiet: still visible (min 70 %)
    b.dwell  = 0;
    b.active = true;
    return;
  }
}

} // namespace

static void mode_champagne(void) {
  const int len = SEGLEN;
  if (len < 8 || !SEGENV.allocateData(sizeof(State))) { SEGMENT.fill(BLACK); return; }
  State* s = reinterpret_cast<State*>(SEGENV.data);
  const uint32_t now = strip.now;
  const float scale = len / 60.0f;

  if (SEGENV.call == 0) {
    memset(s, 0, sizeof(State));
    s->lastT = now;
    for (int k = 0; k < NUM_SITES; k++) s->site[k] = frand(0.0f, len * 0.35f);
    s->segGain = frand(0.7f, 1.3f);
  }
  float dt = (now - s->lastT) / 1000.0f;
  if (dt > 0.1f) dt = 0.1f;
  s->lastT = now;

  // ---- sound ----
  um_data_t* um_data;
  if (!UsermodManager::getUMData(&um_data, USERMOD_ID_AUDIOREACTIVE)) um_data = simulateSound(SEGMENT.soundSim);
  const float    volume = *(float*)um_data->u_data[0] / 255.0f;   // smoothed volume 0..1 (only used to detect silence)
  const uint8_t* fft    = (uint8_t*)um_data->u_data[2];          // 16 frequency bands
  const float bass   = (fft[0] + fft[1] + fft[2] + fft[3]) / 4.0f;
  const float bassLP = (fft[0] + fft[1] + fft[2]) / (3.0f * 255.0f); // low pass: lowest 3 bands (~40-200 Hz), 0..1
  const float treble = (fft[10] + fft[11] + fft[12] + fft[13] + fft[14] + fft[15]) / 6.0f;

  // ---- parameters ----
  const float sens     = SEGMENT.intensity / 255.0f;
  // slider ranges are centered on the user's favourite look (2026-11-14): all sliders at 128 (c3 at 16) = that look
  const float vmax     = (1.5f + SEGMENT.custom1 * (37.0f / 255.0f)) * scale;          // reference top speed px/s (c1=128: ~20 px/s)
  const float baseBig  = SEGMENT.custom3 / 16.0f * 0.4f;                               // share of big bubbles in silence (c3=16: 40 %)
  const float soundBig = (bass + treble > 8.0f) ? bass / (bass + treble) : 0.0f;       // bass-heavy -> big bubbles
  const float pBig     = min(0.8f, baseBig + soundBig * sens * 0.6f) * min(1.0f, s->level * 3.0f); // quiet: small bubbles only
  const uint32_t bubCol  = SEGCOLOR(0);
  uint32_t bigCol = SEGCOLOR(1);
  if (bigCol == 0) bigCol = bubCol;
  uint32_t foamCol = SEGCOLOR(2);
  if (foamCol == 0) foamCol = color_blend(bubCol, WHITE, 128);

  // ---- spawn ----
  const float amount = SEGMENT.speed / 128.0f * 0.08f;                                 // overall amount (slider), sx=128: 0.08
  float rate = 1.0f * scale * amount;                                                  // bubbles/s in silence
  // loudness like Gravimeter: volume x sensitivity (ix=128 -> volume as is), no long-term averaging
  float target = constrain(volume * SEGMENT.intensity / 64.0f * s->segGain, 0.0f, 1.0f); // ix=128: volume x2
  if (target > s->level) s->level = target;                                            // fast attack
  else s->level += (target - s->level) * min(1.0f, dt / LEVEL_RELEASE);                // short release
  rate += s->level * s->level * 12.0f * scale * amount;                                // louder -> more bubbles (moderate, beats dominate)
  // ---- beat tracker ----
  if (!s->period) s->period = 480;                                                     // start value ~125 BPM, adapts
  const float flux = max(0.0f, bassLP - s->bassRef);                                   // bass rise
  s->bassRef += (bassLP - s->bassRef) * min(1.0f, dt / KICK_REF_TAU);
  const uint32_t gap = max((uint32_t)250, s->period * 6 / 10);                         // no onsets in between beats
  const bool onset = volume >= 0.02f && flux > max(0.02f, s->fluxAvg * ONSET_FACTOR) && now - s->lastOnset > gap;
  s->fluxAvg += (flux - s->fluxAvg) * min(1.0f, dt / 3.0f);                            // typical rise, ~3 s
  bool beat = false;
  if (onset) {
    if (s->lastOnset) {                                                                // learn the tempo
      uint32_t iv = now - s->lastOnset;
      for (int m = 2; m <= 4 && iv > PERIOD_MAX; m++) if (iv / m >= PERIOD_MIN && iv / m <= PERIOD_MAX) iv /= m; // missed beats
      if (iv >= PERIOD_MIN && iv <= PERIOD_MAX) s->period += ((int)iv - (int)s->period) / 5;
    }
    s->lastOnset = now;
    beat = true;
  }
  s->spawnAcc += rate * dt;
  while (s->spawnAcc >= 1.0f) {
    s->spawnAcc -= 1.0f;
    float pos = (frand(0.0f, 1.0f) < SITE_SHARE) ? s->site[hw_random8(NUM_SITES)] : frand(0.0f, 1.5f);
    spawnBubble(s, pos, frand(0.0f, 1.0f) < pBig, vmax, s->level);
  }
  // beat -> burst of bright bubbles on ~85 % of the strips
  if (SEGMENT.check1 && beat && sens > 0.0f && now - s->lastBurst > BURST_COOLDOWN && hw_random8() < 217) {
    s->lastBurst = now;
    int n = max(1, (int)((3 + s->level * 4.0f + hw_random8(3)) * min(1.0f, amount) * 0.6f + 0.5f)); // at least one per beat, more when louder/more amount
    for (int k = 0; k < n; k++) spawnBubble(s, frand(0.0f, len / 8.0f), k == 0 || frand(0.0f, 1.0f) < max(pBig, 0.5f), vmax * 1.2f, max(s->level, 0.8f)); // first one is always big & bright
  }

  // ---- glass: the liquid ends below the top, the foam sits on the liquid and grows upwards ----
  const float foamMax = SEGMENT.custom2 ? (1.0f + SEGMENT.custom2 * (8.0f / 255.0f)) * scale : 0.0f; // full foam height px (c2=128: 5)
  const int   surface = len - 1 - (int)ceilf(foamMax);  // liquid surface: bubbles pop here; full foam reaches the top

  // ---- draw ----
  SEGMENT.fill(BLACK);

  for (int k = 0; k < MAX_BUBBLES; k++) {
    Bubble& b = s->b[k];
    if (!b.active) continue;
    b.vel += b.vmax * ACCEL * dt;                    // speed up gently on the way up
    if (b.vel > b.vmax) b.vel = b.vmax;
    b.pos += b.vel * dt;
    if (b.pos >= surface) {                          // reached the liquid surface: rest there a moment, then pop
      b.pos = surface;
      if (!b.dwell) {                                // random resting time, skewed towards short (r^2)
        bool instant = hw_random8() < (b.big ? DWELL_INSTANT_BIG : DWELL_INSTANT_SMALL);
        float r = frand(0.0f, 1.0f);
        b.dwell = instant ? (uint16_t)frand(30.0f, 150.0f) : (uint16_t)(200.0f + r * r * ((b.big ? DWELL_BIG_MAX : DWELL_SMALL_MAX) - 200.0f));
      }
      uint16_t step = (uint16_t)(dt * 1000.0f);
      if (b.dwell <= step) {                         // pop
        b.active = false;
        if (SEGMENT.custom2) s->foam = min(1.0f, s->foam + (b.big ? 0.25f : 0.1f));
        continue;
      }
      b.dwell -= step;
    }
    const uint32_t col = b.big ? bigCol : bubCol;
    drawDot(b.pos, col, b.bri);
    if (b.big) drawDot(b.pos - 0.7f, col, b.bri / 2);
  }

  // ---- foam crown: sits on the liquid surface and grows upwards ----
  s->foam -= FOAM_DECAY * dt;
  if (s->foam < 0.0f) s->foam = 0.0f;
  if (SEGMENT.custom2 && s->foam > 0.0f) {
    const float height = foamMax * s->foam;                                             // current foam height in px
    for (int k = 0; k <= (int)height + 1; k++) {
      float w = height - k;
      if (w <= 0.0f) break;
      if (w > 1.0f) w = 1.0f;
      uint8_t shimmer = 190 + (sin8_t((uint8_t)(now / 8 + k * 50)) * 65) / 255;       // slow, gentle shimmer (~2 s), no flicker
      uint8_t a = (uint8_t)(w * shimmer);
      int idx = surface + 1 + k;                     // from the surface upwards
      if (idx >= len) break;
      SEGMENT.setPixelColor(idx, color_blend(SEGMENT.getPixelColor(idx), foamCol, a));
    }
  }

}

static const char _data_FX_MODE_CHAMPAGNE[] PROGMEM =
  "Champagne@Amount,Sensitivity,Rising speed,Foam,Big bubbles,Beat bursts;Bubbles,Big bubbles,Foam;;1vf;sx=128,ix=128,c1=128,c2=128,c3=16,o1=1";

// registered from the icicle_fx usermod so that the effect IDs stay in a fixed order
// (usermod setup order is not defined; new effects must always be added AFTER the existing ones, see icicle_fx.cpp)
void registerChampagneFx() { strip.addEffect(255, &mode_champagne, _data_FX_MODE_CHAMPAGNE); }
