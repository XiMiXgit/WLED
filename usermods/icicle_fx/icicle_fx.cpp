// Local usermod (own firmware only, not part of any PR): effect "Icicle"
//
// A static icicle hangs from the top (end of segment, SEGLEN-1). A water drop runs down the icicle in a stick-slip
// manner (slides a bit, gets caught on a bump, continues), hangs at the tip (swells and jitters), falls with gravity,
// splashes at the bottom and leaves a small puddle that slowly soaks into the ground.
// Optionally a second drop follows on the wet track; when it catches up, both merge into one bigger drop that runs
// and falls faster.
// Timings are randomized per drop so that many segments (strips) do not run in lock-step.
// Everything scales with the segment length (reference: 60 LEDs).
//
// Sliders: sx = run-down speed, ix = hang time, c1 = icicle length, c2 = jitter, c3 = gravity
// Option:  o1 = second drops
// Colors:  1 = drop, 2 = splash & puddle (black -> drop color), 3 = icicle (black -> dimmed drop color)
// The background is always black: a dim background color would be shown differently on the master's own LEDs
// (video scaling keeps it at least 1) and on DDP receivers (rounded down to black).
#include "wled.h"

namespace {

// ---- tuning ----------------------------------------------------------------------------------------------------
constexpr int   MAX_SPLASH        = 6;       // splash droplets
constexpr float BIG_OFFSET        = 0.6f;    // a merged (big) drop is drawn as two dots this far apart
constexpr uint8_t BIG_BRI         = 110;     // brightness of the second dot of a big drop
constexpr uint8_t RUN_BRI         = 150;     // thin film running down is dimmer than the final drop
constexpr float MERGED_RUN_FACTOR = 2.5f;    // merged drop runs this much faster ...
constexpr float MERGED_HANG_FACTOR= 0.35f;   // ... and hangs this much shorter
constexpr float MERGED_SPLASH     = 1.4f;    // ... and splashes higher / longer
constexpr float SECOND_RUN_FACTOR = 1.3f;    // second drop is faster on the already wet track
constexpr uint8_t SECOND_CHANCE   = 100;     // out of 256: ~40 % of the drops get a follower
constexpr uint32_t PUDDLE_FLASH_MS= 150;     // bright impact flash before the puddle starts soaking in

enum Phase : uint8_t { PH_PAUSE = 0, PH_RUN, PH_HANG, PH_FALL, PH_SPLASH };

struct Splash {
  float   pos;
  float   vel;
  uint8_t bri;
  bool    active;
};

// a drop running down the icicle (stick-slip motion)
struct Runner {
  float    pos;
  float    v;          // current speed px/s (positive = downwards)
  float    slideF;     // speed factor of the current slide
  float    nextStop;   // position of the next bump
  uint32_t stickUntil; // caught on a bump until this time
  bool     active;
};

struct State {
  uint8_t  phase;
  bool     merged;        // main drop has absorbed the second one (bigger, faster)
  bool     secondPlanned; // a second drop will start once the main drop passes secondSpawnAt
  float    secondSpawnAt;
  float    pos;           // hanging / falling drop position (px, 0 = bottom)
  float    vel;           // falling speed px/s (negative = down)
  float    speedFactor;   // per-drop random factor for run-down speed
  float    jitterPhase;
  uint32_t phaseStart;
  uint32_t phaseDur;      // pause / hang duration in ms
  uint32_t lastT;
  uint32_t puddleStart;   // 0 = no puddle
  uint32_t seepMs;        // how long the puddle takes to soak into the ground
  Runner   run[2];        // [0] = main drop, [1] = optional second drop
  Splash   sp[MAX_SPLASH];
};

// values derived from sliders and segment length, computed once per frame
struct Params {
  int      len;
  int      icLen;    // icicle length in px
  int      top;
  int      tipIdx;   // lowest icicle pixel
  float    tipPos;   // where the drop hangs (directly below the tip)
  float    runPps;   // base run-down speed px/s
  float    gravity;  // px/s^2
  float    jitAmp;   // jitter amplitude px
  uint32_t dropCol;
  uint32_t splashCol;
  uint32_t iceCol;
};

inline float frand(float a, float b) { return a + (b - a) * (hw_random16() / 65535.0f); }

// ---- drawing ---------------------------------------------------------------------------------------------------

// anti-aliased dot: blend color into the two pixels around a fractional position
void drawDot(float pos, uint32_t col, uint8_t bri) {
  const int len = SEGLEN;
  if (pos < -1.0f || pos >= len) return;
  int i = (int)floorf(pos);
  float f = pos - i;
  if (i >= 0 && i < len)         SEGMENT.setPixelColor(i,     color_blend(SEGMENT.getPixelColor(i),     col, (uint8_t)(bri * (1.0f - f))));
  if (i + 1 >= 0 && i + 1 < len) SEGMENT.setPixelColor(i + 1, color_blend(SEGMENT.getPixelColor(i + 1), col, (uint8_t)(bri * f)));
}

// a drop; a big (merged) drop gets a second dot. dir = side of the second dot (+1 above, -1 below)
void drawDrop(const Params& P, float pos, uint8_t bri, bool big, float dir) {
  drawDot(pos, P.dropCol, bri);
  if (big) drawDot(pos + dir * BIG_OFFSET, P.dropCol, BIG_BRI);
}

// icicle: bright at the top, fading towards the tip (tip keeps ~60 % so it stays visible at low brightness)
void drawIcicle(const Params& P) {
  for (int k = 0; k < P.icLen; k++)
    SEGMENT.setPixelColor(P.top - k, color_blend(BLACK, P.iceCol, 255 - (uint8_t)((k * 100) / P.icLen)));
}

// wet, glistening tip: blends the tip pixel towards the drop color (connects the hanging drop to the icicle)
void wetTip(const Params& P, float amount) {
  if (amount <= 0.0f || P.tipIdx < 0 || P.tipIdx >= P.len) return;
  if (amount > 1.0f) amount = 1.0f;
  SEGMENT.setPixelColor(P.tipIdx, color_blend(SEGMENT.getPixelColor(P.tipIdx), P.dropCol, (uint8_t)(170 * amount)));
}

// puddle after impact: short bright flash, then slowly soaks into the ground (fades and shrinks)
void drawPuddle(const Params& P, State* s, uint32_t now) {
  if (!s->puddleStart) return;
  uint32_t el = now - s->puddleStart;
  if (el >= s->seepMs) { s->puddleStart = 0; return; }
  float t = el / (float)s->seepMs;                   // 0..1
  float level = (el < PUDDLE_FLASH_MS) ? 1.0f : (1.0f - t) * (1.0f - t); // fades quickly at first, then lingers
  float width = 0.6f + 2.4f * (1.0f - t);            // shrinks while soaking in
  for (int k = 0; k < 4 && k < P.len; k++) {
    float w = 1.0f - k / width;
    if (w <= 0.0f) break;
    SEGMENT.setPixelColor(k, color_blend(SEGMENT.getPixelColor(k), P.splashCol, (uint8_t)(230.0f * level * w)));
  }
}

// ---- motion ----------------------------------------------------------------------------------------------------

void runnerStart(Runner& r, float pos) {
  r.pos = pos;
  r.v = 0.0f;
  r.slideF = frand(1.3f, 2.2f);
  r.nextStop = pos - frand(1.0f, 4.0f);
  r.stickUntil = 0;
  r.active = true;
}

// stick-slip motion: slide at a varying speed, at each bump either get caught for a moment or keep going
void runnerStep(Runner& r, float dt, uint32_t now, float basePps, float stickProb, uint32_t maxStickMs, float tipPos) {
  float target = (now < r.stickUntil) ? basePps * 0.04f : basePps * r.slideF;
  float k = dt * 8.0f; if (k > 1.0f) k = 1.0f;       // ~125 ms to pick up speed
  r.v += (target - r.v) * k;
  r.pos -= r.v * dt;
  if (now >= r.stickUntil && r.pos <= r.nextStop) {   // reached a bump
    if (frand(0.0f, 1.0f) < stickProb) {
      r.stickUntil = now + (uint32_t)frand(150.0f, (float)maxStickMs);
      r.v *= 0.2f;                                     // abrupt braking
    }
    r.nextStop = r.pos - frand(1.0f, 4.0f);
    r.slideF = frand(1.3f, 2.2f);
  }
  if (r.pos < tipPos) r.pos = tipPos;
}

void setPhase(State* s, uint8_t phase, uint32_t now, uint32_t dur = 0) {
  s->phase = phase;
  s->phaseStart = now;
  s->phaseDur = dur;
}

void startPause(State* s, uint32_t now, uint32_t minMs, uint32_t maxMs) {
  setPhase(s, PH_PAUSE, now, (uint32_t)frand(minMs, maxMs));
}

// next main drop: either a fresh one from the top or the second drop that is already on its way
void startRun(const Params& P, State* s, uint32_t now) {
  if (s->run[1].active) {
    s->run[0] = s->run[1];
    s->run[1].active = false;
    s->secondPlanned = false;
  } else {
    runnerStart(s->run[0], (float)P.top);
    s->secondPlanned = SEGMENT.check1 && P.icLen >= 6 && hw_random8() < SECOND_CHANCE;
    s->secondSpawnAt = (float)P.top - P.icLen * frand(0.25f, 0.5f);
  }
  s->merged = false;
  s->speedFactor = frand(0.7f, 1.3f);
  setPhase(s, PH_RUN, now);
}

void startSplash(const Params& P, State* s, uint32_t now) {
  const float big = s->merged ? MERGED_SPLASH : 1.0f;
  setPhase(s, PH_SPLASH, now);
  s->puddleStart = now;
  s->seepMs = (uint32_t)(frand(2500.0f, 4500.0f) * big);
  int n = s->merged ? 5 + hw_random8(2) : 3 + hw_random8(4);
  for (int k = 0; k < MAX_SPLASH; k++) {
    Splash& d = s->sp[k];
    d.active = k < n;
    if (!d.active) continue;
    float h = frand(1.5f, 7.0f) * (P.len / 60.0f) * big; // splash height in px
    h = min(h, max(1.5f, P.tipPos * 0.5f));               // stay well below the icicle tip
    d.pos = 0.0f;
    d.vel = sqrtf(2.0f * P.gravity * h);
    d.bri = 90 + hw_random8(130);
  }
}

// second drop: follows on the already wet track (faster, rarely caught), merges with the main drop when it catches up
void updateSecondDrop(const Params& P, State* s, float dt, uint32_t now) {
  Runner& r2 = s->run[1];
  if (!r2.active) return;
  runnerStep(r2, dt, now, P.runPps * SECOND_RUN_FACTOR, 0.35f, 400, P.tipPos);
  if (s->phase == PH_RUN && r2.pos - s->run[0].pos < 0.8f) {
    s->merged = true;                                  // both continue together, faster
    s->run[0].v = max(s->run[0].v, r2.v);
    s->run[0].stickUntil = 0;
    r2.active = false;
  } else if (s->phase == PH_HANG && r2.pos <= P.tipPos + 0.3f) {
    s->merged = true;                                  // joins the hanging drop -> too heavy, falls soon
    uint32_t elapsed = now - s->phaseStart;
    if (s->phaseDur > elapsed + 300) s->phaseDur = elapsed + 300;
    r2.active = false;
  } else {
    drawDot(r2.pos, P.dropCol, RUN_BRI);
  }
}

} // namespace

static void mode_icicle(void) {
  const int len = SEGLEN;
  if (len < 8 || !SEGENV.allocateData(sizeof(State))) { SEGMENT.fill(SEGCOLOR(0)); return; }
  State* s = reinterpret_cast<State*>(SEGENV.data);
  const uint32_t now = strip.now;

  if (SEGENV.call == 0) {
    memset(s, 0, sizeof(State));
    s->lastT = now;
    startPause(s, now, 0, 4000); // random start offset per segment
  }

  float dt = (now - s->lastT) / 1000.0f;
  if (dt > 0.1f) dt = 0.1f;
  s->lastT = now;

  // ---- parameters ----
  Params P;
  P.len = len;
  // icicle length: 1 .. 3/4 of the segment, progressive curve (c1=90 ~ 10 px, c1=255 = 3/4 SEGLEN at 60 LEDs);
  // always keep at least 6 px (or 1/6 of the segment) below the tip for the fall and splash
  const float c1n    = SEGMENT.custom1 / 255.0f;
  const int   maxLen = min((len * 3) / 4, len - max(6, len / 6));
  P.icLen   = 1 + (int)(c1n * sqrtf(c1n) * (maxLen - 1) + 0.5f);
  P.top     = len - 1;
  P.tipIdx  = len - P.icLen;
  P.tipPos  = (float)P.tipIdx - 0.9f;
  // run-down speed, scaled with icicle length so long icicles don't take forever (factor 1 at ~8 px)
  P.runPps  = (0.3f + SEGMENT.speed * (5.0f / 255.0f)) * s->speedFactor * max(1.0f, 0.5f + P.icLen / 16.0f);
  P.gravity = (15.0f + SEGMENT.custom3 * 6.0f) * (len / 60.0f);
  P.jitAmp  = SEGMENT.custom2 * (1.5f / 255.0f);
  P.dropCol = SEGCOLOR(0);
  P.splashCol = SEGCOLOR(1) ? SEGCOLOR(1) : SEGCOLOR(0);
  P.iceCol  = SEGCOLOR(2);
  if (P.iceCol == 0) P.iceCol = color_fade(P.dropCol, 150);

  SEGMENT.fill(BLACK);
  drawIcicle(P);

  // ---- main drop ----
  switch (s->phase) {
    case PH_PAUSE:
      // a second drop already on its way starts immediately, otherwise wait for the pause to end
      if (s->run[1].active || now - s->phaseStart >= s->phaseDur) startRun(P, s, now);
      break;

    case PH_RUN: {
      Runner& r = s->run[0];
      if (s->merged) runnerStep(r, dt, now, P.runPps * MERGED_RUN_FACTOR, 0.0f, 0, P.tipPos); // heavy: fast, no sticking
      else           runnerStep(r, dt, now, P.runPps, 0.8f, 1000, P.tipPos);
      if (s->secondPlanned && r.pos <= s->secondSpawnAt) {   // a second drop starts at the top
        runnerStart(s->run[1], (float)P.top);
        s->secondPlanned = false;
      }
      wetTip(P, 0.7f - (r.pos - P.tipPos) * (0.7f / 3.0f));  // tip gets wet during the last 3 px
      drawDrop(P, r.pos, s->merged ? 220 : RUN_BRI, s->merged, +1.0f);
      if (r.pos <= P.tipPos) {
        s->pos = P.tipPos;
        s->jitterPhase = frand(0.0f, 6.28f);
        float hang = (300.0f + SEGMENT.intensity * 25.0f) * frand(0.6f, 1.4f) * (s->merged ? MERGED_HANG_FACTOR : 1.0f);
        setPhase(s, PH_HANG, now, (uint32_t)hang);
      }
    } break;

    case PH_HANG: {
      const uint32_t el = now - s->phaseStart;
      float p = el / (float)(s->phaseDur ? s->phaseDur : 1); // 0..1
      if (p > 1.0f) p = 1.0f;
      // swelling: brighter, slightly stretched down, jittering more and more
      float t = el / 1000.0f;
      float jit = P.jitAmp * p * (0.7f * sinf(t * 9.0f + s->jitterPhase) + 0.3f * sinf(t * 23.0f));
      float pos = P.tipPos - 0.7f * p + jit;
      uint8_t bri = s->merged ? 200 + (uint8_t)(55 * p) : 160 + (uint8_t)(95 * p);
      drawDrop(P, pos, bri, s->merged, -1.0f);
      wetTip(P, 0.6f + 0.4f * p);
      if (p >= 1.0f) {
        s->pos = pos;
        s->vel = 0;
        setPhase(s, PH_FALL, now);
      }
    } break;

    case PH_FALL: {
      wetTip(P, 1.0f - (now - s->phaseStart) / 400.0f);    // tip dries
      s->vel -= P.gravity * dt;
      s->pos += s->vel * dt;
      if (s->pos <= 0.0f) {
        startSplash(P, s, now);
      } else {
        drawDrop(P, s->pos, 255, s->merged, +1.0f);
        float tail = min(4.0f, -s->vel * 0.06f);            // short tail, longer when faster
        for (int k = 1; k <= (int)tail; k++) drawDot(s->pos + k, P.dropCol, (uint8_t)(140 / (k + 1)));
      }
    } break;

    case PH_SPLASH: {
      bool any = false;
      for (int k = 0; k < MAX_SPLASH; k++) {
        Splash& d = s->sp[k];
        if (!d.active) continue;
        d.vel -= P.gravity * dt;
        d.pos += d.vel * dt;
        if (d.pos < 0.0f) { d.active = false; continue; }
        any = true;
        drawDot(d.pos, P.splashCol, d.bri);
      }
      if (!any && now - s->phaseStart > 500) startPause(s, now, 300, 2500);
    } break;
  }

  updateSecondDrop(P, s, dt, now);
  drawPuddle(P, s, now);
}

static const char _data_FX_MODE_ICICLE[] PROGMEM =
  "Icicle@Run-down speed,Hang time,Icicle length,Jitter,Gravity,Second drops;Drop,Splash,Icicle;;1;sx=60,ix=128,c1=90,c2=110,c3=10,o1=1";

void registerChampagneFx(); // usermods/champagne_fx

// Registers ALL own effects in a fixed order: effect IDs are assigned in registration order (first free slot) and
// presets store the ID. New effects must be appended at the end, never inserted, so existing IDs stay the same.
class IcicleFxUsermod : public Usermod {
 public:
  void setup() override {
    strip.addEffect(255, &mode_icicle, _data_FX_MODE_ICICLE); // 1st own effect (currently ID 142)
    registerChampagneFx();                                     // 2nd own effect (currently ID 169)
  }
  void loop() override {}
};

static IcicleFxUsermod icicle_fx;
REGISTER_USERMOD(icicle_fx);
