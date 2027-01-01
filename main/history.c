#include "history.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"

#include "tube.h"        // tube_get_total_counts(), tube_is_enabled()
#include "tube_logic.h"  // counts_to_cpm()
#include "tube_pcnt.h"   // V2.5.16: tube_pcnt_filtered_total() (filtered source)

static const char *TAG = "history";

#define HIST_SAMPLE_MS   60000u   // 60 s between minute samples
#define HIST_MIN_PER_HR  60u      // minute samples that roll up into one hour

// --- Ring state (guarded by s_mux for cross-task reads) ---------------------
static uint16_t s_min[HIST_MIN_DEPTH];
static uint8_t  s_min_head;        // index of next write
static uint8_t  s_min_count;       // valid entries (caps at HIST_MIN_DEPTH)

static uint16_t s_hour[HIST_HOUR_DEPTH];
static uint8_t  s_hour_head;
static uint8_t  s_hour_count;

static uint16_t s_cpm_now;
static uint16_t s_cpm5;
static uint16_t s_cpm15;

// --- Sampler bookkeeping (writer-only; not under the mutex) -----------------
static uint32_t s_last_total;      // tube total at the previous sample
static uint32_t s_last_ms;         // ms at the previous sample
static bool     s_primed;          // first tick establishes the baseline
static bool     s_filtered_src;    // V2.5.16: which total feeds the last sample
static uint32_t s_hour_sum;        // running sum of minute samples this hour
static uint8_t  s_hour_n;          // minute samples accumulated this hour

static SemaphoreHandle_t s_mux;

// --- V2.8.3 live display window (main task only; no mutex) -----------------
// Deliberately disjoint from the sampler state above: sharing s_last_total or
// the re-prime would let the display shift the uploaded cpm5/cpm15.
#define LIVE_WINDOW_MS    60000u  // sliding window the display CPM spans
#define LIVE_SAMPLE_MS      900u  // ≥ this between samples; < the main loop's
                                  // ~1000 ms+work period, so jitter never
                                  // skips a slot (a 1000 gate could alias)
#define LIVE_MIN_SPAN_MS  10000u  // below this the window is too short to
                                  // show (1 count in 1 s would read 60 CPM)
#define LIVE_SLOTS           72u  // > LIVE_WINDOW_MS / LIVE_SAMPLE_MS (67), so
                                  // the 60 s-old sample is never overwritten
static uint32_t s_live_total[LIVE_SLOTS];
static uint32_t s_live_ms[LIVE_SLOTS];
static uint8_t  s_live_head;       // index of next write
static uint8_t  s_live_count;      // valid entries (caps at LIVE_SLOTS)
static bool     s_live_filtered;   // source the ring's samples came from
static uint32_t s_live_bw;         // tube_get_blanked_wide_total() at the
                                   // newest sample (subtract-mode step watch)

// Push v into a circular ring (head = next write, count caps at depth).
static void ring_push(uint16_t *ring, uint8_t depth,
                      uint8_t *head, uint8_t *count, uint16_t v) {
    ring[*head] = v;
    *head = (uint8_t)((*head + 1) % depth);
    if (*count < depth) (*count)++;
}

// Mean of the newest n samples (n clamped to count), rounded. 0 if empty.
static uint16_t ring_mean_last(const uint16_t *ring, uint8_t depth,
                               uint8_t head, uint8_t count, uint8_t n) {
    if (count == 0) return 0;
    if (n > count) n = count;
    uint32_t sum = 0;
    for (uint8_t i = 0; i < n; i++) {
        uint8_t idx = (uint8_t)((head + depth - 1 - i) % depth);   // newest backwards
        sum += ring[idx];
    }
    return (uint16_t)((sum + n / 2u) / n);
}

void history_init(void) {
    memset(s_min,  0, sizeof(s_min));
    memset(s_hour, 0, sizeof(s_hour));
    s_min_head = s_min_count = 0;
    s_hour_head = s_hour_count = 0;
    s_cpm_now = s_cpm5 = s_cpm15 = 0;
    s_last_total = s_last_ms = 0;
    s_primed = false;
    s_filtered_src = false;
    s_hour_sum = 0;
    s_hour_n = 0;
    s_live_head = s_live_count = 0;
    s_live_filtered = false;
    s_live_bw       = 0;
    s_mux = xSemaphoreCreateMutex();
    if (!s_mux) ESP_LOGE(TAG, "mutex alloc failed — history disabled");
}

// --- Count source -----------------------------------------------------------

// The monotonic count total both consumers (history_tick, history_live_cpm)
// take their deltas from. V2.8.3: factored out so the 1 Hz display window and
// the uploaded cpm5/cpm15 can never disagree on WHICH total they count —
// only the sampling state is per-consumer.
static uint32_t source_total(bool use_filtered) {
    // V2.5.16: count source = PCNT width-filtered monotonic total when the
    // filter is on, else the raw ISR total — so cpm5/cpm15 stay consistent with
    // the filtered per-cycle CPM. Both totals are monotonic since boot; this is
    // the only place that reads the filtered one for the rolling averages.
    // V2.6.29 (PCNT subtract mode): the filtered source additionally subtracts
    // a monotonic blanked total, mirroring do_tx_cycle's per-cycle subtraction.
    // V2.6.31: the subtrahend is the WIDE-phantom total (pcnt_blank_wide) —
    // subtracting the raw blanked total double-subtracted warm-hour phantoms
    // the width filter had already dropped (see tube_logic.h). CADENCE NOTE:
    // the wide total advances once per TX cycle (~3 min) in a lump of ~18,
    // while the pcnt total advances live — so between cycles the composed
    // total runs up to one cycle's phantoms (~6 CPM-minutes) hot and the
    // lump minute reads correspondingly low; cpm5/cpm15 average it back out
    // and the per-cycle CPM (the uploaded value) is exact. With blanking off
    // the wide total is frozen (or 0) and the delta contribution is zero, and
    // the UNFILTERED branch is untouched — plain counting mode sees no
    // change. A blank on/off toggle shifts only future increments, never the
    // level, so no source re-prime is needed.
    return use_filtered ? (tube_pcnt_filtered_total() - tube_get_blanked_wide_total())
                        : tube_get_total_counts();
}

// --- 60 s sampler (uploaded cpm5/cpm15 + /status graph) ---------------------

void history_tick(uint32_t now_ms, bool use_filtered) {
    if (!s_mux) return;
    if (!tube_is_enabled()) return;   // radiation-only; dust node collects nothing

    uint32_t total = source_total(use_filtered);

    // (Re)prime on the first tick (now_ms unknown at init) OR on a source
    // switch (a runtime pcnt_filter toggle) — the two totals have different
    // magnitudes, so carrying a delta across the switch would inject one
    // garbage minute. Re-priming skips a single sample instead.
    if (!s_primed || use_filtered != s_filtered_src) {
        s_last_total   = total;
        s_last_ms      = now_ms;
        s_primed       = true;
        s_filtered_src = use_filtered;
        return;
    }
    uint32_t span_ms = now_ms - s_last_ms;    // unsigned, wrap-safe
    if (span_ms < HIST_SAMPLE_MS) return;
    s_last_ms = now_ms;

    uint32_t d = total - s_last_total;        // unsigned, wrap-safe
    s_last_total = total;
    // V2.6.29: the composed filtered total can DECREASE within a minute —
    // V2.6.31: routinely so on a low-CPM node, since the wide-phantom
    // subtrahend lands as a once-per-cycle lump (~18) that can exceed a slow
    // minute's pcnt delta (the V2.6.29 double-subtract cause is fixed, but
    // the lump cadence keeps this guard necessary). The unsigned delta then
    // wraps huge and the clamp below would paint a 65534 spike on the graph.
    // A top-bit delta is that wrap (a real 2^31-count minute is physically
    // impossible) — read it as 0.
    if (d & 0x80000000u) d = 0;
    // V2.8.52: rate over the real span. The main loop comes by about once a second,
    // so a sample spans a little more than 60 s, and minutes after a long stall.
    uint32_t rate = counts_to_cpm(d, span_ms);
    uint16_t cpm = (rate > 0xFFFEu) ? 0xFFFEu : (uint16_t)rate;

    xSemaphoreTake(s_mux, portMAX_DELAY);
    ring_push(s_min, HIST_MIN_DEPTH, &s_min_head, &s_min_count, cpm);
    s_cpm_now = cpm;
    s_cpm5  = ring_mean_last(s_min, HIST_MIN_DEPTH, s_min_head, s_min_count, 5);
    s_cpm15 = ring_mean_last(s_min, HIST_MIN_DEPTH, s_min_head, s_min_count, 15);

    // Hourly rollup by SAMPLE COUNT (drift-proof): 60 minute samples → 1 hour.
    s_hour_sum += cpm;
    if (++s_hour_n >= HIST_MIN_PER_HR) {
        ring_push(s_hour, HIST_HOUR_DEPTH, &s_hour_head, &s_hour_count,
                  (uint16_t)((s_hour_sum + HIST_MIN_PER_HR / 2u) / HIST_MIN_PER_HR));
        s_hour_sum = 0;
        s_hour_n = 0;
    }
    xSemaphoreGive(s_mux);
}

void history_get(history_snapshot_t *out) {
    // Empty by default — sentinel-fill the arrays so unfilled slots read clean.
    memset(out->cpm_min,  0xFF, sizeof(out->cpm_min));    // → HIST_EMPTY
    memset(out->cpm_hour, 0xFF, sizeof(out->cpm_hour));
    out->min_count = out->hour_count = 0;
    out->cpm_now = out->cpm5 = out->cpm15 = 0;
    if (!s_mux) return;

    xSemaphoreTake(s_mux, portMAX_DELAY);
    for (uint8_t i = 0; i < s_min_count; i++) {
        uint8_t idx = (uint8_t)((s_min_head + HIST_MIN_DEPTH - s_min_count + i) % HIST_MIN_DEPTH);
        out->cpm_min[i] = s_min[idx];
    }
    for (uint8_t i = 0; i < s_hour_count; i++) {
        uint8_t idx = (uint8_t)((s_hour_head + HIST_HOUR_DEPTH - s_hour_count + i) % HIST_HOUR_DEPTH);
        out->cpm_hour[i] = s_hour[idx];
    }
    out->min_count  = s_min_count;
    out->hour_count = s_hour_count;
    out->cpm_now = s_cpm_now;
    out->cpm5    = s_cpm5;
    out->cpm15   = s_cpm15;
    xSemaphoreGive(s_mux);
}

// --- V2.8.3 live display window ---------------------------------------------

// Append one (total, ms) sample at head; the oldest is overwritten when full.
// bw = the wide-phantom total the sample was taken against (see below).
static void live_push(uint32_t total, uint32_t now_ms, bool use_filtered, uint32_t bw) {
    s_live_total[s_live_head] = total;
    s_live_ms[s_live_head]    = now_ms;
    s_live_head = (uint8_t)((s_live_head + 1) % LIVE_SLOTS);
    if (s_live_count < LIVE_SLOTS) s_live_count++;
    s_live_filtered = use_filtered;
    s_live_bw       = bw;
}

void history_live_reset(void) {
    // Count alone defines validity (head is left where it is — every reader
    // indexes back from head over count slots), same as the internal resets.
    s_live_count = 0;
}

bool history_live_cpm(uint32_t now_ms, bool use_filtered, uint32_t *cpm_out) {
    if (!tube_is_enabled()) return false;

    uint32_t total = source_total(use_filtered);
    uint32_t bw    = tube_get_blanked_wide_total();

    // Source switch: the raw and filtered totals differ in magnitude, so a
    // delta across the switch is garbage — empty the ring and start over.
    if (s_live_count > 0 && use_filtered != s_live_filtered) s_live_count = 0;

    // PCNT subtract mode: do_tx_cycle subtracts the cycle's wide phantoms
    // (~18) from the filtered total in ONE step, via tube_note_blanked_wide().
    // Every sample before that step is ~18 counts too high against the ones
    // after it, so a window spanning it reads low (or 0 on a slow node) for
    // up to a minute, every cycle. Comparing totals cannot catch the step
    // reliably — it lands inside do_tx_cycle's multi-second main-task pause,
    // where new counts can hide it — so watch the subtrahend itself instead:
    // tube_note_blanked_wide() runs on this same main task, so a change since
    // the newest sample is exact, never a race. Restart the window and let
    // the caller hold its last frame for ~10 s. Unfiltered totals never
    // include the subtrahend, so the check is skipped there.
    if (s_live_count > 0 && use_filtered && bw != s_live_bw) {
        s_live_count = 0;
        live_push(total, now_ms, use_filtered, bw);
        return false;
    }

    // Append at most one sample per ~1 s. The newest slot sits at head-1.
    uint8_t newest = (uint8_t)((s_live_head + LIVE_SLOTS - 1) % LIVE_SLOTS);
    if (s_live_count == 0 || (uint32_t)(now_ms - s_live_ms[newest]) >= LIVE_SAMPLE_MS) {
        live_push(total, now_ms, use_filtered, bw);
    }

    // Window base = the NEWEST sample at least LIVE_WINDOW_MS old, else the
    // oldest one held. Steady state: the sample ~60 s back (LIVE_SLOTS keeps
    // one that old in the ring). Boot / reset / source switch: none is 60 s
    // old yet, so the oldest post-reset sample — the window grows from 0 and
    // the LIVE_MIN_SPAN_MS gate below holds the display until it spans 10 s.
    // Main-task stall > 60 s (daily FTPS upload): the base stays on the last
    // pre-stall sample until post-stall samples are 60 s old, so the window is
    // never shorter than 60 s after a stall (a "within 60 s" rule would land
    // on a seconds-old post-stall sample and blank, then show a noisy short
    // window). The rate is over the actual span, so a longer window is still
    // correct. Unsigned ms differences are wrap-safe across the 49.7-day
    // uint32 rollover.
    uint8_t base = (uint8_t)((s_live_head + LIVE_SLOTS - s_live_count) % LIVE_SLOTS);
    for (uint8_t i = 1; i <= s_live_count; i++) {
        uint8_t idx = (uint8_t)((s_live_head + LIVE_SLOTS - i) % LIVE_SLOTS);   // newest backwards
        if ((uint32_t)(now_ms - s_live_ms[idx]) >= LIVE_WINDOW_MS) {
            base = idx;
            break;
        }
    }

    uint32_t span_ms = now_ms - s_live_ms[base];
    if (span_ms < LIVE_MIN_SPAN_MS) return false;

    uint32_t d = total - s_live_total[base];
    // Backstop for the subtrahend watch above: a total below the base would
    // wrap to a top-bit delta. history_tick reads that as 0 because
    // cpm5/cpm15 average it out; the live display would paint "0" (a
    // dead-looking tube), so restart the window instead.
    if (d & 0x80000000u) {
        s_live_count = 0;
        live_push(total, now_ms, use_filtered, bw);
        return false;
    }
    *cpm_out = counts_to_cpm(d, span_ms);
    return true;
}
