#pragma once

/** @file
 *  @brief Waiting for an MQTT connect attempt, and when to retry (V2.8.41).
 *  Pure functions, free of FreeRTOS, so the host tests can cover them.
 *
 *  Main-task callers of mqtt_stop() (the FTP log upload, the 24 h PSA
 *  refresh) must not stop MQTT in the middle of a connect attempt:
 *  esp_mqtt_client_stop() waits for the MQTT task, which only notices the
 *  stop between steps, so the caller would block until the attempt ends.
 *  They hold off (non-blocking, they return and try again next pass) while
 *  mqtt_is_connecting(), with a cap in case the flag ever sticks.
 *  mqtt_wait_step() is that rule, shared so both callers behave the same.
 */

#include <stdbool.h>
#include <stdint.h>

/** @brief A wait that was not looked at for longer than this is stale: the
 *  next connecting attempt starts a fresh wait instead of inheriting a
 *  cap that was used up long ago. The main loop passes at least about once
 *  a second; an FTP upload blocks it for longer, but the upload ends the
 *  wait itself (caller clears @c active). */
#define MQTT_WAIT_GAP_MS  5000u

/** @brief State of one caller's wait (zero-initialise). */
typedef struct {
    bool     active;        ///< a wait is in progress
    uint32_t since_ms;      ///< when it started (uptime ms)
    uint32_t last_seen_ms;  ///< when it was last checked
} mqtt_wait_t;

/** @brief Result of one mqtt_wait_step() call. */
typedef enum {
    MQTT_WAIT_NO = 0,   ///< MQTT is not connecting: go ahead
    MQTT_WAIT_HOLD,     ///< connecting and within the cap: hold off this pass
    MQTT_WAIT_CAPPED,   ///< connecting, but the cap is used up: go ahead anyway
} mqtt_wait_result_t;

/** @brief One pass of "wait while MQTT is connecting".
 *
 *  A wait starts when @p connecting is first seen, or again when the
 *  previous check is more than MQTT_WAIT_GAP_MS ago (an interrupted wait —
 *  e.g. the caller was held by another gate for a while — must not keep an
 *  old start time, or the cap would read as used up for a new attempt).
 *  While the caller keeps checking every pass, a used-up cap stays used up:
 *  a caller held by a later gate does not restart its wait each pass.
 *
 *  @param w           the caller's wait state
 *  @param connecting  mqtt_is_connecting()
 *  @param now_ms      uptime in ms (wrap-safe differences)
 *  @param cap_ms      longest wait
 *  @param started     out, may be NULL: true if this call started a wait
 */
static inline mqtt_wait_result_t mqtt_wait_step(mqtt_wait_t *w, bool connecting,
                                                uint32_t now_ms, uint32_t cap_ms,
                                                bool *started) {
    if (started) *started = false;
    if (!connecting) {
        w->active = false;
        return MQTT_WAIT_NO;
    }
    if (!w->active || (uint32_t)(now_ms - w->last_seen_ms) > MQTT_WAIT_GAP_MS) {
        w->active   = true;
        w->since_ms = now_ms;
        if (started) *started = true;
    }
    w->last_seen_ms = now_ms;
    return ((uint32_t)(now_ms - w->since_ms) < cap_ms) ? MQTT_WAIT_HOLD : MQTT_WAIT_CAPPED;
}

/** @brief A reference this far AHEAD of "now" (or less) is taken as "just
 *  happened": an event can store its time between the caller reading the
 *  clock and the check. Anything further ahead is really an old reference
 *  seen across the uptime wrap. */
#define MQTT_RETRY_AHEAD_MS  60000u

/** @brief True when at least @p interval_ms have passed since @p last_ms.
 *
 *  Unsigned difference, so a reference of any age reads as due — a node can
 *  stay connected for months without refreshing it (2026-12-04 review: a
 *  signed difference read references older than ~24.9 days as "not yet"
 *  and froze the retry). Only a @p last_ms up to MQTT_RETRY_AHEAD_MS after
 *  @p now_ms (an event stored between the caller reading the time and this
 *  check) reads as "not yet", not as ~49 days ago.
 */
static inline bool mqtt_retry_due(uint32_t now_ms, uint32_t last_ms, uint32_t interval_ms) {
    const uint32_t d = now_ms - last_ms;
    if (d > 0xFFFFFFFFu - MQTT_RETRY_AHEAD_MS) return false;   // last_ms just ahead of now
    return d >= interval_ms;
}
