#pragma once

/** @file
 *  @brief What to log during a WiFi outage (V2.8.49) and when to step in
 *  because nobody reconnects (V2.8.50). Pure functions, free of ESP-IDF, so the
 *  host tests can cover them.
 *
 *  While the access point is out of reach the driver reports a failed attempt
 *  about every 2.4 s. One log line for each of them fills the log ring and, on
 *  a weak link, delays the syslog lines that wait behind them. So only the
 *  start of an outage and every reason code that is new in it get their own
 *  line; the rest is counted and reported once a minute and at the end.
 *
 *  An outage lasts from the first disconnect until the node has an IP address
 *  again. Being associated is not enough: on a weak link the key handshake or
 *  DHCP often fails right after it, which would split one outage into many.
 *  A failed first connect after boot counts as an outage too, so "WiFi back"
 *  can appear although there was no connection before.
 *
 *  Not thread-safe: all calls with a wifi_outage_t belong on the event-loop
 *  task. Only its .active and .number may be read from another task.
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "util.h"   // buf_append

/** @brief The first disconnects of an outage that are logged one by one. */
#define WIFI_OUTAGE_DETAIL_COUNT  3u

/** @brief Shortest time between two "still down" lines. They are written when
 *  a disconnect arrives, so no timer is needed and a quiet phase stays quiet. */
#define WIFI_OUTAGE_SUMMARY_US    (60 * 1000000LL)

/** @brief Different reason codes counted separately. The longest outages seen
 *  had 5 or 6; any further code is counted as "other" and gets no line of its
 *  own. */
#define WIFI_OUTAGE_REASONS_MAX   8u

/** @brief Enough for the longest line: 8 reasons of 3 digits plus "other",
 *  each with a 10-digit count (host-tested). */
#define WIFI_OUTAGE_LINE_MAX      224u

/** @brief So long without a disconnect while offline means that nobody is
 *  trying to connect any more. A failed attempt ends in a disconnect after 2 to
 *  13 s; the longest time seen on a very weak link was 66 s. */
#define WIFI_STALL_MS             120000u

/** @brief State of the current outage (zero-initialise). */
typedef struct {
    bool     active;            ///< an outage is in progress
    uint8_t  n_reasons;         ///< used entries of reason[] and count[]
    uint8_t  reason[WIFI_OUTAGE_REASONS_MAX];   ///< codes in order of appearance
    uint32_t count[WIFI_OUTAGE_REASONS_MAX];    ///< disconnects per code
    uint32_t disconnects;       ///< all disconnects, "other" included
    uint32_t number;            ///< outages since boot, this one included
    int64_t  start_us;          ///< first disconnect
    int64_t  last_summary_us;   ///< last "still down" line, or the start
} wifi_outage_t;

/** @brief What the caller should log for one disconnect. */
typedef struct {
    bool detail;    ///< the disconnect itself
    bool summary;   ///< a "still down" line (wifi_outage_line)
} wifi_outage_log_t;

/** @brief Count one disconnect; the first one starts an outage.
 *  @param o       outage state
 *  @param now_us  esp_timer_get_time()
 *  @param reason  reason code of the disconnect event
 *  @return what to log for it
 */
static inline wifi_outage_log_t wifi_outage_disconnect(wifi_outage_t *o, int64_t now_us,
                                                       uint8_t reason) {
    if (!o->active) {
        // Field by field, not one struct assignment: that would clear .number
        // for an instant, and another task may read it at any time.
        o->active          = true;
        o->n_reasons       = 0;
        o->disconnects     = 0;
        o->start_us        = now_us;
        o->last_summary_us = now_us;
        memset(o->count, 0, sizeof o->count);
        o->number++;
    }
    o->disconnects++;

    // A code seen for the first time gets its own line, however late it comes:
    // it is often the interesting one (e.g. 15 = the key handshake failed)
    // among hundreds of 201 (no AP found).
    bool    new_reason = false;
    uint8_t i = 0;
    while (i < o->n_reasons && o->reason[i] != reason) i++;
    if (i == o->n_reasons && i < WIFI_OUTAGE_REASONS_MAX) {
        o->reason[i] = reason;
        o->n_reasons++;
        new_reason = true;
    }
    if (i < WIFI_OUTAGE_REASONS_MAX) o->count[i]++;

    wifi_outage_log_t log = {
        .detail  = new_reason || o->disconnects <= WIFI_OUTAGE_DETAIL_COUNT,
        .summary = now_us - o->last_summary_us >= WIFI_OUTAGE_SUMMARY_US,
    };
    if (log.summary) o->last_summary_us = now_us;
    return log;
}

/** @brief The node has an IP address: end the outage. The counts stay readable
 *  for wifi_outage_line() until the next disconnect.
 *  @return true if an outage was in progress (GOT_IP also comes at boot and
 *          when DHCP changes the address)
 */
static inline bool wifi_outage_end(wifi_outage_t *o) {
    const bool was_active = o->active;
    o->active = false;
    return was_active;
}

/** @brief Has everybody stopped trying to reconnect? Unlike "no IP address for
 *  N minutes", this stays false while the access point is just out of reach.
 *  @param outage           wifi_outage_t::active
 *  @param linked           associated with an access point (with or without IP)
 *  @param now_ms           uptime, may have wrapped (every 49.7 days)
 *  @param last_attempt_ms  uptime of the last disconnect or forced connect
 *  @return true if the caller should start a connection attempt itself
 */
static inline bool wifi_reconnect_stalled(bool outage, bool linked, uint32_t now_ms,
                                          uint32_t last_attempt_ms) {
    // Signed difference: right across the wrap, and a last_attempt_ms slightly
    // ahead of now_ms (read in the other order) counts as "just now", not as 49 days.
    return outage && !linked && (int32_t)(now_ms - last_attempt_ms) >= (int32_t)WIFI_STALL_MS;
}

/** @brief Write the summary line, most frequent reason first, e.g.
 *  "WiFi still down: 5 min, 91 disconnects (201: 85, 2: 3, 200: 2, 4: 1)" or,
 *  after wifi_outage_end(), "WiFi back after 9.9 min, 153 disconnects (...)"
 *  (in seconds if it was shorter than a minute).
 *  @param o       outage state
 *  @param now_us  esp_timer_get_time()
 *  @param out     buffer, WIFI_OUTAGE_LINE_MAX bytes hold every line
 *  @param sz      its size
 */
static inline void wifi_outage_line(const wifi_outage_t *o, int64_t now_us,
                                    char *out, size_t sz) {
    // Tenths of a minute, rounded down; integer only.
    const uint32_t tenths = (uint32_t)((now_us - o->start_us) / 6000000);
    int n;
    if (o->active) {
        n = buf_append(out, sz, 0, "WiFi still down: %" PRIu32 " min", tenths / 10u);
    } else if (tenths < 10u) {
        // A change of access point takes a few seconds: "0.0 min" says nothing.
        n = buf_append(out, sz, 0, "WiFi back after %" PRIu32 " s",
                       (uint32_t)((now_us - o->start_us) / 1000000));
    } else {
        n = buf_append(out, sz, 0, "WiFi back after %" PRIu32 ".%" PRIu32 " min",
                       tenths / 10u, tenths % 10u);
    }
    n = buf_append(out, sz, n, ", %" PRIu32 " disconnect%s (", o->disconnects,
                   o->disconnects == 1u ? "" : "s");

    // Pick the largest remaining count each round (at most 8 x 8 steps); equal
    // counts keep their order of appearance.
    uint32_t other = o->disconnects;
    uint32_t printed = 0;   // bit i = reason[i] is already in the line
    for (uint8_t k = 0; k < o->n_reasons; k++) {
        uint8_t best = WIFI_OUTAGE_REASONS_MAX;
        for (uint8_t i = 0; i < o->n_reasons; i++) {
            if (printed & (1u << i)) continue;
            if (best == WIFI_OUTAGE_REASONS_MAX || o->count[i] > o->count[best]) best = i;
        }
        if (best == WIFI_OUTAGE_REASONS_MAX) break;   // cannot happen; for cppcheck
        printed |= 1u << best;
        other   -= o->count[best];
        n = buf_append(out, sz, n, "%s%u: %" PRIu32, k ? ", " : "",
                       (unsigned)o->reason[best], o->count[best]);
    }
    if (other) n = buf_append(out, sz, n, ", other: %" PRIu32, other);
    buf_append(out, sz, n, ")");
}
