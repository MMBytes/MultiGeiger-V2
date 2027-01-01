#pragma once

/** @file
 *  @brief Upload pipeline for all HTTP(S) targets (Madavi, sensor.community,
 *         Radmon, openSenseMap + staging, aqi.eco, GMC, ThingSpeak x2 —
 *         see tx_target_id_t).
 *
 *  tx_transmit() enqueues a snapshot onto a worker task — CPU1-pinned on
 *  every dual-core board so mbedTLS handshakes don't starve the CPU0 idle
 *  task (which feeds the task watchdog); unpinned on the single-core
 *  BOARD_SPARKFUN_THING_PLUS_ESP32C5, where there is no second core to pin
 *  to (see tx_setup() in transmission.c). Each target is POST (or GET for
 *  Radmon) with retry,
 *  response-body checks for Radmon, and a circuit breaker that backs off
 *  when Radmon fails repeatedly — repeated failed TLS handshakes fragment
 *  the heap and eventually stall the whole pipeline.
 */

#include <stdbool.h>
#include <stdint.h>

#include "config.h"         // CFG_*_MAX — by-value credential fields below
#include "pm_sensor.h"      // pm_sample_t
#include "noise_sensor.h"   // noise_sample_t

// Circuit breaker applied to every upload target (per-target streak, see
// tx_run()): 3 consecutive all-retry failures trip the breaker; the target is
// then skipped for 5 cycles (~12.5 min at the default 150 s tx_interval_ms)
// before being retried. V2.8.35: was 20 cycles — in 30 days of fleet logs the
// first round after the pause succeeded in 19 of 22 trips, so the outage was
// usually over long before the pause ended.
#define TX_CB_FAIL_THRESHOLD 3
#define TX_CB_SKIP_CYCLES    5

typedef struct {
    bool        enabled;
    const char *url_http;
    const char *url_https;
    bool        use_https;
    bool        use_insecure;   // skip cert verification (cert bundle used otherwise)
} tx_target_t;

typedef struct {
    // Per-window measurement payload.
    uint32_t dt_ms;
    uint32_t hv_pulses;
    uint32_t gm_counts;
    uint32_t cpm;
    uint32_t min_micro;
    uint32_t max_micro;

    // V2.5.6: rolling CPM averages from history.c (windowed means of the last
    // 5 / 15 one-minute samples). roll_valid=false during ramp-up (before the
    // first minute sample) — callers fall back to the current per-cycle cpm.
    // GMC ACPM=cpm5; ThingSpeak field3=cpm5, field4=cpm15.
    uint32_t cpm5;
    uint32_t cpm15;
    bool     roll_valid;

    // When false, the entire radiation payload (CPM, dose, HV, pulse stats)
    // is suppressed. Madavi sends only the THP body, sensor.community sends
    // only the X-PIN 11 POST, and Radmon (radiation-only) is skipped.
    // Mirrors config_t.tube_enabled — copied into the context at snapshot
    // time so the worker task sees a stable value across the cycle.
    bool tube_enabled;

    // V2.6.1: tube type index (tube_type_t) driving the cps→µSv/h dose factor.
    // Snapshotted from config_t.tube_type alongside tube_enabled so the worker
    // task derives dose with a stable factor even if /config Save swaps the tube
    // mid-cycle. Used by tx_payload.c via tube_cps_to_usvph().
    uint32_t tube_type;

    // Environmental readings. bme_valid = at least one of the three was measured
    // this cycle. have_t/h/p say which (V2.8.51): a node can have no pressure or
    // humidity sensor, or one chip can fail. A value without its flag is 0 and
    // must be left out of the payloads, never sent.
    bool  bme_valid;
    bool  have_t;
    bool  have_h;
    bool  have_p;
    float bme_temperature_c;
    float bme_humidity_pct;
    float bme_pressure_pa;

    // Sensirion SPS30 particulate-matter readings. pm_valid = false means
    // either no PM sensor is attached or the last read failed — skip all
    // SPS30_* fields in the payloads. Madavi picks them up in the env body
    // alongside BME280_*; sensor.community gets them as a separate X-PIN 1
    // POST.
    bool        pm_valid;
    pm_sample_t pm;

    // hbitter DNMS noise sensor readings. noise_valid = false means either no
    // DNMS is attached or the integration window failed — skip all DNMS_noise_*
    // fields in the payloads. Madavi picks them up in the env body alongside
    // BME280_* / SPS30_*; sensor.community gets them as a separate X-PIN 15
    // POST (canonical airrohr DNMS_API_PIN).
    bool             noise_valid;
    noise_sample_t   noise;

    // Station altitude (m above sea level) and flag for emitting
    // pressure-at-sealevel to sensor.community. When the flag is false the
    // altitude-derived value is omitted regardless of altitude.
    float station_altitude_m;
    bool  send_sealevel_pressure;

    // Identification.
    const char *sw_version;
    const char *chip_id;

    // WiFi signal strength at snapshot time (dBm). -127 = unknown / not associated.
    int8_t rssi;

    // Upload targets.
    //
    // V2.5.20 (review R8): credentials/tokens are copied BY VALUE into the
    // context (were `const char *` aliases into `g_cfg`). The worker task
    // reads the context for the whole multi-second upload cycle while a
    // concurrent `/config` Save on the httpd task rewrites `g_cfg` wholesale
    // (`*s_cfg = next`) — an aliasing pointer could hand a torn/changed
    // credential to an in-flight request. `sw_version`/`chip_id` stay
    // pointers (static literals, never mutated).
    tx_target_t madavi;
    tx_target_t sensorc;
    tx_target_t radmon;
    char radmon_user[CFG_USER_NAME_MAX + 1];
    char radmon_password[CFG_PASSWORD_MAX + 1];

    // openSenseMap — single HTTPS POST per cycle to ingress.opensensemap.org
    // /boxes/<box_id>/data?luftdaten=1. Body is the standard combined
    // Luftdaten payload (Si22G_* + BME280_* + SPS30_* fields).
    tx_target_t osm;            // V2.5.5: url_http/url_https stay NULL (dynamic per-box URL)
    char osm_box_id[CFG_OSM_BOX_MAX + 1];
    // V2.3.16: optional OSM access token. Empty string = unauthenticated upload
    // (the historical Luftdaten path). When set, send_osm adds an
    // `Authorization: <token>` header (raw, no Bearer prefix — V2.4.21) —
    // needed if the box has the server-side authentication toggle enabled
    // on opensensemap.org.
    char osm_access_token[CFG_TOKEN_MAX + 1];

    // openSenseMap STAGING (beta "new openSenseMap") — same Luftdaten POST as
    // `osm` above but to the staging ingest host upload.staging.opensensemap.org.
    // HTTPS-only. Independent box-id/token so a node can mirror to prod +
    // staging simultaneously during the beta. V2.5.26.
    tx_target_t osm_staging;    // url_http/url_https stay NULL (dynamic per-box URL)
    char osm_staging_box_id[CFG_OSM_BOX_MAX + 1];
    char osm_staging_token[CFG_TOKEN_MAX + 1];

    // aqi.eco — single HTTPS POST per cycle to api.aqi.eco/update/<token>.
    // Body is the standard Luftdaten payload prefixed with an esp8266id
    // field (legacy field name, accepts our esp32-N chip ID format).
    tx_target_t aqi;            // V2.5.5: url_http/url_https stay NULL (dynamic per-token URL)
    char aqi_token[CFG_TOKEN_MAX + 1];

    // GMCMap (gmcmap.com / GQ Electronics) — radiation-only GET upload, HTTP
    // only (gmcmap has no TLS). Skipped when tube_enabled is false. V2.5.1.
    tx_target_t gmc;
    char gmc_account_id[CFG_USER_NAME_MAX + 1];
    char gmc_geiger_id[CFG_USER_NAME_MAX + 1];

    // ThingSpeak — generic GET channel update keyed by the channel write API
    // key. field1=CPM, field2=µSv/h, field3/4=cpm5/cpm15 (rolling 5/15 min,
    // = CPM during ramp-up), +field5/6/7=T/H/P, each only if measured. HTTPS supported. V2.5.1.
    tx_target_t thingspeak;
    char thingspeak_api_key[CFG_TOKEN_MAX + 1];

    // ThingSpeak (Particulate Matter) — a SECOND, independent ThingSpeak
    // channel for the SPS30 dust node. Separate write key. NOT tube-gated;
    // skipped at runtime when pm_valid is false. field1..4 = PM1.0/PM2.5/
    // PM4.0/PM10, field5/6/7 = T/H/P, field8 = typical particle size (µm).
    // HTTPS supported. V2.5.4.
    tx_target_t thingspeak_pm;
    char thingspeak_pm_api_key[CFG_TOKEN_MAX + 1];

    // V2.5.18: INTERNAL-fragmentation auto-reboot floor (KB); 0 = disabled
    // (default). Evaluated once per cycle in tx_run, at the same quiescent
    // pre-upload moment the per-cycle heap line is logged — so the guard reads
    // the true resting floor it reports, not the inbound-/log transient that
    // misfired the old per-tick V2.5.14 guard. See tx_run()/tx_heap_guard().
    uint32_t heap_guard_floor_kb;

    // V2.5.33: consecutive below-floor cycles required before the guard reboots.
    // Default 10 — rides out the self-healing TLS/inbound-buffer transient dip.
    uint32_t heap_guard_confirm_cycles;
} tx_context_t;

/** @brief Create the worker task and queue. Call once at boot. */
void tx_setup(void);

/** @brief Enqueue one transmission cycle. Non-blocking; drops if the worker
 *         is still busy on the previous cycle.
 */
void tx_transmit(const tx_context_t *ctx);

/** @brief True when the TX queue is empty and no job is in-flight.
 *
 *  Used to defer FTP uploads so they don't share bandwidth and heap with
 *  an active TX cycle.
 */
bool tx_is_idle(void);

/** @brief Per-target upload statistics, surfaced on the status page.
 *
 *  Counters cover the lifetime of the boot. `attempted` counts every cycle
 *  the target was actually called (skipped-because-breaker-open cycles do
 *  NOT increment attempted — they're suppressed before send). `last_rc` is
 *  the HTTP status from the last send, or a negative code (-1 transport
 *  error, -2 WiFi down, TX_RC_SKIPPED, TX_RC_NO_ANSWER; see tx_rc.h). `last_at`
 *  is the unix-epoch timestamp of the last send attempt (0 = never sent).
 *  `breaker_open_cycles` is the number of TX cycles remaining until the
 *  circuit breaker re-closes (0 = closed / normal).
 */
typedef struct {
    int64_t  last_at;               // first: no padding (V2.8.27, 32 -> 24 bytes)
    uint32_t attempted;
    uint32_t succeeded;
    int      last_rc;
    int      breaker_open_cycles;
} tx_target_stats_t;

typedef enum {
    TX_TARGET_MADAVI = 0,
    TX_TARGET_SENSORC,
    TX_TARGET_RADMON,
    TX_TARGET_OSM,
    TX_TARGET_AQI,
    TX_TARGET_GMC,          // V2.5.1: gmcmap.com (radiation-only, HTTP)
    TX_TARGET_THINGSPEAK,   // V2.5.1: ThingSpeak channel update (radiation)
    TX_TARGET_THINGSPEAK_PM, // V2.5.4: ThingSpeak channel update (SPS30 PM)
    TX_TARGET_OSM_STAGING,  // V2.5.26: openSenseMap beta (upload.staging.opensensemap.org)
    TX_TARGET_COUNT
} tx_target_id_t;

/** @brief Short human-readable target name (never NULL). */
const char *tx_target_name(tx_target_id_t id);

/** @brief Read the per-target stats snapshot. Safe from any task —
 *         fields are 32-bit/64-bit aligned; reads are torn-tolerant.
 */
void tx_get_stats(tx_target_id_t id, tx_target_stats_t *out);

/** @brief Populate a tx_target_t for a built-in upload target.
 *
 *  V2.4.1 (C9): URL strings for Madavi / sensor.community / Radmon live
 *  inside transmission.c instead of being hardcoded at the main.c call
 *  site. Caller passes the per-cycle config flags; this fills the static
 *  URLs + `use_insecure = false` default. No-op (leaves `*out` zero-init)
 *  if `id` is one of TX_TARGET_OSM / TX_TARGET_AQI — those URLs are built
 *  dynamically from per-box / per-account tokens, see send_osm() /
 *  send_aqi() in transmission.c.
 */
void tx_target_configure(tx_target_t *out, tx_target_id_t id,
                         bool enabled, bool use_https);
