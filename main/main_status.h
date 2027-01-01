#pragma once

/** @file
 *  @brief Status snapshot exposed by main.c to the HTTP server + display.
 *
 *  Single getter replaces the 13 hand-extern'd `main_status_*` accessors
 *  that used to live as `extern uint32_t main_status_cycles(void); ...`
 *  prologues at the top of http_server.c and display.c. The reader gets a
 *  consistent snapshot of all fields in one call.
 *
 *  All fields are filled by `do_tx_cycle()` on the main task; this struct
 *  is the lock-respecting projection — `last_cycle_at` is the only i64
 *  and takes a brief spinlock for atomic 64-bit read on the 32-bit Xtensa
 *  cores (see B1 in version.h V2.4.1). Other scalars are word-aligned
 *  and torn-tolerant, so no lock is taken for them — the snapshot is not
 *  inter-field consistent (e.g. cpm could be from cycle N and env_t from
 *  cycle N+1) but each field individually is intact.
 */

#include <stdbool.h>
#include <stdint.h>

#include "esp_wifi_types_generic.h"   // wifi_ap_record_t (an unnamed struct: no forward declaration)

typedef struct {
    uint32_t cycles;          // total completed TX cycles since boot
    uint32_t last_dt_ms;      // wall-clock duration of the last cycle
    uint32_t last_cpm;        // GM counts-per-minute from the last cycle
    float    last_usvph;      // dose rate from the last cycle
    uint32_t last_hv_pulses;        // cumulative HV recharge pulses since boot
                                    //   (HA total_increasing semantic — MQTT publishes this raw)
    uint32_t last_hv_pulses_delta;  // V2.4.27: HV recharge pulses THIS cycle only.
                                    //   Matches the V1.x firmware's per-cycle semantic
                                    //   for the field named `hv_pulses` in
                                    //   sensor.community / Madavi / Radmon CSV
                                    //   archives. Status page and legacy HTTPS
                                    //   uploads use this; MQTT keeps cumulative.
    bool     last_hv_error;   // true if HV cap never reached full in last cycle
    bool     have_env;        // OR of have_env_{t,h,p} — kept for callers
                              //   that only care "is any env field valid"
                              //   (http_server.c / transmission.c). New
                              //   per-field callers (mqtt.c) use the three
                              //   below to avoid e.g. publishing a phantom
                              //   0 hPa pressure on SHT45-only setups.
    bool     have_env_t;      // V2.4.12
    bool     have_env_h;      // V2.4.12
    bool     have_env_p;      // V2.4.12
    float    env_t;
    float    env_h;
    float    env_p;
    int64_t  last_cycle_at;   // unix epoch when the last cycle finished (0 = never)
    uint32_t last_cycle_ms;   // monotonic uptime ms at last cycle (0 = never)
    uint32_t reconnects;      // WiFi STA reconnect count since boot
    uint32_t i2c_errors;      // V2.4.28: cumulative I²C sensor read failures
    bool     pcnt_filtering;  // V2.5.16: last_cpm is PCNT width-filtered
    uint32_t last_cpm_raw;    // V2.5.16: pre-filter CPM (== last_cpm when off)
    uint32_t pcnt_filter_width_ns;  // V2.5.16: active filter width (0 = off)
} main_status_t;

/** @brief Snapshot the cached last-cycle state into `out`.
 *
 *  Always populates every field. Cheap — a memcpy-style copy with one
 *  brief spinlock around the int64_t read. Safe to call from any task.
 */
void main_status_snapshot(main_status_t *out);

/** @brief Request a deferred reboot from any task.
 *
 *  V2.4.1 (A9): replaces the pre-V2.4.1 polled flag exposed by
 *  http_server.c. Sets a persistent flag AND wakes the main loop via an
 *  event-group bit so the restart fires within ms instead of up to 1 s.
 *  The actual `esp_restart()` is still deferred until `tx_is_idle()`
 *  returns true — see the main loop for the policy.
 *
 *  Idempotent: calling twice has the same effect as once. Once set, the
 *  flag cannot be cleared (the only way out is the reboot).
 */
void main_request_restart(void);

/** @brief Sticky "stop re-arming MQTT and syslog clients" flag.
 *
 *  V2.4.17: the V2.4.13 OTA teardown path calls `mqtt_stop()` /
 *  `syslog_stop()` before the OTA receive loop to free heap. Without
 *  this flag the main-loop poll re-inits both within ~1 s — undoing
 *  the teardown during the bulk of the OTA write. Observed 2026-05-19:
 *  esp32-176432 V2.4.16 → V2.4.16 OTA logged `mqtt: CONNECTED` ~6 s
 *  after `mqtt: stop`, while the OTA recv loop was still running.
 *
 *  Setting this flag tells the main-loop poll to skip re-init for both
 *  MQTT and syslog until reboot. On successful OTA the device reboots
 *  immediately, so services come back fresh on the new firmware. On
 *  failed OTA the user must manually `/reboot` to restore them —
 *  matching `log_ftp_pause()`'s already-sticky semantics.
 *
 *  Deliberately NOT called by V2.4.14's FTPS teardown — that path
 *  wants MQTT to auto-restart between FTPS uploads so per-cycle
 *  publishes resume.
 *
 *  Since V2.5.28 the teardown no longer calls `syslog_stop()` (syslog
 *  stays up so the OTA trace reaches the server); the flag still keeps
 *  a not-yet-started syslog client from being initialised. V2.8.38: the
 *  OTA handler sets it already before its wait for the upload round / FTP
 *  log upload (right after the firmware-confirm check), so an FTP upload
 *  that stopped MQTT and ends during that wait cannot have MQTT re-started
 *  into the teardown. No return path lies between that call and the
 *  teardown, so the end states above are unchanged. V2.8.39: mqtt_init()
 *  reads it again under its state mutex just before creating the client,
 *  so an init the poll had already started cannot finish after the
 *  teardown's mqtt_stop() (which takes the same mutex).
 *
 *  Idempotent. Once set, cannot be cleared (only path out is reboot).
 */
void main_suspend_services(void);

/** @brief Read the V2.4.17 services-suspended flag. */
bool main_services_suspended(void);

/** @brief V2.4.24: mark the start of an OTA receive-and-write window.
 *
 *  Called by `/update`'s POST handler immediately after auth/CSRF pass,
 *  cleared by `main_ota_end()` when the update failed. While the flag is set,
 *  the main loop's scheduled TX cycle is skipped — frees the WiFi link
 *  for the OTA upload, which is otherwise sharing airtime with
 *  Madavi / sensor.community / Radmon HTTPS POSTs every 2 minutes.
 *
 *  Unlike `main_suspend_services` this flag is NOT sticky — it's
 *  explicitly cleared on every failure path of update_post. A failed OTA
 *  leaves the sensor functional; TX resumes immediately on the next
 *  main-loop tick after the OTA gives up. After a successful one it stays
 *  set until the reboot (V2.8.51).
 *
 *  Discovered as a cause of slow / failing OTAs on marginal WiFi after
 *  the 2026-05-22 failed-update log review on a V2.4.22 FeatherS3-D —
 *  CYCLE #220 + #221 (and their Madavi/SC/Radmon TLS handshakes) both
 *  fired during the OTA recv-retry window. Not the root cause of that
 *  particular failure (client-side WiFi flake was), but strict
 *  improvement for every OTA on every device.
 *
 *  V2.8.35: the TX worker reads it too and drops a round that was queued
 *  after the OTA began (the main loop checks only before do_tx_cycle()).
 *  Seq-cst atomic, so the OTA prep's "set flag, then wait for tx_is_idle()"
 *  and the worker's "mark busy, then read flag" can't both miss each other.
 *  V2.8.38: log_ftp_loop() reads it the same way (publish s_ftps_busy, then
 *  read the flag), and the OTA prep also waits while log_ftp_is_busy().
 *  V2.8.51: so does the LoRaWAN worker (exchange_begin() in lorawan.cpp,
 *  lorawan_wait_quiet()).
 */
void main_ota_begin(void);

/** @brief Pair with `main_ota_begin()` — clears the OTA-in-progress flag.
 *  Call it on every failure path of the OTA POST handler, not after a
 *  successful update: the reboot follows, and nothing new should start. */
void main_ota_end(void);

/** @brief Read the V2.4.24 OTA-in-progress flag. */
bool main_ota_in_progress(void);

/** @brief Read the record (RSSI, BSSID, channel, ...) of the connected AP.
 *
 *  Use it instead of a bare esp_wifi_sta_get_ap_info(): the driver logs a
 *  warning on every such call while not associated. Safe from any task.
 *  @param ap  receives the record; use it only if the call returns true
 *  @return    true while the WiFi station is associated with an AP
 */
bool main_sta_ap_info(wifi_ap_record_t *ap);

/** @brief main_sta_ap_info() without the record: the "is WiFi up" test.
 *
 *  Says nothing about an IP address. Cheap enough to poll.
 */
bool main_wifi_up(void);

/** @brief True if the given upload target is enabled in /config.
 *
 *  @param target_id  A tx_target_id_t value. Covers MADAVI, SENSORC, RADMON,
 *                    OSM, OSM_STAGING and AQI only; every other id (GMC,
 *                    THINGSPEAK, THINGSPEAK_PM, unknown) returns false.
 *
 *  Used by the display backends to hide disabled rows on the Uploads page
 *  (and skip the page when none is enabled). V2.8.31: declared here instead
 *  of four hand-written externs in display.c / display_serlcd.c /
 *  display_tft.c, so a signature change fails the build.
 */
bool main_target_enabled(int target_id);
