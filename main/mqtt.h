#pragma once

/** @file
 *  @brief MQTT 3.1.1 publish-only client (V2.4.2).
 *
 *  Lifecycle: `mqtt_init()` at boot, `mqtt_publish_state()` once per TX
 *  cycle from main.c. Internally wraps Espressif's `esp-mqtt` client.
 *
 *  Topic layout (all under `<prefix>/<chip-id>/`):
 *    - `state`         — single JSON object with every present sensor's
 *                        readings, published QoS 0, retain=false each cycle
 *    - `availability`  — "online" on connect, LWT "offline" on disconnect;
 *                        retained so HA shows the sensor as unavailable
 *                        immediately when the device drops
 *
 *  HA Discovery topics (`homeassistant/sensor/...`) land in V2.4.3 (Phase 2),
 *  gated by the `mqtt_ha_discovery` config flag.
 *
 *  Connection model: synchronous-init, async background-task.
 *    - `mqtt_init()` returns immediately. If the broker / WiFi isn't up yet
 *      the underlying esp-mqtt client retries with exponential backoff.
 *    - `mqtt_publish_state()` is non-blocking — drops the publish silently
 *      (with a debug log) if the broker isn't currently connected. The
 *      next cycle will publish a fresh sample, so missing one cycle is fine.
 *    - LWT is registered on every (re)connect so even an abrupt power loss
 *      flips the availability topic to "offline" within `keepalive`*1.5 s.
 *
 *  Disabled-by-default. `mqtt_init()` is a no-op when:
 *    - `cfg->mqtt_enable` is false, OR
 *    - `cfg->mqtt_broker[0]` is empty (defensive — don't DNS-bomb the LAN
 *      with empty-host lookups if the user enabled before configuring)
 */

#include <stdbool.h>
#include <stdint.h>
#include "config.h"
#include "main_status.h"
#include "pm_sensor.h"
#include "noise_sensor.h"

/** @brief Wire up the MQTT client. Safe to call once at boot.
 *
 *  Reads the broker / port / creds from `cfg`. Caches `chip_id` for use in
 *  topic builds (caller-owned pointer; must outlive the client — passing
 *  main.c's `g_chip_id` static buffer satisfies this).
 *
 *  If MQTT is disabled or no broker is configured, returns immediately with
 *  no allocations. Otherwise creates the esp-mqtt client and starts the
 *  background connect task; logging shows progress.
 *
 *  V2.4.13: idempotent — safe to call after `mqtt_stop()` to re-init. Calls
 *  after a successful first init (without an intervening stop) are no-ops.
 */
void mqtt_init(const config_t *cfg, const char *chip_id);

/** @brief Tear down the MQTT client and free its TLS session state.
 *
 *  V2.4.13: called by the OTA path before the receive-write loop to reclaim
 *  ~18-25 KB of heap on the Heltec V2 (4MB), which otherwise runs at
 *  min_free ~13 KB with MQTT TLS + esp_crt_bundle resident — not enough
 *  headroom for esp_ota_write's scratch buffers (caused OTA OOM observed
 *  2026-05-19 on esp32-176432). Idempotent; safe to call when MQTT was
 *  never started or already stopped.
 *
 *  After this call, `mqtt_is_initialized()` returns false, so main.c's
 *  poll loop re-inits MQTT on the next tick — UNLESS the OTA path has set
 *  main_suspend_services(), which it does before calling this. On a
 *  successful OTA the device reboots; on a failed one MQTT stays off until
 *  a reboot or a successful retry (the OTA error response says so).
 *  Waits up to 1.5 s for queued messages to go out (V2.8.51).
 */
void mqtt_stop(void);

/** @brief True if `mqtt_init()` has been called and not subsequently stopped.
 *
 *  V2.4.13: replaces the `mqtt_started` static flag previously held in
 *  main.c — that flag couldn't see external `mqtt_stop()` calls, so after
 *  the OTA teardown the main-loop re-init poll would never re-arm.
 *  Returns true whether the init actually created a client or was a no-op
 *  (disabled / empty broker) — semantics match the old main.c flag.
 */
bool mqtt_is_initialized(void);

/** @brief True while a connect attempt is running in the MQTT task (V2.8.41).
 *
 *  From the start or kick request (set on the main task before
 *  esp_mqtt_client_start() / esp_mqtt_client_reconnect(), and again on
 *  MQTT_EVENT_BEFORE_CONNECT) until the end of MQTT_EVENT_CONNECTED (incl.
 *  the "online" and Home Assistant setup publishes) or MQTT_EVENT_DISCONNECTED;
 *  false after mqtt_stop(). esp_mqtt_client_stop() blocks its caller until a
 *  running attempt ends (normally up to the 10 s network timeout per step, two
 *  steps, e.g. with an unreachable broker), so main-task callers of
 *  mqtt_stop() — the FTP log upload and the 24 h PSA refresh — wait while this
 *  is true (capped, mqtt_wait_rule.h). Every attempt is started on the main
 *  task, so for those callers no attempt can begin between this check and
 *  the stop. Kept by event deliveries, which esp-mqtt can drop when memory
 *  is short; the retry (mqtt_retry_poll) therefore does not rely on it.
 *  Safe from any task (one seq-cst load). */
bool mqtt_is_connecting(void);

/** @brief Why the last mqtt_init() refused to start a client, or NULL.
 *
 *  V2.8.5: set when the stored configuration cannot be used safely —
 *  today only "TLS Mode B with no CA certificate", which used to fall back
 *  to an unverified connection. The string is HTML-safe (it may contain
 *  entities) and static; /status shows it in the MQTT block.
 */
const char *mqtt_config_error(void);

/** @brief Publish one snapshot of sensor state to `<prefix>/<chip>/state`.
 *
 *  Called from `do_tx_cycle()` in main.c before `tx_transmit()`. Builds a
 *  JSON object inline from the supplied sensor samples + main_status. No-op
 *  if MQTT is disabled or the broker isn't currently connected.
 *
 *  Caller passes the same per-cycle samples it already built for tx_transmit
 *  so we don't re-read I²C sensors here.
 */
void mqtt_publish_state(const main_status_t *st,
                        bool pm_valid, const pm_sample_t *pm,
                        bool noise_valid, const noise_sample_t *noise,
                        bool nox_valid, int32_t nox_index);

/** @brief True if the client is currently connected to the broker.
 *
 *  For the /status page row added in V2.4.4 (Phase 3). Safe from any task.
 *  Returns false when MQTT is disabled.
 */
bool mqtt_is_connected(void);

/** @brief Cumulative count of successful publishes since boot.
 *
 *  For the /status page. Increments only when esp-mqtt confirmed the publish
 *  was queued (publishes dropped because broker disconnected don't count).
 */
uint32_t mqtt_publish_count(void);

/** @brief Force an immediate MQTT reconnect attempt (V2.4.30).
 *
 *  Call from the WiFi GOT_IP handler so a re-association reconnects MQTT at
 *  once rather than waiting for the next 30 s retry (V2.8.41:
 *  mqtt_retry_poll; esp-mqtt's own auto-reconnect is off). No-op without a
 *  client (first boot, before mqtt_init); esp-mqtt refuses it while
 *  connected or mid attempt. Safe from any task.
 */
void mqtt_kick_reconnect(void);

/** @brief Retry a dropped / failed MQTT connection every 30 s (V2.8.41).
 *
 *  esp-mqtt's own auto-reconnect is off (its WAIT_RECONNECT sleep made every
 *  mqtt_stop() while the broker was unreachable block for up to 15 s), so the
 *  main loop drives the retry: call this on every pass when MQTT may connect
 *  (WiFi up, services not suspended, no FTP upload imminent, and on
 *  PSRAM-less boards the TX worker idle). Kicks the client at most once per
 *  30 s, and not within 30 s of the last failed attempt or dropped session.
 *  Does not rely on the connected / connecting flags (an event lost when
 *  memory is short must not stop the retry): esp-mqtt itself refuses the
 *  kick unless the client is idle between attempts. No-op without a client.
 *  Main task only.
 *  @param now_ms  uptime in ms (unsigned difference; a reference up to 60 s
 *                 ahead reads as "not yet", see mqtt_retry_due()). */
void mqtt_retry_poll(uint32_t now_ms);

/** @brief Apply MQTT-discovery-affecting config changes live (V2.5.3).
 *
 *  Called from /config Save (the no-reboot path). Re-syncs the cached upload-
 *  target enable flags + the HA-discovery / tube-enabled gates, then
 *  republishes HA discovery — so a target enabled via plain "Save" shows its
 *  HA entities (and starts emitting its rich-state stats) without a reboot.
 *  The TX upload path itself already picks up `g_cfg` live each cycle.
 *
 *  Enable-case only: a target just DISABLED keeps its (stale) HA entity until
 *  a reconnect/reboot — removing it would need a retained-empty discovery
 *  delete. No-op if MQTT isn't currently connected. Safe from the httpd task.
 */
void mqtt_apply_config(const config_t *cfg);
