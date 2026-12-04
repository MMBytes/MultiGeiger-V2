/** @file
 *  @brief Implementation of `periodic_loop()`. See periodic.h for the
 *  full rationale and call-site documentation.
 *
 *  Extracted from `log_ftp.c::log_ftp_loop()` in V2.4.19 — the chores
 *  here are functionally unrelated to FTP and only co-habited that file
 *  for historical convenience. Behaviour is preserved exactly: same
 *  24h interval, same `tx_is_idle()` gate, same retry-on-busy semantics
 *  (no timestamp advance until the chore actually runs).
 */

#include "periodic.h"

#include "esp_log.h"

#include "psa/crypto.h"        // mbedtls_psa_crypto_free / psa_crypto_init

#include "log_ftp.h"           // log_ftp_note_psa_refreshed (resets FTP-side OOM counter)
#include "net_arp.h"           // net_arp_send_gratuitous
#include "transmission.h"      // tx_is_idle
#include "mqtt.h"              // mqtt_is_initialized / mqtt_stop (V2.4.31), mqtt_is_connecting (V2.8.41)
#include "mqtt_wait_rule.h"    // mqtt_wait_step (V2.8.41)
#include "main_status.h"       // main_ota_in_progress (V2.8.5)

static const char *TAG = "periodic";

// V2.5.18: the heap-guard auto-reboot lived here (V2.5.14 periodic_heap_guard)
// but sampled at ~1 Hz on the main task, so it caught the transient largest-
// free dip that any inbound HTTP connection causes — the monitor's own GET
// /log rebooted the Feather every ~4h. It now lives in transmission.c::
// tx_heap_guard(), evaluated once per TX cycle on the resting per-cycle heap
// snapshot. See transmission.c.

void periodic_loop(uint32_t now_ms) {
    // V2.3.23: scheduled PSA crypto refresh. Slow heap fragmentation
    // accumulates across hundreds of TLS handshakes (HTTPS + FTPS
    // combined) — observed in production V2.3.22 soak with min_free
    // dropping ~14 KB/h before stabilising. `mbedtls_psa_crypto_free()`
    // + `psa_crypto_init()` returns the entire PSA slot pool to empty,
    // giving the heap allocator a chance to recompact. Cost: ~20-50 ms
    // extra latency on the next TLS handshake (key material re-derived
    // on first use). Sensor / WiFi / HTTP server unaffected.
    //
    // Gating: `tx_is_idle()` ensures no HTTPS handshake is mid-flight
    // on the worker (CPU1) — calling `psa_crypto_free` during one
    // would corrupt its state. FTPS is structurally safe: this code
    // runs on the main task, and FTPS upload (`do_ftp_upload`) also
    // runs on the main task — they can't overlap because the main
    // task is single-threaded. If the worker is busy when we'd fire,
    // we just defer to the next tick (1 s) and eventually hit an idle
    // window between cycles (TX cycle is ~10 s active out of every
    // 150 s).
    //
    // 24h interval is comfortably below any conceivable fragmentation
    // accumulation rate; if min_free ever shows linear-not-stabilising
    // drop on overnight soaks, drop to 12 h or add a heap-threshold
    // trigger alongside this time-based one.
    //
    // V2.4.19: piggy-back a gratuitous ARP on the same 24h schedule —
    // safety-net for sensors that hold a single WiFi association for
    // days without reconnecting. The per-reconnect ARP in `main.c`
    // handles the common case; this one catches the never-reconnects
    // edge. See `[[reference_mqtt_one_way_loss_after_wifi_roam]]`.
    static uint32_t s_last_refresh_ms = 0;
    const uint32_t  REFRESH_INTERVAL_MS = 24UL * 60 * 60 * 1000;   // 24h

    if ((int32_t)(now_ms - s_last_refresh_ms) < (int32_t)REFRESH_INTERVAL_MS) {
        return;
    }
    if (!tx_is_idle()) {
        // TX worker busy — try again on next loop tick (1 s). No
        // timestamp update so we keep retrying until idle.
        return;
    }
    // V2.8.5 (review 2.6): never during an OTA upload. The upload runs on the
    // httpd task — over TLS on https_enable nodes, with its record keys in PSA
    // slots — and mbedtls_psa_crypto_free() is not safe against a concurrent
    // PSA user. Same deferral as the busy case: retry next tick; a successful
    // OTA reboots first anyway.
    if (main_ota_in_progress()) {
        return;
    }

    // V2.8.41: don't stop MQTT in the middle of a connect attempt. The stop
    // below (esp_mqtt_client_stop) waits without limit for the MQTT task,
    // which only notices it between steps, so a running attempt — normally up
    // to the 10 s network timeout per step, e.g. while the broker is
    // unreachable and the node's own 30 s retry is in an attempt — would block
    // this main task until it ended. Retry next tick instead, like the busy
    // cases above; capped at 25 s (normally at most two 10 s timeouts per
    // attempt: connect, then CONNACK) so a stuck flag cannot hold the refresh
    // off. Same rule as the FTP upload (mqtt_wait_rule.h): an interrupted
    // wait — e.g. the TX-busy return above held the refresh for a while —
    // starts afresh instead of finding its cap used up.
    static mqtt_wait_t s_mqtt_wait = {0};
    static bool        s_mqtt_held = false;   // last pass was a HOLD (log the cap once)
    if (mqtt_is_initialized()) {
        bool started = false;
        const mqtt_wait_result_t mw =
            mqtt_wait_step(&s_mqtt_wait, mqtt_is_connecting(), now_ms, 25000, &started);
        if (mw == MQTT_WAIT_HOLD) {
            if (started) ESP_LOGI(TAG, "PSA refresh: waiting for MQTT to finish connecting");
            s_mqtt_held = true;
            return;
        }
        if (mw == MQTT_WAIT_CAPPED && s_mqtt_held) {
            ESP_LOGW(TAG, "PSA refresh: MQTT still connecting after 25 s - refreshing anyway");
        }
    }
    s_mqtt_held = false;

    // V2.4.31: stop the persistent MQTT client BEFORE freeing PSA.
    //
    // The tx_is_idle() gate above only covers the *transient* HTTPS/FTPS
    // handshakes on the worker. The MQTT client (V2.4.2+) holds a
    // *persistent* TLS session whose AES-GCM record keys live in PSA key
    // slots — `mbedtls_psa_crypto_free()` invalidates them, so the next
    // MQTT TLS write (a keepalive ping, or the FTP-prep DISCONNECT) fails
    // `-0x0084` and the live connection breaks. Symptom before this fix
    // (diagnosed 2026-05-30 from three serial logs, esp32-5963724 +
    // 5965048): every 24h the refresh was immediately followed by
    // `mqtt_client: Error sending ping` / `DISCONNECTED`, then a ~4.5 s
    // blocking `mqtt_stop()`. See [[reference_mqtt_ha_integration]].
    //
    // Stopping MQTT first sends a clean DISCONNECT over still-valid crypto;
    // main.c's "STA has IP + clock sane → starting MQTT client" poll
    // re-inits it on the next tick (the same path FTP relies on). FTP-prep's
    // own `mqtt_is_initialized()` guard then sees it already down and skips
    // its stop, so it's a single clean bounce. Bonus: this actually releases
    // MQTT's PSA slots, so the free now empties the pool — previously the
    // live session held its slots across the refresh, partly defeating the
    // defrag this whole chore exists for.
    if (mqtt_is_initialized()) {
        ESP_LOGI(TAG, "PSA refresh: stopping MQTT first (its TLS keys live in PSA slots)");
        mqtt_stop();
    }

    ESP_LOGI(TAG, "PSA crypto subsystem refresh (24h scheduled)");
    mbedtls_psa_crypto_free();
    psa_status_t ps = psa_crypto_init();
    if (ps == PSA_SUCCESS) {
        ESP_LOGI(TAG, "psa_crypto_init: ok");
        // Reset the FTP-side consecutive-OOM streak counter — a healthy
        // 24h refresh "blesses" any in-flight stretch of post-OOM
        // recoveries. Implementation lives in log_ftp.c because the
        // counter does too.
        log_ftp_note_psa_refreshed();
    } else {
        ESP_LOGE(TAG, "psa_crypto_init failed: %d (PSA in unknown state)",
                 (int)ps);
    }

    net_arp_send_gratuitous();

    s_last_refresh_ms = now_ms;
}
