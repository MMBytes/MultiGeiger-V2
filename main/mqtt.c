/** @file
 *  @brief MQTT 3.1.1 publish-only client implementation (V2.4.2 Phase 1).
 *
 *  Wraps Espressif's `esp-mqtt` (component name `mqtt`, header
 *  `mqtt_client.h`). We use the simple synchronous-init / async-event
 *  flow: `esp_mqtt_client_init` + `esp_mqtt_client_start` once at boot,
 *  then a single ESP_EVENT_ANY_ID handler updates the connected flag and
 *  publishes the "online" availability message on each (re)connect.
 *
 *  Per `mqtt.h` the contract is non-blocking publish — if the broker
 *  isn't currently connected, we silently drop the message (with a debug
 *  log) rather than block the main task waiting for reconnect. Next TX
 *  cycle (~150 s later) tries again with a fresh sample. While connected
 *  the message is queued and the MQTT task sends it (V2.8.51).
 *
 *  Why no cJSON: the state payload is hand-rolled snprintf because the
 *  whole project deliberately avoids cJSON to keep flash use down — see
 *  CHANGELOG.md V2.3.x history for the pattern. The payload is small
 *  enough (~400 bytes max) that the manual approach is readable.
 */

#include "mqtt.h"

#include <inttypes.h>
#include <stdio.h>

#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi_types_generic.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mqtt_client.h"

#include "als.h"
#include "hal.h"              // V2.8.31: HAL_MQTT_RICH_STATE (an #if on an undefined macro is silently 0)
#if HAL_MQTT_RICH_STATE   // only the rich state topics use these (off on the PSRAM-less board)
#include <string.h>
#include <time.h>
#include "history.h"
#include "log_ftp.h"
#include "transmission.h"
#endif
#include "main_status.h"       // V2.8.39: main_services_suspended() re-checked in mqtt_init() (all boards)
#include "mqtt_wait_rule.h"     // V2.8.41: mqtt_retry_due()
#include "mqtt_discovery.h"
#include "sysinfo.h"
#include "veml7700.h"
#include "fuel_gauge.h"        // V2.6.6: MAX17048 battery fuel gauge (FeatherS3-D)
#include "task_prio.h"         // V2.8.34: TASK_PRIO_MQTT
#include "version.h"

static const char *TAG = "mqtt";

// Longest wait in mqtt_stop() for queued messages to go out. The MQTT task
// looks at its queue at least once a second (esp-mqtt's
// MQTT_POLL_READ_TIMEOUT_MS), plus some time for the write itself.
#define MQTT_STOP_FLUSH_MS 1500

// --- Module state -----------------------------------------------------------
//
// Singleton — we only ever connect to one broker per device. Holding the
// client handle here keeps mqtt.h's surface narrow (no opaque-pointer
// dance for callers).
static esp_mqtt_client_handle_t s_client = NULL;
static const char *s_chip_id  = NULL;      // pointer borrowed from main.c
static volatile bool s_connected = false;
// V2.8.41: a connect attempt is running in the MQTT task — set on
// MQTT_EVENT_BEFORE_CONNECT (esp-mqtt dispatches it right before the blocking
// esp_transport_connect() + esp_mqtt_connect(), each up to the 10 s network
// timeout) and also set by the main task right before it starts an attempt
// (mqtt_init before esp_mqtt_client_start, kick_locked before
// esp_mqtt_client_reconnect); cleared at the end of MQTT_EVENT_CONNECTED
// (after the "online" and Home Assistant setup publishes), on
// MQTT_EVENT_DISCONNECTED (every failed attempt ends in
// esp_mqtt_abort_connection(), which sends it — except a transport
// allocation failure, which ends the MQTT task without an event; the next
// mqtt_stop() clears the flag then) and in mqtt_stop() (main or
// httpd task). esp_mqtt_client_stop() waits without limit for the MQTT task,
// which only notices the stop between steps, so a stop during an attempt
// blocks its caller until the attempt ends. log_ftp_loop() and periodic.c's
// PSA refresh read this to wait instead (mqtt_wait_rule.h). Written from
// several tasks, read on the main task: seq-cst atomic.
static bool s_connecting = false;
// V2.8.41: uptime (ms) when the last connect attempt ended without a session
// or the session dropped (MQTT_EVENT_DISCONNECTED), for mqtt_retry_poll()'s
// 30 s cadence. Written by the DISCONNECTED handler — normally in the MQTT
// task, but in whichever task's esp-mqtt call hit the error — read on the
// main task (u32 atomic).
static uint32_t s_last_attempt_end_ms = 0;
// V2.8.41: uptime (ms) of mqtt_retry_poll()'s last kick (rate limit). Main task only.
static uint32_t s_last_kick_ms = 0;
#define MQTT_RETRY_INTERVAL_MS  30000   // V2.8.41: was reconnect_timeout_ms (V2.4.30)
static volatile uint32_t s_publish_count = 0;
static bool s_ha_discovery_enabled = false;   // V2.4.3: cached cfg->mqtt_ha_discovery

// V2.4.26: cached upload-target enables so the rich-state JSON only emits
// per-target stat blocks for targets actually configured. Captured at init
// (and again on /config Save → mqtt_init re-entry path) so the publish hot
// path doesn't need to reach into the global cfg.
#if HAL_MQTT_RICH_STATE
static bool s_send_madavi  = false;
static bool s_send_sensorc = false;
static bool s_send_radmon  = false;
static bool s_send_osm     = false;
static bool s_send_aqi     = false;
static bool s_send_gmc        = false;
static bool s_send_thingspeak = false;
static bool s_send_thingspeak_pm = false;
static bool s_ftp_enabled  = false;
#endif

// Future-V2.4.23: serialises s_client lifecycle against publish_state.
//
// The race: mqtt_publish_state() reads s_client, checks non-NULL + connected,
// then calls esp_mqtt_client_enqueue(s_client, ...). If mqtt_stop() runs on
// another task (httpd, during OTA teardown) between the check and the use,
// it calls esp_mqtt_client_destroy(s_client) and sets s_client=NULL — the
// publish then dereferences a destroyed handle (use-after-free). In practice
// the window is microseconds and the OTA teardown path is rare, so the race
// has never been observed — but it's not strictly synchronised.
//
// Fix: a single mutex serialises {init, stop, publish_state}. Created lazily
// in mqtt_init() — applog_init runs before mqtt_init in app_main so there's
// no ordering concern with our other early-boot mutexes. We do NOT take this
// mutex in mqtt_is_initialized / mqtt_is_connected / mqtt_publish_count
// because those are single-word reads, torn-tolerant on 32-bit Xtensa.
static SemaphoreHandle_t s_state_mux = NULL;
// V2.4.13: sticky "init was called" flag, independent of s_client. Survives
// the disabled-by-config no-op return so main.c's poll doesn't re-call init.
// Cleared by mqtt_stop() so the poll re-arms after the OTA teardown.
static bool s_initialized = false;

// V2.8.5: why the last mqtt_init() deliberately did not start a client, or
// NULL. Read by the /status MQTT block (httpd task); written only by
// mqtt_init() on the main task. A pointer to a string literal, so a reader
// sees either the old or the new value, never a torn one.
static const char *volatile s_cfg_error = NULL;

// Topic scratch — built once at init from prefix + chip_id, reused for
// every publish to avoid repeated snprintf cost in the hot path. Sized
// generously: prefix up to 31 + chip-id up to 19 + "/availability" = 13
// + NUL → 64 bytes is plenty.
#define TOPIC_BUF_SZ  96
static char s_topic_state[TOPIC_BUF_SZ];
static char s_topic_avail[TOPIC_BUF_SZ];

// --- Event handler ----------------------------------------------------------
//
// esp-mqtt callbacks normally run on its dedicated mqtt task (a
// DISCONNECTED for a failed write runs in whichever task's esp-mqtt call hit
// the error) — we keep work brief (set flag, single publish). No locking
// needed: s_connected is a single-byte bool, torn-tolerant on Xtensa; the
// V2.8.41 values (s_connecting, s_last_attempt_end_ms) are atomics.
static void on_mqtt_event(void *arg, esp_event_base_t base,
                          int32_t id, void *data) {
    (void)arg; (void)base;
    esp_mqtt_event_handle_t e = (esp_mqtt_event_handle_t)data;
    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_BEFORE_CONNECT:
        __atomic_store_n(&s_connecting, true, __ATOMIC_SEQ_CST);   // V2.8.41
        // V2.8.41: an attempt is starting, so there is no session now —
        // whatever s_connected says (it can be stale after a lost
        // DISCONNECTED event). Cleared here, in the MQTT task, because this
        // handler is sequenced before this attempt's CONNECTED; clearing it
        // on the main task after an accepted kick could overwrite CONNECTED's
        // "true" if the main task were pre-empted for a whole connect.
        s_connected = false;
        break;
    case MQTT_EVENT_CONNECTED:
        s_connected = true;
        ESP_LOGI(TAG, "CONNECTED to broker");
        // Flip availability to "online" (retained — HA shows the device
        // as available immediately, even before the first state publish).
        // Retain matters here: the LWT we registered is "offline" retained,
        // so a fresh subscriber connecting between our connect and our
        // first state publish would otherwise see the stale "offline".
        esp_mqtt_client_publish(s_client, s_topic_avail,
                                "online", 0, /*qos*/ 1, /*retain*/ 1);
        // V2.4.3: republish HA Discovery config payloads on every
        // (re)connect. They're retained on the broker so HA will pick them
        // up even if it joins later, AND so a wiped broker or broker
        // restart doesn't leave us in a state where HA never sees our
        // entities. Cheap — broker just overwrites identical retained
        // payloads at zero observable cost.
        if (s_ha_discovery_enabled) {
            mqtt_discovery_publish_all(s_client, s_chip_id, s_topic_state, s_topic_avail);
            // V2.8.28: this handler runs IN the MQTT task, and the discovery
            // payloads (768-B buffer) sit on its stack. mqtt.c sets no
            // task.stack_size, so esp-mqtt's default MQTT_TASK_STACK (6*1024,
            // its private lib/include/mqtt_config.h) applies. The figure is the
            // task's lifetime low-water mark: the task survives reconnects, so
            // it includes every earlier publish and the TLS handshake.
            ESP_LOGI(TAG, "MQTT task stack after the Home Assistant setup messages: "
                          "%u of 6144 bytes never used",
                     (unsigned)(uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t)));
        }
        // V2.8.41: the attempt ends here, after the setup publishes above.
        __atomic_store_n(&s_connecting, false, __ATOMIC_SEQ_CST);
        break;
    case MQTT_EVENT_DISCONNECTED:
        s_connected = false;
        __atomic_store_n(&s_last_attempt_end_ms, (uint32_t)(esp_timer_get_time() / 1000),
                         __ATOMIC_SEQ_CST);                              // V2.8.41
        __atomic_store_n(&s_connecting, false, __ATOMIC_SEQ_CST);   // V2.8.41
        ESP_LOGW(TAG, "DISCONNECTED");
        break;
    case MQTT_EVENT_ERROR:
        // esp-mqtt fills in `error_handle` with detail. We don't try to
        // decode every transport error — just log enough to diagnose
        // misconfig (wrong broker, bad creds) from /log.
        if (e && e->error_handle) {
            ESP_LOGW(TAG, "ERROR: type=%d connect_return=%d "
                          "esp_tls_last=0x%x esp_transport_sock_errno=%d",
                     e->error_handle->error_type,
                     e->error_handle->connect_return_code,
                     e->error_handle->esp_tls_last_esp_err,
                     e->error_handle->esp_transport_sock_errno);
        } else {
            ESP_LOGW(TAG, "ERROR: (no detail)");
        }
        break;
    default:
        // PUBLISHED / SUBSCRIBED / DATA — not interesting for a publish-only
        // client. Avoid log spam by ignoring. (BEFORE_CONNECT is handled
        // above since V2.8.41.)
        break;
    }
}

// V2.5.3: refresh the config-derived gates the publish/discovery hot paths
// read — HA-discovery enable, the tube-enabled predicate, and (rich boards)
// the per-target upload-enable flags. Shared by mqtt_init() and
// mqtt_apply_config() so adding an upload target only touches ONE place.
// Deliberately does NOT touch s_chip_id / the topic strings (init-level —
// a broker/prefix change is reboot-required, not live-tunable).
static void mqtt_cache_cfg_gates(const config_t *cfg) {
    s_ha_discovery_enabled = cfg->mqtt_ha_discovery;
    mqtt_discovery_set_tube_enabled(cfg->tube_enabled);
#if HAL_MQTT_RICH_STATE
    s_send_madavi     = cfg->send_madavi;
    s_send_sensorc    = cfg->send_sensorc;
    s_send_radmon     = cfg->send_radmon;
    s_send_osm        = cfg->send_osm;
    s_send_aqi        = cfg->send_aqi;
    s_send_gmc        = cfg->send_gmc;
    s_send_thingspeak = cfg->send_thingspeak;
    s_send_thingspeak_pm = cfg->send_thingspeak_pm;
    s_ftp_enabled     = cfg->ftp_enabled;
    mqtt_discovery_set_upload_flags(s_send_madavi, s_send_sensorc, s_send_radmon,
                                    s_send_osm, s_send_aqi, s_send_gmc,
                                    s_send_thingspeak, s_send_thingspeak_pm,
                                    s_ftp_enabled);
#endif
}

// --- Public API -------------------------------------------------------------

// V2.5.3: apply MQTT-discovery-affecting config changes live, from /config
// Save (no-reboot path). The TX path already picks up g_cfg each cycle, so a
// newly-enabled upload target starts uploading immediately — but the rich-
// state JSON gating and the HA-discovery entity-presence predicates read
// CACHED enable flags that were previously only refreshed inside mqtt_init().
// Re-sync those caches and republish discovery so the new target's entities
// appear at once, no reboot. Enable-case only: a target just DISABLED keeps
// its (now-stale) HA entity until a reconnect/reboot — removing it would need
// a retained-empty delete to the config topic (out of scope here). No-op when
// MQTT isn't connected.
void mqtt_apply_config(const config_t *cfg) {
    if (!cfg) return;
    mqtt_cache_cfg_gates(cfg);
    // Republish under the state mutex — same TOCTOU guard against the OTA
    // teardown's mqtt_stop() that mqtt_publish_state() uses.
    if (s_state_mux) xSemaphoreTake(s_state_mux, portMAX_DELAY);
    if (s_client && s_connected && s_ha_discovery_enabled) {
        mqtt_discovery_publish_all(s_client, s_chip_id, s_topic_state, s_topic_avail);
        ESP_LOGI(TAG, "config applied live — HA discovery republished");
    }
    if (s_state_mux) xSemaphoreGive(s_state_mux);
}

void mqtt_init(const config_t *cfg, const char *chip_id) {
    // Lazy mutex creation. Runs once on first mqtt_init (cold boot)
    // or after a deliberate mqtt_stop (re-init never destroys the mux).
    if (!s_state_mux) {
        s_state_mux = xSemaphoreCreateMutex();
        if (!s_state_mux) {
            ESP_LOGE(TAG, "xSemaphoreCreateMutex failed — TOCTOU race not guarded");
            // Fall through — pre-mux behaviour is what we had before;
            // failing init entirely would be worse than carrying on.
        }
    }
    if (s_client) {
        ESP_LOGW(TAG, "init called twice — ignoring");
        return;
    }
    // V2.4.13: set the sticky flag FIRST so disabled-by-config branches
    // below still register as "initialized" — keeps main.c's poll from
    // calling init in a loop when MQTT is intentionally off.
    s_initialized = true;
    s_cfg_error   = NULL;
    if (!cfg->mqtt_enable) {
        ESP_LOGI(TAG, "disabled (mqtt_enable=false)");
        return;
    }
    if (cfg->mqtt_broker[0] == 0) {
        ESP_LOGI(TAG, "disabled (broker empty)");
        return;
    }

    s_chip_id = chip_id;
    // V2.5.3: cache the config-derived publish/discovery gates (HA-discovery
    // enable, tube-enabled predicate, rich-state upload flags). Shared with
    // mqtt_apply_config() so a /config Save can refresh them live.
    mqtt_cache_cfg_gates(cfg);

    // Pre-build the per-device topic strings so the publish path doesn't
    // re-snprintf every cycle. snprintf return ignored — the buffers are
    // sized for the documented field maxes (CFG_MQTT_PFX_MAX=31 +
    // chip-id 19 + suffix), can't overflow. V2.8.31: built ONCE from the
    // prefix as of init and also handed to HA discovery, so discovery and
    // the publishes cannot disagree after a prefix Save without restart.
    snprintf(s_topic_state, sizeof(s_topic_state),
             "%s/%s/state", cfg->mqtt_topic_prefix, s_chip_id);
    snprintf(s_topic_avail, sizeof(s_topic_avail),
             "%s/%s/availability", cfg->mqtt_topic_prefix, s_chip_id);

    // Build the broker URI. esp-mqtt accepts "mqtt://host:port" for plain
    // TCP and "mqtts://host:port" for TLS — the scheme alone selects the
    // transport. V2.4.6 adds the TLS path with three configurable trust modes
    // (see config_fields.def for the enum).
    const bool tls = cfg->mqtt_tls_enable;
    char uri[16 + CFG_MQTT_HOST_MAX + 1 + 6];   // "mqtts://" + host + ":" + port
    snprintf(uri, sizeof(uri), "%s%s:%" PRIu32,
             tls ? "mqtts://" : "mqtt://",
             cfg->mqtt_broker, cfg->mqtt_port);

    esp_mqtt_client_config_t mc = { 0 };
    mc.broker.address.uri               = uri;
    mc.session.keepalive                = 60;       // seconds
    mc.session.disable_clean_session    = false;    // start fresh each session
    // V2.4.30: slow esp-mqtt's blind auto-reconnect from the 10 s default to
    // 30 s. During a WiFi outage (router reboot) the client otherwise fires a
    // fresh TCP+TLS connect every ~10-15 s — each fails fast with
    // ENETUNREACH but still builds/tears an esp-tls context, churning heap
    // (negligible on PSRAM boards, real fragmentation pressure on the Heltec
    // V2's tight heap — see [[reference_heltec_v2_heap_oom_and_ota_teardown]]).
    // Recovery latency is NOT affected: mqtt_kick_reconnect() forces an
    // immediate reconnect from main.c's GOT_IP handler the instant STA
    // re-associates, so this slower timer only governs the broker-down-but-
    // WiFi-up case (e.g. broker host reboot), where 30 s is fine.
    // V2.8.41: the 30 s cadence now lives in mqtt_retry_poll() (main loop),
    // with esp-mqtt's own auto-reconnect switched off. Reason: between
    // attempts esp-mqtt's task sleeps reconnect_timeout_ms / 2 per wake-up
    // (mqtt_client.c, MQTT_STATE_WAIT_RECONNECT), and esp_mqtt_client_stop()
    // does not wake it — so with 30000 every mqtt_stop() while the broker was
    // unreachable blocked its caller (the main task, for the FTP upload and
    // the PSA refresh) for up to 15 s (bench 2026-12-04: 3-14 s). With auto-
    // reconnect off that sleep only leaves WAIT_RECONNECT on RECONNECT_BIT
    // (esp_mqtt_client_reconnect()), so a short value costs an idle wake-up,
    // not a connect attempt, and bounds a stop there to ~0.25 s. Every attempt
    // now starts on the main task (mqtt_init, mqtt_kick_reconnect,
    // mqtt_retry_poll), so the s_connecting flag is stored before
    // esp_mqtt_client_start() / before RECONNECT_BIT is set, i.e. before the
    // MQTT task can begin the attempt on either core. Remaining races with
    // the event handler are microseconds wide: a flag stuck at true is
    // bounded by the 25 s caps; a flag read as false just as an attempt
    // begins would let one stop wait for the rest of that attempt.
    // V2.8.46: esp-mqtt 1.2.0's esp_mqtt_client_stop() does wake that sleep
    // (STOP_REQ_BIT), so the short value is only a second safeguard now. A
    // stop during a running connect attempt still waits for the attempt.
    // Depends on esp-mqtt 1.2.0's WAIT_RECONNECT loop (mqtt_client.c): re-read
    // it whenever the component is upgraded.
    // esp-mqtt prints "Client force reconnect requested" at INFO on every
    // esp_mqtt_client_reconnect() call, before checking its state, and the
    // retry now calls it every 30 s even while connected (refused there, see
    // kick_locked). Keep its INFO lines (that and similar status noise) out of
    // the node log; its warnings and errors still show.
    esp_log_level_set("mqtt_client", ESP_LOG_WARN);
    mc.network.disable_auto_reconnect   = true;
    mc.network.reconnect_timeout_ms     = 500;
    // V2.8.34: esp-mqtt's default task priority is 5, above the main task; a
    // TLS reconnect is ~1 s of handshake CPU. See task_prio.h.
    mc.task.priority                    = TASK_PRIO_MQTT;
    mc.session.last_will.topic          = s_topic_avail;
    mc.session.last_will.msg            = "offline";
    mc.session.last_will.msg_len        = 7;
    mc.session.last_will.qos            = 1;
    mc.session.last_will.retain         = 1;
    if (cfg->mqtt_user[0] != 0) {
        mc.credentials.username                  = cfg->mqtt_user;
        mc.credentials.authentication.password   = cfg->mqtt_password;
    }

    // V2.4.6: TLS trust-mode wiring. Only consulted when tls_enable is on.
    // Modes — see config_fields.def for the canonical descriptions:
    //   0 = A  Mozilla CA bundle (the same bundle already used for HTTPS
    //          uploads; covers public CAs like Let's Encrypt)
    //   1 = B  custom CA cert pasted by user (typical home Mosquitto with
    //          a self-signed CA)
    //   2 = D  skip server verification (TLS encrypts, doesn't authenticate
    //          — for trusted-LAN deployments)
    const char *tls_mode_str = "n/a";
    if (tls) {
        switch (cfg->mqtt_tls_mode) {
            case 0:  // Mode A — Mozilla CA bundle
                mc.broker.verification.crt_bundle_attach = esp_crt_bundle_attach;
                tls_mode_str = "A (Mozilla CA bundle)";
                break;
            case 1:  // Mode B — custom CA cert from NVS
                if (cfg->mqtt_tls_ca[0] == 0) {
                    // V2.8.5: refuse instead of degrading. Until V2.8.4 an
                    // empty CA fell back to skip-verify, i.e. a Mode B node
                    // silently connected UNVERIFIED and handed its MQTT
                    // credentials to whoever answered on the broker's
                    // address. Unverified TLS stays available, but only as
                    // the explicit Mode D. s_initialized stays true so the
                    // main-loop poll does not retry every second; /config
                    // refuses to save this combination and /status shows
                    // the reason.
                    ESP_LOGE(TAG, "TLS Mode B (custom CA) selected but no CA "
                                  "certificate is configured — NOT connecting. "
                                  "Paste the broker's CA on /config, or choose "
                                  "Mode D to connect unverified.");
                    s_cfg_error = "TLS Mode B is selected but no CA certificate "
                                  "is configured &mdash; not connecting";
                    return;
                } else {
                    mc.broker.verification.certificate = cfg->mqtt_tls_ca;
                    // certificate_len = 0 → esp-tls treats input as NUL-terminated
                    // string and infers length, which is what we want for a PEM.
                    tls_mode_str = "B (custom CA cert)";
                }
                break;
            case 2:  // Mode D — skip server verification
                // V2.5.20 (review R1): this mode also requires
                // CONFIG_ESP_TLS_INSECURE + CONFIG_ESP_TLS_SKIP_SERVER_CERT_VERIFY
                // (now set in sdkconfig.defaults). skip_cert_common_name_check
                // alone only skips the CN match — with no CA attached and the
                // kconfig pair off, esp-tls hard-fails the handshake with
                // "No server verification option set", so Mode D could
                // never connect. (V2.8.5: Mode D is now the ONLY path that
                // connects unverified — Mode B with an empty CA refuses.)
                mc.broker.verification.skip_cert_common_name_check = true;
                tls_mode_str = "D (skip verification)";
                break;
            default:
                // Schema bounds the field at [0,2] so we should never get here.
                // Defensive: fall through to Mode A so connect succeeds.
                ESP_LOGW(TAG, "unknown mqtt_tls_mode=%" PRIu32 " — using Mode A",
                         cfg->mqtt_tls_mode);
                mc.broker.verification.crt_bundle_attach = esp_crt_bundle_attach;
                tls_mode_str = "A (fallback from unknown mode)";
                break;
        }
    }
    // Client ID — broker enforces uniqueness, so embed the chip id. Mosquitto
    // and most brokers will boot a duplicate client ID, which would cause a
    // permanent flap if two devices accidentally shared an ID.
    char client_id[32];
    snprintf(client_id, sizeof(client_id), "geiger_%s", s_chip_id);
    mc.credentials.client_id            = client_id;

    // Take the state mux around s_client assignment so a concurrent
    // publish_state on another task can't read a half-initialised client.
    if (s_state_mux) xSemaphoreTake(s_state_mux, portMAX_DELAY);
    // V2.8.39: an update may have started since main.c's poll decided to call
    // us. Its handler sets main_suspend_services() BEFORE its mqtt_stop()
    // takes this mux. If that stop already ran, it found no client and
    // returned, and we would now start one that lives through the whole image
    // write (~18-25 KB of TLS on the Heltec V2, the memory the teardown frees).
    // Re-checking the flag here, under the same mux, closes that: either we
    // hold the mux first and its stop then finds our client and stops it, or
    // its stop ran first, the flag was set before it, and we see it here.
    if (main_services_suspended()) {
        s_initialized = false;   // same state mqtt_stop() leaves behind
        if (s_state_mux) xSemaphoreGive(s_state_mux);
        ESP_LOGI(TAG, "not started: a firmware update is being prepared");
        return;
    }
    s_client = esp_mqtt_client_init(&mc);
    if (!s_client) {
        if (s_state_mux) xSemaphoreGive(s_state_mux);
        ESP_LOGE(TAG, "esp_mqtt_client_init failed");
        return;
    }

    esp_err_t r = esp_mqtt_client_register_event(
        s_client, ESP_EVENT_ANY_ID, on_mqtt_event, NULL);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "register_event failed: %s", esp_err_to_name(r));
        esp_mqtt_client_destroy(s_client);
        s_client = NULL;
        if (s_state_mux) xSemaphoreGive(s_state_mux);
        return;
    }

    // V2.8.41: the task goes straight into a connect attempt; mark it here,
    // before esp_mqtt_client_start() creates the MQTT task, so a check of
    // mqtt_is_connecting() right after this call already sees it.
    __atomic_store_n(&s_connecting, true, __ATOMIC_SEQ_CST);
    r = esp_mqtt_client_start(s_client);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "client_start failed: %s", esp_err_to_name(r));
        esp_mqtt_client_destroy(s_client);
        s_client = NULL;
        __atomic_store_n(&s_connecting, false, __ATOMIC_SEQ_CST);   // V2.8.41
        if (s_state_mux) xSemaphoreGive(s_state_mux);
        return;
    }
    if (s_state_mux) xSemaphoreGive(s_state_mux);

    ESP_LOGI(TAG, "started — uri=%s tls_mode=%s state=%s avail=%s",
             uri, tls_mode_str, s_topic_state, s_topic_avail);
}

// --- State publish ----------------------------------------------------------
//
// Build payload like:
//   {"v":"V2.4.2","uptime_ms":12345,"cycles":42,"cpm":18,"usvph":0.115,
//    "rssi":-58,"env_t":22.31,"env_h":58.14,"env_p":101325.0,
//    "pm1":2.1,"pm25":4.5,"pm10":5.2,"nc25":3.1,
//    "noise_laeq":42.3,"lux":350.2}
//
// Field naming follows HA Discovery's natural attribute names (pm1, pm25,
// pm10) so the Phase 2 discovery payloads reference value_template like
// `{{ value_json.pm25 }}` without any per-field aliasing.
//
// Fields absent for sensors not present — e.g. on the Heltec V2 Geiger-only
// build, the payload contains just radiation + RSSI + uptime + cycles.
// Bytes saved that way matter because MQTT brokers charge airtime to the
// keepalive budget and WiFi cycle.
void mqtt_publish_state(const main_status_t *st,
                        bool pm_valid, const pm_sample_t *pm,
                        bool noise_valid, const noise_sample_t *noise,
                        bool nox_valid, int32_t nox_index) {
    // Hold s_state_mux from the s_client check all the way through the
    // esp_mqtt_client_enqueue call. Keeps mqtt_stop() (called by OTA
    // teardown on the httpd task) from destroying the handle between
    // our NULL-check and the publish — the original TOCTOU described
    // in the V2.4.22 audit.
    // V2.8.51: enqueue, not publish. esp_mqtt_client_publish() writes to the
    // network on the caller's task and can block it for the network timeout
    // (~10 s) when the broker link is half-open. esp_mqtt_client_enqueue()
    // only copies the message into the outbox, and the MQTT task sends it
    // within about a second.
    if (s_state_mux) xSemaphoreTake(s_state_mux, portMAX_DELAY);
    if (!s_client || !s_connected) {
        ESP_LOGD(TAG, "publish skipped (client=%p connected=%d)",
                 s_client, s_connected);
        if (s_state_mux) xSemaphoreGive(s_state_mux);
        return;
    }

    // Buffer sizing (V2.4.26 base; rich grown V2.5.2):
    //   - Base 768 B covers all sensor blocks + the always-on system block
    //     (worst case ~365 B on Heltec, ~580 B on FeatherS3-D PM+DNMS).
    //   - Rich (HAL_MQTT_RICH_STATE) adds the per-target upload stats + V2.4.33's
    //     3 internal/DMA heap fields. Worst case on a fully-loaded FeatherS3-D
    //     (tube + env + PM + DNMS + lux + ALL 7 upload targets + FTP, uint32-max
    //     counters) ≈ 1.27 KB — which the old 1280 B sized to (5 targets) could
    //     truncate. V2.5.1 added GMC + ThingSpeak (7 targets × 4 fields ≈ 560 B
    //     of upload stats). Bumped 1280 → 1664 B to restore the original ~380 B
    //     slack. APPEND() truncates safely (no overflow), but a truncated JSON
    //     fails HA's parse for that publish — so keep real headroom here.
    //   - V2.5.6 added cpm5/cpm15 (~24 B) to the rich radiation block; still
    //     well within the ~380 B slack, so the 1792 B ceiling is unchanged.
    //   - V2.6.6 added batt_v/batt_soc/batt_rate (~53 B worst case). Full
    //     re-derivation of every field's worst-case width (all optional
    //     blocks present, uint32-max counters, signed floats at their
    //     widest) totals ~1466 B against this 1792 B buffer — ~326 B
    //     (~18%) slack remains. 1792 B ceiling still unchanged.
    //   - V2.6.15 added nox_index (~20 B worst case, "int32_t" min value).
    //     Well within existing slack; 1792 B ceiling still unchanged.
    // Stack-allocated — cycle task has 4 KB+ stack, so 1792 / 768 B both fit.
#if HAL_MQTT_RICH_STATE
    char buf[1792];   // 8 upload targets + heap split + cpm5/15 + all sensors + FTP
#else
    char buf[768];
#endif
    int n = 0;
    int rem;
#define APPEND(...)                                                  \
    do {                                                             \
        rem = (int)sizeof(buf) - n;                                  \
        if (rem <= 1) break;                                         \
        int _w = snprintf(buf + n, rem, __VA_ARGS__);                \
        if (_w < 0) break;                                           \
        n += (_w < rem) ? _w : (rem - 1);                            \
    } while (0)

    APPEND("{\"v\":\"%s\"", VERSION_STR);
    // V2.8.27: uptime at publish time in 64 bits (the state goes out right
    // after a cycle). The old 32-bit last-cycle value wrapped after 49.7 days.
    APPEND(",\"uptime_ms\":%" PRIu64, (uint64_t)(esp_timer_get_time() / 1000));
    APPEND(",\"cycles\":%" PRIu32,    st->cycles);
    APPEND(",\"reconnects\":%" PRIu32, st->reconnects);
    APPEND(",\"i2c_err\":%" PRIu32,   st->i2c_errors);   // V2.4.28

    // Radiation block — only when there's a real reading. Suppressing
    // the keys (rather than emitting zero) lets HA show the entity as
    // unavailable instead of misleading 0 CPM.
    if (st->last_cpm > 0 || st->last_usvph > 0.0f) {
        APPEND(",\"cpm\":%" PRIu32,   st->last_cpm);
        APPEND(",\"usvph\":%.4f",     st->last_usvph);
        APPEND(",\"hv_pulses\":%" PRIu32, st->last_hv_pulses);
        APPEND(",\"hv_err\":%s",      st->last_hv_error ? "true" : "false");
#if HAL_MQTT_RICH_STATE
        // V2.5.6: rolling 5-/15-min CPM means (history.c). Rich/PSRAM boards
        // only; suppressed during ramp-up so HA shows unavailable, not 0.
        {
            history_snapshot_t h;
            history_get(&h);
            if (h.min_count > 0) {
                APPEND(",\"cpm5\":%u",  (unsigned)h.cpm5);
                APPEND(",\"cpm15\":%u", (unsigned)h.cpm15);
            }
        }
#endif
    }

    // Environment (BME280 / SHT45+BMP581 / etc.)
    // V2.4.12: per-field gating — pre-V2.4.12 used the single have_env
    // flag for all three, which made SHT45-only setups publish env_p=0.0
    // every cycle (SHT45 has no pressure channel). HA then showed a
    // phantom 0.00 hPa entity.
    if (st->have_env_t) APPEND(",\"env_t\":%.2f", st->env_t);
    if (st->have_env_h) APPEND(",\"env_h\":%.2f", st->env_h);
    if (st->have_env_p) APPEND(",\"env_p\":%.1f", st->env_p);    // Pa

    // Particulate matter — sample is per-cycle, passed by caller
    if (pm_valid && pm) {
        APPEND(",\"pm1\":%.2f",    pm->pm1_0);
        APPEND(",\"pm25\":%.2f",   pm->pm2_5);
        APPEND(",\"pm4\":%.2f",    pm->pm4_0);
        APPEND(",\"pm10\":%.2f",   pm->pm10);
        APPEND(",\"nc05\":%.2f",   pm->nc0_5);
        APPEND(",\"nc1\":%.2f",    pm->nc1_0);
        APPEND(",\"nc25\":%.2f",   pm->nc2_5);
        APPEND(",\"nc4\":%.2f",    pm->nc4_0);
        APPEND(",\"nc10\":%.2f",   pm->nc10);
        APPEND(",\"ps_typ\":%.2f", pm->typ_size_um);
    }

    // Noise
    if (noise_valid && noise) {
        APPEND(",\"noise_laeq\":%.1f", noise->laeq);
        APPEND(",\"noise_min\":%.1f",  noise->la_min);
        APPEND(",\"noise_max\":%.1f",  noise->la_max);
    }

    // V2.6.15: SGP41 NOx index (1..500). Suppressed while conditioning /
    // in the Gas Index Algorithm's initial blackout period, same rationale
    // as the radiation block above — HA should show unavailable, not 0.
    if (nox_valid) {
        APPEND(",\"nox_index\":%ld", (long)nox_index);
    }

    // Ambient light — read live (cheap: one ADC sample, ~ms). Two
    // independent ALS implementations may coexist on FeatherS3-D, prefer
    // the calibrated VEML7700 when present; fall back to onboard ALS-PT19.
    float lux = 0.0f;
    bool have_lux = false;
    if (veml7700_present() && veml7700_read(NULL, NULL, &lux) == ESP_OK) {
        have_lux = true;
    } else if (als_present() && als_read(NULL, NULL, &lux) == ESP_OK) {
        have_lux = true;
    }
    if (have_lux) {
        APPEND(",\"lux\":%.1f", lux);
    }

    // Battery (MAX17048, FeatherS3-D only). Presence is the user-set
    // `batt_present` config bool — see fuel_gauge.h for why this can't be
    // auto-detected. Absent entirely from the JSON (not zeros) when the
    // checkbox is unticked, so HA shows "unavailable" rather than a
    // misleading 0V/0%.
    if (fuel_gauge_present()) {
        float batt_v = 0.0f, batt_soc = 0.0f, batt_rate = 0.0f;
        if (fuel_gauge_read(&batt_v, &batt_soc, &batt_rate) == ESP_OK) {
            APPEND(",\"batt_v\":%.3f",    (double)batt_v);
            APPEND(",\"batt_soc\":%.1f",  (double)batt_soc);
            APPEND(",\"batt_rate\":%.2f", (double)batt_rate);
        }
    }

    // --- V2.4.26: system stats (all boards) -------------------------------
    // RSSI + IP from the WiFi STA netif. Both ~free to read (cached by the
    // wifi/netif drivers). IP is emitted as a string for HA-readability.
    {
        wifi_ap_record_t ap;
        if (main_sta_ap_info(&ap)) {
            APPEND(",\"rssi\":%d", (int)ap.rssi);
        }
        esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        if (sta) {
            esp_netif_ip_info_t ip = { 0 };
            if (esp_netif_get_ip_info(sta, &ip) == ESP_OK && ip.ip.addr != 0) {
                char ip_s[16];
                esp_ip4addr_ntoa(&ip.ip, ip_s, sizeof(ip_s));
                APPEND(",\"ip\":\"%s\"", ip_s);
            }
        }
        APPEND(",\"heap_free\":%" PRIu32,      esp_get_free_heap_size());
        APPEND(",\"heap_min\":%" PRIu32,       esp_get_minimum_free_heap_size());
        APPEND(",\"heap_max_alloc\":%" PRIu32, (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
#if HAL_MQTT_RICH_STATE
        // V2.4.33: internal/DMA-RAM split — PSRAM (rich-state) boards only.
        // The heap_* above are PSRAM-dominated totals; WiFi + lwIP RX buffers
        // live in INTERNAL/DMA RAM, so the contiguous-block ceiling THERE (not
        // the ~4 MB total) is what gates a sustained inbound TLS/OTA receive.
        // Publishing it lets HA graph the multi-day internal/DMA drain that is
        // the suspected long-uptime OTA-stall cause (mirror of diag_log_heap()).
        // On Heltec (no PSRAM) total==internal, so these would just duplicate
        // heap_free/heap_max_alloc — hence rich-state-only.
        APPEND(",\"heap_int_free\":%" PRIu32,    (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        APPEND(",\"heap_int_largest\":%" PRIu32, (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        APPEND(",\"heap_dma_largest\":%" PRIu32, (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_DMA));
#endif
        APPEND(",\"reset_reason\":\"%s\"",     reset_reason_str(esp_reset_reason()));
    }

#if HAL_MQTT_RICH_STATE
    // --- V2.4.26: per-target upload stats (PSRAM boards only) -------------
    // Mirror of the /status page's Uploads block — same accessors, same
    // gating on cfg.send_*. Per-target keys use the same short names used
    // by HA Discovery so val_tpl resolves trivially.
    // openSenseMap staging (TX_TARGET_OSM_STAGING) is left out on purpose: it
    // is a short-lived test target for checking uploads before going live, not
    // something to watch in Home Assistant, and a row here would also need
    // matching discovery entities in mqtt_discovery.c.
    static const struct {
        tx_target_id_t  id;
        const bool     *enabled;
        const char     *key;     // JSON field prefix, e.g. "madavi"
    } UL_TARGETS[] = {
        { TX_TARGET_MADAVI,  &s_send_madavi,  "madavi" },
        { TX_TARGET_SENSORC, &s_send_sensorc, "sc"     },
        { TX_TARGET_RADMON,  &s_send_radmon,  "radmon" },
        { TX_TARGET_OSM,     &s_send_osm,     "osm"    },
        { TX_TARGET_AQI,     &s_send_aqi,     "aqi"    },
        { TX_TARGET_GMC,        &s_send_gmc,        "gmc" },
        { TX_TARGET_THINGSPEAK, &s_send_thingspeak, "ts"  },
        { TX_TARGET_THINGSPEAK_PM, &s_send_thingspeak_pm, "tspm" },
    };
    for (size_t i = 0; i < sizeof(UL_TARGETS)/sizeof(UL_TARGETS[0]); i++) {
        if (!*UL_TARGETS[i].enabled) continue;
        tx_target_stats_t s;
        tx_get_stats(UL_TARGETS[i].id, &s);
        const char *k = UL_TARGETS[i].key;
        APPEND(",\"%s_ok\":%" PRIu32,  k, s.succeeded);
        APPEND(",\"%s_att\":%" PRIu32, k, s.attempted);
        APPEND(",\"%s_rc\":%d",        k, s.last_rc);
        APPEND(",\"%s_breaker\":%d",   k, s.breaker_open_cycles);
    }
    if (s_ftp_enabled) {
        log_ftp_stats_t f;
        log_ftp_get_stats(&f);
        APPEND(",\"ftp_ok\":%s",       f.have_last && f.last_ok ? "true" : "false");
        APPEND(",\"ftp_bytes\":%" PRIu32, f.last_bytes);
        int32_t age_s = 0;
        if (f.have_last && f.last_at > 0) {
            time_t now = time(NULL);
            if (now > (time_t)f.last_at) age_s = (int32_t)((int64_t)now - f.last_at);
        }
        APPEND(",\"ftp_age_s\":%" PRId32, age_s);
    }
#endif

    APPEND("}");
#undef APPEND

    // store=true: a QoS 0 message is refused without it. msg_id -2 = outbox
    // full. "publish ok" below means queued while connected.
    int msg_id = esp_mqtt_client_enqueue(s_client, s_topic_state,
                                         buf, n, /*qos*/ 0, /*retain*/ 0, /*store*/ true);
    if (msg_id < 0) {
        ESP_LOGW(TAG, "publish failed (msg_id=%d, bytes=%d)", msg_id, n);
    } else {
        s_publish_count++;
        ESP_LOGI(TAG, "publish ok: %d bytes (#%" PRIu32 ")", n, s_publish_count);
    }
    if (s_state_mux) xSemaphoreGive(s_state_mux);
}

bool mqtt_is_connected(void) {
    return s_connected;
}

uint32_t mqtt_publish_count(void) {
    return s_publish_count;
}

// V2.4.30: force an immediate reconnect attempt. Called from main.c's GOT_IP
// handler so a WiFi re-association (router reboot, channel hop, roam)
// reconnects MQTT promptly instead of waiting for the next retry (up to
// V2.8.40 esp-mqtt's internal 30 s timer, since V2.8.41 mqtt_retry_poll's
// 30 s cadence). Without this, after a router
// reboot STA can hold a valid IP for ~10 s while the broker connection sits
// dormant (observed 2026-05-29: GOT_IP at 00:18:59, MQTT reconnect at 00:19:10).
//
// esp_mqtt_client_reconnect() returns ESP_FAIL when the client is already
// connected/connecting (its "invalid state") — exactly when we want to do
// nothing. (Up to V2.8.40 we gated on s_connected and ignored the return;
// since V2.8.41 kick_locked() below relies on that refusal instead and
// checks the return, see there.)
// Mux-guarded against mqtt_stop()'s teardown for the same TOCTOU reason as
// mqtt_publish_state (s_client could be destroyed between the check and use).
// V2.8.41: with esp-mqtt's auto-reconnect off (see mqtt_init), this is the
// only way a dropped or failed client connects again. Caller holds s_state_mux.
// Deliberately NOT gated on s_connected / s_connecting: those are kept by
// MQTT_EVENT_* deliveries, and esp-mqtt drops an event silently if posting it
// fails (esp_mqtt_dispatch_event() ignores esp_event_post_to()'s result, e.g.
// when the event copy cannot be allocated), so a stale flag must never stop
// the retry (2026-12-04 review, finding 1). The real guard is esp-mqtt itself:
// esp_mqtt_client_reconnect() is accepted only in MQTT_STATE_WAIT_RECONNECT
// (no session, no attempt running) and refused in every other state.
// s_connecting is set BEFORE asking, so mqtt_is_connecting() is true from the
// moment the MQTT task can start the attempt (it is set before RECONNECT_BIT
// is). If esp-mqtt accepts, the client was not connected whatever s_connected
// said (the attempt's BEFORE_CONNECT handler clears it); if it refuses, the
// flag goes back to its earlier value (a refusal while an attempt runs must
// not clear that attempt's flag).
static void kick_locked(void) {
    if (!s_client) return;
    const bool was_connecting = __atomic_load_n(&s_connecting, __ATOMIC_SEQ_CST);
    // Store only when it was false: if it was true, writing true again could
    // overwrite a "false" the CONNECTED handler stored in between (dual-core)
    // and leave the flag stuck while connected.
    if (!was_connecting) __atomic_store_n(&s_connecting, true, __ATOMIC_SEQ_CST);
    if (esp_mqtt_client_reconnect(s_client) != ESP_OK && !was_connecting) {
        __atomic_store_n(&s_connecting, false, __ATOMIC_SEQ_CST);
    }
    // Accepted: the attempt's MQTT_EVENT_BEFORE_CONNECT clears a stale
    // s_connected (see on_mqtt_event).
}

void mqtt_kick_reconnect(void) {
    if (s_state_mux) xSemaphoreTake(s_state_mux, portMAX_DELAY);
    kick_locked();
    if (s_state_mux) xSemaphoreGive(s_state_mux);
}

void mqtt_retry_poll(uint32_t now_ms) {
    // V2.8.41: the 30 s retry that esp-mqtt's auto-reconnect used to do: at
    // most one kick per MQTT_RETRY_INTERVAL_MS, and not within that interval
    // after the last failed attempt / dropped session. Flag-independent (see
    // kick_locked): while connected the kick is simply refused by esp-mqtt,
    // so a lost DISCONNECTED event costs at most one interval. The caller
    // (main.c) applies the gates (WiFi up, not suspended, no FTP upload
    // imminent, TX idle on PSRAM-less boards).
    if (!s_client) return;
    const uint32_t ended = __atomic_load_n(&s_last_attempt_end_ms, __ATOMIC_SEQ_CST);
    if (!mqtt_retry_due(now_ms, ended, MQTT_RETRY_INTERVAL_MS)) return;
    if (!mqtt_retry_due(now_ms, s_last_kick_ms, MQTT_RETRY_INTERVAL_MS)) return;
    s_last_kick_ms = now_ms;
    if (s_state_mux) xSemaphoreTake(s_state_mux, portMAX_DELAY);
    kick_locked();
    if (s_state_mux) xSemaphoreGive(s_state_mux);
}

// V2.4.13: tear down the client to free TLS state — called by /update POST
// handler before the OTA receive loop. Heap freed ≈ 18-25 KB on the Heltec
// V2 (mbedTLS context + session ticket + read/write bufs); negligible on
// FeatherS3-D, where heap was never tight to begin with. Idempotent.
void mqtt_stop(void) {
    // Take s_state_mux for the entire teardown so a concurrent publish_state
    // (main task during a TX cycle) finishes its in-flight enqueue before
    // we destroy the handle. See the s_state_mux declaration above for the
    // race we're guarding against.
    if (s_state_mux) xSemaphoreTake(s_state_mux, portMAX_DELAY);
    if (!s_client) {
        // Either never started (disabled by config) or already stopped.
        // Reset the sticky flag anyway so main.c's poll will retry init —
        // covers the "OTA failed after teardown, want MQTT back" case.
        s_initialized = false;
        s_connected   = false;
        __atomic_store_n(&s_connecting, false, __ATOMIC_SEQ_CST);   // V2.8.41
        ESP_LOGI(TAG, "stop: no client to stop (already idle)");
        if (s_state_mux) xSemaphoreGive(s_state_mux);
        return;
    }
    ESP_LOGI(TAG, "stopping client to free TLS state");
    // V2.8.51: let the MQTT task send what is still queued. An FTP log upload
    // can stop the client right after this cycle's values were queued, and
    // destroying the client drops its queue.
    for (int waited_ms = 0; waited_ms < MQTT_STOP_FLUSH_MS && s_connected &&
                            esp_mqtt_client_get_outbox_size(s_client) > 0; waited_ms += 10) {
        vTaskDelay(pdMS_TO_TICKS(10));   // 1 tick at 100 Hz
    }
    // esp_mqtt_client_stop sends a graceful DISCONNECT to the broker and
    // joins the internal task. esp_mqtt_client_destroy frees the mbedTLS
    // session, allocators, and the client struct itself.
    esp_mqtt_client_stop(s_client);
    esp_mqtt_client_destroy(s_client);
    s_client      = NULL;
    s_connected   = false;
    s_initialized = false;
    __atomic_store_n(&s_connecting, false, __ATOMIC_SEQ_CST);   // V2.8.41: no client, no attempt
    ESP_LOGI(TAG, "stop: client destroyed");
    if (s_state_mux) xSemaphoreGive(s_state_mux);
}

bool mqtt_is_initialized(void) {
    return s_initialized;
}

bool mqtt_is_connecting(void) {
    return __atomic_load_n(&s_connecting, __ATOMIC_SEQ_CST);
}

const char *mqtt_config_error(void) {
    return s_cfg_error;
}
