#include "http_server.h"

#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <time.h>
#include <errno.h>             // V2.8.30: EAGAIN etc. — /log send-failure reason
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_chip_info.h"     // chip model + revision for the status page
#include "esp_app_format.h"    // V2.3.13: ESP_CHIP_ID_* constants for OTA validation
#include "esp_app_desc.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_attr.h"          // V2.8.26: RTC_NOINIT_ATTR for the login lockout state
#include "esp_rtc_time.h"      // V2.8.26: esp_rtc_get_time_us — keeps counting across resets
#include <inttypes.h>
#include "esp_wifi.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include "mbedtls/base64.h"
#include "esp_tls_errors.h"   // V2.8.0: ESP_TLS_ERR_SSL_WANT_READ/_WRITE — how
                              // a TLS recv timeout reaches update_post
#include "mbedtls/net_sockets.h" // V2.8.30: MBEDTLS_ERR_NET_* — OTA failure reasons
#include "mbedtls/ssl.h"         // V2.8.30: MBEDTLS_ERR_SSL_CONN_EOF — OTA failure reasons

#include "version.h"
#include "applog.h"
#include "diag.h"              // V2.4.32: diag_log_heap (net-RAM split at OTA-prep)
#include "coredump.h"          // V2.4.18: panic dump availability + summary + /coredump.elf
#include "hal.h"
#if HAL_HAS_PSRAM
#include "esp_psram.h"         // V2.8.2: esp_psram_get_size — the /status Memory line was a literal "8 MB"
#endif
#include "pm_sensor.h"
#include "env_sensor.h"
#include "noise_sensor.h"
#include "sgp41.h"             // V2.6.15: SGP41 VOC+NOx sensor (NOx index only)
#include "display.h"           // V2.3.30: live-apply OLED brightness via display_set_contrast
#include "als.h"               // V2.3.29: ambient light sensor (FeatherS3-D)
#include "veml7700.h"          // V2.3.30: I²C ambient light sensor (any board)
#include "fuel_gauge.h"        // V2.6.6: MAX17048 battery fuel gauge (FeatherS3-D)
#include "gnss.h"              // V2.5.8: I²C GNSS receiver (PA1010D / MAX-M10S)
#if HAL_HAS_SD_CARD
#include "sd_logger.h"         // V2.6.19: standalone-mode CSV logger status (/status card)
#endif
#include "tube.h"
#include "tube_types.h"     // tube_type_name(), TUBE_TYPE_COUNT (was reached through transmission.h)
#include "tube_pcnt.h"         // V2.5.16: release PCNT comb DRAM in OTA teardown
#include "speaker.h"           // V2.7.5: silence the pulse tick in OTA teardown
#include "history.h"            // V2.5.6: CPM history for the /status graph
#include "transmission.h"
#include "tx_rc.h"   // TX_RC_NO_ANSWER: "no answer" as the last result on the status page
#include "log_ftp.h"
#include "main_status.h"       // V2.4.1 (A4): consolidated status snapshot
#include "mqtt.h"              // V2.4.4: MQTT connection state for /status row
#include "sysinfo.h"           // V2.4.26: reset_reason_str / chip_model_str (also used by mqtt.c)
#include "ntp.h"               // ntp_time_valid — the clock-sane gate
#include "util.h"              // V2.4.1+ (T1): ct_memcmp, html_esc, url_decode, safe_strcpy
#include "env_api.h"           // V2.7.3: /api/env wire contract (format + parse)
#include "lorawan.h"           // V2.6.23 (T8): lorawan_get_status()/_state_name()/_region_name()
                               // for /status; no-op stubs on the boards without LoRaWAN (see
                               // lorawan.h) so this include is unconditional like gnss.h/sgp41.h.
#include "freertos/task.h"     // V2.8.0: uxTaskGetStackHighWaterMark — httpd stack headroom on /
#if HAL_HAS_HTTPS
#include "tls_cert.h"          // V2.8.0: PEM pointers + fingerprint for HTTPS
#include "tls_logic.h"         // V2.8.0: https_redirect_location (Task 5)
#include "esp_https_server.h"  // V2.8.0: httpd_ssl_start — same httpd underneath, TLS on top
#endif
#include "config_form.h"       // V2.8.10 (C3b): /config POST parser + cross-field rules
                               // (the LoRa EUI/key checks moved there with it)
#include "ota_guard.h"         // V2.8.20: confirm the running image before an update / restart
#include "auth_lockout.h"      // V2.8.26: admin login lockout rule
#include "task_prio.h"         // V2.8.34: TASK_PRIO_HTTPD

static const char *TAG = "http";

static httpd_handle_t s_server   = NULL;
#if HAL_HAS_HTTPS
// V2.8.0: true once httpd_ssl_start() succeeded on :443. Read by the :80
// instance bring-up (Task 5) and the /status Device card; false means we
// fell back to plain HTTP on :80 and there is nothing to redirect to.
static bool s_https_up = false;
// V2.8.0 (fix wave 5): https_enable as read at http_server_start(), before a
// /config POST can overwrite *s_cfg in place. The transport cannot change
// live, so the /status Device card must describe what THIS boot is doing,
// not a pending edit — read this instead of s_cfg->https_enable there.
static bool s_https_cfg_at_boot = false;
static httpd_handle_t s_redirect = NULL;   // :80 instance, NULL if not running
#endif
static config_t      *s_cfg      = NULL;
static const char    *s_chip_id  = "";
static char           s_mac_str[18] = "??:??:??:??:??:??";   // filled at start
// V2.4.1 (A9): the pre-V2.4.1 `static volatile bool s_restart_requested`
// + `http_server_restart_requested()` polled-flag pair was replaced with
// an event-bit notification — handlers now call main_request_restart()
// from main_status.h, which both sets a persistent flag and wakes the
// main loop's xEventGroupWaitBits via EV_RESTART. Drops "click Save and
// restart" -> reboot latency from up to 1 s to ~µs.

// --- Access log --------------------------------------------------------------
// Logs every incoming request with its URI and client IP. Called at the top of
// every handler, before auth checks, so unauthorised attempts are visible too.

static void peer_ipstr(httpd_req_t *req, char *out, size_t outsz) {
    if (outsz == 0) return;
    out[0] = '?';
    out[1] = 0;
    int sockfd = httpd_req_to_sockfd(req);
    if (sockfd < 0) return;
    struct sockaddr_storage addr;
    socklen_t len = sizeof(addr);
    if (getpeername(sockfd, (struct sockaddr *)&addr, &len) != 0) return;
    if (addr.ss_family == AF_INET) {
        inet_ntop(AF_INET,
                  &((struct sockaddr_in *)&addr)->sin_addr,
                  out, outsz);
    } else if (addr.ss_family == AF_INET6) {
        inet_ntop(AF_INET6,
                  &((struct sockaddr_in6 *)&addr)->sin6_addr,
                  out, outsz);
    }
}

/** @brief "WiFi rssi=-91dBm", or "WiFi not connected" when the STA is not
 *         associated (a client on the setup AP, or right after a WiFi drop).
 *
 *  V2.8.30: put on every transfer-failure line (/log, OTA), because on a weak
 *  link the first question is "how weak", and the node log must answer it on
 *  its own. A text rather than a sentinel number, so "not connected" can never
 *  be read as a measurement.
 *  @param buf  output buffer, 24 bytes are enough
 *  @param n    size of buf
 *  @return buf
 */
static const char *wifi_rssi_str(char *buf, size_t n) {
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        snprintf(buf, n, "WiFi rssi=%ddBm", ap.rssi);
    } else {
        snprintf(buf, n, "WiFi not connected");
    }
    return buf;
}

#if HAL_HAS_HTTPS
static void tls_sess_mark_served(int fd);   // defined in the TLS session accounting block below
#endif
static void log_access(httpd_req_t *req, const char *what) {
    char ipstr[48];
    peer_ipstr(req, ipstr, sizeof(ipstr));
    ESP_LOGI(TAG, "%s from %s", what, ipstr);
#if HAL_HAS_HTTPS
    // Only the :443 instance has TLS sessions to account for; the :80
    // handlers share this helper but must not touch the table (single-task
    // rule, see the TLS session accounting block).
    if (req->handle == s_server) tls_sess_mark_served(httpd_req_to_sockfd(req));
#endif
}

#if HAL_HAS_HTTPS
// --- TLS session accounting (V2.8.1) ------------------------------------------
// A browser opens several connections to a new host at once; on this single
// httpd task each TLS handshake is ~1 s of software ECDSA (the S3 has no ECC
// block), so the spares wait their turn, COMPLETE the handshake, and are then
// reset by the client before sending a request (bench + five-node review,
// 2026-09-13; still the case with the CA imported into the browser, so it is
// ordinary speculative pre-connection, not a certificate-error retry).
// esp-tls logs each such first-read reset at ERROR
// ("read error :-0x0050"), two to five per page load, and that tag also
// carries every genuine TLS read/write failure — so it must stay at ERROR.
// Instead, account for sessions here: mark the socket at its first request,
// and at session close report the ones that never carried one at INFO. A
// "read error" that is NOT paired with a "closed before any request" line is
// the real thing.
//
// Both callbacks run on the :443 httpd task, and log_access() marks a
// session only when the request arrived on that instance (req->handle ==
// s_server) — the :80 handlers also call log_access() but never reach the
// table — so every access is from ONE task and it needs no lock.
#define TLS_MAX_OPEN_SOCKETS 5   // sc.httpd.max_open_sockets (see http_server_start)
#define TLS_SESS_SLOTS 8         // > max_open_sockets + the accept in flight
// V2.8.33: was two unrelated literals. A full table only loses the "closed
// before any request" accounting, but it would do so silently.
_Static_assert(TLS_SESS_SLOTS > TLS_MAX_OPEN_SOCKETS,
               "TLS session table must hold every open socket plus the accept in flight");
static struct { int fd; bool served; } s_tls_sess[TLS_SESS_SLOTS];

static void tls_sess_mark_served(int fd) {
    for (int i = 0; i < TLS_SESS_SLOTS; i++) {
        if (s_tls_sess[i].fd == fd) { s_tls_sess[i].served = true; return; }
    }
}

static void tls_sess_user_cb(esp_https_server_user_cb_arg_t *arg) {
    int fd = -1;
    if (!arg || !arg->tls || esp_tls_get_conn_sockfd(arg->tls, &fd) != ESP_OK) return;
    switch (arg->user_cb_state) {
    case HTTPD_SSL_USER_CB_SESS_CREATE:
        for (int i = 0; i < TLS_SESS_SLOTS; i++) {
            if (s_tls_sess[i].fd == 0 || s_tls_sess[i].fd == fd) {
                s_tls_sess[i].fd = fd; s_tls_sess[i].served = false; return;
            }
        }
        return;                      // table full: this session goes unaccounted
    case HTTPD_SSL_USER_CB_SESS_ERROR:
        // Handshake never completed. This fires for EVERY failed handshake —
        // a browser hanging up mid-handshake (-0x7280, about once per cold
        // page load), but also a port scan, a plaintext probe on :443, a
        // version mismatch, or the 9 s handshake budget — and the callback
        // cannot tell them apart: httpd_ssl_open clears the esp-tls error
        // record before invoking it. So this line is a marker, not a verdict;
        // the code on the esp-tls line above it says which case. V2.8.2: name
        // the two codes an operator actually meets. The stress test of
        // 2026-09-15 showed a silent client logs
        // "esp_tls_create_server_session failed, 0xffff7ff7" — that is
        // -0x8009 = ESP_ERR_ESP_TLS_SERVER_HANDSHAKE_TIMEOUT, our 9 s
        // tls_handshake_timeout_ms — and the old text still blamed a browser.
        ESP_LOGI(TAG, "TLS handshake on fd %d did not complete — see the esp-tls line above "
                      "(-0x7280 = client hung up, a browser's spare connection; "
                      "0xffff7ff7 = the 9 s handshake budget, a client that never spoke)", fd);
        return;
    case HTTPD_SSL_USER_CB_SESS_CLOSE:
        for (int i = 0; i < TLS_SESS_SLOTS; i++) {
            if (s_tls_sess[i].fd == fd) {
                if (!s_tls_sess[i].served) {
                    ESP_LOGI(TAG, "TLS session on fd %d closed before any request "
                                  "(a browser's abandoned parallel connection — harmless)", fd);
                }
                s_tls_sess[i].fd = 0;
                return;
            }
        }
        return;
    default:
        return;
    }
}
#endif  // HAL_HAS_HTTPS

// --- Auth --------------------------------------------------------------------

// V2.4.1+ (T1): ct_memcmp moved to util.h as a static inline so the host-
// side test runner under `test/` can include it directly. Same constant-
// time semantics as the V2.3.33 (B2) original.

// V2.8.26: login lockout state (rule in auth_lockout.h). RTC no-init RAM keeps
// it across crashes, watchdog and software restarts; auth_lock_on_boot() wipes
// it on a power-on (incl. the reset button) or when it does not validate. Only
// the main httpd task touches it: check_auth() runs on that one task (the :80
// redirector registers no protected route; AP and STA share the instance), so
// no lock is needed.
static RTC_NOINIT_ATTR auth_lockout_t s_auth_lock;

/** @brief Answer a protected request while the login is locked: 429 with
 *         Retry-After and a one-line plain-text reason. */
static void send_locked(httpd_req_t *req, uint32_t remaining_s) {
    // httpd keeps the header POINTER until httpd_resp_send, so `ra` must stay
    // in scope until then.
    char ra[12];
    snprintf(ra, sizeof(ra), "%" PRIu32, remaining_s);
    char body[96];
    snprintf(body, sizeof(body),
             "Login locked after wrong passwords. Try again in %" PRIu32 " min.\n",
             (remaining_s + 59u) / 60u);
    httpd_resp_set_status(req, "429 Too Many Requests");
    httpd_resp_set_hdr(req, "Retry-After", ra);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

// Returns true if Authorization header is "Basic base64(admin:<ap_password>)".
// On failure, sends 401 + WWW-Authenticate (or 429 while the login is locked)
// and returns false. The caller must return ESP_OK immediately without
// sending anything further.
//
// Distinguishes two failure modes: header absent (expected first-touch from
// a fresh browser — not counted, nothing logged) vs. header present but wrong
// credentials (a real bad-password attempt — counted towards the lockout and
// logged as WARN so it stands out in /log).
//
// V2.8.26: AUTH_LOCK_FAILS wrong passwords in a row lock the login; while
// locked every request here is refused with 429, the correct password too,
// and the password is not even looked at.
static bool check_auth(httpd_req_t *req) {
    const uint64_t now = esp_rtc_get_time_us();   // once: it briefly masks interrupts
    auth_lock_verdict_t v = auth_lock_check(&s_auth_lock, now);
    char ipstr[48];
    if (v.just_unlocked) {
        char d[24];
        auth_lock_fmt_duration(v.lock_s, d, sizeof(d));   // V2.8.28: "8 h 32 min", not "512 min"
        ESP_LOGI(TAG, "admin login lock had ended before this request (it lasted %s; %" PRIu32
                      " requests were refused during it since the last boot)",
                 d, v.refused);
    }
    if (v.remaining_s > 0) {
        if (v.refused == 1) {
            peer_ipstr(req, ipstr, sizeof(ipstr));
            char d[24];
            auth_lock_fmt_remaining(v.remaining_s, d, sizeof(d));   // rounded up, like the 429 page
            ESP_LOGI(TAG, "admin login refused for %s from %s: still locked for %s "
                          "(the correct password is refused too until then)",
                     req->uri, ipstr, d);
        }
        send_locked(req, v.remaining_s);
        return false;
    }

    char header[160];
    size_t hlen = httpd_req_get_hdr_value_len(req, "Authorization");
    bool header_present = (hlen > 0 && hlen < sizeof(header));
    if (!header_present) goto unauth;
    if (httpd_req_get_hdr_value_str(req, "Authorization", header, sizeof(header)) != ESP_OK) {
        goto unauth;
    }
    if (strncmp(header, "Basic ", 6) != 0) goto unauth;

    char userpass[128];
    int n = snprintf(userpass, sizeof(userpass), "admin:%s", s_cfg->ap_password);
    if (n <= 0 || (size_t)n >= sizeof(userpass)) goto unauth;

    unsigned char expected[200];
    size_t enc_len = 0;
    if (mbedtls_base64_encode(expected, sizeof(expected) - 1, &enc_len,
                              (const unsigned char *)userpass, strlen(userpass)) != 0) {
        goto unauth;
    }
    expected[enc_len] = 0;
    // V2.3.33: length check first, then constant-time byte compare. Length
    // mismatch is non-secret (derivable from the credential layout) so the
    // early exit is fine; the byte comparison must be timing-safe.
    size_t got_len = strlen(header + 6);
    if (got_len != enc_len) goto unauth;
    if (ct_memcmp(header + 6, expected, enc_len) != 0) goto unauth;
    auth_lock_on_success(&s_auth_lock);
    return true;

unauth:
    if (header_present) {
        peer_ipstr(req, ipstr, sizeof(ipstr));
        uint32_t lock_s = auth_lock_on_fail(&s_auth_lock, now);
        if (lock_s > 0) {
            char d[24];
            auth_lock_fmt_duration(lock_s, d, sizeof(d));
            ESP_LOGW(TAG, "admin login LOCKED for %s after %d wrong passwords in a row "
                          "(last from %s); until then every login is refused, the correct password too",
                     d, AUTH_LOCK_FAILS, ipstr);
            send_locked(req, lock_s);
            return false;
        }
        ESP_LOGW(TAG, "auth failed for %s from %s (wrong password %u of %d before a lockout)",
                 req->uri, ipstr, (unsigned)s_auth_lock.fails, AUTH_LOCK_FAILS);
    }
    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"MultiGeiger\"");
    httpd_resp_send(req, NULL, 0);
    return false;
}

// --- CSRF guard for state-changing POST handlers ----------------------------
//
// V2.3.33: defends against cross-site request forgery on /config, /update,
// /reboot. Basic-auth credentials are cached per-origin by browsers and
// auto-attached to any subsequent request to the same origin — including
// cross-origin form POSTs from a malicious page the admin happens to visit
// in the same browser session. Without this guard, an attacker page can
// `<form action="http://device/config" method=POST>` with arbitrary fields,
// the browser attaches the cached Authorization header, and the request
// succeeds silently.
//
// Defence: require the request's Origin header to match this server's scheme
// AND Host (preferred — all modern browsers set Origin on cross-origin POST
// and on most same-origin POSTs); fall back to Referer, matched the same way
// on its host prefix. If neither header is present, deny — programmatic
// clients (curl, scripts) can pass `-H "Origin: http://<device>:<port>"`, or
// `-H "Origin: https://<device>"` on an HTTPS node, to satisfy the check.
//
// V2.8.0 (fix wave 7): the scheme is part of the comparison, not stripped and
// ignored. An origin is scheme+host+port, and with :80 still open (redirector,
// no HSTS) an attacker who answers port 80 — or spoofs it on the LAN — can
// serve a page from `http://<device>` whose form POSTs to `https://<device>`;
// a host-only check would call that same-origin, and the browser attaches the
// Basic credential it cached for :443. Binding the scheme the main server
// actually runs on closes that path.
//
// Caller must `return ESP_OK` immediately when this returns false.
static bool check_same_origin(httpd_req_t *req) {
    char host[64];
    if (httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) != ESP_OK) {
        goto deny;
    }
    size_t host_len = strlen(host);
    // The transport this handler is reachable on. Protected POSTs only ever
    // land on the main instance: the :80 instance serves only /cert.pem, /log
    // and /api/env (none protected) plus the 301 wildcard, so there is no
    // mixed case to consider here.
#if HAL_HAS_HTTPS
    const char *scheme = s_https_up ? "https://" : "http://";
#else
    const char *scheme = "http://";
#endif
    size_t scheme_len = strlen(scheme);

    char origin[128];
    if (httpd_req_get_hdr_value_str(req, "Origin", origin, sizeof(origin)) == ESP_OK) {
        // Origin format: "scheme://host[:port]" with no path. The scheme must
        // be ours, and what follows it must equal Host exactly.
        if (strncmp(origin, scheme, scheme_len) != 0) goto deny;
        if (strcmp(origin + scheme_len, host) == 0) return true;
        goto deny;
    }

    char referer[160];
    if (httpd_req_get_hdr_value_str(req, "Referer", referer, sizeof(referer)) == ESP_OK) {
        // Referer format: "scheme://host[:port]/path?query#frag". Same scheme
        // rule, then the host portion (up to the first '/', '?', '#' or NUL
        // terminator) must equal Host.
        if (strncmp(referer, scheme, scheme_len) != 0) goto deny;
        const char *p = referer + scheme_len;
        if (strncmp(p, host, host_len) == 0) {
            char next = p[host_len];
            if (next == '/' || next == 0 || next == '?' || next == '#') {
                return true;
            }
        }
        goto deny;
    }

deny:
    {
        char ipstr[48];
        peer_ipstr(req, ipstr, sizeof(ipstr));
        ESP_LOGW(TAG, "CSRF check failed for POST %s from %s", req->uri, ipstr);
    }
    httpd_resp_set_status(req, "403 Forbidden");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_send(req, "Cross-origin POST refused (CSRF protection). "
                        "Submit from the device's own pages.",
                    HTTPD_RESP_USE_STRLEN);
    return false;
}

// --- Security response headers ----------------------------------------------
//
// V2.3.33: clickjacking protection for the admin UI. `DENY` blocks framing
// from any origin (the device never frames itself either). Applied to
// success responses on /config, /update, /reboot — the pages browsers
// actually render. Error responses funnelled through `httpd_resp_send_err`
// build their own minimal response and aren't normally framed in attacks.
static void set_security_headers(httpd_req_t *req) {
    httpd_resp_set_hdr(req, "X-Frame-Options", "DENY");
}

// --- HTML escape + URL decode + hex_nibble ----------------------------------
// V2.4.1+ (T1): moved to util.h as static inline so the host-side test
// runner under `test/` can include them directly. Same semantics as before
// (html_esc V2.0+, hex_nibble V2.0+, url_decode V2.4.1 B6 RFC-strict).

// V2.6.24: html_esc()'s TRUE worst case is 6 bytes out per byte in (every
// char -> "&quot;"), per its own doc in util.h. Every escape buffer in this
// file was historically sized to a ~3-4x convention (traceable to a V2.4.4
// comment that called "&amp;" the worst case), which made html_esc truncate
// metacharacter-dense values — and for /config that truncation is not just
// cosmetic: the form re-displays the shortened value and the next Save
// PERSISTS it back. Size every escape destination with ESC_WORST().
// V2.8.8: ESC_WORST moved to util.h, next to html_esc, so the host tests pin
// the exact macro these buffers use (see its comment there for the +2).

// --- GET / (status, no auth) -------------------------------------------------

// V2.5.33: format_uptime() moved to util.h (static inline) so transmission.c's
// heap-guard reboot log line can reuse the exact /status uptime formatting.

// Decode wifi_auth_mode_t to a short label. Names match what most APs use in
// their admin UI (the IDF enum names like AUTH_WPA2_PSK are too jargon-y).
static const char *wifi_auth_str(wifi_auth_mode_t m) {
    switch (m) {
        case WIFI_AUTH_OPEN:            return "Open";
        case WIFI_AUTH_WEP:             return "WEP";
        case WIFI_AUTH_WPA_PSK:         return "WPA-PSK";
        case WIFI_AUTH_WPA2_PSK:        return "WPA2-PSK";
        case WIFI_AUTH_WPA_WPA2_PSK:    return "WPA/WPA2-PSK";
        case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2-Enterprise";
        case WIFI_AUTH_WPA3_PSK:        return "WPA3-PSK";
        case WIFI_AUTH_WPA2_WPA3_PSK:   return "WPA2/WPA3-PSK";
        default:                        return "?";
    }
}

// Compact phy-mode summary like "bgn" or "ax". Each capability bit becomes a
// letter; absent radios just drop out (no padding). IDF 6.0 exposes 11a/ac/ax
// flags too — prepended with their own letters where relevant.
static void wifi_phy_str(const wifi_ap_record_t *ap, char *out, size_t sz) {
    char buf[16];
    int n = 0;
    if (ap->phy_11b)  buf[n++] = 'b';
    if (ap->phy_11g)  buf[n++] = 'g';
    if (ap->phy_11n)  buf[n++] = 'n';
    if (ap->phy_11a)  buf[n++] = 'a';
    if (ap->phy_11ac) { buf[n++] = 'a'; buf[n++] = 'c'; }
    if (ap->phy_11ax) { buf[n++] = 'a'; buf[n++] = 'x'; }
    if (ap->phy_lr)   buf[n++] = 'L';      // ESP-NOW long-range, rare
    buf[n] = 0;
    if (n == 0) snprintf(out, sz, "?");
    else        snprintf(out, sz, "%s", buf);
}

// --- Certificate line (V2.8.0; moved to the Network card in V2.8.1) -----------
// The certificate is bound to the network — its SAN names the STA address and
// it re-issues when that address changes — so it lives at the bottom of the
// Network card, after the address it certifies. Every Network branch (STA,
// AP-only, no connection) ends with it: an AP-only node serves the same
// certificate at 192.168.4.1.
//
// Five states, not three: a /config POST writes *s_cfg in place before the
// reboot that would act on it, so the live s_cfg->https_enable can disagree
// with what THIS boot is doing; s_https_cfg_at_boot is the value latched in
// http_server_start. The fingerprint is a 95-char token with no spaces, so
// it needs .fp (monospace + overflow-wrap:anywhere) to wrap inside the card
// instead of running past its edge (V2.8.1).
//
// Static return buffer: the whole page renders on the ONE :443 httpd task
// (see the CRITICAL note in http_server_start), same rule as every other
// scratch buffer in this file.
static const char *cert_status_html(void) {
#if HAL_HAS_HTTPS
    if (s_https_up && s_cfg->https_enable) {
        static char cert_line[192];
        snprintf(cert_line, sizeof(cert_line),
                 "SHA-256 <span class=\"fp\">%s</span> &middot; <a href=\"/cert.pem\">cert.pem</a>",
                 tls_cert_fingerprint());
        return cert_line;
    }
    if (s_https_up && !s_cfg->https_enable) {
        return "HTTPS on this boot; disabled in /config &mdash; plain HTTP after the next reboot";
    }
    if (!s_https_up && s_cfg->https_enable && !s_https_cfg_at_boot) {
        return "HTTPS enabled in /config &mdash; takes effect after the next reboot";
    }
    if (!s_https_up && !s_https_cfg_at_boot) {
        return "plain HTTP (HTTPS off in /config)";
    }
    // Wanted at boot (s_https_cfg_at_boot) but httpd_ssl_start failed — the
    // one genuine failure case, kept red.
    return "<span style=\"color:#c00\">plain HTTP — TLS start failed, see /log</span>";
#else
    return "plain HTTP (board has no PSRAM for a TLS server)";
#endif
}

static void format_net_info(char *out, size_t sz) {
    wifi_mode_t mode = WIFI_MODE_NULL;
    esp_wifi_get_mode(&mode);

    esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    wifi_ap_record_t ap;
    bool sta_up = (sta != NULL) && (esp_wifi_sta_get_ap_info(&ap) == ESP_OK);

    // ap_name is a user-editable config field, so escape it once for whichever
    // Network branch renders below — same treatment as the joined SSID
    // (ssid_esc) and the /config page. V2.6.24: sized ESC_WORST (was 96, which
    // truncated metacharacter-dense names) and static per the V2.4.22 pattern
    // (httpd runs all handlers on one thread) to keep it off the 8 KB stack.
    static char ap_name_esc[ESC_WORST(CFG_AP_NAME_MAX)];
    html_esc(s_cfg->ap_name, ap_name_esc, sizeof(ap_name_esc));

    // DHCP hostname (config wifi_hostname) — user-editable, so escaped like
    // ap_name above. Shown in both the STA and AP branches: main.c sets it on
    // both netifs before esp_wifi_start().
    static char host_esc[ESC_WORST(CFG_HOSTNAME_MAX)];
    html_esc(s_cfg->wifi_hostname, host_esc, sizeof(host_esc));

    if (sta_up) {
        esp_netif_ip_info_t ip = { 0 };
        esp_netif_get_ip_info(sta, &ip);
        esp_netif_dns_info_t d1 = { 0 }, d2 = { 0 };
        esp_netif_get_dns_info(sta, ESP_NETIF_DNS_MAIN,   &d1);
        esp_netif_get_dns_info(sta, ESP_NETIF_DNS_BACKUP, &d2);
        char ip_s[16], gw_s[16], nm_s[16], d1_s[16], d2_s[16];
        esp_ip4addr_ntoa(&ip.ip,      ip_s, sizeof(ip_s));
        esp_ip4addr_ntoa(&ip.gw,      gw_s, sizeof(gw_s));
        esp_ip4addr_ntoa(&ip.netmask, nm_s, sizeof(nm_s));
        esp_ip4addr_ntoa(&d1.ip.u_addr.ip4, d1_s, sizeof(d1_s));
        esp_ip4addr_ntoa(&d2.ip.u_addr.ip4, d2_s, sizeof(d2_s));
        bool has_d2 = (d2.ip.u_addr.ip4.addr != 0) &&
                      (d2.ip.u_addr.ip4.addr != d1.ip.u_addr.ip4.addr);
        // SSID is up to 32 bytes; the escape buffer takes the full 6x worst
        // case (V2.6.24, was 66 which truncated quote-heavy joined SSIDs —
        // this one isn't even our own config, it's whatever AP we joined).
        // static per the V2.4.22 single-threaded-httpd pattern.
        static char ssid_esc[ESC_WORST(32)];
        char ssid_raw[33] = {0};
        memcpy(ssid_raw, ap.ssid, sizeof(ap.ssid));
        ssid_raw[32] = 0;
        html_esc(ssid_raw, ssid_esc, sizeof(ssid_esc));
        char phy[8];
        wifi_phy_str(&ap, phy, sizeof(phy));
        const char *bw = (ap.second == WIFI_SECOND_CHAN_NONE) ? "BW20" : "BW40";
        // AID lives in a separate API in IDF 6.0 (was a wifi_ap_record_t
        // member in 5.x). 0 = not associated / unknown.
        uint16_t aid = 0;
        esp_wifi_sta_get_aid(&aid);
        main_status_t st;
        main_status_snapshot(&st);
        snprintf(out, sz,
                 "<div class=\"info\"><h3>Network</h3>"
                 // AP SSID = this device's own fallback/AP-mode SSID (config
                 // ap_name); distinct from the "SSID:" below = the network it's
                 // joined to. Lives in the Network block (moved out of System).
                 "<b>AP SSID:</b> %s<br>"
                 "<b>SSID:</b> %s<br>"
                 "<b>Security:</b> %s &middot; PHY %s &middot; %s &middot; channel %d<br>"
                 "<b>BSSID:</b> %02x:%02x:%02x:%02x:%02x:%02x &nbsp; AID %u<br>"
                 "<b>RSSI:</b> %d dBm<br>"
                 "<b>Hostname:</b> %s<br>"
                 "<b>IP:</b> %s<br>"
                 "<b>Gateway:</b> %s<br>"
                 "<b>Network Mask:</b> %s<br>"
                 "<b>DNS:</b> %s%s%s<br>"
                 "<b>Reconnects:</b> %lu since boot<br>"
                 "<b>Certificate:</b> %s"
                 "</div>",
                 ap_name_esc,
                 ssid_esc,
                 wifi_auth_str(ap.authmode), phy, bw, (int)ap.primary,
                 ap.bssid[0], ap.bssid[1], ap.bssid[2],
                 ap.bssid[3], ap.bssid[4], ap.bssid[5],
                 (unsigned)aid,
                 (int)ap.rssi,
                 host_esc,
                 ip_s, gw_s, nm_s,
                 d1_s, has_d2 ? ", " : "", has_d2 ? d2_s : "",
                 (unsigned long)st.reconnects,
                 cert_status_html());
        return;
    }

    if (mode == WIFI_MODE_AP || mode == WIFI_MODE_APSTA) {
        esp_netif_t *apn = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
        esp_netif_ip_info_t ip = { 0 };
        if (apn) esp_netif_get_ip_info(apn, &ip);
        char ip_s[16];
        esp_ip4addr_ntoa(&ip.ip, ip_s, sizeof(ip_s));
        snprintf(out, sz, "<div class=\"info\"><h3>Network</h3><b>AP SSID:</b> %s<br><b>Hostname:</b> %s<br><b>IP:</b> %s (AP mode)<br><b>Certificate:</b> %s</div>",
                 ap_name_esc, host_esc, ip_s, cert_status_html());
        return;
    }

    snprintf(out, sz, "<div class=\"info\"><h3>Network</h3><b>Network:</b> No connection<br><b>Certificate:</b> %s</div>",
             cert_status_html());
}

// --- Device identity block ---------------------------------------------------
// All format_* helpers emit a complete self-wrapping <div class="info"> block
// so status_get can stream them sequentially via httpd_resp_send_chunk without
// needing a top-level body buffer. Empty output (e.g. tube disabled, no env
// sensor) is a single null terminator — the caller's strlen() sees 0, the
// chunk is skipped.
static void format_device(char *out, size_t sz) {
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    uint32_t flash_size = 0;
    esp_flash_get_size(NULL, &flash_size);
    const char *model = chip_model_str(chip.model);
    char feat[32]; feat[0] = 0;
    if (chip.features & CHIP_FEATURE_WIFI_BGN) strncat(feat, "WiFi ", sizeof(feat)-strlen(feat)-1);
    if (chip.features & CHIP_FEATURE_BLE)      strncat(feat, "BLE ",  sizeof(feat)-strlen(feat)-1);
    if (chip.features & CHIP_FEATURE_BT)       strncat(feat, "BT ",   sizeof(feat)-strlen(feat)-1);
    bool emb_flash = (chip.features & CHIP_FEATURE_EMB_FLASH) != 0;
    bool emb_psram = (chip.features & CHIP_FEATURE_EMB_PSRAM) != 0;
    if (emb_flash) strncat(feat, "EmbFlash ", sizeof(feat)-strlen(feat)-1);
    if (emb_psram) strncat(feat, "EmbPSRAM ", sizeof(feat)-strlen(feat)-1);
    // Strip trailing space.
    size_t fl = strlen(feat); if (fl && feat[fl-1] == ' ') feat[fl-1] = 0;

    const esp_app_desc_t *app = esp_app_get_description();
    const char *fw_date = app ? app->date : __DATE__;
    const char *fw_time = app ? app->time : __TIME__;

#if HAL_HAS_ANTENNA_SWITCH
    const char *antenna = s_cfg->use_external_antenna ? "EXTERNAL u.FL" : "internal PCB";
#else
    const char *antenna = "(N/A — internal only)";
#endif

    // V2.8.2: report the PSRAM the chip actually found, not a literal. The
    // string was hard-coded "8 MB" for every HAL_HAS_PSRAM board and so lied on
    // the six 2 MB boards (QT Py PICO, Heltec V4-R2, SparkFun Thing Plus S3,
    // TFT Feather, Feather V2, Feather S3 4MB/2MB); only FeatherS3-D, XIAO S3
    // and SparkFun C5 truly have 8 MB. Same call applog.c uses for its boot
    // line. Reads 0 if PSRAM init failed — honest, unlike the old literal.
#if HAL_HAS_PSRAM
    char psram[32];
    snprintf(psram, sizeof(psram), " &middot; %u MB PSRAM",
             (unsigned)(esp_psram_get_size() / (1024 * 1024)));
#else
    const char *psram = "";      // no PSRAM line at all on internal-RAM-only boards
#endif

    snprintf(out, sz,
        "<div class=\"info\"><h3>Device</h3>"
        "<b>Chip ID:</b> %s<br>"
        "<b>MAC:</b> %s<br>"
        "<b>Board:</b> %s<br>"
        "<b>Chip:</b> %s rev v%d.%d &middot; %d cores &middot; %s<br>"
        "<b>Memory:</b> %lu MB flash%s<br>"
        "<b>Firmware:</b> %s &nbsp; (built %s %s)<br>"
        "<b>Antenna:</b> %s"
        "</div>",
        s_chip_id,
        s_mac_str,
        BOARD_NAME,
        model, chip.revision / 100, chip.revision % 100, chip.cores, feat[0] ? feat : "?",
        (unsigned long)(flash_size / (1024 * 1024)),
        psram,
        VERSION_STR, fw_date, fw_time,
        antenna);
}

// --- System block ------------------------------------------------------------
// Uptime, reset reason, heap, NTP last-sync.
static void format_ago(int64_t now_unix, int64_t past_unix, char *out, size_t sz) {
    if (past_unix <= 0 || now_unix < past_unix) { snprintf(out, sz, "never"); return; }
    long s = (long)(now_unix - past_unix);
    if (s < 60)        snprintf(out, sz, "%lds ago", s);
    else if (s < 3600) snprintf(out, sz, "%ldm %lds ago", s / 60, s % 60);
    else if (s < 86400)snprintf(out, sz, "%ldh %ldm ago", s / 3600, (s / 60) % 60);
    else               snprintf(out, sz, "%ldd %ldh ago", s / 86400, (s / 3600) % 24);
}

static void format_wallclock(int64_t unix_t, char *out, size_t sz) {
    if (unix_t <= 0) { snprintf(out, sz, "—"); return; }
    time_t t = (time_t)unix_t;
    struct tm tm;
    localtime_r(&t, &tm);
    strftime(out, sz, "%Y-%m-%d %H:%M:%S", &tm);
}

static void format_system(char *out, size_t sz, unsigned long uptime_s, time_t now_wall) {
    uint32_t free_heap = esp_get_free_heap_size();
    uint32_t min_free  = esp_get_minimum_free_heap_size();
    uint32_t max_alloc = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    char uptime_buf[32];
    format_uptime(uptime_s, uptime_buf, sizeof(uptime_buf));

    // NTP last-sync. sntp_get_sync_status() returns COMPLETED briefly after
    // each callback then resets to RESET — which is misleading on a page that
    // refreshes infrequently. Better: just check whether the wall clock looks
    // sane (same predicate ntp_time_valid uses) and show the most recent
    // localtime sample.
    // now_wall is captured once in status_get so "clock now" and "Started+Uptime"
    // are rooted in the same timestamp — their arithmetic is always consistent.
    char ntp_line[96];
    if (ntp_time_valid()) {     // clock is real (NTP-synced or sane RTC carry-over)
        char ts[24];
        format_wallclock((int64_t)now_wall, ts, sizeof(ts));
        snprintf(ntp_line, sizeof(ntp_line), "synced &middot; clock now %s", ts);
    } else {
        snprintf(ntp_line, sizeof(ntp_line), "<span style='color:#c80'>not synced yet</span>");
    }

    // V2.5.22: append the boot wall-clock to the Uptime line. Boot epoch is
    // captured once at first NTP sync (ntp_boot_epoch()) so it never drifts:
    // recomputing now-uptime on every page load walks ~1s per few hours because
    // esp_timer counts raw crystal ticks while time(NULL) is NTP-slewed.
    char started_suffix[48] = "";
    time_t boot_epoch = ntp_boot_epoch();
    if (boot_epoch) {
        char started[24];
        format_wallclock((int64_t)boot_epoch, started, sizeof(started));
        snprintf(started_suffix, sizeof(started_suffix), " (Started %s)", started);
    }

    // V2.4.18: core dump line. Three render modes:
    //   - no dump:  "none"
    //   - dump:     "yes &middot; crashed: <time> &middot; <SZ> bytes &middot;
    //                task=<NAME> PC=0x... <reason> [download] [erase]"
    // The download link is always shown when a dump exists; the erase
    // button submits via a tiny form to /coredump_erase (CSRF-checked
    // POST) and reloads.
    // V2.4.22: cd_summary[320] + cd_line[640] = ~960 B moved from stack
    // to BSS. Same V2.4.20 fix pattern — large buffers on the httpd task's
    // 8 KB stack are fragile, and format_system is called from the `/`
    // handler which already pays the static-ified buf[1600] tax. Safe
    // because esp_http_server uses a single thread (httpd_thread runs all
    // URI handlers serially via select), so format_system is never
    // re-entered. Both branches of the if/else below always populate
    // cd_line before it's read, so no per-call zero-init needed.
    // 384 B (was 320) since the crash time joined the summary; with the ~241 B
    // of markup below it still fits cd_line.
    static char cd_summary[384];
    coredump_get_summary_html(cd_summary, sizeof(cd_summary));
    static char cd_line[640];
    if (coredump_have_dump()) {
        // Inline form for the erase button keeps the System block
        // self-contained — no JS, no separate page. The hidden submit
        // POSTs to /coredump_erase with same-origin so the CSRF check
        // succeeds; basic-auth is auto-attached by the browser since
        // the user already authenticated for /status.
        snprintf(cd_line, sizeof(cd_line),
            "<b>Core dump:</b> %s &middot; "
            "<a href=\"/coredump.elf\">download .elf</a> &middot; "
            "<form method=\"POST\" action=\"/coredump_erase\" "
            "style=\"display:inline\" "
            "onsubmit=\"return confirm('Erase core dump?');\">"
            "<button type=\"submit\">erase</button></form><br>",
            cd_summary);
    } else {
        snprintf(cd_line, sizeof(cd_line),
                 "<b>Core dump:</b> %s<br>", cd_summary);
    }

    // V2.4.28: I²C sensor-read-error counter. Climbs when env / PM / noise /
    // light reads fail at the top-level call site in do_tx_cycle. A
    // monotonically rising value points at marginal supply, flaky bus, or
    // a failing sensor — pair it with `reset_reason: BROWNOUT` to confirm
    // power vs bus suspicion.
    main_status_t st;
    main_status_snapshot(&st);

    // V2.8.0: this handler runs ON the httpd task, so the high-water mark
    // read here is the httpd task's own — after TLS handshakes on HTTPS
    // boards, which run on this task before any handler. Below ~1 KB means
    // the stack_size in http_server_start needs raising.
    const unsigned httpd_stack_free = (unsigned)uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t);

    snprintf(out, sz,
             "<div class=\"info\"><h3>System</h3>"
             "<b>Uptime:</b> %s%s<br>"
             "<b>Reset reason:</b> %s<br>"
             "%s"   // core-dump line (V2.4.18)
             "<b>Free heap:</b> %lu bytes<br>"
             "<b>Min free heap:</b> %lu bytes<br>"
             "<b>Max allocation:</b> %lu bytes<br>"
             "<b>httpd stack headroom:</b> %u bytes<br>"
             "<b>I²C errors:</b> %lu since boot<br>"
             "<b>NTP:</b> %s<br>"
             // V2.4.9: resolved display layout mode. Shows what display.c
             // picked at boot (e.g. "auto (resolved: rotation)" or
             // "radiation (forced)") so the user can confirm the runtime
             // decision without digging into /log.
             "<b>Display layout:</b> %s<br>"
             // V2.6.30: attached panel identity (probe result, e.g. "SerLCD
             // 20x4 @0x72"), so a fleet sweep over /status answers "which
             // display is on this node" without serial access to the boot log.
             "<b>Display hardware:</b> %s"
             "</div>",
             uptime_buf, started_suffix,
             reset_reason_str(esp_reset_reason()),
             cd_line,
             (unsigned long)free_heap,
             (unsigned long)min_free,
             (unsigned long)max_alloc,
             httpd_stack_free,
             (unsigned long)st.i2c_errors,
             ntp_line,
             display_mode_str(),
             display_backend_str());
}

// --- Cycle block -------------------------------------------------------------
static void format_cycle(char *out, size_t sz, unsigned long uptime_ms) {
    main_status_t st;
    main_status_snapshot(&st);

    char wall[32], ago[24];
    format_wallclock(st.last_cycle_at, wall, sizeof(wall));
    format_ago((int64_t)time(NULL), st.last_cycle_at, ago, sizeof(ago));

    // V2.8.14: with LoRaWAN running, the cycle follows the LoRaWAN schedule
    // (main.c), not the configured tx_interval_ms — show the one in use.
    const uint32_t lw_ms = lorawan_cycle_interval_ms();
    // cppcheck-suppress knownConditionTrueFalse ; always 0 only on boards without LoRaWAN (lorawan.h stub)
    const uint32_t interval_ms = lw_ms ? lw_ms : s_cfg->tx_interval_ms;
    char interval[96];
    // cppcheck-suppress knownConditionTrueFalse ; as above — real on the LoRaWAN boards
    if (lw_ms) {
        lorawan_status_t lw;
        lorawan_get_status(&lw);
        snprintf(interval, sizeof(interval),
                 "%lu min &mdash; LoRaWAN schedule for SF%u (limits air time, TTN Fair Use)",
                 (unsigned long)(lw_ms / 60000u), (unsigned)lw.cycle_sf);
    } else {
        snprintf(interval, sizeof(interval), "%lu ms", (unsigned long)interval_ms);
    }

    // Next cycle = last + interval. If we haven't run yet, "—".
    char next_line[64];
    if (st.last_cycle_ms == 0) {
        snprintf(next_line, sizeof(next_line), "—");
    } else {
        // V2.8.27: difference in unsigned 32-bit, then signed — casting each
        // operand to long first overflowed when they straddled 24.8 / 49.7 days.
        long remaining_ms = (long)(int32_t)((uint32_t)(st.last_cycle_ms + interval_ms) -
                                            (uint32_t)uptime_ms);
        if (remaining_ms < 0) remaining_ms = 0;
        snprintf(next_line, sizeof(next_line), "in %lds", remaining_ms / 1000);
    }

    snprintf(out, sz,
        "<div class=\"info\"><h3>Cycle</h3>"
        "<b>Cycle #:</b> %lu<br>"
        "<b>Last dt:</b> %lu ms<br>"
        "<b>Interval:</b> %s<br>"
        "<b>Last cycle:</b> %s &nbsp; (%s)<br>"
        "<b>Next cycle:</b> %s"
        "</div>",
        (unsigned long)st.cycles,
        (unsigned long)st.last_dt_ms,
        interval,
        wall, ago,
        next_line);
}

// --- Radiation block (only when tube is enabled) -----------------------------
static void format_radiation(char *out, size_t sz) {
    if (!tube_is_enabled()) { out[0] = 0; return; }

    main_status_t st;
    main_status_snapshot(&st);

    // HV pulses per minute over the last cycle window. dt_ms == 0 means no
    // cycle has run yet; show a dash so we don't divide by zero. V2.4.27:
    // uses `last_hv_pulses_delta` (per-cycle) instead of `last_hv_pulses`
    // (cumulative-since-boot) — the previous form divided the cumulative
    // counter by one cycle's duration, producing a number that grew
    // unboundedly with uptime instead of the intended pulses/min rate.
    char hv_line[64];
    if (st.last_dt_ms > 0) {
        float hv_per_min = (float)st.last_hv_pulses_delta * 60000.0f / (float)st.last_dt_ms;
        snprintf(hv_line, sizeof(hv_line), "%.1f / min  (cumulative %lu)",
                 hv_per_min, (unsigned long)st.last_hv_pulses);
    } else {
        snprintf(hv_line, sizeof(hv_line), "—  (cumulative %lu)",
                 (unsigned long)st.last_hv_pulses);
    }

    // V2.5.16: width-filter indicator — only shown when the filter is active.
    // Makes it obvious on the page that the CPM above is POST-filter, and what
    // the pre-filter value was, so the effect is visible without the syslog.
    char filt_line[128];
    if (st.pcnt_filtering) {
        snprintf(filt_line, sizeof(filt_line),
                 "<b>PCNT width filter:</b> ON @%lu ns &mdash; raw CPM %lu "
                 "&rarr; filtered %lu<br>",
                 (unsigned long)st.pcnt_filter_width_ns,
                 (unsigned long)st.last_cpm_raw, (unsigned long)st.last_cpm);
    } else {
        filt_line[0] = 0;
    }

    snprintf(out, sz,
        "<div class=\"info\"><h3>Radiation</h3>"
        "<b>Tube:</b> enabled &middot; %s%s<br>"
        "<b>CPM:</b> %lu<br>"
        "%s"
        "<b>Dose rate:</b> %.3f µSv/h<br>"
        "<b>HV pulses:</b> %s"
        "</div>",
        tube_type_name(s_cfg->tube_type),   // V2.6.1: show the selected tube
        st.last_hv_error ? " &middot; <span style='color:#c00;font-weight:bold'>HV ERROR</span>" : "",
        (unsigned long)st.last_cpm, filt_line, st.last_usvph,
        hv_line);
}

// --- Environment block -------------------------------------------------------
static void format_environment(char *out, size_t sz) {
    if (!env_sensor_present()) { out[0] = 0; return; }
    main_status_t st;
    main_status_snapshot(&st);
    if (!st.have_env) {
        snprintf(out, sz,
            "<div class=\"info\"><h3>Environment</h3>"
            "<b>Sensor:</b> %s<br>"
            "awaiting first cycle..."
            "</div>", env_sensor_name());
        return;
    }
    snprintf(out, sz,
        "<div class=\"info\"><h3>Environment</h3>"
        "<b>Sensor:</b> %s<br>"
        "<b>Temperature:</b> %.2f °C<br>"
        "<b>Humidity:</b> %.2f %%<br>"
        "<b>Pressure:</b> %.2f hPa"
        "</div>",
        env_sensor_name(),
        st.env_t,
        st.env_h,
        st.env_p / 100.0f);
}

// The multi-segment formatters below (ALS / GNSS / PM / ...) accumulate with
// util.h's buf_append(), never the bare `n += snprintf` pattern (V2.5.20
// review R4: on truncation it pushes n past sz and `sz - n` underflows).
// V2.8.33: was a file-local append_safe copy, forward-declared here.

// --- Ambient light block ----------------------------------------------------
// Two possible sources, both shown when present:
//   * VEML7700 (I²C, any board, fixed 0x10) — accurate lux + raw ALS + white
//   * ALS-PT19 (FeatherS3-D analog, GPIO 4) — rough lux from voltage divider
//
// Reads happen on every /status request — VEML7700 is two short I²C reads
// (~1 ms total at 400 kHz), ALS-PT19 is a ~10 µs ADC oneshot. Fresh data
// for a page that's only loaded when the user opens it. The whole block
// is skipped if neither sensor is present.
static void format_als(char *out, size_t sz) {
    bool have_veml = veml7700_present();
    bool have_pt19 = als_present();
    if (!have_veml && !have_pt19) { out[0] = 0; return; }

    int n = buf_append(out, sz, 0, "<div class=\"info\"><h3>Ambient light</h3>");

    if (have_veml) {
        uint16_t als_raw = 0, white_raw = 0;
        float    lux = 0.0f;
        if (veml7700_read(&als_raw, &white_raw, &lux) == ESP_OK) {
            n = buf_append(out, sz, n,
                "<b>Sensor:</b> VEML7700 (I²C, 0x10)<br>"
                "<b>Reading:</b> %.1f lux (raw ALS=%u, white=%u, %s)",
                (double)lux, (unsigned)als_raw, (unsigned)white_raw,
                als_brightness_label(lux));
        } else {
            n = buf_append(out, sz, n,
                "<b>Sensor:</b> VEML7700 (I²C, 0x10)<br>read failed");
        }
        if (have_pt19) n = buf_append(out, sz, n, "<br><br>");
    }

    if (have_pt19) {
        uint32_t mv = 0;
        float    lux = 0.0f;
        if (als_read(NULL, &mv, &lux) == ESP_OK) {
            n = buf_append(out, sz, n,
                "<b>Sensor:</b> ALS-PT19 (analog, GPIO 4)<br>"
                "<b>Reading:</b> %lu mV (~%d lux, %s)",
                (unsigned long)mv, (int)lux, als_brightness_label(lux));
        } else {
            n = buf_append(out, sz, n,
                "<b>Sensor:</b> ALS-PT19 (analog, GPIO 4)<br>read failed");
        }
    }

    buf_append(out, sz, n, "</div>");
}

// --- Battery (MAX17048 fuel gauge, FeatherS3-D only) -----------------------
// V2.6.6: presence is the user-set `batt_present` config bool (see
// fuel_gauge.h for why VCELL alone can't auto-detect this), so this block
// is simply absent on every other board and on a FeatherS3-D where the user
// hasn't ticked "Battery attached". Read happens on every /status request,
// same cost class as the ambient-light block above it.
static void format_battery(char *out, size_t sz) {
    if (!fuel_gauge_present()) { out[0] = 0; return; }

    float volts = 0.0f, soc = 0.0f, rate = 0.0f;
    if (fuel_gauge_read(&volts, &soc, &rate) != ESP_OK) {
        int n = buf_append(out, sz, 0, "<div class=\"info\"><h3>Battery</h3>");
        buf_append(out, sz, n, "<b>Sensor:</b> MAX17048 (I²C, 0x36)<br>read failed</div>");
        return;
    }

    int n = buf_append(out, sz, 0, "<div class=\"info\"><h3>Battery</h3>");
    n = buf_append(out, sz, n,
        "<b>Sensor:</b> MAX17048 (I²C, 0x36)<br>"
        "<b>Voltage:</b> %.3f V<br>"
        "<b>Charge:</b> %.1f %%<br>"
        "<b>Rate:</b> %+.2f %%/hr (%s)",
        (double)volts, (double)soc, (double)rate,
        rate > 0.0f ? "charging" : (rate < 0.0f ? "discharging" : "idle"));
    buf_append(out, sz, n, "</div>");
}

// --- GNSS / position block --------------------------------------------------
// V2.5.8: shown only when a GNSS receiver was auto-detected at boot. Reads the
// cached fix snapshot — no I²C here; the receiver is drained on the main
// service task. Until the first valid fix we show the acquisition state
// (satellite count climbs as the receiver locks on).
static void format_gnss(char *out, size_t sz) {
    if (!gnss_present()) { out[0] = 0; return; }

    gnss_fix_t f;
    gnss_get_fix(&f);

    int n = buf_append(out, sz, 0,
        "<div class=\"info\"><h3>GNSS / Position</h3>"
        "<b>Sensor:</b> %s (I²C, 0x%02X)<br>",
        gnss_chip_name(), gnss_i2c_addr());

    // Unique chip ID — MAX-M10S only (UBX-SEC-UNIQID); empty for the PA1010D.
    const char *serial = gnss_serial();
    if (serial[0]) {
        n = buf_append(out, sz, n, "<b>Serial:</b> 0x%s<br>", serial);
    }

    if (!f.valid) {
        n = buf_append(out, sz, n,
            "<b>Fix:</b> acquiring… (%u satellites visible)", (unsigned)f.sats);
    } else {
        char utc[32] = "—";
        if (f.utc > 0) {
            struct tm tm_utc;
            gmtime_r(&f.utc, &tm_utc);
            strftime(utc, sizeof(utc), "%Y-%m-%dT%H:%M:%SZ", &tm_utc);
        }
        n = buf_append(out, sz, n,
            "<b>Fix:</b> %s, %u satellites, HDOP %.1f<br>"
            "<b>Position:</b> %.6f, %.6f "
            "(<a href=\"https://www.openstreetmap.org/?mlat=%.6f&amp;mlon=%.6f"
            "#map=15/%.6f/%.6f\" target=\"_blank\" rel=\"noopener\">map</a>)<br>"
            "<b>Altitude:</b> %.0f m MSL<br>"
            "<b>UTC:</b> %s",
            f.fix_3d ? "3D" : "2D", (unsigned)f.sats, (double)f.hdop,
            f.lat, f.lon, f.lat, f.lon, f.lat, f.lon,
            (double)f.alt_m, utc);
    }

    // V2.5.11: no "system time source" line — GNSS no longer sets the clock
    // (NTP is the sole source). The UTC above is the receiver's reported time.
    buf_append(out, sz, n, "</div>");
}

// --- SD logger block (standalone mode) --------------------------------------
// V2.6.19: standalone-mode CSV logging status (design spec §7). Board- AND
// mode-gated: sd_logger_get_status() only ever has real data on
// HAL_HAS_SD_CARD boards with standalone_sd ticked — everywhere else the
// fields sit at their zero/empty init forever (sd_logger.h), so showing the
// card there would just be permanent, misleading clutter. This is the only
// place a field node without a permanent AP can see logging health without
// pulling the card; a dedicated OLED page is deliberately deferred (spec §7).
#if HAL_HAS_SD_CARD
static void format_sd_logger(char *out, size_t sz) {
    if (!s_cfg->standalone_sd) { out[0] = 0; return; }

    sd_logger_status_t sd;
    sd_logger_get_status(&sd);

    int n = buf_append(out, sz, 0,
        "<div class=\"info\"><h3>SD Logger</h3>"
        "<b>SD card:</b> %s<br>",
        sd.mounted ? "mounted" : "NOT MOUNTED");

    if (sd.filename[0]) {
        // Device-generated (chip-id + UTC timestamp, sd_logger.h) — same
        // no-escape treatment as the GNSS serial/chip-id strings above,
        // not user-supplied config text.
        n = buf_append(out, sz, n, "<b>CSV file:</b> %s<br>", sd.filename);
    } else if (sd.mounted) {
        // File creation waits for the first GNSS clock sync (sd_logger.h) —
        // an empty name while mounted means "no fix yet", not a fault.
        n = buf_append(out, sz, n,
            "<b>CSV file:</b> &mdash; (waiting for GPS fix)<br>");
    }

    n = buf_append(out, sz, n,
        "<b>Rows written:</b> %lu", (unsigned long)sd.rows_written);

    if (sd.last_err != 0) {
        // V2.6.22 (M2): the two error domains sd_logger mixes into last_err
        // render differently — one bare %d showed ESP_ERR_TIMEOUT (0x107)
        // as a baffling "263" that reads like an errno.
        if (sd.last_err_is_esp) {
            n = buf_append(out, sz, n,
                "<br><b>Last error:</b> %s (streak %lu)",
                esp_err_to_name(sd.last_err), (unsigned long)sd.fail_streak);
        } else {
            n = buf_append(out, sz, n,
                "<br><b>Last error:</b> errno %d (%s) (streak %lu)",
                sd.last_err, strerror(sd.last_err),
                (unsigned long)sd.fail_streak);
        }
    }

    buf_append(out, sz, n, "</div>");
}
#endif

// --- Noise block -------------------------------------------------------------
static void format_noise(char *out, size_t sz) {
    if (!noise_sensor_present()) { out[0] = 0; return; }
    noise_sample_t n;
    if (noise_sensor_get_last_sample(&n) != ESP_OK) {
        snprintf(out, sz,
            "<div class=\"info\"><h3>Noise</h3>"
            "<b>Sensor:</b> %s<br>"
            "first window still integrating..."
            "</div>", noise_sensor_name());
        return;
    }
    snprintf(out, sz,
        "<div class=\"info\"><h3>Noise</h3>"
        "<b>Sensor:</b> %s (%s)<br>"
        "<b>LAeq:</b> %.1f dB(A)<br>"
        "<b>LA min / max:</b> %.1f / %.1f dB(A)"
        "</div>",
        noise_sensor_name(), noise_sensor_version(),
        n.laeq, n.la_min, n.la_max);
}

// --- SGP41 gas (NOx) block -----------------------------------------------
static void format_sgp41(char *out, size_t sz) {
    if (!sgp41_present()) { out[0] = 0; return; }
    int32_t nox_index;
    if (sgp41_get_nox_index(&nox_index) != ESP_OK) {
        // V2.6.15: distinguish first-boot warmup from a sensor that was
        // working and has since gone unresponsive (age-based cache
        // staleness in sgp41_get_nox_index()) — a fixed wording would
        // mislead hours/days into uptime.
        snprintf(out, sz,
            "<div class=\"info\"><h3>Gas (SGP41)</h3>%s"
            "</div>",
            sgp41_had_valid_reading() ? "sensor unresponsive"
                                       : "conditioning / warming up...");
        return;
    }
    snprintf(out, sz,
        "<div class=\"info\"><h3>Gas (SGP41)</h3>"
        "<b>NOx index:</b> %ld"
        "</div>",
        (long)nox_index);
}

// --- MQTT block --------------------------------------------------------------
//
// V2.4.4 (Phase 3): /status row for the MQTT client added in V2.4.2. Skipped
// when the user hasn't enabled MQTT — keeps the page tight on Madavi-only
// devices. Reads only from mqtt.c's connect-state flag + publish counter,
// never touches the broker from this HTTP-handler context (no I/O blocking).
static void format_mqtt(char *out, size_t sz) {
    if (!s_cfg->mqtt_enable) { out[0] = 0; return; }

    const bool connected = mqtt_is_connected();
    const uint32_t pubs  = mqtt_publish_count();
    // V2.8.5: a client that mqtt_init() refused to start (today: TLS Mode B
    // with no CA certificate) says WHY instead of a bare "disconnected".
    const char *cfg_err = mqtt_config_error();
    static char state_err[160];
    if (cfg_err) {
        snprintf(state_err, sizeof(state_err),
                 "<span style='color:#c00'>not started &mdash; %s</span>", cfg_err);
    }
    const char *state_html = cfg_err ? state_err
        : connected
        ? "<span style='color:#080'>connected</span>"
        : "<span style='color:#c00'>disconnected</span>";
    // V2.8.5: broker and topic prefix are user-entered config strings, so
    // they are HTML-escaped like ap_name / wifi_hostname on this page (they
    // went in raw before — a `<` or `"` in either broke the page). Static,
    // not stack, per the V2.4.22 pattern: all handlers share one 8 KB task.
    static char broker_esc[ESC_WORST(CFG_MQTT_HOST_MAX)];
    static char prefix_esc[ESC_WORST(CFG_MQTT_PFX_MAX)];
    html_esc(s_cfg->mqtt_broker,       broker_esc, sizeof(broker_esc));
    html_esc(s_cfg->mqtt_topic_prefix, prefix_esc, sizeof(prefix_esc));
    const char *broker_html = (s_cfg->mqtt_broker[0])
        ? broker_esc
        : "<i>(not set)</i>";

    // V2.4.6: TLS status row. Compact one-liner — full config lives on /config.
    const char *tls_html;
    if (!s_cfg->mqtt_tls_enable) {
        tls_html = "<span style='color:#888'>off (plain MQTT)</span>";
    } else {
        switch (s_cfg->mqtt_tls_mode) {
            case 0:  tls_html = "<span style='color:#080'>on &mdash; Mode A (Mozilla CA bundle)</span>"; break;
            case 1:  tls_html = s_cfg->mqtt_tls_ca[0]
                         ? "<span style='color:#080'>on &mdash; Mode B (custom CA cert)</span>"
                         : "<span style='color:#c00'>on &mdash; Mode B, but no CA cert configured</span>";
                     break;
            case 2:  tls_html = "<span style='color:#c80'>on &mdash; Mode D (skip verification)</span>"; break;
            default: tls_html = "<span style='color:#c00'>on &mdash; unknown mode</span>";              break;
        }
    }

    snprintf(out, sz,
        "<div class=\"info\"><h3>MQTT</h3>"
        "<b>Broker:</b> %s:%lu<br>"
        "<b>State:</b> %s<br>"
        "<b>Publishes since boot:</b> %lu<br>"
        "<b>Topic prefix:</b> <code>%s</code><br>"
        "<b>HA Discovery:</b> %s<br>"
        "<b>TLS:</b> %s"
        "</div>",
        broker_html, (unsigned long)s_cfg->mqtt_port,
        state_html,
        (unsigned long)pubs,
        s_cfg->mqtt_topic_prefix[0] ? prefix_esc : "<i>(empty)</i>",
        s_cfg->mqtt_ha_discovery ? "enabled" : "disabled",
        tls_html);
}

// --- Uploads block -----------------------------------------------------------
//
// Per-target succeeded/attempted + last_rc + breaker state, plus FTPS line.
// Targets that aren't enabled in config are omitted (keeps the block tight).
static bool target_enabled(tx_target_id_t id) {
    switch (id) {
        case TX_TARGET_MADAVI:  return s_cfg->send_madavi;
        case TX_TARGET_SENSORC: return s_cfg->send_sensorc;
        case TX_TARGET_RADMON:  return s_cfg->send_radmon;
        case TX_TARGET_OSM:     return s_cfg->send_osm;
        case TX_TARGET_OSM_STAGING: return s_cfg->send_osm_staging;
        case TX_TARGET_AQI:     return s_cfg->send_aqi;
        case TX_TARGET_GMC:        return s_cfg->send_gmc;
        case TX_TARGET_THINGSPEAK: return s_cfg->send_thingspeak;
        case TX_TARGET_THINGSPEAK_PM: return s_cfg->send_thingspeak_pm;
        default:                return false;
    }
}

// --- CPM history graph data (V2.5.6) -----------------------------------------
// Emits the minute + hour rings as a JS object for the inline SVG graph
// (STATUS_GRAPH). Empty when the tube is disabled — the dust node has no
// radiation history. Values are CPM, only the valid ring entries, oldest..newest.
static void format_history_data(char *out, size_t sz) {
    if (!tube_is_enabled()) { out[0] = 0; return; }
    history_snapshot_t h;
    history_get(&h);
    int n = buf_append(out, sz, 0, "<script>var H={min:[");
    for (uint8_t i = 0; i < h.min_count; i++)
        n = buf_append(out, sz, n, "%s%u", i ? "," : "", (unsigned)h.cpm_min[i]);
    n = buf_append(out, sz, n, "],hour:[");
    for (uint8_t i = 0; i < h.hour_count; i++)
        n = buf_append(out, sz, n, "%s%u", i ? "," : "", (unsigned)h.cpm_hour[i]);
    buf_append(out, sz, n, "]};</script>");
}

static void format_uploads(char *out, size_t sz) {
    int n = buf_append(out, sz, 0,
        "<div class=\"info\"><h3>Uploads</h3>"
        "<table class=u>"
        "<tr><th align=left>Target</th>"
        "<th class=ar>OK / Attempted</th>"
        "<th class=ar>Last rc</th>"
        "<th class=ar>Breaker</th></tr>");

    for (int i = 0; i < TX_TARGET_COUNT; i++) {
        if (!target_enabled(i)) continue;
        tx_target_stats_t s;
        tx_get_stats(i, &s);
        const char *breaker_html =
            (s.breaker_open_cycles == 0) ? "<span class=g>closed</span>" : NULL;
        char breaker_buf[80];
        if (!breaker_html) {
            snprintf(breaker_buf, sizeof(breaker_buf),
                     "<b class=o>open (%d cyc)</b>",
                     s.breaker_open_cycles);
            breaker_html = breaker_buf;
        }
        const char *rc_class =
            (s.attempted == 0)                            ? "d" :
            (s.last_rc >= 200 && s.last_rc < 300)         ? "g" :
            (s.last_rc == -1)                             ? "r" :
                                                            "o";
        char rc_buf[16];
        if (s.attempted == 0)                  snprintf(rc_buf, sizeof(rc_buf), "—");
        else if (s.last_rc == TX_RC_NO_ANSWER) snprintf(rc_buf, sizeof(rc_buf), "no answer");
        else                                   snprintf(rc_buf, sizeof(rc_buf), "%d", s.last_rc);

        n = buf_append(out, sz, n,
            "<tr><td>%s</td>"
            "<td class=ar>%lu / %lu</td>"
            "<td class=\"ar %s\">%s</td>"
            "<td class=ar>%s</td></tr>",
            tx_target_name(i),
            (unsigned long)s.succeeded, (unsigned long)s.attempted,
            rc_class, rc_buf,
            breaker_html);
    }
    n = buf_append(out, sz, n, "</table>");

    // FTPS line — separate from the table because it has its own cadence.
    if (s_cfg->ftp_enabled) {
        log_ftp_stats_t f;
        log_ftp_get_stats(&f);
        char wall[32], ago[24], next_buf[32];
        if (f.have_last) {
            format_wallclock(f.last_at, wall, sizeof(wall));
            format_ago((int64_t)time(NULL), f.last_at, ago, sizeof(ago));
        } else {
            snprintf(wall, sizeof(wall), "never");
            ago[0] = 0;
        }
        // next_due_ms is monotonic uptime ms. Convert to a duration string
        // mirroring format_ago's H/M/S split (V2.3.24 — was "in Nseconds"
        // only, awkward at hourly cadence).
        unsigned long uptime_ms = (unsigned long)(esp_timer_get_time() / 1000LL);
        long remaining_ms = (long)(f.next_due_ms - uptime_ms);
        if (remaining_ms < 0) remaining_ms = 0;
        long rs = remaining_ms / 1000;
        if      (rs < 60)    snprintf(next_buf, sizeof(next_buf), "in %lds", rs);
        else if (rs < 3600)  snprintf(next_buf, sizeof(next_buf), "in %ldm %lds", rs / 60, rs % 60);
        else if (rs < 86400) snprintf(next_buf, sizeof(next_buf), "in %ldh %ldm", rs / 3600, (rs / 60) % 60);
        else                 snprintf(next_buf, sizeof(next_buf), "in %ldd %ldh", rs / 86400, (rs / 3600) % 24);
        // V2.8.40: say what a due upload waits for instead of an "in 0s" that
        // never moves (waiting for WiFi / the clock, paused until restart after
        // a failed update, or no server set). Literals, not next_buf: the
        // longest does not fit its 32 bytes.
        const char *next_txt = next_buf;
        switch (f.next_state) {
            case LOG_FTP_NEXT_WAIT_WIFI:  next_txt = "due, waiting for WiFi"; break;
            case LOG_FTP_NEXT_WAIT_CLOCK: next_txt = "due, waiting for the clock (NTP)"; break;
            case LOG_FTP_NEXT_WAIT_MQTT:  next_txt = "due, waiting for MQTT to finish connecting"; break;
            case LOG_FTP_NEXT_PAUSED:     next_txt = "paused until restart (firmware update)"; break;
            case LOG_FTP_NEXT_NO_SERVER:  next_txt = "none (no server set)"; break;
            case LOG_FTP_NEXT_SCHEDULED:  default: break;
        }

        const char *result_html;
        if (!f.have_last)         result_html = "—";
        else if (f.last_ok)       result_html = "<span class=g>OK</span>";
        else                      result_html = "<span class=r>FAIL</span>";

        n = buf_append(out, sz, n,
            "<br><b>FTP%s:</b> last %s%s%s &middot; %lu bytes &middot; result %s &middot; next %s",
            s_cfg->ftp_tls ? "S" : "",
            wall,
            f.have_last ? " (" : "",
            f.have_last ? ago  : "",
            (unsigned long)f.last_bytes,
            result_html,
            next_txt);
        if (f.have_last) {
            n = buf_append(out, sz, n, ")");
        }
    }
    buf_append(out, sz, n, "</div>");
}

// --- LoRaWAN block (V2.6.23, T8; HAL_HAS_LORAWAN boards only) ----------------
//
// HAL_HAS_LORAWAN-gated so the other boards' /status pages stay byte-
// identical (lorawan_get_status()'s no-op stub would otherwise render a
// "disabled" card everywhere there's no radio to disable). Modeled on the
// adjacent format_mqtt() — a single target's state, not a multi-row table
// like format_uploads(), since there's exactly one LoRaWAN radio per node.
#if HAL_HAS_LORAWAN
static void format_lorawan(char *out, size_t sz) {
    lorawan_status_t st;
    lorawan_get_status(&st);

    const char *state_class =
        (st.state == LORAWAN_ST_JOINED)   ? "g" :
        (st.state == LORAWAN_ST_JOINING)  ? "o" :
        (st.state == LORAWAN_ST_DISABLED) ? "d" : "r";   // no_config / hw_fail

    int n = buf_append(out, sz, 0,
        "<div class=\"info\"><h3>LoRaWAN (TTN)</h3>"
        "<b>State:</b> <span class=\"%s\">%s</span><br>"
        "<b>Region:</b> %s, sub-band %u<br>",
        state_class, lorawan_state_name(st.state),
        lorawan_region_name(st.region), (unsigned)st.subband);

    if (st.state == LORAWAN_ST_JOINED) {
        n = buf_append(out, sz, n, "<b>DevAddr:</b> %08lx<br>", (unsigned long)st.dev_addr);
    }

    n = buf_append(out, sz, n,
        "<b>Join attempts:</b> %lu<br>"
        "<b>Uplinks sent:</b> %lu<br>"
        "<b>Duty-skipped:</b> %lu<br>"
        "<b>Failed:</b> %lu",
        (unsigned long)st.join_attempts,
        (unsigned long)st.uplinks_sent,
        (unsigned long)st.duty_skipped,
        (unsigned long)st.failed);
    if (st.last_error != 0) {
        n = buf_append(out, sz, n, " (last error %d)", (int)st.last_error);
    }

    // format_ago() already renders "never" for a <=0 timestamp — matches
    // last_uplink_at's "0 = never" contract (lorawan.h).
    char ago[24];
    format_ago((int64_t)time(NULL), st.last_uplink_at, ago, sizeof(ago));
    n = buf_append(out, sz, n, "<br><b>Last uplink:</b> %s", ago);

    // last_dl_rssi == 0 means no downlink has ever been seen (lorawan.h).
    // V2.8.12: MAC-only downlinks count too; age is uptime-based, so it is
    // right even on a LoRaWAN-only node whose clock still reads 1970.
    if (st.last_dl_rssi != 0) {
        uint32_t ago_min = 0;
        if (st.last_dl_uptime_s != 0) {
            const uint32_t up_s = (uint32_t)(esp_timer_get_time() / 1000000LL);
            ago_min = (up_s - st.last_dl_uptime_s) / 60u;
        }
        n = buf_append(out, sz, n,
            "<br><b>Last downlink:</b> RSSI %.0f dBm%s, SNR %.1f dB, %lu min ago",
            (double)st.last_dl_rssi,
            lorawan_dl_rssi_includes_lna() ? " (incl. ~24 dB LNA gain)" : "",   // V2.8.19
            (double)st.last_dl_snr, (unsigned long)ago_min);
    }
    if (st.state == LORAWAN_ST_JOINED) {
        // 64 = the node starts asking "do you hear me?" (ADRACKReq); RadioLib's
        // ADR backoff then (from 96) restores max TX power if it was lowered,
        // and lowers the data rate one step every 32 further uplinks.
        n = buf_append(out, sz, n,
            "<br><b>Uplinks since last downlink:</b> %lu"
            "<br><b>Air time (24 h):</b> %.1f s (TTN Fair Use: 30 s)",
            (unsigned long)st.uplinks_since_dl, (double)st.airtime_24h_ms / 1000.0);
    }
    // V2.8.14: the TX-cycle interval LoRaWAN imposes (0 = it imposes none).
    if (st.cycle_interval_ms != 0) {
        char dr_mode[24] = "ADR";
        if (st.fixed_dr) snprintf(dr_mode, sizeof(dr_mode), "fixed DR%u", (unsigned)st.fixed_dr_value);
        n = buf_append(out, sz, n,
            "<br><b>Uplink interval:</b> %lu min (SF%u, %s)",
            (unsigned long)(st.cycle_interval_ms / 60000u), (unsigned)st.cycle_sf, dr_mode);
    }

    buf_append(out, sz, n, "</div>");
}
#endif

// Favicon — radiation trefoil ☢ (U+2622) on yellow, served as SVG.
static const char s_favicon_svg[] =
    "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 100 100'>"
    "<rect width='100' height='100' rx='14' fill='#FFE000'/>"
    "<text x='50' y='82' font-size='80' text-anchor='middle' fill='#111'>"
    "\xe2\x98\xa2"   // UTF-8 for ☢
    "</text></svg>";

static esp_err_t favicon_get(httpd_req_t *req) {
#if HAL_HAS_HTTPS
    // Not access-logged (one per page load would be noise), but it IS a
    // served request: without this a connection whose only request was the
    // icon would be reported as "closed before any request".
    if (req->handle == s_server) tls_sess_mark_served(httpd_req_to_sockfd(req));
#endif
    httpd_resp_set_type(req, "image/svg+xml");
    httpd_resp_set_hdr(req, "Cache-Control", "max-age=86400");
    return httpd_resp_send(req, s_favicon_svg, HTTPD_RESP_USE_STRLEN);
}

// PM sensor status block. Emits a self-contained <div class="info"> if a PM
// sensor is connected, otherwise an empty string (caller drops it cleanly into
// the page). Reads only from the cache populated by the cycle thread — never
// touches I²C from this HTTP-handler context.
static void format_pm_info(char *out, size_t sz) {
    if (!pm_sensor_present()) {
        out[0] = 0;
        return;
    }
    pm_sensor_status_t st;
    bool have_status = (pm_sensor_get_last_status(&st) == ESP_OK);
    pm_sample_t pm;
    bool have_sample = (pm_sensor_get_last_sample(&pm) == ESP_OK);

    // Pretty status badges with colour. Red for hard faults so they jump out;
    // orange for the soft "fan speed warning"; green for OK. CSS is inline
    // because the parent page only carries minimal styling.
    const char *fan_html =
        !have_status            ? "<span style='color:#888'>unknown</span>" :
        st.fan_fail             ? "<span style='color:#c00;font-weight:bold'>FAULT</span>" :
        st.fan_speed_warn       ? "<span style='color:#c80;font-weight:bold'>SPEED WARN</span>" :
                                  "<span style='color:#080'>OK</span>";
    const char *laser_html =
        !have_status            ? "<span style='color:#888'>unknown</span>" :
        st.laser_fail           ? "<span style='color:#c00;font-weight:bold'>FAULT</span>" :
                                  "<span style='color:#080'>OK</span>";

    int n = buf_append(out, sz, 0,
        "<div class=\"info\"><h3>Particulate matter</h3>"
        "<b>Sensor:</b> %s<br>"
        "<b>Fan:</b> %s<br>"
        "<b>Laser:</b> %s<br>"
        "<b>Status raw:</b> <code>0x%08lx</code><br>",
        pm_sensor_name(), fan_html, laser_html,
        have_status ? (unsigned long)st.raw : 0UL);

    if (have_sample) {
        n = buf_append(out, sz, n,
            "<b>PM1.0 / PM2.5 / PM4.0 / PM10:</b> "
            "%.1f / %.1f / %.1f / %.1f µg/m³<br>"
            "<b>Typical particle size:</b> %.2f µm<br>",
            pm.pm1_0, pm.pm2_5, pm.pm4_0, pm.pm10, pm.typ_size_um);
    } else {
        n = buf_append(out, sz, n,
            "<b>PM readings:</b> awaiting first cycle...<br>");
    }
    buf_append(out, sz, n, "</div>");
}

// Static page chrome — wrapper HTML that doesn't change between requests.
// Sent as string literals via httpd_resp_send_chunk → no per-request copy.
static const char STATUS_HEAD[] =
    "<!doctype html><html><head><meta charset=\"utf-8\">"
    "<link rel=\"icon\" type=\"image/svg+xml\" href=\"/favicon.ico\">"
    "<title>MultiGeiger</title>"
    "<style>body{font-family:sans-serif;max-width:680px;margin:20px auto;padding:0 10px}"
    "h1{color:#333}h3{margin:0 0 6px 0;color:#444}a{color:#0066cc}"
    ".info{background:#f5f5f5;border:1px solid #ddd;padding:10px;border-radius:4px;margin:10px 0}"
    ".u{border-collapse:collapse;font-size:.95em}.ar{text-align:right;padding-left:10px}"
    ".g{color:#080}.r{color:#c00}.o{color:#c80}.d{color:#888}"
    ".fp{font-family:monospace;overflow-wrap:anywhere}"
    "</style></head><body>";
// V2.3.32: split into HEAD + TAIL so status_get can inject the optional
// per-chip Madavi graphs link between them when madavi uploads are enabled.
// Resolved once per page render (no JS): if Madavi is toggled on/off in
// /config, the link only appears/disappears on the next page load.
static const char STATUS_LINKS_HEAD[] =
    "<p><a href=\"/config\">&#9881; Configuration</a> (requires password)</p>"
    "<p><a href=\"/update\">&#11014; Firmware Update (OTA)</a> (requires password)</p>"
    "<p><a href=\"/log\">&#128221; View log buffer</a></p>";
static const char STATUS_LINKS_TAIL[] =
    "</body></html>";

// V2.5.6: CPM-history graph chrome — static SVG + hand-drawn JS (no external
// lib; offline device). Drawing runs in the browser; the device only serves
// this markup + the per-request data object `H` (emitted by format_history_data
// just before this chunk). `Hh` is the SVG height — must NOT shadow the data
// object `H`. Sent verbatim via send_chunk, so `%` is literal.
static const char STATUS_GRAPH[] =
    "<div class='info'><h3>CPM history</h3>"
    "<svg id='hg' viewBox='0 0 320 140' style='width:100%;height:auto;"
    "background:#111;border-radius:4px;font-family:sans-serif'>"
    "<g id='hgrid'></g><g id='hxlab'></g><g id='hylab'></g>"
    "<polyline id='hpl' fill='none' stroke='#4caf50' stroke-width='1.5' points=''/>"
    "<text id='hlbl' x='316' y='11' fill='#888' font-size='9' text-anchor='end'></text>"
    "</svg><br>"
    "<button onclick=\"hdraw('min')\">60 min</button> "
    "<button onclick=\"hdraw('hour')\">24 h</button>"
    "<script>function hdraw(s){"
    "var d=(s=='hour'?H.hour:H.min);"
    "var gr=document.getElementById('hgrid'),yl=document.getElementById('hylab'),"
    "xl=document.getElementById('hxlab'),pl=document.getElementById('hpl'),"
    "lb=document.getElementById('hlbl');"
    "if(!d||!d.length){lb.textContent='no data yet';pl.setAttribute('points','');"
    "gr.innerHTML='';yl.innerHTML='';xl.innerHTML='';return;}"
    "var mx=Math.max.apply(null,d),mn=Math.min.apply(null,d),sp=(mx-mn)||1,n=d.length;"
    "var W=320,Hh=140,L=24,R=6,T=10,B=20,x0=L,x1=W-R,y0=T,y1=Hh-B;"
    "function X(i){return x0+i*(x1-x0)/(n>1?n-1:1);}"
    "function Y(v){return y1-(v-mn)*(y1-y0)/sp;}"
    // horizontal gridlines at every 1 CPM (skipped when the range is huge so we
    // don't emit hundreds of <line>s); emphasise + label round steps.
    "var st=sp>40?10:sp>12?5:1,mok=sp<=45,g='',yt='';"
    "for(var v=Math.ceil(mn);v<=Math.floor(mx);v++){"
    "var bg=(v%st==0);if(!bg&&!mok)continue;var y=Y(v).toFixed(1);"
    "g+='<line x1=\"'+x0+'\" y1=\"'+y+'\" x2=\"'+x1+'\" y2=\"'+y+'\" stroke=\"#fff\" stroke-opacity=\"'+(bg?0.18:0.05)+'\" stroke-width=\"0.5\"/>';"
    "if(bg)yt+='<text x=\"'+(x0-3)+'\" y=\"'+(Y(v)+3).toFixed(1)+'\" fill=\"#888\" font-size=\"8\" text-anchor=\"end\">'+v+'</text>';"
    "}"
    "gr.innerHTML=g;yl.innerHTML=yt;"
    "pl.setAttribute('points',d.map(function(v,i){return X(i).toFixed(1)+','+Y(v).toFixed(1);}).join(' '));"
    // x-axis reading times — newest point = now (viewer's clock), evenly spaced.
    "var ms=(s=='hour'?3600000:60000),nw=Date.now(),xt='',tk=Math.min(5,n);"
    "for(var k=0;k<tk;k++){"
    "var i=Math.round(k*(n-1)/(tk>1?tk-1:1)),t=new Date(nw-(n-1-i)*ms);"
    "var hh=('0'+t.getHours()).slice(-2)+':'+('0'+t.getMinutes()).slice(-2),xx=X(i).toFixed(1);"
    "xt+='<line x1=\"'+xx+'\" y1=\"'+y0+'\" x2=\"'+xx+'\" y2=\"'+y1+'\" stroke=\"#fff\" stroke-opacity=\"0.05\" stroke-width=\"0.5\"/>';"
    "xt+='<text x=\"'+xx+'\" y=\"'+(Hh-7)+'\" fill=\"#888\" font-size=\"8\" text-anchor=\"middle\">'+hh+'</text>';"
    "}"
    "xl.innerHTML=xt;"
    "lb.textContent=(s=='hour'?'last '+n+' h':'last '+n+' min');}"
    "hdraw('min');</script></div>";

// Streaming-friendly send: skip if format function emitted nothing (the
// "block hidden" case for radiation/env/noise/PM). Returns false on
// transport error — caller bails immediately.
static bool send_block(httpd_req_t *req, const char *buf) {
    size_t len = strlen(buf);
    if (len == 0) return true;
    return httpd_resp_send_chunk(req, buf, len) == ESP_OK;
}

static esp_err_t status_get(httpd_req_t *req) {
    log_access(req, "GET /");
    // Single shared scratch buffer reused across all blocks. Sized for the
    // worst-case block (uploads with 5 enabled targets ≈ 1.4 KB). Stream each
    // chunk via httpd chunked transfer-encoding — same pattern V2.3.17 used
    // for /log to avoid heap-pressure transient peaks.
    //
    // V2.4.22: moved from stack to BSS. 1.6 KB on the httpd task's 8 KB
    // stack stacks with config_get's escape buffers and format_system's
    // cd_summary/cd_line on adjacent /status renders. Safe because
    // esp_http_server uses a single thread (httpd_thread runs all URI
    // handlers serially), so this handler is never re-entered; the entire
    // function fills buf then sends each block before next overwrite.
    static char buf[1600];
    int64_t       now_us    = esp_timer_get_time();
    // uptime_ms stays crystal-based (esp_timer) because format_cycle compares
    // it against last_cycle_ms which is also esp_timer — mixing time bases
    // there would corrupt the "Next cycle in Xs" display.
    unsigned long uptime_ms = (unsigned long)(now_us / 1000LL);
    // Capture wall clock once so "clock now" in format_system and "Started +
    // Uptime" below are always rooted in the same timestamp.
    time_t        now_wall   = time(NULL);
    time_t        boot_ep    = ntp_boot_epoch();
    time_t        uptime_t   = boot_ep
        ? now_wall - boot_ep
        : (time_t)(now_us / 1000000LL);
    unsigned long uptime_s   = uptime_t > 0 ? (unsigned long)uptime_t : 0UL;

    httpd_resp_set_type(req, "text/html; charset=utf-8");

    if (httpd_resp_send_chunk(req, STATUS_HEAD, sizeof(STATUS_HEAD) - 1) != ESP_OK) goto fail;

    // Title — small, dynamic, fits trivially.
    int n = snprintf(buf, sizeof(buf), "<h1>&#9762; MultiGeiger %s</h1>", VERSION_STR);
    if (httpd_resp_send_chunk(req, buf, n) != ESP_OK) goto fail;

    format_device     (buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
    format_net_info   (buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
    format_system     (buf, sizeof(buf), uptime_s, now_wall);  if (!send_block(req, buf)) goto fail;
    format_cycle      (buf, sizeof(buf), uptime_ms); if (!send_block(req, buf)) goto fail;
    format_radiation  (buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
    // V2.5.6: CPM-history graph — radiation nodes only. Data object first, then
    // the static SVG+JS chrome that draws it.
    if (tube_is_enabled()) {
        format_history_data(buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
        if (httpd_resp_send_chunk(req, STATUS_GRAPH, sizeof(STATUS_GRAPH) - 1) != ESP_OK) goto fail;
    }
    format_environment(buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
    format_als        (buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
    format_battery    (buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
    format_gnss       (buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
#if HAL_HAS_SD_CARD
    format_sd_logger  (buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
#endif
    format_noise      (buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
    format_sgp41      (buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
    format_pm_info    (buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
    format_uploads    (buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
#if HAL_HAS_LORAWAN
    format_lorawan    (buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;
#endif
    format_mqtt       (buf, sizeof(buf)); if (!send_block(req, buf)) goto fail;

    if (httpd_resp_send_chunk(req, STATUS_LINKS_HEAD, sizeof(STATUS_LINKS_HEAD) - 1) != ESP_OK) goto fail;

    // V2.3.32: optional per-chip Madavi graph link. Only emitted if the
    // user has Madavi uploads enabled — there's no point linking to a graph
    // page that has no data behind it. The dashboard ID + path are baked in
    // from the user's confirmed working URL on 2026-05-16; if Madavi ever
    // restructures the Grafana URL space we'll need to refresh it here.
    if (s_cfg && s_cfg->send_madavi && s_chip_id && s_chip_id[0]) {
        n = snprintf(buf, sizeof(buf),
            "<p><a href=\"https://api-rrd.madavi.de:3000/grafana/d/q87EBfWGk/"
            "temperature-humidity-pressure?var-chipID=%s\" target=\"_blank\" "
            "rel=\"noopener\">&#128202; Madavi graphs for %s</a></p>",
            s_chip_id, s_chip_id);
        if (httpd_resp_send_chunk(req, buf, n) != ESP_OK) goto fail;
    }

    if (httpd_resp_send_chunk(req, STATUS_LINKS_TAIL, sizeof(STATUS_LINKS_TAIL) - 1) != ESP_OK) goto fail;
    httpd_resp_send_chunk(req, NULL, 0);   // end-of-stream sentinel
    return ESP_OK;
fail:
    // Best-effort terminate the chunked stream so the socket isn't half-open.
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_FAIL;
}

// --- GET /config (auth'd form) -----------------------------------------------

// Bumped from 6144 in V2.3.3 — adding the openSenseMap + aqi.eco rows pushed
// the worst-case formatted length past the old ceiling. V2.3.33: bumped 8192
// → 16384 after silent snprintf truncation surfaced as missing page tail on
// devices with longer field values (longer SSIDs/FTP paths/tokens consumed
// the remaining budget; cut point varied per board because field lengths
// varied). 16 KB gives ~8 KB headroom; truncation is now also logged at
// ERROR level (see config_get) so any future near-miss is loud, not silent.
//
// V2.4.6: per-board buffer size — moved to hal.h. Heltec V2 runs 24 KB
// (V2.5.29, tight internal-DRAM budget; the "16 KB" this comment used to
// claim is two bumps stale), every other board 32 KB — room for the MQTT
// TLS PEM textarea + future config sections without stressing heap on
// PSRAM-backed boards.
#define CFG_FORM_BUF_SIZE HAL_CFG_FORM_BUF_SIZE

/** @brief Placeholder text of a secret field on /config (V2.8.26): says only
 *         whether a value is stored, never the value. */
static const char *secret_placeholder(const char *stored) {
    return (stored && stored[0]) ? CONFIG_SECRET_PLACEHOLDER_SET : CONFIG_SECRET_PLACEHOLDER_UNSET;
}

static esp_err_t config_get(httpd_req_t *req) {
    log_access(req, "GET /config");
    if (!check_auth(req)) return ESP_OK;

    char *body = malloc(CFG_FORM_BUF_SIZE);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "oom");
        return ESP_OK;
    }

    // Escape every string field for safe use in value="..." attributes.
    //
    // V2.6.24: the whole e_* workspace is ONE heap-transient struct, each
    // field sized ESC_WORST(its source's CFG_*_MAX) — see the ESC_WORST
    // comment at the top of this file for why the previous ~3-4x static
    // sizes were wrong (truncate-then-persist-back on Save). Heap rather
    // than the V2.4.22 BSS statics because at full 6x sizing the workspace
    // is ~9 KB: as BSS that would tax every board permanently (the Heltec
    // V2's internal-DRAM budget is the tightest), while as a malloc it
    // exists only while a /config GET is in flight — a path that already
    // heap-allocates CFG_FORM_BUF_SIZE (24-32 KB) + the PEM buffer, with a
    // graceful 500-on-OOM. This also RETURNS the old ~4.4 KB of BSS to the
    // heap. Stack was never an option (V2.4.22: 8 KB httpd stack budget).
    // html_esc() fully overwrites each field before the big snprintf reads
    // it, so plain malloc (no calloc) is sufficient.
    typedef struct {
        char ssid       [ESC_WORST(CFG_WIFI_SSID_MAX)];
        char chip       [96];   // chip id: digits/dashes only, never expands
        char ru         [ESC_WORST(CFG_USER_NAME_MAX)];
        char ntp1       [ESC_WORST(CFG_NTP_HOST_MAX)];
        char ntp2       [ESC_WORST(CFG_NTP_HOST_MAX)];
        char ntp3       [ESC_WORST(CFG_NTP_HOST_MAX)];
        char tz         [ESC_WORST(CFG_TZ_POSIX_MAX)];
        char apn        [ESC_WORST(CFG_AP_NAME_MAX)];
        char host       [ESC_WORST(CFG_HOSTNAME_MAX)];
        char fhost      [ESC_WORST(CFG_FTP_HOST_MAX)];
        char fuser      [ESC_WORST(CFG_USER_NAME_MAX)];
        char fpath      [ESC_WORST(CFG_FTP_PATH_MAX)];
        char osm        [ESC_WORST(CFG_OSM_BOX_MAX)];
        char osm_st     [ESC_WORST(CFG_OSM_BOX_MAX)];   // V2.5.26: OSM staging
        // V2.5.1: GMCMap + ThingSpeak. Numeric/hex by validation, but escaped
        // for the same defence-in-depth reason as the LoRa fields below.
        char gmc_aid    [ESC_WORST(CFG_USER_NAME_MAX)];
        char gmc_gid    [ESC_WORST(CFG_USER_NAME_MAX)];
        char mhost      [ESC_WORST(CFG_MQTT_HOST_MAX)];
        char muser      [ESC_WORST(CFG_USER_NAME_MAX)];
        char mpfx       [ESC_WORST(CFG_MQTT_PFX_MAX)];
        char slh        [ESC_WORST(CFG_SYSLOG_HOST_MAX)];   // V2.4.15: syslog
#if HAL_HAS_SYSLOG_RELP
        // V2.8.42: transport select + port field + RELP note, built here so the
        // page snprintf keeps exactly one argument in that place (the port's):
        // a changed argument count moves cppcheck's sprintfOverlappingData
        // false positive onto other "" arguments (see the revc args below).
        char slrelp     [800];
#endif
#if HAL_HAS_LORAWAN
        // V2.6.23 (T8): DevEUI/JoinEUI are plain hex strings — no HTML
        // metacharacters possible in a value that later passes lw_hex_decode —
        // but escaped anyway: defence-in-depth against a stored value that
        // predates/bypasses POST validation (hand-crafted request, NVS carried
        // over from a future firmware).
        char lora_deveui [ESC_WORST(CFG_LORA_EUI_MAX)];
        char lora_joineui[ESC_WORST(CFG_LORA_EUI_MAX)];
#endif
    } esc_bufs_t;
    esc_bufs_t *e = malloc(sizeof(*e));
    if (!e) {
        free(body);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "oom");
        return ESP_OK;
    }
    // V2.4.6: MQTT TLS PEM cert, its own allocation (folding it into the
    // struct above would make that a single ~23 KB contiguous ask — two
    // smaller allocs are kinder to a fragmented heap). V2.6.24: sized to the
    // honest 6x worst case (the old 8192 comment claimed it "covers even
    // pathological inputs", which 6 x 2400 = 14400 disproves); real PEM is
    // mostly base64 so the extra 6 KB transient is never touched in practice.
    char *e_mca = malloc(ESC_WORST(CFG_MQTT_CA_CERT_MAX));
    if (!e_mca) {
        free(e);
        free(body);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "oom");
        return ESP_OK;
    }
    html_esc(s_cfg->wifi_ssid,     e->ssid, sizeof(e->ssid));
    html_esc(s_chip_id,            e->chip, sizeof(e->chip));  // read-only display
    html_esc(s_cfg->radmon_user,   e->ru,   sizeof(e->ru));
    html_esc(s_cfg->ntp_server,    e->ntp1, sizeof(e->ntp1));
    html_esc(s_cfg->ntp_server2,   e->ntp2, sizeof(e->ntp2));
    html_esc(s_cfg->ntp_server3,   e->ntp3, sizeof(e->ntp3));
    html_esc(s_cfg->tz_posix,      e->tz,   sizeof(e->tz));
    html_esc(s_cfg->ap_name,       e->apn,  sizeof(e->apn));
    html_esc(s_cfg->wifi_hostname, e->host, sizeof(e->host));
    html_esc(s_cfg->ftp_host,      e->fhost, sizeof(e->fhost));
    html_esc(s_cfg->ftp_user,      e->fuser, sizeof(e->fuser));
    html_esc(s_cfg->ftp_path,      e->fpath, sizeof(e->fpath));
    html_esc(s_cfg->osm_box_id,       e->osm,     sizeof(e->osm));
    html_esc(s_cfg->osm_staging_box_id, e->osm_st,     sizeof(e->osm_st));
    html_esc(s_cfg->gmc_account_id,     e->gmc_aid, sizeof(e->gmc_aid));
    html_esc(s_cfg->gmc_geiger_id,      e->gmc_gid, sizeof(e->gmc_gid));
    html_esc(s_cfg->mqtt_broker,       e->mhost, sizeof(e->mhost));
    html_esc(s_cfg->mqtt_user,         e->muser, sizeof(e->muser));
    html_esc(s_cfg->mqtt_topic_prefix, e->mpfx,  sizeof(e->mpfx));
    html_esc(s_cfg->mqtt_tls_ca,       e_mca,   ESC_WORST(CFG_MQTT_CA_CERT_MAX));
    html_esc(s_cfg->syslog_host,       e->slh,   sizeof(e->slh));
#if HAL_HAS_SYSLOG_RELP
    snprintf(e->slrelp, sizeof(e->slrelp),
             "<label>Syslog transport <span class=\"r\">*</span>"
             "<select name=\"syslog_pr\">"
             "<option value=\"0\"%s>UDP</option>"
             "<option value=\"1\"%s>RELP (TCP, every line confirmed, resends after an outage)</option>"
             "</select></label>"
             "<label>Syslog port <span class=\"r\">*</span> <small>Port: 514 for UDP, 2514 for RELP</small>"
             "<input type=\"text\" inputmode=\"numeric\" name=\"syslog_p\" value=\"%lu\"></label>"
             "<p style=\"font-size:0.85em;color:#666;line-height:1.4\">RELP (rsyslog&#39;s "
             "<code>imrelp</code> input on the server) confirms every line; after a WiFi or "
             "server outage the node sends what the server missed, from its log memory. "
             "A few lines can arrive twice after a reconnect.</p>",
             s_cfg->syslog_proto == 0 ? " selected" : "",
             s_cfg->syslog_proto == 1 ? " selected" : "",
             (unsigned long)s_cfg->syslog_port);
#endif
#if HAL_HAS_LORAWAN
    html_esc(s_cfg->lorawan_deveui,    e->lora_deveui,  sizeof(e->lora_deveui));
    html_esc(s_cfg->lorawan_joineui,   e->lora_joineui, sizeof(e->lora_joineui));
#endif

    // V2.3.30: build the display-brightness <option> list dynamically — OFF
    // (0 %) followed by 10 % through 100 % in 10 % steps. Builder keeps the
    // main snprintf args list sane (one extra %s instead of eleven "selected"
    // vs "" args). V2.3.32: added OFF entry — turns the SerLCD backlight
    // fully dark (panel pixels still drawn but invisible) and powers the
    // OLED panel down via 0xAE (zero-current state). See display_set_contrast.
    // V2.4.22: br_opts also static — same justification as the e_* block above.
    static char br_opts[512];
    int br_n = 0;
    // V2.8.33: buf_append, not bare `n += snprintf` (fits today: ~350 of 512 B).
    br_n = buf_append(br_opts, sizeof(br_opts), br_n,
                      "<option value=\"0\"%s>OFF</option>",
                      (s_cfg->oled_brightness_pct == 0) ? " selected" : "");
    for (int v = 10; v <= 100; v += 10) {
        br_n = buf_append(br_opts, sizeof(br_opts), br_n,
                          "<option value=\"%d\"%s>%d%%</option>",
                          v,
                          (s_cfg->oled_brightness_pct == v) ? " selected" : "",
                          v);
    }

    // V2.6.1: tube-type dropdown options built from the shared tube_types table
    // (single source of truth) instead of hardcoded <option> lines + per-option
    // selected-marker args. buf_append keeps the accumulation truncation-safe.
    // V2.6.4: static — same justification as e_* + br_opts (V2.4.22).
    static char tube_opts[384];
    int tube_n = 0;
    for (uint32_t t = 0; t < TUBE_TYPE_COUNT; t++) {
        tube_n = buf_append(tube_opts, sizeof(tube_opts), tube_n,
                             "<option value=\"%lu\"%s>%s%s</option>",
                             (unsigned long)t,
                             (s_cfg->tube_type == t) ? " selected" : "",
                             tube_type_name(t), tube_type_menu_suffix(t));
    }

#if HAL_HAS_LORAWAN
    // V2.6.23 (T8): LoRaWAN region <option> list, table-driven like tube_opts/
    // br_opts above — one %s instead of 8 per-option "selected" args. Names
    // match lorawan.cpp's REGION_NAMES (lorawan_region_name()) 1:1; kept as a
    // literal local table here (rather than calling lorawan_region_name() in
    // a loop) so this stays plain-string, no round-trip through that API.
    static char lora_region_opts[320];
    {
        static const char *const k_lora_region_names[] = {
            "EU868", "US915", "AU915", "AS923", "IN865", "KR920", "EU433", "CN470"
        };
        int lora_rn = 0;
        for (uint8_t r = 0; r < 8; r++) {
            lora_rn = buf_append(lora_region_opts, sizeof(lora_region_opts), lora_rn,
                                 "<option value=\"%u\"%s>%s</option>",
                                 (unsigned)r,
                                 (s_cfg->lorawan_region == r) ? " selected" : "",
                                 k_lora_region_names[r]);
        }
    }
    // V2.8.14: uplink data rate <option> list — 0 = ADR (default), 1..6 =
    // fixed DR0..DR5 (config_fields.def lorawan_dr; lorawan_sched.h decodes it).
    static char lora_dr_opts[400];
    {
        int lora_dn = buf_append(lora_dr_opts, sizeof(lora_dr_opts), 0,
                                  "<option value=\"0\"%s>ADR &mdash; set by the network (recommended)</option>",
                                  (s_cfg->lorawan_dr == 0) ? " selected" : "");
        for (uint8_t d = 1; d <= 6; d++) {
            lora_dn = buf_append(lora_dr_opts, sizeof(lora_dr_opts), lora_dn,
                                  "<option value=\"%u\"%s>Fixed DR%u</option>",
                                  (unsigned)d, (s_cfg->lorawan_dr == d) ? " selected" : "",
                                  (unsigned)(d - 1));
        }
    }
#endif
    // V2.8.14: with LoRaWAN on, the upload interval field is read-only — every
    // TX round follows the LoRaWAN schedule (lorawan_cycle_interval_ms()).
    // Keyed on the SAVED setting; empty strings on boards without the radio.
#if HAL_HAS_LORAWAN
    const bool tx_int_locked = s_cfg->lorawan_enabled;
#else
    const bool tx_int_locked = false;
#endif
    const char *tx_int_attr = tx_int_locked ? " readonly style=\"background:#eee\"" : "";
    const char *tx_int_note = tx_int_locked
        ? "<p class=\"r\" style=\"font-size:0.85em;margin:.3em 0 0\">LoRaWAN is enabled: this "
          "interval is not used while LoRaWAN runs (if the radio or credentials fail, it applies "
          "again). All uploads follow the LoRaWAN schedule, set by the spreading "
          "factor: SF7 4 min, SF8 7 min, SF9 12 min, SF10 22 min, SF11 and SF12 30 min.</p>"
        : "";

    // V2.8.29: red banner while the admin password is the published default
    // or too short for a protected setup AP. Only a warning — nothing is refused.
    const admin_pw_warning_t pw_warn = config_form_admin_pw_warning(s_cfg->ap_password);
    const char *pw_banner =
        pw_warn == ADMIN_PW_DEFAULT
            ? "<p class=\"warn\">The admin password is still the default password.</p>"
        : pw_warn == ADMIN_PW_SHORT
            ? "<p class=\"warn\">The admin password is shorter than 8 characters, "
              "so the setup WiFi is open.</p>"
            : "";

    int n = snprintf(body, CFG_FORM_BUF_SIZE,
                     "<!doctype html><html><head><meta charset=\"utf-8\">"
                     "<title>Config — MultiGeiger V2</title>"
                     "<style>body{font-family:system-ui;max-width:40em;margin:2em auto;padding:0 1em}"
                     "label{display:block;margin-top:.8em}"
                     "input[type=text],input[type=password],input[type=number]{width:100%%;padding:.4em;box-sizing:border-box}"
                     "input[type=submit]{padding:.6em 1.2em;margin-top:1.2em;font-size:1em}"
                     ".chk{display:inline-block;margin-right:1em;margin-top:.4em}"
                     // V2.5.7: indent each TX target's config fields under its enable checkbox.
                     ".cfg{margin:.1em 0 .9em 1.7em;padding-left:.8em;border-left:2px solid #ccc}"
                     ".cfg label{margin-top:.5em}"
                     // V2.3.24: browsers' user-agent stylesheet shrinks <code> to ~85 % of
                     // body text. Override so the chip-id / MAC values stay visually equal
                     // to the surrounding label text — monospace is the distinguishing cue,
                     // not size.
                     "code{font-size:1em}"
                     // V2.3.24: red asterisk class for "requires reboot" field markers.
                     // Paired with two submit buttons (Save / Save and restart) so the
                     // user picks the right one based on whether they touched any of the
                     // marked fields.
                     ".r{color:#c00;font-weight:bold}"
                     // Stack the two submit buttons with a small gap; suppress the
                     // .8em label-style top margin browsers apply when an input lives
                     // inside a non-label parent.
                     ".btns{margin-top:1.2em}.btns input{margin-right:.6em}"
                     ".warn{background:#c00;color:#fff;padding:.6em;font-weight:bold}</style>"
                     "</head><body>%s<h1>Configuration</h1>"
                     // V2.8.29: running firmware, compile-time literal like /update.
                     "<p><small style=\"color:#777\">Firmware " VERSION_STR "</small></p>"
                     "<p><span class=\"r\">*</span> requires reboot to take effect &mdash; "
                     "use <b>Save and restart</b> at the bottom when changing these.</p>"
                     "<form method=\"post\" action=\"/config\">"
                     "<p><small>Secret fields: leave empty to keep, enter - to clear.</small></p>"
                     "<h3>Network</h3>"
                     "<label>WiFi SSID <span class=\"r\">*</span>"
                     "<input type=\"text\" name=\"wifi_ssid\" value=\"%s\" maxlength=\"32\"></label>"
                     "<label>WiFi password <span class=\"r\">*</span>"
                     "<input type=\"password\" name=\"wifi_pw\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label>"
                     "<label>DHCP hostname (visible in router) <span class=\"r\">*</span>"
                     "<input type=\"text\" name=\"wifi_host\" value=\"%s\" maxlength=\"32\"></label>"
                     "<label>AP SSID (used in AP / fallback mode) <span class=\"r\">*</span>"
                     "<input type=\"text\" name=\"ap_name\" value=\"%s\" maxlength=\"32\"></label>"
                     // V2.5.30: moved here (below AP SSID) from the old "Other" section.
                     "<label>Web admin and access point password"
                     "<input type=\"password\" name=\"ap_pw\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" minlength=\"8\" maxlength=\"32\"></label>"
#if HAL_HAS_AP_WPA3
                     // V2.8.44: security mode of the setup AP (ap_auth_t).
                     "<label>Access point security <span class=\"r\">*</span>"
                     "<select name=\"ap_auth\">"
                     "<option value=\"0\"%s>WPA2 (if a device cannot join with WPA2/WPA3)</option>"
                     "<option value=\"1\"%s>WPA2/WPA3 (recommended)</option>"
                     "<option value=\"2\"%s>WPA3 only</option>"
                     "</select></label>"
                     "<p style=\"font-size:0.85em;color:#666;line-height:1.4\">WPA3 only: a device without WPA3 "
                     "cannot join the setup access point. If the node also loses your WiFi, you then need a "
                     "device with WPA3, or you must erase and flash the node again over USB.</p>"
#endif
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"wifi_11bg\" "
                     "id=\"wifi_11bg\" onchange=\"syncHt20()\" %s> Limit to 802.11b/g <span class=\"r\">*</span>"
                     "%s</label></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"wifi_ht20\" "
                     "id=\"wifi_ht20\" %s> Limit to 20MHz <span class=\"r\">*</span>"
                     "%s</label></div>"
                     "<script>function syncHt20(){"
                     "var bg=document.getElementById('wifi_11bg');"
                     "var ht=document.getElementById('wifi_ht20');"
                     "if(bg.checked){ht.checked=true;ht.disabled=true;}"
                     "else{ht.disabled=false;}"
                     "}syncHt20();</script>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"wifi_ps_dis\" "
                     "id=\"wifi_ps_dis\" onchange=\"syncFtpPs()\" %s> "
                     "Disable WiFi power save (always-on radio; may reduce mesh re-keying drops) "
                     "<span class=\"r\">*</span></label></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"wifi_ext_a\" "
                     "id=\"wifi_ext_a\" %s %s> Use External Antenna Port <span class=\"r\">*</span>"
                     "%s</label></div>"
#if HAL_HAS_HTTPS
                     // V2.8.0 (design D13): per-node opt-in, default off. Only
                     // rendered on HAL_HAS_HTTPS boards — on the others there is
                     // no TLS server to enable, so the field stays out of the form
                     // (and out of the POST parser) entirely.
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"https_en\" "
                     "id=\"https_en\" %s> "
                     "Serve the web UI over HTTPS (port 443; applies after reboot) "
                     "<span class=\"r\">*</span> "
                     "<small>Generates a per-device certificate on first use; the browser "
                     "warns once &mdash; see /cert.pem on the status page. Port 80 keeps "
                     "/log and /api/env plain and redirects the rest.</small></label></div>"
#endif
                     "<p>Chip ID (auto-derived from MAC): <code>%s</code><br>"
                     "MAC: <code>%s</code></p>"
                     "<h3>Hardware</h3>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"tube_en\" "
                     "id=\"tube_en\" onchange=\"syncTube()\" %s> "
                     "Enable Geiger tube (HV pump, pulse counter, radiation uploads). "
                     "Uncheck for non-Geiger deployments &mdash; disables HV/ISR/gptimer at boot "
                     "and skips Madavi geiger POST, sensor.community X-PIN 19, and Radmon. "
                     "<span class=\"r\">*</span></label></div>"
                     // V2.6.1: tube type — picks the cps→µSv/h dose conversion factor (the only
                     // tube-dependent term; CPM is unchanged). Options are pre-built into
                     // `tube_opts` from the shared tube_types table above. Live-applied (no `*`):
                     // dose is recomputed each cycle from the saved tube_type.
                     "<label>Geiger tube type "
                     "<select name=\"tube_type\" id=\"tube_type\">"
                     "%s"
                     "</select> <small>(sets the CPM&rarr;&micro;Sv/h factor; CPM unaffected; "
                     "live on Save)</small></label>"
                     // V2.5.16: PCNT pulse-width filter — indented under the tube enable like
                     // the TX sub-options, and tube-gated via syncTube() (greyed when the
                     // tube is off; it can't run without count pulses).
                     "<div class=\"cfg\">"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"pcnt_filt\" "
                     "id=\"pcnt_filt\" onchange=\"syncGuard()\" %s> "
                     "PCNT pulse-width filter &mdash; drops count-line pulses narrower than the "
                     "width below (removes the ESP32-S3 narrow-pulse over-count). When ON it "
                     "<b>changes the counted CPM</b> (dose/uploads use the filtered count); the log "
                     "still shows the full <code>DIAG</code>/<code>PCNT</code> data and a "
                     "<code>FILTER:</code> line with the pre-filter CPM. "
                     "<b>This REPLACES the always-on 190&micro;s dead-time gate</b> as the "
                     "protection on the published count &mdash; it is not an extra layer. The "
                     "gate rejects an edge for arriving too soon; this rejects it for being too "
                     "narrow. Which one your board needs depends on its phantom population: on "
                     "the ESP32-S3 the narrow pulses pass the gate, so this filter genuinely "
                     "lowers CPM, while on a board whose phantoms are narrow <i>and</i> "
                     "close-spaced the gate already caught them and this changes nothing. "
                     "Check <code>removed</code> on the <code>FILTER:</code> line to tell which "
                     "you have &mdash; a steady 0 means it removed nothing the gate had not "
                     "already rejected. Applies on Save (no restart needed).</label></div>"
                     "<label>Filter width (ns, 250&ndash;12000; ~4000 = 4&micro;s) "
                     "<input type=\"text\" inputmode=\"numeric\" name=\"pcnt_filt_w\" "
                     "id=\"pcnt_filt_w\" value=\"%lu\"> <span class=\"r\">*</span></label>"
                     // V2.5.30: dead-time guard — checkbox + window, indented under the tube
                     // enable alongside the PCNT filter. MUTUALLY EXCLUSIVE with PCNT: syncGuard()
                     // greys+unticks this when PCNT is on (pcnt_filter wins — it makes the PCNT
                     // hardware path authoritative, bypassing the ISR guard). Live-applied (no
                     // `*`). Time-domain twin of the width filter: collapses 1-5ms re-triggers.
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"dt_guard\" "
                     "id=\"dt_guard\" %s> "
                     "Dead-time guard &mdash; collapses 1-5ms re-trigger trains to one count "
                     "(time domain; reaches what the width filter can't). <b>Costly: at the "
                     "default 3000&micro;s window and background rates (~90 CPM), chance "
                     "coincidence alone discards roughly 4.5 genuine counts per 1000, and "
                     "proportionally more as the count rate rises. Its target population was "
                     "not found on either board tested 2026-08-29 &mdash; leave OFF unless "
                     "characterising.</b> <b>Mutually "
                     "exclusive with the PCNT width filter above</b> &mdash; if PCNT is on it "
                     "takes the count and this is forced off. <b>Cannot reach anything under "
                     "190&micro;s</b>: the window floor is 200&micro;s, and edges inside the "
                     "dead-time gate are already rejected by it, so they never reach this guard. "
                     "If you are chasing the 50-190&micro;s band on the <code>DIAG</code> line, "
                     "this is not the control &mdash; that band is a count-node RC recovery "
                     "artifact and the gate already excludes it.</label></div>"
                     "<label>Guard window (&micro;s, 200&ndash;20000; ~3000 typical) "
                     "<input type=\"text\" inputmode=\"numeric\" name=\"dt_guard_us\" "
                     "id=\"dt_guard_us\" value=\"%lu\"></label>"
                     // V2.6.29: HV blanking window — checkbox + window under the dead-time
                     // guard (user request). Live-applied like the guard, but unlike the guard
                     // it COMPOSES with the PCNT width filter: subtract mode (V2.6.31: do_tx_cycle
                     // / history.c subtract only the wide-blanked share, pcnt_blank_wide), so
                     // only syncTube() gates these controls. Phantom-pulse suppression for the
                     // Rev B/C PCB coupling defect: one phantom count per HV charge pulse, ~10µs
                     // after FET turn-off — see config_fields.def for the full story + the
                     // archive-step warning. V2.7.4: the V2.6.31 "hv_blank pre-arms the comb"
                     // side effect is GONE, and with it the cold-start/pre-armed asymmetry —
                     // the comb is up on every tube-enabled node, so a pcnt_filter tick is
                     // ALWAYS live on Save and that box no longer carries a `*` marker. This
                     // box has never needed one (ISR volatile).
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"hv_blank\" "
                     "id=\"hv_blank\" %s> "
                     "HV blanking window &mdash; ignores count edges for the window below after "
                     "each HV charge pulse. Removes the Rev B/C PCB phantom count (one per HV "
                     "pulse, ~10&micro;s after FET turn-off). <b>Only Rev B/C carrier layouts "
                     "have this defect</b> &mdash; on a Rev A or Rev B V2 board it catches "
                     "nothing and is a no-op. <b>Check before enabling:</b> with this box OFF, "
                     "compare <code>hv_coincident</code> and <code>hv_pulses</code> on the "
                     "<code>DIAG</code>/<code>CYCLE</code> lines. Tracking ~1:1 means your board "
                     "is affected; ~0.3%% of counts is the chance-coincidence floor and means it "
                     "is not. <b>Do this first</b> &mdash; once blanking is on, blanked edges "
                     "skip the coincidence tally and <code>hv_coincident</code> falls to that "
                     "same ~0.3%% floor whether or not you had the defect, so an affected node "
                     "becomes indistinguishable from a clean one. On an affected node it "
                     "<b>steps CPM down by the phantom share (~6-9%%)</b> &mdash; "
                     "deliberate archive decision. Suppressed counts are logged as "
                     "<code>hv_blanked</code>. Safe to combine with the PCNT width filter on any "
                     "board: only the phantoms still inside the filtered count are subtracted "
                     "(width-aware since V2.6.31 &mdash; phantom width varies with tube "
                     "temperature). Also composes with the dead-time guard. The PCNT "
                     "width-comb diagnostic no longer depends on this box &mdash; since "
                     "V2.7.4 the <code>PCNT</code> width line is logged on every "
                     "tube-enabled node regardless of these settings.</label></div>"
                     "<label>Blanking window (&micro;s, 5&ndash;1000; ~30 typical &mdash; covers "
                     "the 3-16&micro;s observed phantom delay with margin) "
                     "<input type=\"text\" inputmode=\"numeric\" name=\"hv_blank_us\" "
                     "id=\"hv_blank_us\" value=\"%lu\"></label></div>"
                     // V2.5.19: I²C pin-out route toggle. Board-gated like the antenna switch
                     // (greyed + force-off on boards without HAL_HAS_I2C_PINOUT_SWITCH). 3 %s
                     // slots: disabled-attr, checked-attr, trailing note.
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"i2c_pinout\" "
                     "id=\"i2c_pinout\" %s %s> Route I&sup2;C to the pin-out pads "
                     "(QT Py: SDA/SCL pads IO4/IO33 instead of the STEMMA QT connector) "
                     "<span class=\"r\">*</span>%s</label></div>"
                     // V2.8.10: Rev C carrier revision — which socket pad carries the Geiger
                     // pulse. Board-gated like i2c_pinout above (greyed on boards without
                     // HAL_HAS_CARRIER_REV_SWITCH; config_apply_form forces 2 there, or the
                     // HAL_REVC_CARRIER_FIXED value on a one-carrier board, V2.8.11). 4 slots:
                     // disabled-attr, selected-on-V2, selected-on-V3, trailing note.
                     "<label>Rev C carrier <span class=\"r\">*</span>"
                     "<select name=\"revc_carrier\" %s>"
                     "<option value=\"2\"%s>V2 &mdash; Geiger pulse on the SCK pad</option>"
                     "<option value=\"3\"%s>V3 &mdash; Geiger pulse on the RX pad (frees SCK/MISO/MOSI, "
                     "e.g. for the Wio-SX1262 LoRa board)</option>"
                     "</select>%s</label>"
                     // V2.6.6: battery-attached toggle. Board-gated like the antenna switch
                     // and i2c_pinout above (greyed + force-off on boards without
                     // HAL_HAS_FUEL_GAUGE). 3 %s slots: disabled-attr, checked-attr,
                     // trailing note. No asterisk — live-apply, no reboot needed.
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"batt_present\" "
                     "id=\"batt_present\" %s %s> Battery attached (MAX17048 fuel gauge) "
                     "&mdash; shows battery voltage/charge/rate on this page, MQTT, and HA "
                     "Discovery. Can't be auto-detected: USB power alone makes the chip read "
                     "a plausible battery-shaped voltage even with none attached.%s</label></div>"
                     // Heap-guard floor + confirm cycles. Positioned just above the
                     // keep-AP-on toggle (user request, 2026-07-18). No asterisk — read
                     // live each TX cycle by tx_heap_guard() (V2.5.18), so it applies on
                     // plain Save (no reboot). V2.5.33: confirm window configurable.
                     "<label>Heap-guard auto-reboot floor (KB, 0 = off)"
                     "<input type=\"text\" inputmode=\"numeric\" name=\"heap_guard\" value=\"%lu\"></label>"
                     "<label>Heap-guard confirm cycles"
                     "<input type=\"text\" inputmode=\"numeric\" name=\"hg_confirm\" value=\"%lu\"></label>"
                     // V2.6.23: keep-AP-on checkbox generalized off standalone-SD (was a
                     // sub-toggle of sd_stand, HAL_HAS_SD_CARD-gated, greyed/cleared by
                     // the syncSdAp() script). main.c now honors s_standalone_ap_on_latched
                     // in ALL modes (see the latch's declaration comment in main.c), so
                     // this renders unconditionally on every board and no longer has any
                     // JS coupling to sd_stand.
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"sd_ap_on\" "
                     "id=\"sd_ap_on\" %s> Keep config AP on permanently (no STA WiFi "
                     "&mdash; node stays reachable at 192.168.4.1) "
                     "<span class=\"r\">*</span></label></div>"
#if HAL_HAS_SD_CARD
                     // V2.6.19: standalone SD-logging block (2026-07-15 design spec §2).
                     "<h3>Standalone mode</h3>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"sd_stand\" "
                     "id=\"sd_stand\" %s> Standalone mode (SD logging, "
                     "radio off). After the boot AP window the radio turns off and every TX "
                     "cycle appends one CSV row of all attached sensor readings to the microSD "
                     "card. Requires a FAT32 card and a GPS receiver (clock source &mdash; "
                     "logging starts at first fix). <span class=\"r\">*</span></label></div>"
#endif
#if HAL_HAS_LORAWAN
                     // V2.6.23 (T8): LoRaWAN /config section — HAL_HAS_LORAWAN boards
                     // only. All fields are reboot-required: the worker task (lorawan_setup())
                     // reads config_t once at boot, so a plain Save persists to NVS but the
                     // already-running worker keeps its latched values until restart — same
                     // "starred" convention as the other reboot-required fields above.
                     "<h3>LoRaWAN (TTN)</h3>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"lora_en\" "
                     "id=\"lora_en\" %s> Enable LoRaWAN uplinks (SX1262, OTAA join) "
                     "<span class=\"r\">*</span></label></div>"
                     "<label>Region <span class=\"r\">*</span>"
                     "<select name=\"lora_region\">%s</select></label>"
                     "<label>Sub-band (US915/AU915/CN470 only; 0 = all channels; TTN typically "
                     "uses a single sub-band) <span class=\"r\">*</span>"
                     "<input type=\"text\" inputmode=\"numeric\" name=\"lora_subband\" "
                     "value=\"%u\" min=\"0\" max=\"8\"></label>"
                     // V2.8.14: ADR or a fixed uplink data rate.
                     "<label>Uplink data rate <span class=\"r\">*</span>"
                     "<select name=\"lora_dr\">%s</select>"
                     "<small>Fixed DR only for a stationary node with a known link: the network "
                     "then no longer adapts it, and a rate that is too fast is not heard. The "
                     "upload interval follows the data rate's spreading factor either way. A DR "
                     "the region can't use falls back to ADR.</small></label>"
                     "<label>DevEUI (16 hex chars) <span class=\"r\">*</span>"
                     "<input type=\"text\" name=\"lora_deveui\" value=\"%s\" maxlength=\"16\" "
                     "pattern=\"[0-9a-fA-F]{16}\" style=\"font-family:monospace\" "
                     "placeholder=\"as shown in TTN console\"></label>"
                     "<label>JoinEUI (16 hex chars) <span class=\"r\">*</span>"
                     "<input type=\"text\" name=\"lora_joineui\" value=\"%s\" maxlength=\"16\" "
                     "pattern=\"[0-9a-fA-F]{16}\" style=\"font-family:monospace\" "
                     "placeholder=\"as shown in TTN console\"></label>"
                     "<label>AppKey (32 hex chars) <span class=\"r\">*</span>"
                     "<input type=\"password\" name=\"lora_appkey\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"32\" "
                     "pattern=\"[0-9a-fA-F]{32}|-\"></label>"
                     // V2.6.34: the "Drive FEM enable (GPIO2)" checkbox is gone —
                     // the GC1109 front end is required for LoRa RX, so lorawan.cpp
                     // now always enables it. High power stays a choice: the PA
                     // costs current and adds power only where the band allows more
                     // than 22 dBm (V2.8.22: its gain is subtracted, so the band's
                     // EIRP limit holds either way; GPIO46 is free on the V1.10
                     // mainboard). V2.8.11: on a board without the front end
                     // (HAL_HAS_LORA_FEM 0) it is greyed and forced off.
#if HAL_HAS_LORA_FEM
                     // V2.8.19: on a Heltec V4.3 (KCT8103L detected at boot) GPIO46
                     // drives nothing and the PA is always used in TX, so the box
                     // is greyed there (and, being disabled, saved as off).
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"lora_hp\" %s%s> "
                     "High-power mode: V4.2 amplifier (GPIO46) <span class=\"r\">*</span> %s</label></div>"
                     // V2.8.19: KCT8103L receive LNA. Never greyed: a disabled box
                     // is not POSTed, which would flip the default (on) to off on
                     // every save of a V4.2 node.
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"lora_lna\" %s> "
                     "Receive through the LNA (Heltec V4.3 only) <span class=\"r\">*</span> "
                     "<small>Untick near strong transmitters (LNA bypass). Takes effect "
                     "after a restart.</small></label></div>"
#else
                     // V2.8.11: bare SX1262 (XIAO + Wio) — greyed like the other
                     // hardware-gated options; config_apply_form() forces it off.
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"lora_hp\" %s "
                     "disabled> High-power mode "
                     "<small>(no power amplifier on this board)</small></label></div>"
#endif
                     "<p style=\"font-size:0.85em;color:#666;line-height:1.4\">With LoRaWAN "
                     "enabled, the 'Sensor data upload interval' is not used: every upload "
                     "(LoRaWAN, WiFi targets, MQTT) follows the LoRaWAN schedule, set by the "
                     "data rate's spreading factor (SF7 4 min ... SF12 30 min; up to SF10 the "
                     "counts frame stays within TTN's Fair Use Policy). Without a Geiger tube no counts frame is "
                     "sent; with tube and environment sensor, the environment frame goes out "
                     "at most once an hour.</p>"
#endif
                     // V2.5.10: GNSS receiver is auto-detected at boot (no toggle) — a
                     // MAX-M10S (0x42) or PA1010D (0x10) is found automatically; nothing to
                     // configure here. See the "GNSS / Position" card on /status.
                     // V2.5.7: each target = main enable (+ inline HTTPS) at the left margin,
                     // with its config fields indented in a .cfg block. Station altitude +
                     // sea-level toggle live under sensor.community (its only consumer — the
                     // old standalone "BME280 (environmental)" section was retired).
                     "<h3>Transmission targets</h3>"
                     // V2.5.30: TX interval moved here to the TOP of Transmission targets
                     // (was in "Other").
                     "<label>Sensor data upload interval (ms) <span class=\"r\">*</span>"
                     "<input type=\"text\" inputmode=\"numeric\" name=\"tx_int_ms\" value=\"%lu\"%s></label>%s"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_mad\" %s> Madavi</label></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"mad_https\" %s> HTTPS</label></div><br>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_sc\" %s> sensor.community</label></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"sc_https\" %s> HTTPS</label></div>"
                     "<div class=\"cfg\">"
                     "<label>Station altitude (m above sea level)"
                     "<input type=\"text\" inputmode=\"decimal\" name=\"alt_m\" value=\"%.1f\"></label>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_sl\" %s> "
                     "Send pressure-at-sealevel</label></div></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_rad\" id=\"send_rad\" %s> "
                     "Radmon &mdash; radiation-only</label></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"rad_https\" %s> HTTPS</label></div>"
                     "<div class=\"cfg\">"
                     "<label>Radmon user<input type=\"text\" name=\"rad_user\" value=\"%s\" maxlength=\"32\"></label>"
                     "<label>Radmon password<input type=\"password\" name=\"rad_pw\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_osm\" %s> "
                     "openSenseMap (HTTPS only)</label></div>"
                     "<div class=\"cfg\">"
                     "<label>Box ID (24-char MongoDB ObjectId &mdash; per-device on opensensemap.org)"
                     "<input type=\"text\" name=\"osm_box\" value=\"%s\" maxlength=\"25\"></label>"
                     "<label>Access Token (optional &mdash; only if your box has authentication enabled)"
                     "<input type=\"password\" name=\"osm_tok\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_osm_st\" %s> "
                     "openSenseMap STAGING (HTTPS only)</label></div>"
                     "<div class=\"cfg\">"
                     "<label>Staging Box ID (beta &mdash; per-device on staging.opensensemap.org)"
                     "<input type=\"text\" name=\"osm_st_box\" value=\"%s\" maxlength=\"25\"></label>"
                     "<label>Staging Access Token (optional)"
                     "<input type=\"password\" name=\"osm_st_tok\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_aqi\" %s> "
                     "aqi.eco (HTTPS only)</label></div>"
                     "<div class=\"cfg\">"
                     "<label>aqi.eco token"
                     "<input type=\"password\" name=\"aqi_tok\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_gmc\" id=\"send_gmc\" %s> "
                     "GMCMap (gmcmap.com, HTTP only) &mdash; radiation-only</label></div>"
                     "<div class=\"cfg\">"
                     "<label>Account ID"
                     "<input type=\"text\" name=\"gmc_aid\" value=\"%s\" maxlength=\"32\"></label>"
                     "<label>Geiger Counter ID"
                     "<input type=\"text\" name=\"gmc_gid\" value=\"%s\" maxlength=\"32\"></label></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_ts\" id=\"send_ts\" %s> "
                     "ThingSpeak &mdash; radiation-only</label></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"ts_https\" %s> HTTPS</label></div>"
                     "<div class=\"cfg\">"
                     "<label>Channel Write API Key"
                     "<input type=\"password\" name=\"ts_key\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label></div>"
                     // V2.5.4: ThingSpeak (Particulate Matter) — independent channel for the
                     // SPS30 dust node. field1-4=PM1.0/2.5/4.0/10, 5-7=T/H/P, 8=typ. size.
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_ts_pm\" %s> "
                     "ThingSpeak (Particulate Matter) &mdash; SPS30 dust node (separate channel)</label></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"ts_pm_https\" %s> HTTPS</label></div>"
                     "<div class=\"cfg\">"
                     "<label>Channel Write API Key"
                     "<input type=\"password\" name=\"ts_pm_key\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label></div>"
                     "<h3>FTP log upload</h3>"
                     "<p>Periodically uploads the in-memory log ring (same content as "
                     "<a href=\"/log\">/log</a>) to a LAN FTP server. Passive mode. "
                     "For anonymous login leave the user empty and clear the password (enter -).</p>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"ftp_en\" %s> "
                     "Enable FTP log upload</label></div>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"ftp_tls\" %s> "
                     "Use explicit TLS (AUTH TLS on port 21) &mdash; certificate NOT verified</label></div>"
                     "<label>FTP host (or host:port if non-default)<input type=\"text\" name=\"ftp_host\" value=\"%s\" maxlength=\"63\"></label>"
                     "<label>FTP user (blank = anonymous)<input type=\"text\" name=\"ftp_user\" value=\"%s\" maxlength=\"32\"></label>"
                     "<label>FTP password<input type=\"password\" name=\"ftp_pw\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label>"
                     "<label>Remote directory (e.g. /geiger)<input type=\"text\" name=\"ftp_path\" value=\"%s\" maxlength=\"63\"></label>"
                     "<label>Upload interval (minutes) (Max 10090)<input type=\"text\" inputmode=\"numeric\" name=\"ftp_int\" value=\"%lu\"></label>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"ftp_ps_dis\" "
                     "id=\"ftp_ps_dis\" %s> Disable WiFi power save during FTP transfer "
                     "(prevents DTIM-delayed TCP ACKs; auto-cleared if WiFi PS is already disabled above)</label></div>"
                     "<script>function syncFtpPs(){"
                     "var w=document.getElementById('wifi_ps_dis');"
                     "var f=document.getElementById('ftp_ps_dis');"
                     "if(w.checked){f.checked=false;f.disabled=true;}"
                     "else{f.disabled=false;}"
                     "}syncFtpPs();"
                     // V2.5.4: radiation upload targets are meaningless without the tube.
                     // Grey + force-uncheck Radmon/GMCMap/ThingSpeak when "Enable Geiger
                     // tube" is off (server-side enforcement in config_post mirrors this).
                     "function syncTube(){"
                     "var t=document.getElementById('tube_en');"
                     // V2.6.29: hv_blank/hv_blank_us are tube-gated ONLY (they compose with
                     // the PCNT filter via the subtract mode, unlike the guard) — so they
                     // ride the syncTube() array, not syncGuard()'s pcnt-driven greying.
                     "var a=['send_rad','send_gmc','send_ts','pcnt_filt','pcnt_filt_w',"
                     "'hv_blank','hv_blank_us'];"
                     "for(var i=0;i<a.length;i++){var e=document.getElementById(a[i]);"
                     "if(!e)continue;"
                     "if(t.checked){e.disabled=false;}"
                     "else{e.checked=false;e.disabled=true;}}"
                     "syncGuard();"
                     "}"
                     // V2.5.30: dead-time guard is mutually exclusive with the PCNT width filter
                     // (pcnt_filter wins — it makes the PCNT path authoritative, bypassing the
                     // ISR guard). Greyed + unticked when the tube is off OR PCNT is on. Mirrors
                     // the server-side force-clear in config_post. (V2.6.29: the HV blanking
                     // controls do NOT ride this rule — they compose with PCNT via the subtract
                     // mode, so they're gated by syncTube() alone.)
                     "function syncGuard(){"
                     "var t=document.getElementById('tube_en');"
                     "var p=document.getElementById('pcnt_filt');"
                     "var g=document.getElementById('dt_guard');"
                     "var gw=document.getElementById('dt_guard_us');"
                     "if(!t.checked||p.checked){g.checked=false;g.disabled=true;gw.disabled=true;}"
                     "else{g.disabled=false;gw.disabled=false;}"
                     "}"
                     "syncTube();</script>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"ftp_t12only\" %s> "
                     "Limit FTPS to TLS 1.2 (only tick if your FTPS server can't handle TLS 1.3)</label></div>"
                     "<h3>MQTT (Home Assistant / Mosquitto)</h3>"
                     "<p>Publish-only MQTT 3.1.1 client. Per TX cycle, sends one JSON state "
                     "message to <code>&lt;prefix&gt;/&lt;chip-id&gt;/state</code> with all "
                     "present-sensor readings. If the device drops abruptly (power loss, "
                     "WiFi failure, crash), the broker publishes <code>offline</code> to "
                     "<code>&lt;prefix&gt;/&lt;chip-id&gt;/availability</code> on the "
                     "device's behalf (MQTT Last-Will-and-Testament), so Home Assistant "
                     "flips the entity to <i>unavailable</i> within ~90 seconds instead "
                     "of showing the stale last reading as fresh. If <i>HA Discovery</i> "
                     "is on, retained config payloads land at "
                     "<code>homeassistant/sensor/geiger_&lt;chip-id&gt;/&hellip;/config</code> "
                     "on every reconnect so Home Assistant auto-creates the entities.</p>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"mqtt_en\" %s> "
                     "Enable MQTT publishing <span class=\"r\">*</span></label></div>"
                     "<label>Broker host (or IP) <span class=\"r\">*</span>"
                     "<input type=\"text\" name=\"mqtt_brk\" value=\"%s\" maxlength=\"63\"></label>"
                     "<label>Broker port <span class=\"r\">*</span>"
                     "<input type=\"text\" inputmode=\"numeric\" name=\"mqtt_port\" value=\"%lu\"></label>"
                     "<label>Username (optional)"
                     "<input type=\"text\" name=\"mqtt_user\" value=\"%s\" maxlength=\"32\"></label>"
                     "<label>Password (optional)"
                     "<input type=\"password\" name=\"mqtt_pw\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label>"
                     "<label>Topic prefix <span class=\"r\">*</span>"
                     "<input type=\"text\" name=\"mqtt_pfx\" value=\"%s\" maxlength=\"31\"></label>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"mqtt_ha\" %s> "
                     "Publish Home Assistant Discovery payloads "
                     "<span class=\"r\">*</span></label></div>"
                     // V2.4.6: MQTT TLS rows. Master enable + mode dropdown + CA textarea.
                     // PEM textarea is conditionally relevant (only Mode B uses it) but
                     // always rendered to keep the form layout stable across mode changes;
                     // an unused PEM is just dead bytes in NVS.
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"mqtt_tls\" %s> "
                     "Use TLS to broker (mqtts:// — change port to 8883 if applicable) "
                     "<span class=\"r\">*</span></label></div>"
                     "<label>TLS trust mode <span class=\"r\">*</span>"
                     "<select name=\"mqtt_tls_m\">"
                     "<option value=\"0\"%s>A &mdash; Mozilla CA bundle (Let&#39;s Encrypt etc.)</option>"
                     "<option value=\"1\"%s>B &mdash; Custom CA cert (paste PEM below)</option>"
                     "<option value=\"2\"%s>D &mdash; Skip server verification (LAN only!)</option>"
                     "</select></label>"
                     "<label>CA cert PEM (Mode B only) <span class=\"r\">*</span>"
                     "<textarea name=\"mqtt_tls_ca\" rows=\"8\" maxlength=\"2400\" "
                     "style=\"width:100%%;font-family:monospace;font-size:0.85em;box-sizing:border-box\" "
                     "placeholder=\"-----BEGIN CERTIFICATE-----&#10;...&#10;-----END CERTIFICATE-----\""
                     ">%s</textarea></label>"
                     // V2.4.15: UDP syslog client. Plaintext UDP — LAN-only. rsyslog on
                     // the broker host (or any syslog receiver) catches every ESP_LOG
                     // line emitted after STA connect. Boot logs stay in the on-device
                     // ring buffer (visible via /log). See [[reference_syslog_pi_setup]].
#if HAL_HAS_SYSLOG_RELP
                     // V2.8.42: both transports on this board (static text only, no args).
                     "<h3>Syslog</h3>"
                     "<p style=\"font-size:0.85em;color:#666;line-height:1.4\">"
                     "Sends every device log entry (RFC 5424) to a LAN syslog server (e.g. "
                     "<code>rsyslog</code>), over UDP (fire-and-forget, no buffering) or RELP "
                     "(below). Plaintext — for trusted-LAN use only.</p>"
#else
                     "<h3>Syslog (UDP)</h3>"
                     "<p style=\"font-size:0.85em;color:#666;line-height:1.4\">"
                     "Per-line UDP shipping (RFC 5424) of every device log entry to a LAN "
                     "syslog server (e.g. <code>rsyslog</code> on the same Pi running the "
                     "MQTT broker). Plaintext — for trusted-LAN use only. Tiny heap "
                     "footprint (~0 KB persistent) and zero retry/buffer state, making it "
                     "the cheapest log-shipping path on Heltec V2.</p>"
#endif
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"syslog_en\" %s> "
                     "Enable syslog forwarding <span class=\"r\">*</span></label></div>"
                     "<label>Syslog server host (or IP) <span class=\"r\">*</span>"
                     "<input type=\"text\" name=\"syslog_h\" value=\"%s\" maxlength=\"63\"></label>"
#if HAL_HAS_SYSLOG_RELP
                     // V2.8.42: transport select + port + note, pre-built in e->slrelp
                     // (one %s in the port's place); boards without RELP keep the old
                     // markup exactly.
                     "%s"
#else
                     "<label>Syslog UDP port <span class=\"r\">*</span>"
                     "<input type=\"text\" inputmode=\"numeric\" name=\"syslog_p\" value=\"%lu\"></label>"
#endif
                     "<h3>Tick, LED and display</h3>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"sp_tick\" %s> "
                     "Speaker tick on each GM pulse <span class=\"r\">*</span></label></div><br>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"led_tick\" %s> "
                     "Indicator flash on each GM pulse (LED or NeoPixel, board-dependent) <span class=\"r\">*</span></label></div><br>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"play_sound\" %s> "
                     "Play boot chirp <span class=\"r\">*</span></label></div><br>"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"show_disp\" %s> "
                     "Enable Display <span class=\"r\">*</span></label></div>"
                     // V2.4.9: display layout mode dropdown. AUTO uses panel-based rule
                     // (SerLCD or SSD1309 → rotation; SSD1306 → radiation). Explicit
                     // overrides bypass the auto rule entirely.
                     "<label>Display layout <span class=\"r\">*</span>"
                     "<select name=\"disp_mode\">"
                     "<option value=\"0\"%s>Auto (panel-based: small OLED &rarr; radiation, big OLED / SerLCD / TFT &rarr; rotation)</option>"
                     "<option value=\"1\"%s>Radiation only (Heltec-style single page)</option>"
                     "<option value=\"2\"%s>Rotation (Env / PM / Number / Uploads / System)</option>"
                     "</select></label>"
                     "<label>Display brightness "
                     "<select name=\"oled_bright\">%s</select>"
                     " <small>(live — applies on Save without reboot)</small></label>"
                     "<h3>Time</h3>"
                     "<label>NTP server 1 <span class=\"r\">*</span>"
                     "<input type=\"text\" name=\"ntp\" value=\"%s\" maxlength=\"63\"></label>"
                     "<label>NTP server 2 (optional) <span class=\"r\">*</span>"
                     "<input type=\"text\" name=\"ntp2\" value=\"%s\" maxlength=\"63\"></label>"
                     "<label>NTP server 3 (optional) <span class=\"r\">*</span>"
                     "<input type=\"text\" name=\"ntp3\" value=\"%s\" maxlength=\"63\"></label>"
                     "<label>Timezone (POSIX TZ) <span class=\"r\">*</span>"
                     "<input type=\"text\" name=\"tz_posix\" value=\"%s\" maxlength=\"47\">"
                     "<small>e.g. <code>AEST-10AEDT,M10.1.0,M4.1.0/3</code> (Sydney), "
                     "<code>CET-1CEST,M3.5.0,M10.5.0/3</code> (Germany), "
                     "<code>UTC0</code> (UTC). See <code>man tzset</code>.</small></label>"
                     // V2.5.30: ap_pw moved to Network (below AP SSID), tx_int_ms to the top of
                     // Transmission targets, heap_guard to the bottom of Hardware — leaving this
                     // section Time-only (header renamed from "Other" to "Time" above).
                     // V2.3.24: two submit buttons. The clicked button's name=value is the
                     // only one included in the POST body (standard HTML form behaviour),
                     // so the handler distinguishes via the "save_restart" key. Plain
                     // "Save" leaves the device running with the new NVS values applied
                     // live to the fields that read s_cfg per cycle / per request — see
                     // asterisk legend at the top of the form for which fields don't.
                     "<div class=\"btns\">"
                     "<input type=\"submit\" name=\"save\" value=\"Save\">"
                     "<input type=\"submit\" name=\"save_restart\" value=\"Save and restart\">"
                     "</div>"
                     "</form>"
#if HAL_HAS_LORAWAN
                     // V2.6.26-pending: own <form> (can't nest inside the main config
                     // form) posting to the authed+CSRF-checked /lorawan_reset endpoint.
                     // Session-only wipe by default; the DevNonce checkbox is the
                     // explicitly-scary re-registered-device path (see lorawan_reset_post).
                     "<h3>LoRaWAN session</h3>"
                     "<form method=\"post\" action=\"/lorawan_reset\" "
                     "onsubmit=\"return confirm('Forget the LoRaWAN session and reboot? "
                     "The device will perform a fresh OTAA join.');\">"
                     "<div class=\"chk\"><label><input type=\"checkbox\" name=\"wipe_nonces\" value=\"1\"> "
                     "Also wipe DevNonce history "
                     "<small style=\"color:#c00\">ONLY after &quot;Reset used DevNonces&quot; in the "
                     "TTN console &mdash; otherwise the network silently rejects the next "
                     "joins as replays.</small></label></div>"
                     "<input type=\"submit\" value=\"Forget session and reboot (fresh OTAA join)\">"
                     "</form>"
#endif
                     "<h3>Reboot</h3>"
                     "<form method=\"post\" action=\"/reboot\" "
                     "onsubmit=\"return confirm('Reboot the device now?');\">"
                     "<input type=\"submit\" value=\"Reboot now\">"
                     "</form>"
                     "<p><a href=\"/\">Back to status</a> &middot; "
                     "<a href=\"/update\">Firmware update</a></p>"
                     "</body></html>",
                     pw_banner,   // V2.8.29: before <h1>, the first %s of the format
                     e->ssid, secret_placeholder(s_cfg->wifi_password), e->host, e->apn, secret_placeholder(s_cfg->ap_password),   // V2.5.30: ap_pw moved to Network
#if HAL_HAS_AP_WPA3
                     s_cfg->ap_auth == AP_AUTH_WPA2 ? " selected" : "",
                     // Also for a corrupt stored value: the mode it really runs. With no
                     // option selected the browser would show and save the first one, WPA2.
                     s_cfg->ap_auth != AP_AUTH_WPA2 && s_cfg->ap_auth != AP_AUTH_WPA3 ? " selected" : "",
                     s_cfg->ap_auth == AP_AUTH_WPA3 ? " selected" : "",
#endif
                     s_cfg->wifi_11bg_only ? "checked" : "",
    // V2.6.17: on dual-band chips (ESP32-C5 today) this checkbox only
    // restricts the 2.4GHz protocol set — 5GHz has no 802.11b/g to limit
    // it to, so apply_radio_limits_sta() (main.c) always leaves 5GHz at
    // its fullest protocol set. Disclose that scoping here rather than
    // implying (as the label alone would) that the whole device is
    // capped to legacy rates on every band.
#if CONFIG_SOC_WIFI_SUPPORT_5G
                     " <small>(2.4GHz only &mdash; this board's 5GHz radio stays "
                     "unrestricted)</small>",
#else
                     "",
#endif
                     s_cfg->wifi_ht20_only ? "checked" : "",
    // V2.6.17: on CONFIG_SOC_WIFI_HE_SUPPORT chips (ESP32-C5 today),
    // apply_radio_limits_sta() (main.c) caps 2.4GHz at 20MHz regardless
    // of this checkbox once 802.11ax is in the protocol mask (IDF only
    // allows WIFI_BW40 without 11AC/11AX in the mask) — confirmed live.
    // Disclose the no-op rather than implying the checkbox still gates
    // a real 40MHz mode on these boards.
#if CONFIG_SOC_WIFI_HE_SUPPORT
                     " <small>(no effect on this board &mdash; its 802.11ax radio runs "
                     "at 20MHz in every mode)</small>",
#else
                     "",
#endif
                     s_cfg->wifi_ps_disabled ? "checked" : "",
#if HAL_HAS_ANTENNA_SWITCH
                     "",                                             // not disabled on this board
                     s_cfg->use_external_antenna ? "checked" : "",   // current state
                     "",                                             // no trailing note
#else
                     "disabled",   // greyed out
                     "",           // never checked on this board
                     " <small>(not available on this board)</small>",
#endif
#if HAL_HAS_HTTPS
                     s_cfg->https_enable ? "checked" : "",    // V2.8.0: opt-in TLS
#endif
                     e->chip, s_mac_str,
                     s_cfg->tube_enabled ? "checked" : "",
                     tube_opts,                                    // V2.6.1: table-driven tube dropdown
                     s_cfg->pcnt_filter ? "checked" : "",          // V2.5.16: indented under tube_en
                     (unsigned long)s_cfg->pcnt_filter_width_ns,   // V2.5.16: filter width input
                     s_cfg->deadtime_guard ? "checked" : "",       // V2.5.30: guard enable checkbox
                     (unsigned long)s_cfg->deadtime_guard_us,      // V2.5.30: guard window µs
                     s_cfg->hv_blank ? "checked" : "",             // V2.6.29: HV blanking enable checkbox
                     (unsigned long)s_cfg->hv_blank_us,            // V2.6.29: blanking window µs
#if HAL_HAS_I2C_PINOUT_SWITCH
                     "",                                   // not disabled on this board
                     s_cfg->i2c_pinout ? "checked" : "",   // current state
                     "",                                   // no trailing note
#else
                     "disabled",   // greyed out
                     "",           // never checked on this board
                     // cppcheck-suppress sprintfOverlappingData ; false positive (cppcheck 2.22,
                     // V2.8.14): body is a malloc'd buffer no argument aliases; the finding
                     // moves between these "not available" args with the argument count.
                     " <small>(not available on this board)</small>",
#endif
#if HAL_HAS_CARRIER_REV_SWITCH
                     "",                                               // V2.8.10: not disabled here
                     s_cfg->revc_carrier == 2 ? " selected" : "",      // V2 carrier (pad 9 / SCK)
                     s_cfg->revc_carrier == 3 ? " selected" : "",      // V3 carrier (pad 8 / RX)
                     " <small>Must match the carrier the module sits in. After changing "
                     "it, check the <code>tube setup: GMC pin</code> line in /log.</small>",
#elif defined(HAL_REVC_CARRIER_FIXED)
                     // V2.8.11: board built for one carrier (XIAO + Wio: V3 only).
                     "disabled",
                     HAL_REVC_CARRIER_FIXED == 2 ? " selected" : "",
                     HAL_REVC_CARRIER_FIXED == 3 ? " selected" : "",
                     " <small>(fixed: this board needs the matching Rev C carrier)</small>",
#else
                     "disabled",   // greyed out
                     " selected",  // always shows V2, the only value this board can store
                     "",
                     // cppcheck-suppress sprintfOverlappingData ; false positive (cppcheck 2.22,
                     // V2.8.14): body is a malloc'd buffer no argument aliases; the finding
                     // moves between these "not available" args with the argument count.
                     " <small>(not available on this board)</small>",
#endif
#if HAL_HAS_FUEL_GAUGE
                     "",                                     // not disabled on this board
                     s_cfg->batt_present ? "checked" : "",   // current state
                     "",                                     // no trailing note
#else
                     "disabled",   // greyed out
                     "",           // never checked on this board
                     // cppcheck-suppress sprintfOverlappingData ; false positive (cppcheck 2.22,
                     // V2.8.14): body is a malloc'd buffer no argument aliases; the finding
                     // moves between these "not available" args with the argument count.
                     " <small>(not available on this board)</small>",
#endif
                     (unsigned long)s_cfg->heap_guard_floor_kb,         // moved above keep-AP-on (user request)
                     (unsigned long)s_cfg->heap_guard_confirm_cycles,   // V2.5.33: confirm cycles box
                     s_cfg->standalone_ap_on ? "checked" : "",          // V2.6.23: keep-AP-on, now unconditional
#if HAL_HAS_SD_CARD
                     s_cfg->standalone_sd ? "checked" : "",   // V2.6.19: standalone SD-logging
#endif
#if HAL_HAS_LORAWAN
                     // V2.6.23 (T8): LoRaWAN section args — 8 in order: enable, region
                     // <option> list (table-driven, see lora_region_opts above — collapses
                     // what would otherwise be 8 per-option "selected" args into one %s,
                     // same convention as tube_opts/br_opts), sub-band, data-rate <option>
                     // list (V2.8.14, lora_dr_opts), DevEUI, JoinEUI, AppKey, high-power
                     // enable — plus, on HAL_HAS_LORA_FEM boards (V2.8.19), high-power
                     // "disabled", high-power note and LNA enable: 8 args on the XIAO,
                     // 11 on the Heltec V4. Must match the "%s"/"%u" slots in the
                     // "LoRaWAN (TTN)" HTML block above 1:1 (V2.6.34: FEM-enable arg
                     // removed with its checkbox).
                     s_cfg->lorawan_enabled ? "checked" : "",
                     lora_region_opts,
                     (unsigned)s_cfg->lorawan_subband,
                     lora_dr_opts,   // V2.8.14: uplink data rate <option> list
                     e->lora_deveui,
                     e->lora_joineui,
                     secret_placeholder(s_cfg->lorawan_appkey),
#if HAL_HAS_LORA_FEM
                     s_cfg->lorawan_high_power ? "checked" : "",
                     lorawan_fem_kct8103l_detected() ? " disabled" : "",
                     lorawan_fem_kct8103l_detected()
                         ? "<small>(no effect on a Heltec V4.3: it always transmits through its PA)</small>"
                         : "<small>Power stays within your region's limit (EU868 16 dBm, AU915 30 dBm "
                           "EIRP); gains only where that exceeds 22 dBm. Takes effect after a restart.</small>",
                     s_cfg->lorawan_lna ? "checked" : "",
#else
                     "",   // V2.8.11: no PA — never ticked, even with a carried-over NVS true
#endif
#endif
                     (unsigned long)s_cfg->tx_interval_ms,   // V2.5.30: top of Transmission targets
                     tx_int_attr, tx_int_note,               // V2.8.14: read-only + note with LoRaWAN on
                     s_cfg->send_madavi ? "checked" : "",
                     s_cfg->madavi_https ? "checked" : "",
                     s_cfg->send_sensorc ? "checked" : "",
                     s_cfg->sensorc_https ? "checked" : "",
                     (double)s_cfg->station_altitude_m,   // V2.5.7: moved under sensor.community
                     s_cfg->send_sealevel_pressure ? "checked" : "",
                     s_cfg->send_radmon ? "checked" : "",
                     s_cfg->radmon_https ? "checked" : "",
                     e->ru, secret_placeholder(s_cfg->radmon_password),
                     s_cfg->send_osm ? "checked" : "",
                     e->osm,
                     secret_placeholder(s_cfg->osm_access_token),
                     s_cfg->send_osm_staging ? "checked" : "",
                     e->osm_st,
                     secret_placeholder(s_cfg->osm_staging_token),
                     s_cfg->send_aqi ? "checked" : "",
                     secret_placeholder(s_cfg->aqi_token),
                     s_cfg->send_gmc ? "checked" : "",
                     e->gmc_aid,
                     e->gmc_gid,
                     s_cfg->send_thingspeak ? "checked" : "",
                     s_cfg->thingspeak_https ? "checked" : "",
                     secret_placeholder(s_cfg->thingspeak_api_key),
                     s_cfg->send_thingspeak_pm ? "checked" : "",
                     s_cfg->thingspeak_pm_https ? "checked" : "",
                     secret_placeholder(s_cfg->thingspeak_pm_api_key),
                     s_cfg->ftp_enabled ? "checked" : "",
                     s_cfg->ftp_tls ? "checked" : "",
                     e->fhost, e->fuser, secret_placeholder(s_cfg->ftp_password), e->fpath,
                     (unsigned long)s_cfg->ftp_interval_min,
                     s_cfg->ftp_ps_disabled ? "checked" : "",
                     s_cfg->ftp_tls12_only ? "checked" : "",
                     // V2.4.4: MQTT row format args (must match order of %s/%lu/%s/%s/%s/%s in the form HTML above).
                     s_cfg->mqtt_enable ? "checked" : "",
                     e->mhost,
                     (unsigned long)s_cfg->mqtt_port,
                     e->muser,
                     secret_placeholder(s_cfg->mqtt_password),
                     e->mpfx,
                     s_cfg->mqtt_ha_discovery ? "checked" : "",
                     // V2.4.6: MQTT TLS row format args (5 in order: enable, then three
                     // <option selected> markers for the trust-mode dropdown 0/1/2, then
                     // the CA cert PEM body).
                     s_cfg->mqtt_tls_enable ? "checked" : "",
                     s_cfg->mqtt_tls_mode == 0 ? " selected" : "",
                     s_cfg->mqtt_tls_mode == 1 ? " selected" : "",
                     s_cfg->mqtt_tls_mode == 2 ? " selected" : "",
                     e_mca,
                     // V2.4.15: syslog row format args (3 in order: enable / host / port;
                     // V2.8.42: where RELP exists the port slot is the pre-built e->slrelp).
                     s_cfg->syslog_enable ? "checked" : "",
                     e->slh,
#if HAL_HAS_SYSLOG_RELP
                     e->slrelp,   // V2.8.42: select + port + note, one argument
#else
                     (unsigned long)s_cfg->syslog_port,
#endif
                     s_cfg->speaker_tick ? "checked" : "",
                     s_cfg->led_tick ? "checked" : "",
                     s_cfg->play_sound ? "checked" : "",
                     s_cfg->show_display ? "checked" : "",
                     // V2.4.9: display layout mode dropdown (3 args — selected markers
                     // for the three options Auto/Radiation/Rotation).
                     s_cfg->display_mode == 0 ? " selected" : "",
                     s_cfg->display_mode == 1 ? " selected" : "",
                     s_cfg->display_mode == 2 ? " selected" : "",
                     br_opts,
                     e->ntp1, e->ntp2, e->ntp3, e->tz);   // V2.5.30: ap_pw/tx_int/heap_guard relocated above

    // V2.3.33: snprintf returns the would-have-been length on truncation,
    // not the bytes actually written. If n >= buffer size the page tail was
    // cut — log loudly so the issue surfaces in serial instead of silently
    // producing a broken HTML page. Clamp the send length to the buffer
    // to avoid reading past it.
    if (n >= (int)CFG_FORM_BUF_SIZE) {
        ESP_LOGE(TAG, "config page truncated: needed %d bytes, buffer is %u; "
                 "increase CFG_FORM_BUF_SIZE", n, (unsigned)CFG_FORM_BUF_SIZE);
        n = CFG_FORM_BUF_SIZE - 1;
    }

    httpd_resp_set_type(req, "text/html; charset=utf-8");
    set_security_headers(req);
    // V2.8.5: no-store keeps the browser and any proxy from writing the page
    // to a disk cache. V2.8.26: stored secrets are no longer on the page (their
    // fields are empty; only the placeholder says whether one is set), but the
    // page still shows addresses, user names and the node's setup.
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_send(req, body, n > 0 ? n : 0);
    free(body);
    free(e_mca);
    free(e);
    return err;
}

// --- POST /config (parse form, save, flag restart) --------------------------
//
// V2.8.10 (review 2.1 C3b): parsing the form and applying the cross-field
// rules is config_apply_form() in config_form.c (NVS-free, host-tested in
// test/test_main.c). This handler owns the HTTP side and the side effects:
//   * auth / same-origin checks and the HTTP body slurp
//   * config_save(), then committing to s_cfg only once NVS has it
//   * the live-apply calls (display brightness, battery flag, MQTT, tube
//     guard + blanking) and the result page

static esp_err_t config_post(httpd_req_t *req) {
    log_access(req, "POST /config");
    if (!check_auth(req)) return ESP_OK;
    if (!check_same_origin(req)) return ESP_OK;

    // V2.4.1 (C5): content_len is size_t in esp_http_server. Hold it
    // as size_t throughout to avoid silent narrowing on huge values.
    // Hard cap blocks abuse; recv loop uses size_t for position
    // and the (signed) int return value of httpd_req_recv for error.
    //
    // V2.4.6: cap raised from 4096 to 12288 to fit the URL-encoded MQTT
    // TLS CA cert (PEM up to CFG_MQTT_CA_CERT_MAX ≈ 2400 raw, ~5 KB
    // URL-encoded) plus all other form fields (~5-6 KB). 12 KB sits well
    // under both the 24 KB Heltec form buffer (16 KB until V2.5.29) and the
    // 32 KB PSRAM-board form buffer — POST and GET are separate transient
    // allocations.
    size_t total = req->content_len;
    if (total == 0 || total > 12288) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "body size out of range");
        return ESP_OK;
    }
    char *buf = malloc(total + 1);
    if (!buf) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "oom");
        return ESP_OK;
    }
    size_t received = 0;
    while (received < total) {
        int r = httpd_req_recv(req, buf + received, total - received);
        if (r <= 0) {
            free(buf);
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "recv failed");
            return ESP_OK;
        }
        received += (size_t)r;
    }
    buf[total] = 0;

    // V2.6.4: static instead of stack — config_t is ~4 KB (dominated by
    // mqtt_tls_ca[2401]) and putting that on the 8 KB httpd stack caused a stack
    // overflow on POST (confirmed via coredump). Static is safe: httpd runs all
    // handlers serially on one task (see http_server_start), so config_post is
    // never re-entered. Every call reinitialises via cfg_next = *s_cfg before any
    // read. Follows the same pattern as config_get's e_* + br_opts (V2.4.22).
    static config_t cfg_next;
    cfg_next = *s_cfg;

    // V2.8.10 (C3b): parse + cross-field rules live in config_form.c. It starts
    // from this copy of the saved config, pre-clears the bools, applies each
    // field, and reports the "Save and restart" button and any rejected values.
    // `buf` is decoded in place, so it is freed only afterwards.
    // V2.8.28: static like cfg_next (~330 B with the unknown-name fields; httpd
    // is serial), so the 8 KB httpd stack does not carry it.
    static config_form_result_t form_res;
    const config_form_caps_t caps = config_form_caps_from_hal();
    config_apply_form(&cfg_next, s_cfg, buf, &caps, &form_res);
    free(buf);
    const bool restart_after_save = form_res.restart_requested;
    const char *rejected = form_res.rejected;

    // V2.8.28: the result page is a heap buffer (was a 1280-B static), taken
    // BEFORE the save so an allocation failure stores nothing — never an error
    // page for a save that happened. Worst case: today's page ≤ ~1.05 KB
    // (≤ 1280) + "Changed" paragraph + "Unknown" paragraph, each with its tags.
    // V2.8.29: + the LoRaWAN session paragraph (111 or 122 B, 128 reserved).
    enum { RESULT_PAGE_SZ = 2304 };
    _Static_assert(RESULT_PAGE_SZ >= 1280 + CONFIG_CHANGES_BUF + 24 + CONFIG_UNKNOWN_TEXT_BUF + 40 + 128,
                   "result page buffer too small for the change summaries");
    char *page = malloc(RESULT_PAGE_SZ);
    if (!page) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "oom (nothing saved)");
        return ESP_OK;
    }

    // V2.8.28: which settings this save changes (keys only, secrets excluded)
    // and which field names nothing matched. Both hold only schema keys or
    // names that passed the [A-Za-z0-9_]{1,24} rule plus fixed text, so they
    // are safe to echo unescaped. Compared before *s_cfg is overwritten.
    static char changed[CONFIG_CHANGES_BUF];
    config_form_changes(s_cfg, &cfg_next, changed, sizeof(changed));
    static char unknown[CONFIG_UNKNOWN_TEXT_BUF];
    config_form_unknown_text(&form_res, unknown, sizeof(unknown));

    // V2.8.26: name the secrets this save changes or clears (names only, never
    // values) — on the result page and in the log, so an unexpected change
    // (e.g. a browser filling a field) is seen at once. Compared before the
    // commit below overwrites *s_cfg. Contents come from the fixed key list,
    // so they are safe to echo into the page unescaped.
    static char secrets_changed[192];
    config_form_secret_changes(s_cfg, &cfg_next, secrets_changed, sizeof(secrets_changed));

    // V2.8.29: a session saved for the old region/sub-band must not be
    // restored on the new one (RadioLib would apply the old channel masks).
    // Compared before *s_cfg is overwritten; acted on only after the save.
    // Changing the sub-band and back without a restart also forgets the
    // (still valid) session — one extra join, no harm.
    const bool    lw_plan_changed = HAL_HAS_LORAWAN && config_form_lorawan_plan_changed(s_cfg, &cfg_next);
    const uint8_t lw_old_region   = s_cfg->lorawan_region;
    const uint8_t lw_old_subband  = s_cfg->lorawan_subband;

    // Persist to NVS before committing to s_cfg — if the write fails, s_cfg
    // stays unchanged so the device continues on the old in-memory config
    // and the user can retry without a RAM/NVS split-brain until next reboot.
    esp_err_t err = config_save(&cfg_next);
    if (err != ESP_OK) {
        free(page);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, esp_err_to_name(err));
        return ESP_OK;
    }
    *s_cfg = cfg_next;
    // V2.8.28: one line with everything the save did, spelled like the result
    // page. Parts are separated by " | " because the secrets text itself uses
    // "; " ("changed: a; cleared: b").
    if (changed[0] || secrets_changed[0] || unknown[0]) {
        char ipstr[48];
        peer_ipstr(req, ipstr, sizeof(ipstr));
        const bool c = changed[0], s = secrets_changed[0], u = unknown[0];
        ESP_LOGI(TAG, "config saved from %s: %s%s%s%s%s%s%s%s", ipstr,
                 c ? "Changed: " : "", c ? changed : "",
                 (c && s) ? " | " : "", s ? "Secrets " : "", s ? secrets_changed : "",
                 ((c || s) && u) ? " | " : "", u ? "Unknown fields ignored: " : "", u ? unknown : "");
    }

    // V2.8.29: forget the saved LoRaWAN session after a region/sub-band
    // change (DevNonce history kept). Not gated on LoRaWAN being enabled: a
    // stale session must not come back when it is switched on later. No
    // restart is forced; the node joins fresh at the next one.
    bool lw_forgot = false;
    if (lw_plan_changed) {
        lw_forgot = lorawan_forget_session(false);
        if (lw_forgot) {
            ESP_LOGW(TAG, "LoRaWAN session forgotten because the region/sub-band changed "
                          "(%s sub-band %u -> %s sub-band %u); the next join after a restart starts fresh",
                     lorawan_region_name(lw_old_region), (unsigned)lw_old_subband,
                     lorawan_region_name(s_cfg->lorawan_region), (unsigned)s_cfg->lorawan_subband);
        } else {
            ESP_LOGE(TAG, "LoRaWAN region/sub-band changed, but the saved LoRaWAN session could NOT "
                          "be forgotten; use the LoRaWAN reset button on the settings page");
        }
    }

    // V2.3.30: live-apply OLED/SerLCD brightness (no reboot for this field).
    // No-op if the panel is dark (show_display=false) or if the value didn't
    // change. ~1 ms (OLED) or ~10 ms (SerLCD) of I²C traffic.
    display_set_contrast(s_cfg->oled_brightness_pct);

    // V2.6.6: live-apply the "Battery attached" checkbox — no reboot needed,
    // it's a plain flag read by fuel_gauge_present() on every /status load
    // and TX cycle. No-op on boards without HAL_HAS_FUEL_GAUGE.
    fuel_gauge_set_user_present(s_cfg->batt_present);

    // V2.5.3: live-apply MQTT discovery for upload-target enable changes. The
    // TX path picks up g_cfg next cycle, but MQTT's cached enable flags + the
    // HA-discovery entities only refresh in mqtt_init() — so without this a
    // target toggled via plain "Save" wouldn't show its HA entities until a
    // reconnect/reboot. No-op when MQTT isn't running.
    if (mqtt_is_initialized()) {
        mqtt_apply_config(s_cfg);
    }

    // V2.5.30 (review #4): live-apply the dead-time guard. The GMC ISR reads the
    // window (a volatile uint32) on every edge, so a /config change takes effect
    // immediately — no reboot, unlike the hardware-latched pcnt_filter. No-op when
    // the tube wasn't started at boot (the count ISR isn't installed). When tube
    // is off, config_apply_form() has already cleared the guard + blank enables.
    if (tube_is_enabled()) {
        tube_set_guard_us(config_effective_guard_us(s_cfg));
        // V2.6.29: live-apply the HV blanking window the same way — the count
        // ISR re-reads its volatile each edge, so Save takes effect immediately.
        tube_set_blank_us(config_effective_blank_us(s_cfg));
    }

    httpd_resp_set_type(req, "text/html; charset=utf-8");
    set_security_headers(req);
    // V2.5.34: single render path for both result pages — they differ only in the
    // <h1> + body text, so pick those with a ternary and build the page once. The
    // out-of-range notice (when any field was kept) is appended inline, so there's
    // no separate warn[] buffer. Previously an out-of-range value was kept silently
    // with no feedback, so a too-large ftp_int looked like the save did nothing.
    if (rejected[0]) {
        ESP_LOGW(TAG, "config POST: invalid or out-of-range value(s) NOT saved (kept prior): %s",
                 rejected);
    }
    if (restart_after_save) {
        (void)ota_guard_confirm_now("restart after a settings save");   // V2.8.20: see reboot_post()
        main_request_restart();
    }
    ESP_LOGI(TAG, "config saved via POST — %s",
             restart_after_save ? "restart flagged" : "no restart requested");

    const char *h1   = restart_after_save ? "Saved. Restarting..." : "Saved.";
    const char *body = restart_after_save
        ? "<p>Device will restart in ~2 seconds. Your browser will drop the "
          "connection; reconnect to the new WiFi settings if you changed them.</p>"
          "<p><a href=\"/\">Back to status</a></p>"
        : "<p>New settings persisted to NVS and applied live. If you changed "
          "any field marked with <span style=\"color:#c00;font-weight:bold\">*</span> "
          "(reboot-required) the new value won't take effect until the next "
          "restart.</p>"
          "<p><a href=\"/config\">Back to configuration</a> &middot; "
          "<a href=\"/\">Back to status</a></p>";

    // `page` (RESULT_PAGE_SZ, heap) was taken before the save, see above.
    int n = buf_append(page, RESULT_PAGE_SZ, 0,
        "<!doctype html><html><head><meta charset=\"utf-8\">"
        "<title>Saved</title></head><body><h1>%s</h1>", h1);
    if (rejected[0]) {
        n = buf_append(page, RESULT_PAGE_SZ, n,
            "<p style=\"color:#c00;font-weight:bold\">&#9888; These fields were invalid "
            "or out of range and were NOT saved (previous value kept): %s</p>", rejected);
    }
    if (changed[0]) {
        n = buf_append(page, RESULT_PAGE_SZ, n, "<p>Changed: %s</p>", changed);
    }
    if (secrets_changed[0]) {
        n = buf_append(page, RESULT_PAGE_SZ, n, "<p>Secrets %s</p>", secrets_changed);
    }
    if (unknown[0]) {
        n = buf_append(page, RESULT_PAGE_SZ, n, "<p>Unknown fields ignored: %s</p>", unknown);
    }
    if (lw_plan_changed) {
        n = buf_append(page, RESULT_PAGE_SZ, n, "%s", lw_forgot
            ? "<p>LoRaWAN session forgotten because the region/sub-band changed; "
              "the next join after a restart starts fresh.</p>"
            : "<p style=\"color:#c00;font-weight:bold\">The saved LoRaWAN session could NOT be "
              "forgotten; use the LoRaWAN reset button.</p>");
    }
    buf_append(page, RESULT_PAGE_SZ, n, "%s</body></html>", body);
    esp_err_t sent = httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
    free(page);
    return sent;
}

// --- POST /reboot (manual restart button) ----------------------------------

static esp_err_t reboot_post(httpd_req_t *req) {
    log_access(req, "POST /reboot");
    if (!check_auth(req)) return ESP_OK;
    if (!check_same_origin(req)) return ESP_OK;
    // V2.8.20: a deliberate restart must not undo a good update — confirm a
    // still-unconfirmed image first (a reset during probation rolls back).
    (void)ota_guard_confirm_now("reboot");
    main_request_restart();
    ESP_LOGW(TAG, "manual reboot requested via /reboot");
    const char *ok =
        "<!doctype html><html><head><meta charset=\"utf-8\">"
        "<title>Rebooting</title></head><body>"
        "<h1>Rebooting...</h1>"
        "<p>Device will restart in ~2 seconds.</p>"
        "<p><a href=\"/\">Back to status</a></p>"
        "</body></html>";
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    set_security_headers(req);
    return httpd_resp_send(req, ok, HTTPD_RESP_USE_STRLEN);
}

#if HAL_HAS_LORAWAN
// --- POST /lorawan_reset (forget LoRaWAN session, fresh OTAA join) ----------
//
// V2.6.26-pending: erases the persisted LoRaWAN session from NVS and
// reboots, so the next boot performs a fresh OTAA join instead of resuming.
// Needed whenever the network-side session dies (device deleted/re-added in
// the TTN console, join server lost state) — the node would otherwise
// "session resumed" forever into a network that no longer accepts its FCnt.
//
// The optional "wipe_nonces" checkbox additionally erases the DevNonce
// history. Deliberately NOT the default: LoRaWAN 1.0.4 DevNonce is a
// monotonic counter the join server tracks, so wiping it makes every
// subsequent join-request look like a replay (silently dropped) until the
// operator also clicks "Reset used DevNonces" in the TTN console. Same
// auth + CSRF gates as /reboot; reboot semantics mirror reboot_post().

static esp_err_t lorawan_reset_post(httpd_req_t *req) {
    log_access(req, "POST /lorawan_reset");
    if (!check_auth(req)) return ESP_OK;
    if (!check_same_origin(req)) return ESP_OK;

    // Tiny form body: either empty or "wipe_nonces=1" (checkbox present only
    // when ticked — standard HTML form behavior). 64 B is ample; a larger
    // body is not this form and reads as "checkbox absent".
    char body[64] = {0};
    int r = httpd_req_recv(req, body, sizeof(body) - 1);
    bool wipe_nonces = (r > 0) && (strstr(body, "wipe_nonces=") != NULL);

    const bool forgot = lorawan_forget_session(wipe_nonces);   // V2.8.29: result shown below
    (void)ota_guard_confirm_now("LoRaWAN reset");   // V2.8.20: see reboot_post()
    main_request_restart();
    ESP_LOGW(TAG, "LoRaWAN session reset requested via /lorawan_reset (wipe_nonces=%d)",
             (int)wipe_nonces);
    const char *ok =
        "<!doctype html><html><head><meta charset=\"utf-8\">"
        "<title>LoRaWAN session reset</title></head><body>"
        "<h1>LoRaWAN session forgotten</h1>"
        "<p>Device will restart in ~2 seconds and perform a fresh OTAA join.</p>"
        "<p><a href=\"/\">Back to status</a></p>"
        "</body></html>";
    const char *fail =
        "<!doctype html><html><head><meta charset=\"utf-8\">"
        "<title>LoRaWAN session reset</title></head><body>"
        "<h1>LoRaWAN session could NOT be forgotten</h1>"
        "<p>The settings storage could not be changed (see the log). The device "
        "restarts in ~2 seconds and may resume the old session; try again.</p>"
        "<p><a href=\"/\">Back to status</a></p>"
        "</body></html>";
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    set_security_headers(req);
    return httpd_resp_send(req, forgot ? ok : fail, HTTPD_RESP_USE_STRLEN);
}
#endif // HAL_HAS_LORAWAN

// --- GET /coredump.elf (download dump) + POST /coredump_erase (clear) -------
//
// V2.4.18: panic-dump retrieval over the air. Pairs with the 64 KB
// `coredump` partition added to partitions.csv / partitions_4mb.csv and
// with CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH=y. ESP-IDF writes the dump
// during the panic handler; this endpoint streams the partition bytes
// out so the operator can decode them off-device with:
//   espcoredump.py info_corefile -t elf -c prod_node.elf build_<board>/geiger_v2.elf
//
// Both endpoints are basic-auth gated. The GET is not CSRF-checked (it's
// idempotent, read-only); the POST erase is CSRF-checked like /config,
// /update, /reboot.
//
// Why a dedicated endpoint and not just GET /partition?: we need to stop
// at the actual dump SIZE (from esp_core_dump_image_get), not the full
// 64 KB partition — otherwise the client downloads 64 KB of mostly 0xFF.
// And we need the content-type / disposition headers so browsers
// download-as-file rather than try to render.

static esp_err_t coredump_get(httpd_req_t *req) {
    log_access(req, "GET /coredump.elf");
    if (!check_auth(req)) return ESP_OK;
    if (!coredump_have_dump()) {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "No core dump present");
        return ESP_OK;
    }
    httpd_resp_set_type(req, "application/octet-stream");
    // Filename baked from chip-id so multi-device captures don't collide
    // on the operator's download folder. ASCII only — Content-Disposition
    // RFC 6266 quoted-string with non-ASCII would need RFC 5987 encoding.
    char disp[96];
    snprintf(disp, sizeof(disp),
             "attachment; filename=\"coredump_%s.elf\"",
             s_chip_id[0] ? s_chip_id : "device");
    httpd_resp_set_hdr(req, "Content-Disposition", disp);
    esp_err_t r = coredump_stream_to_http(req);
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "/coredump.elf stream failed: %s", esp_err_to_name(r));
        // httpd has already started the response — there's no clean way
        // to send_err at this point. Return ESP_OK so the framework
        // tears the response down without complaining.
        return ESP_OK;
    }
    return ESP_OK;
}

static esp_err_t coredump_erase_post(httpd_req_t *req) {
    log_access(req, "POST /coredump_erase");
    if (!check_auth(req)) return ESP_OK;
    if (!check_same_origin(req)) return ESP_OK;
    esp_err_t r = coredump_erase();
    if (r != ESP_OK) {
        char msg[96];
        snprintf(msg, sizeof(msg), "erase failed: %s", esp_err_to_name(r));
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, msg);
        return ESP_OK;
    }
    // Redirect back to status. 303 See Other is the right code for
    // POST→GET redirection per RFC 7231 §6.4.4.
    httpd_resp_set_status(req, "303 See Other");
    httpd_resp_set_hdr(req, "Location", "/");
    set_security_headers(req);
    return httpd_resp_send(req, NULL, 0);
}

// --- GET /update (upload form) ----------------------------------------------
// Uses XHR to POST the raw .bin as the request body (Content-Type:
// application/octet-stream). Avoids multipart parsing on the device.

// V2.3.14: board-specific upload-form prompt — the /update page names the
// board this build is for, as the last human check before an image lands (the
// 4 MB and 8 MB Heltec images are not interchangeable either way). Literal-
// string concatenation resolves at compile time. Bold red inline so we don't
// add a CSS rule for one element.
// V2.6.34: UPLOAD_PROMPT_HW names the hardware revision this build's pin map
// requires (Rev B/C V2 carrier, V1.10 mainboard rework — see hal.h's cutover
// note). There is no runtime hardware-revision detect, so the warning
// paragraph built from it below is the only guard against flashing a
// swapped-pin build onto original hardware.
// V2.8.11 (review 2.9): both texts now come from each hal.h board block
// (HAL_BOARD_LABEL, optional HAL_HW_REV_NOTE). The old #if chain here missed
// three ports, which then showed "(unknown board)"; hal.h now refuses to build
// a board without a label. .github/scripts/check_ota_label.sh checks that this
// line still uses HAL_BOARD_LABEL — keep it on one line.
#define UPLOAD_PROMPT_BOARD "<b style=\"color:red\">" HAL_BOARD_LABEL "</b>"
#ifdef HAL_HW_REV_NOTE
    #define UPLOAD_PROMPT_HW    HAL_HW_REV_NOTE
#endif

// Hardware-cutover warning paragraph, empty on boards without one.
#ifdef UPLOAD_PROMPT_HW
    #define UPLOAD_PROMPT_HW_NOTE \
        "<p><b style=\"color:red\">Hardware check:</b> V2.6.34+ builds for " \
        "this board use the <b>" UPLOAD_PROMPT_HW "</b> pinout. " \
        "Original-revision hardware must stay on firmware &le; V2.6.33.</p>"
#else
    #define UPLOAD_PROMPT_HW_NOTE ""
#endif

static esp_err_t update_get(httpd_req_t *req) {
    log_access(req, "GET /update");
    if (!check_auth(req)) return ESP_OK;
    // The page was one static string until the DHCP hostname was added
    // (V2.6.25) — that's runtime config, so the page is now streamed as
    // head + escaped hostname + tail chunks. Keeping head/tail static
    // avoids a format-string pass over literals containing '%' (CSS
    // "width:100%").
    static const char page_head[] =
        "<!doctype html><html><head><meta charset=\"utf-8\">"
        "<title>OTA — MultiGeiger V2</title>"
        "<style>body{font-family:system-ui;max-width:40em;margin:2em auto;padding:0 1em}"
        "progress{width:100%;height:1.4em;margin-top:1em}"
        "#msg{margin-top:1em;white-space:pre-wrap}</style>"
        "</head><body><h1>Firmware update</h1>"
        // Compile-time string-literal concatenation — VERSION_STR is a
        // #define so the version is baked into this static page at build
        // time. Zero runtime cost. version.h's include here means a tag
        // bump auto-rebuilds this TU.
        "<p><b>Current firmware:</b> <code>" VERSION_STR "</code></p>"
        // Hostname on the OTA page = "am I about to flash the right
        // device?" sanity check for multi-node fleets.
        "<p><b>Hostname:</b> <code>";
    static const char page_tail[] =
        "</code></p>"
        "<p>Select a firmware .bin for " UPLOAD_PROMPT_BOARD ".</p>"
        UPLOAD_PROMPT_HW_NOTE
        // V2.8.35: the handler first waits for a running upload round
        // (OTA_TX_WAIT_MAX_S = 4 min) and the LoRaWAN stop (up to 60 s), so
        // the progress bar stops for a while (2026-11-25 bench test, Chrome:
        // jumps to ~12 % = what Windows buffers, stands still for the full
        // 300 s wait, then completes; no browser timeout). A reload then
        // would not stop the node's preparation.
        // V2.8.38: the same wait now also covers a running FTP log upload.
        "<p>Before the update starts, the node finishes a running upload round "
        "or log upload. "
        "The progress bar can stop for up to 5 minutes meanwhile. Please do not "
        "reload the page.</p>"
        "<input type=\"file\" id=\"f\" accept=\".bin\">"
        "<button id=\"go\" onclick=\"upload()\">Upload</button>"
        "<progress id=\"p\" value=\"0\" max=\"1\"></progress>"
        "<div id=\"msg\" style=\"white-space:pre-wrap\"></div>"   // V2.8.5: keep the failure note's line breaks
        "<p><a href=\"/\">Back to status</a></p>"
        "<script>"
        "function upload(){"
        " var f=document.getElementById('f').files[0];"
        " if(!f){document.getElementById('msg').textContent='No file selected';return;}"
        " var go=document.getElementById('go');go.disabled=true;"
        " var x=new XMLHttpRequest();"
        " x.upload.onprogress=function(e){if(e.lengthComputable)document.getElementById('p').value=e.loaded/e.total;};"
        " x.onload=function(){document.getElementById('msg').textContent=x.status+' '+x.responseText;go.disabled=false;};"
        " x.onerror=function(){document.getElementById('msg').textContent='Upload failed';go.disabled=false;};"
        " x.open('POST','/update');"
        " x.setRequestHeader('Content-Type','application/octet-stream');"
        " x.send(f);"
        "}"
        "</script></body></html>";
    // Escaped like the /status buffers: user-editable config, static per the
    // V2.4.22 single-threaded-httpd pattern.
    static char host_esc[ESC_WORST(CFG_HOSTNAME_MAX)];
    html_esc(s_cfg->wifi_hostname, host_esc, sizeof(host_esc));
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    set_security_headers(req);
    // Per-chunk checks + best-effort terminator, matching status_get's
    // failure convention. On this 3-chunk page the checks change no observable
    // behavior (a failed chunk poisons the session, so the terminator's
    // error would propagate anyway) — they exist so the file has ONE
    // chunk-send failure idiom instead of three.
    if (httpd_resp_send_chunk(req, page_head, HTTPD_RESP_USE_STRLEN) != ESP_OK) goto fail;
    // Skip the hostname chunk when empty: a zero-length chunk IS httpd's
    // end-of-stream terminator (httpd_txrx.c emits "0\r\n\r\n" for len 0),
    // so sending it would truncate the page before the upload form and
    // desync the keep-alive stream. Reachable: /config accepts an empty
    // wifi_host and the auto-default refill only runs at boot. status_get
    // is immune via send_block()'s len==0 skip.
    if (host_esc[0] &&
        httpd_resp_send_chunk(req, host_esc,  HTTPD_RESP_USE_STRLEN) != ESP_OK) goto fail;
    if (httpd_resp_send_chunk(req, page_tail, HTTPD_RESP_USE_STRLEN) != ESP_OK) goto fail;
    return httpd_resp_send_chunk(req, NULL, 0);
fail:
    // Best-effort terminate the chunked stream so the socket isn't half-open.
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_FAIL;
}

// --- httpd socket timeouts (seconds) -------------------------------------------
// One place for the values http_server_start() applies AND the code that has to
// reason about them (the OTA retry budget, the failure lines), so they cannot
// drift apart. Each bounds ONE send()/recv() call, not a whole transfer.
//
// Send: when a call is cut short after a partial write, lwIP returns the
// partial count and mbedTLS / httpd_send_all call send() again with a fresh
// timeout, so a client that stops reading is given up on after a multiple of
// it. Bench 2026-11-16 (client stops reading, 4 MB /log): at 5 s a 25 s pause
// was cut ~11 s in (two FeatherS3-D nodes); at 15 s a 25 s pause survived and a
// 60 s pause was given up after 46 s.
#define HTTPD_SEND_TIMEOUT_S      15
// Receive, plain HTTP: V2.4.13 weak-WiFi OTA value (see http_server_start).
#define HTTPD_RECV_TIMEOUT_S      30
// V2.8.35: longest wait in update_post_inner() for the running upload round to
// finish before the OTA starts; a safety net only (see there). V2.8.38: the
// same budget also covers a running FTP log upload.
#define OTA_TX_WAIT_MAX_S         240
// Receive, TLS: shorter because the handshake runs on the single httpd task
// (V2.8.0, see http_server_start); the OTA retry count makes up the budget.
#define HTTPS_RECV_TIMEOUT_S      10
// OTA: link silence ridden out AFTER the first receive timeout (retries x the
// receive timeout above). Counting that first timeout, an upload is given up
// after 160 s over TLS (16 x 10 s) or 180 s over plain HTTP (6 x 30 s); the
// failure line prints that full figure. TCP keepalive reaping (180 s, see the
// keep_alive_* settings in http_server_start) must stay at or above it.
#define OTA_RECV_BUDGET_S         150

// TCP keepalive reaping of silent sessions (applied in http_server_start; why
// it exists is explained there). Reap time = IDLE + INTERVAL x COUNT = 180 s.
#define HTTPD_KEEPALIVE_IDLE_S     120   // s of silence before the first probe
#define HTTPD_KEEPALIVE_INTERVAL_S  15   // s between unanswered probes
#define HTTPD_KEEPALIVE_COUNT        4   // unanswered probes before lwIP drops it
// Route slots of the main httpd instance (hc.max_uri_handlers, inherited by
// :443). k_routes[] in http_server_start is _Static_assert'ed to fit.
#define HTTPD_MAIN_URI_SLOTS        14
// V2.8.33: the "reap time must not be below the OTA budget" rule used to live
// in a comment only. The worst OTA stall is one receive timeout plus the
// retry budget; plain HTTP has the longer timeout (30 s), so it is the binding
// case: 120 + 4 x 15 = 180 >= 30 + 150 = 180. Equality is intended (it only
// decides which of two failure lines appears at 180 s), hence >=.
_Static_assert(HTTPD_KEEPALIVE_IDLE_S + HTTPD_KEEPALIVE_INTERVAL_S * HTTPD_KEEPALIVE_COUNT >=
                   HTTPD_RECV_TIMEOUT_S + OTA_RECV_BUDGET_S,
               "TCP keepalive would reap a stalled OTA before its retry budget runs out: "
               "raise HTTPD_KEEPALIVE_* together with OTA_RECV_BUDGET_S");
_Static_assert(HTTPD_RECV_TIMEOUT_S >= HTTPS_RECV_TIMEOUT_S,
               "the keepalive check above assumes plain HTTP has the longer receive timeout");

// --- POST /update (stream body into OTA partition) --------------------------

#define OTA_CHUNK 1024

/** @brief Plain-words reason for a failed httpd_req_recv() during an OTA.
 *
 *  V2.8.30: the failure lines used to print only the raw code, which on
 *  2026-11-15 read "r=-80" and "r=-26880" for two failed OTAs on weak WiFi — a
 *  client reset and a stalled link, indistinguishable without a lookup. Plain
 *  HTTP returns HTTPD_SOCK_ERR_* (or 0 for an orderly close); TLS passes the
 *  mbedTLS code straight through (httpd_ssl_recv -> esp_tls_conn_read), except
 *  a TLS close_notify, which esp-tls already turns into 0.
 *  @param r  what httpd_req_recv() returned (<= 0)
 *  @return a short constant phrase for the failure line
 */
static const char *ota_recv_reason(int r) {
    switch (r) {
    case 0:                                 return "the client closed the connection";
    case HTTPD_SOCK_ERR_TIMEOUT:
    case ESP_TLS_ERR_SSL_WANT_READ:
    case ESP_TLS_ERR_SSL_WANT_WRITE:        return "nothing arrived within the receive timeout";
    case MBEDTLS_ERR_NET_CONN_RESET:        return "the client reset the connection";
    case MBEDTLS_ERR_SSL_CONN_EOF:          return "the connection ended mid-upload";
    case MBEDTLS_ERR_NET_RECV_FAILED:
    case HTTPD_SOCK_ERR_FAIL:               return "receive failed (connection lost)";
    default:                                return "receive error";
    }
}

// V2.8.5 (review 1.1): every failure inside update_post_inner() happens AFTER
// the teardown at its top — MQTT, the FTP log push, the pulse tick and the
// PCNT width filter are stopped and main_suspend_services() keeps MQTT /
// syslog re-init off. Nothing restarts them on failure (deliberately: a
// reboot is the one well-tested way back), so the response says so instead
// of leaving the user to find out from a dark Home Assistant dashboard.
// Sent as chunks with a fixed note so no extra stack buffer lands on the
// 8 KB httpd task (several call sites already hold 128-384 B messages).
static void ota_send_fail(httpd_req_t *req, const char *status, const char *what) {
    static const char note[] =
        "\n\nThe update was not applied; the running firmware is unchanged. "
        "MQTT, the FTP log upload and, where present, the pulse tick and the "
        "PCNT width filter were stopped for the upload and stay off until a "
        "successful retry or a reboot.";
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, HTTPD_TYPE_TEXT);
    httpd_resp_send_chunk(req, what, HTTPD_RESP_USE_STRLEN);
    httpd_resp_send_chunk(req, note, HTTPD_RESP_USE_STRLEN);
    httpd_resp_send_chunk(req, NULL, 0);
}

// Readable name for an image header's chip_id (esp_chip_id_t) — only the
// families this firmware is built for; anything else prints as hex.
static const char *ota_chip_name(uint16_t chip_id) {
    switch (chip_id) {
        case ESP_CHIP_ID_ESP32:   return "ESP32";
        case ESP_CHIP_ID_ESP32S3: return "ESP32-S3";
        case ESP_CHIP_ID_ESP32C5: return "ESP32-C5";
        default:                  return NULL;
    }
}

// V2.8.33: explain a wrong-chip upload. esp_ota_end() verifies the written
// image (esp_image_verify -> bootloader_common_check_chip_validity) and fails
// with ESP_ERR_OTA_VALIDATE_FAILED when the header's chip_id is not this
// build's CONFIG_IDF_FIRMWARE_CHIP_ID — so our own chip check after it (V2.3.13)
// could never run, and a wrong board's .bin got a bare "500
// ESP_ERR_OTA_VALIDATE_FAILED". Called on that failure: re-reads the header
// from the partition (still readable after the handle is freed) and, ONLY if
// the chip really differs, sends the friendly 400. Returns true if it
// answered; false = some other validation failure (bad SHA, chip revision,
// truncated image), which keeps the generic 500.
static bool ota_explain_wrong_chip(httpd_req_t *req, const esp_partition_t *target) {
    esp_image_header_t hdr = {0};
    if (esp_partition_read(target, 0, &hdr, sizeof(hdr)) != ESP_OK ||
        hdr.magic != ESP_IMAGE_HEADER_MAGIC ||
        hdr.chip_id == CONFIG_IDF_FIRMWARE_CHIP_ID) {
        return false;
    }
    // Version is a nice-to-have: the app descriptor of a foreign-chip image
    // is normally readable, but don't depend on it.
    esp_app_desc_t desc = {0};
    const bool have_desc = esp_ota_get_partition_description(target, &desc) == ESP_OK;
    const char *img_chip = ota_chip_name(hdr.chip_id);
    char img_label[24];
    if (img_chip) snprintf(img_label, sizeof(img_label), "%s", img_chip);
    else          snprintf(img_label, sizeof(img_label), "chip_id 0x%04x", (unsigned)hdr.chip_id);
    const char *dev_chip = ota_chip_name(CONFIG_IDF_FIRMWARE_CHIP_ID);
    ESP_LOGE(TAG, "OTA refused: binary is for %s (version=%.32s), this device is "
             BOARD_NAME " (%s)", img_label, have_desc ? desc.version : "?",
             dev_chip ? dev_chip : CONFIG_IDF_TARGET);
    // 384 B: ~200 chars of text + BOARD_NAME (~40) + two chip labels + the
    // 32-char version field + NUL, with margin; same size as the old message.
    char msg[384];
    snprintf(msg, sizeof(msg),
             "OTA refused: this device is " BOARD_NAME " (%s) but the uploaded "
             "binary (version %.32s) is for %s. Check that you uploaded the "
             "correct geiger_v2_<board>.bin file from the GitHub release for "
             "THIS board.",
             dev_chip ? dev_chip : CONFIG_IDF_TARGET, have_desc ? desc.version : "?",
             img_label);
    ota_send_fail(req, "400 Bad Request", msg);
    return true;
}

// V2.4.24: split the auth + flag-management front-end into a thin wrapper
// so the ~250-line body doesn't have to set/clear main_ota_in_progress
// at every one of its ~17 return paths. The wrapper sets the flag once
// after auth/CSRF pass, calls the inner function, and clears the flag
// before returning regardless of inner's outcome. See main_status.h
// main_ota_begin() doc for the WHY (gates the main loop's TX-cycle
// scheduler so OTA gets the WiFi airtime to itself).
static esp_err_t update_post_inner(httpd_req_t *req);

// --- V2.8.6: HV FET on-time across the OTA itself ---------------------------
// V2.8.5's per-cycle "HVON:" line can never see a SUCCESSFUL OTA: the node
// reboots ~2 s after the commit, before the next cycle logs, so the window
// that holds the flash erase (the one event the measurement exists for) is
// lost — seen on the test node's 2026-10-07 OTA. Two extra lines close the gap:
//   window=pre  — counters since the last cycle, read-and-reset here so the
//                 next line covers the upload and nothing else;
//   window=ota  — the upload, erase, write, verify and commit, logged on
//                 EVERY exit path (success and failure) from this wrapper,
//                 with ok=1 only when the new image was committed.
// Own prefix "HVON-OTA:", not "HVON:", so a script that treats each
// "HVON: long=" line as one cycle does not count an OTA as an extra cycle.
// Both reads happen INSIDE main_ota_begin()/main_ota_end(): the main loop's
// cycle also reads-and-resets these counters (main.c do_tx_cycle), and once
// the gate drops it fires the deferred cycle on its next tick — on the other
// core of a dual-core chip that can beat a read placed after main_ota_end()
// and leave window=ota empty. After a failed OTA the next cycle's HVON line
// covers only the time since the upload ended; the three lines still tile.
// Skipped when the tube is off: no recharge timer, nothing to measure.
static bool s_ota_committed = false;   // set by update_post_inner() at commit

static void ota_log_hv_ontime(const char *window, int64_t t0_us) {
    if (!tube_is_enabled()) return;
    uint32_t n_long = 0, max_us = 0;
    tube_get_hv_ontime(&n_long, &max_us);
    if (t0_us == 0) {
        ESP_LOGI(TAG, "HVON-OTA: window=%s long=%lu max_us=%lu (threshold %u us)",
                 window, (unsigned long)n_long, (unsigned long)max_us,
                 (unsigned)HV_ON_LONG_US);
    } else {
        // ok= carries the outcome in the line itself: not every refusal path
        // logs an "OTA FAILED" line, and other tasks' lines (e.g. the main
        // loop's "restart requested") can land between SUCCESS and this one.
        ESP_LOGI(TAG, "HVON-OTA: window=%s ok=%d long=%lu max_us=%lu dur_ms=%lu "
                      "(threshold %u us)",
                 window, s_ota_committed ? 1 : 0,
                 (unsigned long)n_long, (unsigned long)max_us,
                 (unsigned long)((esp_timer_get_time() - t0_us) / 1000),
                 (unsigned)HV_ON_LONG_US);
    }
}

static esp_err_t update_post(httpd_req_t *req) {
    log_access(req, "POST /update");
    if (!check_auth(req)) return ESP_OK;
    if (!check_same_origin(req)) return ESP_OK;
    main_ota_begin();
    s_ota_committed = false;
    ota_log_hv_ontime("pre", 0);
    const int64_t t_ota_us = esp_timer_get_time();
    esp_err_t result = update_post_inner(req);
    ota_log_hv_ontime("ota", t_ota_us);
    main_ota_end();
    return result;
}

static esp_err_t update_post_inner(httpd_req_t *req) {
    // V2.8.20: on a rollback bootloader esp_ota_begin() refuses while the
    // running image is still PENDING_VERIFY. Confirm it first — and before
    // the service teardown below, so a failed confirm leaves everything up.
    if (!ota_guard_confirm_now("firmware update")) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            "could not confirm the running firmware - update not started");
        return ESP_OK;
    }
    // V2.4.13: reclaim heap BEFORE the OTA receive/write loop. Heltec V2
    // (4MB) with V2.4.11+ ran at min_free ~13 KB at steady state (MQTT TLS
    // session + esp_crt_bundle + WiFi stack); not enough headroom for
    // esp_ota_write's scratch buffers — caused OTA OOM observed 2026-05-19
    // on esp32-176432. Three-step teardown:
    //   1) Drain the TX worker so a Madavi HTTPS POST in flight doesn't
    //      compete with the OTA recv loop on TLS state.
    //   2) Pause FTPS scheduling so the next due upload doesn't fire
    //      mid-OTA (FTPS holds ~15-20 KB during its TLS handshake).
    //   3) Stop+destroy MQTT to free its ~18-25 KB TLS session.
    // Effect: lifts min_free back to ~50 KB on Heltec V2, plenty for OTA.
    // On FeatherS3-D the teardown is harmless — heap was never tight.
    // Scoped to POST only: GET /update (the form render) leaves network
    // state intact, so just viewing the page has zero impact.
    // V2.4.32: snapshot the net-stack RAM split at OTA start — this is the
    // failure moment for the long-uptime inbound-stall (esp32-5965048,
    // 2026-05-30). Logged before the teardown below so we capture the degraded
    // state with WiFi / MQTT / FTP still up.
    diag_log_heap("OTA prep");

    // V2.8.38: keep the main loop from re-starting MQTT / syslog from here on,
    // not only from the teardown below. An FTP log upload stops MQTT; when it
    // ends during the wait below, the main loop's re-init poll and this
    // handler's teardown would otherwise line up within ~100 ms — either a
    // needless TLS connect torn down again, or (check-then-act) mqtt_init()
    // landing just after the teardown's mqtt_stop() and keeping a TLS client
    // (~18-25 KB idle on the Heltec V2, more while it connects) up through the whole image write, the Heltec V2 case the
    // teardown exists for. The main loop is inside the upload while it runs,
    // so it reads the flag before its next re-init check. Sticky like before:
    // no return path between here and the teardown (the confirm refusal above
    // returns before it), so a refused update still leaves the services up and
    // a failed one leaves them off exactly as the teardown did.
    main_suspend_services();

    // Wait for the upload round in progress to finish, so the OTA write does
    // not share WiFi and TLS memory with it (V2.4.32: 60 s, was 10 s;
    // V2.8.35: up to OTA_TX_WAIT_MAX_S = 4 min, since openSenseMap alone
    // normally takes up to ~90 s, see osm_retry_rule.h).
    // No new round can start meanwhile: main_ota_begin() above makes the main
    // loop skip do_tx_cycle(), and a round queued just before that is dropped
    // by the TX worker (tx_task(): it marks itself busy, then reads the flag;
    // we set the flag, then read tx_is_idle() — seq-cst on both sides).
    // The 4 min are a safety net: a stuck worker can never block the OTA
    // that fixes it. Only many unreachable services in one round take longer
    // (e.g. a WAN outage). With up to 60 s for the LoRaWAN stop below, an
    // upload client needs ~5 min before the first byte is read: our scripts
    // allow 600 s (curl -m) / 420 s per socket operation. The web pages do
    // not answer while this handler waits.
    //
    // V2.8.38: the same wait also covers a running FTP log upload. It runs on
    // the main task, not the TX worker, so tx_is_idle() never saw it, and
    // log_ftp_pause() below only stops uploads that have not started yet
    // (2026-12-04 XIAO: an upload started 54 s before the POST ran on beside
    // the image write for 78 s, both at a crawl). No new upload starts while
    // we wait: log_ftp_loop() publishes its busy flag and then reads
    // main_ota_in_progress(), set in update_post() before we read
    // log_ftp_is_busy() here (seq-cst, see rt_ftps_may_start()). Shared
    // budget, so the total prep time and the client timeouts above stay as
    // they were; an upload still running at the cap (a whole 4 MB log at a
    // few KB/s can take longer) overlaps as before.
    ESP_LOGI(TAG, "OTA prep: waiting for a running upload round or FTP log upload to finish (up to %d min)",
             OTA_TX_WAIT_MAX_S / 60);
    const int64_t t_wait_us = esp_timer_get_time();
    int64_t next_note_s = 30;
    bool ftp_noted = false;   // log the FTP wait once, not every 100 ms
    for (;;) {
        const bool round_busy = !tx_is_idle();
        const bool ftp_busy   = log_ftp_is_busy();
        if (!round_busy && !ftp_busy) break;
        // Plain words for the log: which of the two is still running.
        const char *what = round_busy && ftp_busy ? "upload round and FTP log upload"
                         : round_busy             ? "upload round"
                         :                          "FTP log upload";
        if (ftp_busy && !ftp_noted) {
            ESP_LOGI(TAG, "OTA prep: an FTP log upload is running - waiting for it to finish");
            ftp_noted = true;
        }
        const int64_t waited_s = (esp_timer_get_time() - t_wait_us) / 1000000;
        if (waited_s >= OTA_TX_WAIT_MAX_S) {
            ESP_LOGW(TAG, "OTA prep: %s still running after %d s - starting the update anyway "
                     "(a round normally ends well within this time; only many unreachable services "
                     "or a whole log over a slow link take longer)",
                     what, OTA_TX_WAIT_MAX_S);
            break;
        }
        if (waited_s >= next_note_s) {
            ESP_LOGI(TAG, "OTA prep: still waiting for the %s to finish (%d s so far)",
                     what, (int)waited_s);
            next_note_s += 30;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    // V2.8.12: stop the LoRaWAN worker too and let a running exchange finish.
    // An RX-window DIO1 interrupt during the flash writes below (cache off,
    // RadioLib's callback in flash) hung the XIAO into an interrupt-watchdog
    // reset on 2026-10-18 — the OTA had started mid port-2 exchange. The stub
    // returns true at once on boards without the radio / with LoRaWAN off.
    if (!lorawan_suspend(60000)) {
        ESP_LOGW(TAG, "OTA prep: LoRaWAN transmission (with its repeats and receive windows) still running after 60 s — "
                      "proceeding anyway");
    }
    // V2.8.5 (review 1.8): suspend FIRST. The main loop polls every ~1 s and
    // re-inits MQTT whenever it is down and services are not suspended; with
    // this call after mqtt_stop() (as it was until V2.8.4) a poll landing in
    // the gap rebuilt the TLS client (~18-25 KB idle, more while connecting) mid-OTA — the exact Heltec OOM
    // the teardown exists to prevent. See the V2.4.17 note further down.
    // V2.8.38: now set before the upload wait above (see there); repeating
    // the set-only call here costs nothing and keeps this teardown readable
    // on its own.
    main_suspend_services();
    log_ftp_pause();
    mqtt_stop();
    // V2.5.28: syslog deliberately stays UP through the whole flash (was
    // syslog_stop() here pre-V2.5.28). The teardown's heap win is mqtt_stop
    // (~18-25 KB of TLS idle on the Heltec V2, measured V2.4.13) + log_ftp_pause; the UDP socket is only a few hundred
    // bytes, so keeping it open is negligible and lets the entire OTA trace
    // (progress / verify / SUCCESS / FAILED) reach the syslog server —
    // including failures, which used to be invisible server-side.
    // V2.7.5: stop the pulse tick for the rest of the flash. Unlike the calls
    // around it this is not a heap measure — it is the same "quiesce the noisy
    // subsystems before flashing" move, for the one subsystem the user can
    // hear. The piezo tone is latched in LEDC and only the 1 ms audio timer
    // ever ends it, so a tick caught by the OTA write holds its tone instead
    // of clicking. Takes the per-pulse LED/NeoPixel flash with it on boards
    // that have a speaker — see speaker_suspend()'s doc. No-op where
    // HAL_HAS_SPEAKER==0 (led.c owns the tick there and keeps blinking).
    speaker_suspend();
    tube_pcnt_stop(); // V2.5.16: release the PCNT comb's internal DRAM (no-op
                      // when the comb never came up). V2.7.4: the comb is no
                      // longer config-gated, so on a tube-enabled node this
                      // ALWAYS has something to release — measured below the
                      // heap noise floor and it does not move `largest`, so
                      // this call is kept for hygiene rather than necessity.
    // V2.4.17: main_suspend_services() (called at the top of this teardown
    // since V2.8.5) tells the main-loop poll NOT to re-init MQTT/syslog.
    // Without it the poll re-armed both within ~1 s of the stops above,
    // undoing the V2.4.13 heap-freeing intent during the bulk of the OTA
    // write. log_ftp_pause is already sticky; MQTT and syslog needed the
    // equivalent gate. Flag is set-only — device reboots on OTA success; on
    // failure everything stays off until a reboot or a successful retry, and
    // ota_send_fail() tells the user so.
    ESP_LOGI(TAG, "OTA prep: heap free=%u min=%u largest=%u",
             (unsigned)esp_get_free_heap_size(),
             (unsigned)esp_get_minimum_free_heap_size(),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT));

    // V2.4.1 (C5): content_len is size_t; hold as size_t throughout.
    size_t total = req->content_len;
    if (total == 0) {
        // V2.8.5: logged here because ota_send_fail() does not log (the
        // httpd_resp_send_err() it replaced did) — every other failure site
        // below already carries its own ESP_LOGE.
        ESP_LOGW(TAG, "OTA refused: empty body");
        ota_send_fail(req, "400 Bad Request", "empty body");
        return ESP_OK;
    }

    const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
    if (!target) {
        ESP_LOGE(TAG, "OTA FAILED: no OTA slot (esp_ota_get_next_update_partition)");
        ota_send_fail(req, "500 Internal Server Error", "no OTA slot");
        return ESP_OK;
    }

    // V2.3.33: bound the upload size by the OTA partition before doing any
    // work. esp_ota_begin would fail on out-of-range image_size anyway,
    // but checking here lets us reject early with a clear error and
    // prevents a malicious client from claiming a giant content_len and
    // slowloris-ing the recv loop one chunk at a time.
    if (total > target->size) {
        ESP_LOGE(TAG, "OTA refused: claimed body %u > partition size %lu",
                 (unsigned)total, (unsigned long)target->size);
        char msg[128];
        snprintf(msg, sizeof(msg),
                 "Image (%u bytes) larger than OTA partition (%lu bytes)",
                 (unsigned)total, (unsigned long)target->size);
        ota_send_fail(req, "400 Bad Request", msg);
        return ESP_OK;
    }

    ESP_LOGI(TAG, "OTA: %u bytes -> partition %s @ 0x%lx",
             (unsigned)total, target->label, (unsigned long)target->address);

    esp_ota_handle_t ota = 0;
    esp_err_t err = esp_ota_begin(target, total, &ota);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "OTA FAILED: esp_ota_begin — %s", esp_err_to_name(err));
        ota_send_fail(req, "500 Internal Server Error", esp_err_to_name(err));
        return ESP_OK;
    }

    char *buf = malloc(OTA_CHUNK);
    if (!buf) {
        esp_ota_abort(ota);
        ota_send_fail(req, "500 Internal Server Error", "oom");
        return ESP_OK;
    }

    size_t received = 0;
    // V2.4.13: weak-WiFi resilience — retry transient recv timeouts instead
    // of aborting the whole OTA. Combined with the recv_wait_timeout set in
    // http_server_start, this gives OTA_RECV_BUDGET_S (150 s) of retries after
    // the first timeout — 160 s (TLS) / 180 s (plain) of silence in total —
    // before we give up. Only timeouts are retried; HTTPD_SOCK_ERR_FAIL (-1)
    // and peer-close (0) are still fatal — there's no recovering from those.
    // The retry counter resets on every successful recv so a long upload over
    // a generally-OK link with occasional hiccups doesn't drain the budget.
    int recv_retries = 0;
    // V2.8.0: the budget follows the transport this boot actually runs on,
    // because the per-recv timeout does. A live TLS server sets
    // recv_wait_timeout = 10 s (http_server_start: the TLS handshake runs on
    // the httpd task, so a half-open connection must not be able to stall every
    // other session for 30 s), and 15 × 10 s = 150 s. Plain HTTP keeps the 30 s
    // socket and 5 × 30 s = the same 150 s — that includes an HTTPS-capable
    // board with https_enable off (the fleet default, design D13) and one in the
    // D9 fallback, which is why this is a runtime read of s_https_up and not the
    // compile-time HAL_HAS_HTTPS: keyed on the macro those nodes would wait 450 s.
#if HAL_HAS_HTTPS
    const int recv_timeout_s = s_https_up ? HTTPS_RECV_TIMEOUT_S : HTTPD_RECV_TIMEOUT_S;
#else
    const int recv_timeout_s = HTTPD_RECV_TIMEOUT_S;
#endif
    // V2.8.30: derived instead of the literal 15 / 5, same values (150 / 10,
    // 150 / 30), so a timeout change cannot silently change the budget.
    const int recv_max_retries = OTA_RECV_BUDGET_S / recv_timeout_s;
    // V2.5.28: per-flash telemetry — wall-clock start + a 128 KB progress gate.
    const int64_t t_start  = esp_timer_get_time();
    size_t        next_log = 128 * 1024;
    while (received < total) {
        size_t want = total - received;
        if (want > OTA_CHUNK) want = OTA_CHUNK;
        int r = httpd_req_recv(req, buf, want);
        // V2.8.0: a stalled read looks different per transport. Plain HTTP
        // gives HTTPD_SOCK_ERR_TIMEOUT (-3); over TLS a recv_wait_timeout
        // expiry arrives as WANT_READ (-0x6900), because IDF ships its OWN
        // mbedTLS port (components/mbedtls/port/net_sockets.c:196-210, NOT
        // upstream library/net_sockets.c) whose net_would_block maps EAGAIN/
        // EWOULDBLOCK to WANT_READ with no check of the socket's blocking mode
        // (:354) — bench 2026-09-13, "recv at 48/1351 KB (r=-26880)". Genuine
        // socket errors arrive as MBEDTLS_ERR_NET_RECV_FAILED/_CONN_RESET
        // (:358-366) and are NOT retried, so a dead socket fails fast.
        // `received > 0` is the pending-buffer rule: httpd_recv_with_opt drains
        // body bytes that arrived with the headers into `buf` before recv and
        // preserves them only for a TIMEOUT, so a first-read stall must abort.
        // remaining_len is untouched on a negative return, and retrying
        // mbedtls_ssl_read after WANT_READ is contract-supported (ssl.h).
        if (r == HTTPD_SOCK_ERR_TIMEOUT ||
            ((r == ESP_TLS_ERR_SSL_WANT_READ ||
              r == ESP_TLS_ERR_SSL_WANT_WRITE) &&
             received > 0)) {
            char wifi[24];
            if (recv_retries < recv_max_retries) {
                recv_retries++;
                ESP_LOGW(TAG, "OTA: nothing arrived for %d s at %u/%u KB, waiting again (%d/%d); %s",
                         recv_timeout_s, (unsigned)(received / 1024), (unsigned)(total / 1024),
                         recv_retries, recv_max_retries, wifi_rssi_str(wifi, sizeof(wifi)));
                continue;
            }
            // +1: the first timeout is the one that started the retries.
            ESP_LOGE(TAG, "OTA FAILED at %u/%u KB: nothing arrived for %d s (%d receive timeouts in a row); %s",
                     (unsigned)(received / 1024), (unsigned)(total / 1024),
                     (recv_max_retries + 1) * recv_timeout_s, recv_max_retries + 1,
                     wifi_rssi_str(wifi, sizeof(wifi)));
            free(buf);
            esp_ota_abort(ota);
            ota_send_fail(req, "500 Internal Server Error", "recv timeout");
            return ESP_OK;
        }
        // V2.8.0: esp_mbedtls_read returns ESP_ERR_NO_MEM (+0x101) instead of a
        // negative code on the TLS 1.3 session-ticket path (esp_tls_mbedtls.c),
        // and httpd_req_recv passes a positive return straight through — the
        // loop would read it as "257 bytes received" and flash 257 bytes of
        // stale buffer. A recv can never deliver more than it was asked for.
        if (r > (int)want) {
            ESP_LOGE(TAG, "OTA: impossible recv count %d — aborting", r);
            free(buf);
            esp_ota_abort(ota);
            ota_send_fail(req, "500 Internal Server Error", "recv failed");
            return ESP_OK;
        }
        if (r <= 0) {
            char wifi[24];
            ESP_LOGE(TAG, "OTA FAILED at %u/%u KB: %s (r=%d); %s",
                     (unsigned)(received / 1024), (unsigned)(total / 1024),
                     ota_recv_reason(r), r, wifi_rssi_str(wifi, sizeof(wifi)));
            free(buf);
            esp_ota_abort(ota);
            ota_send_fail(req, "500 Internal Server Error", "recv failed");
            return ESP_OK;
        }
        recv_retries = 0;   // got bytes — reset the retry budget
        err = esp_ota_write(ota, buf, (size_t)r);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "OTA FAILED: esp_ota_write at %u KB — %s",
                     (unsigned)(received / 1024), esp_err_to_name(err));
            free(buf);
            esp_ota_abort(ota);
            ota_send_fail(req, "500 Internal Server Error", esp_err_to_name(err));
            return ESP_OK;
        }
        received += (size_t)r;
        if (received >= next_log) {
            ESP_LOGI(TAG, "OTA progress: %u/%u KB (%u%%)",
                     (unsigned)(received / 1024), (unsigned)(total / 1024),
                     (unsigned)(received * 100 / total));
            next_log += 128 * 1024;
        }
    }
    free(buf);

    const uint32_t recv_ms = (uint32_t)((esp_timer_get_time() - t_start) / 1000);
    ESP_LOGI(TAG, "OTA receive complete: %u KB in %us (%u KB/s)",
             (unsigned)(total / 1024), (unsigned)(recv_ms / 1000),
             recv_ms > 0 ? (unsigned)((uint64_t)(total / 1024) * 1000 / recv_ms) : 0);

    err = esp_ota_end(ota);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "OTA FAILED: esp_ota_end — %s", esp_err_to_name(err));
        // A wrong-chip image lands here (IDF validates the chip ID inside
        // esp_ota_end); say so in plain words instead of the bare error code.
        if (err == ESP_ERR_OTA_VALIDATE_FAILED && ota_explain_wrong_chip(req, target)) {
            return ESP_OK;
        }
        ota_send_fail(req, "500 Internal Server Error", esp_err_to_name(err));
        return ESP_OK;
    }
    ESP_LOGI(TAG, "OTA image written + finalized (esp_ota_end ok) — verifying");

    // V2.3.13: validate the just-written app's project_name BEFORE committing
    // the boot partition, so a foreign ESP-IDF firmware gets a clean HTTP 400
    // and the current firmware stays untouched. (The chip ID is checked by
    // esp_ota_end() itself — see ota_explain_wrong_chip(). Neither check
    // catches same-chip-different-board mistakes, e.g. WiFi LoRa 32 V2 vs
    // WiFi Kit 32 V2 — both ESP32 and both geiger_v2.)
    //
    // Two reads, because the two fields live in different structures:
    //   - chip_id lives in esp_image_header_t at partition offset 0
    //     (NOT in esp_app_desc_t). Read via esp_partition_read directly;
    //     only logged in the "OTA verified" line below.
    //   - project_name + version + date live in esp_app_desc_t, accessible
    //     via esp_ota_get_partition_description.
    esp_image_header_t img_hdr = {0};
    err = esp_partition_read(target, 0, &img_hdr, sizeof(img_hdr));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_partition_read(image header) failed: %s",
                 esp_err_to_name(err));
        ota_send_fail(req, "500 Internal Server Error",
                            "Could not read uploaded image header");
        return ESP_OK;
    }

    esp_app_desc_t new_desc = {0};
    err = esp_ota_get_partition_description(target, &new_desc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_get_partition_description failed: %s",
                 esp_err_to_name(err));
        ota_send_fail(req, "500 Internal Server Error",
                            "Could not read uploaded image descriptor");
        return ESP_OK;
    }

    // Project-name check first: catches "user uploaded a totally unrelated
    // ESP-IDF firmware by mistake". CMakeLists.txt sets project(geiger_v2)
    // so every legitimate build's app descriptor carries that name.
    if (strcmp(new_desc.project_name, "geiger_v2") != 0) {
        ESP_LOGE(TAG, "OTA refused: project_name='%.32s' (expected 'geiger_v2')",
                 new_desc.project_name);
        // 256-byte buffer is comfortable: max payload is the 32-char
        // project_name field plus ~130 chars of static text + NUL.
        char msg[256];
        snprintf(msg, sizeof(msg),
                 "OTA refused: uploaded binary's project_name is '%.32s', "
                 "expected 'geiger_v2'. This does not look like a "
                 "MultiGeiger-V2 firmware build.",
                 new_desc.project_name);
        ota_send_fail(req, "400 Bad Request", msg);
        return ESP_OK;
    }

    // Chip ID: no check needed here. esp_ota_end() above already verified
    // the image against CONFIG_IDF_FIRMWARE_CHIP_ID and a mismatch never gets
    // this far (ota_explain_wrong_chip() answers it). V2.8.33 removed the old
    // per-chip switch that sat here: it could not fire, and a new chip family
    // is covered by IDF's check without any case to add.

    ESP_LOGI(TAG, "OTA verified: project=%.32s version=%.32s built=%.16s "
             "chip_id=0x%04x — committing", new_desc.project_name,
             new_desc.version, new_desc.date, (unsigned)img_hdr.chip_id);

    err = esp_ota_set_boot_partition(target);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "OTA FAILED: esp_ota_set_boot_partition — %s", esp_err_to_name(err));
        ota_send_fail(req, "500 Internal Server Error", esp_err_to_name(err));
        return ESP_OK;
    }

    s_ota_committed = true;   // V2.8.6: HVON-OTA window=ota reports ok=1
    main_request_restart();
    ESP_LOGW(TAG, "OTA SUCCESS: %s -> %.32s (%u bytes) — boot set to %s, rebooting in ~2s",
             VERSION_STR, new_desc.version, (unsigned)total, target->label);
    // V2.5.28: syslog send is fire-and-forget (MSG_DONTWAIT). The main loop's
    // 2 s pre-restart delay already covers the flush, but yield briefly here
    // too so the SUCCESS line is on the wire before this handler returns.
    vTaskDelay(pdMS_TO_TICKS(100));

    const char *ok = "OTA OK — restarting in ~2s";
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    set_security_headers(req);
    return httpd_resp_send(req, ok, HTTPD_RESP_USE_STRLEN);
}

// --- GET /log (no auth, streams the ring buffer as text/plain) --------------

// V2.8.30: 2 KB -> 32 KB. Every httpd_resp_send_chunk() is THREE socket writes
// (size line, data, "\r\n"), and over TLS each write is its own record; the two
// tiny framing records cost ~3 ms each on the wire. The data itself is cut into
// 4 KB records by esp-tls regardless (MBEDTLS_SSL_OUT_CONTENT_LEN = 4096), so a
// bigger chunk only means fewer framing records. Measured on a FeatherS3-D with
// a full 4 MB ring, HTTPS from a LAN host: 2 KB 19.6 s, 16 KB 11.1 s, 32 KB
// 10.3 s; plain HTTP 7.4 s -> 4.1 s. No RAM cost: the chunk is sent straight
// from the ring (no copy), and what lwIP buffers is capped by the 16 KB TCP
// send buffer on every board. A rate-limited (30 KiB/s) reader behaved
// identically at 16 and 32 KB.
#define LOG_CHUNK (32 * 1024)

// --- /log send-failure line (V2.8.30) -----------------------------------------
// When a chunk send fails, httpd and esp-tls only log raw codes ("uri handler
// execution failed", "error in send : N", "write error :-0x..."), which do not
// say WHY in words — and on a weak link that is the one thing worth knowing.
// errno and SO_ERROR are NOT reliable after the fact (bench
// 2026-11-16): on a client reset esp-tls logs "write error" at ERROR on the way
// out, and that console write overwrites errno (seen: EIO), and lwIP's write
// path may already have consumed the netconn's pending error, so SO_ERROR can
// read 0 (seen once as 0, once as 104 for the same client reset).
// What survives is the return code, the state of the socket and the time
// spent. Checked in this order:
//   * the chunk call failed without touching the socket (no memory for the
//     first chunk's headers, invalid request): its esp_err_t. Every socket
//     failure returns ESP_ERR_HTTPD_RESP_SEND (httpd_txrx.c), anything else
//     never reached the socket, whatever errno says;
//   * a pending SO_ERROR, when one is left: reset by the client (ECONNRESET);
//     aborted (ECONNABORTED — inside a /log send practically always the
//     node's own address going away, since the send timeout fires long before
//     TCP's retransmission or keepalive give-up); any other code is printed
//     as "connection closed (socket error N)";
//   * connection gone (getpeername fails) with no code left.
//   For both of the last two: if the node's STA was associated when the
//   download started and is not now, lwIP aborted the connection when the
//   address went away (tcp_netif_ip_addr_changed) — not the client's doing.
//   "STA not associated" alone proves nothing: in the boot setup-AP window
//   the node runs AP-only and a client on that AP is the normal case. So the
//   STA state is captured at the start of the download and compared;
//   * connection still up and the failing chunk took >= the send timeout: the
//     send stalled. SO_SNDTIMEO guarantees a timed-out call blocked the whole
//     timeout, so the time alone identifies it (errno does not: stale). The
//     node cannot tell a client that stopped reading from a link that went
//     silent (TCP only gives up after LWIP_TCP_MAXRTX = 12 retransmissions,
//     minutes later), so the line names both and the WiFi signal strength
//     next to it points at the link. The time covers the whole chunk (three
//     socket writes), so on a very slow link some of it may have moved data;
//   * anything else: errno for what it is worth.
// Times are printed as integer tenths, not %.1f: this also runs on the :80
// redirect task, whose stack is sized tight (see http_server_start), and
// float formatting is the deepest printf path.

/** @brief Log one human-readable line explaining why a /log download stopped.
 *
 *  Called after the stream is released, before httpd closes the socket.
 *  @param req      the request whose send failed
 *  @param ipstr    client address, captured when the download started (the
 *                  socket may no longer know its peer by now)
 *  @param sent     bytes of log body in the chunks completed before the failure
 *  @param total    bytes the full body would have had
 *  @param t0_us    esp_timer time when the download started
 *  @param call_us  esp_timer time when the failing chunk send started
 *  @param ret      what httpd_resp_send_chunk returned
 *  @param err      errno captured right after the failing call (may be stale)
 *  @param sta_at_start  whether the node's STA was associated when the
 *                       download started (see the comment block above)
 */
static void log_send_failure(httpd_req_t *req, const char *ipstr, size_t sent,
                             size_t total, int64_t t0_us, int64_t call_us,
                             esp_err_t ret, int err, bool sta_at_start) {
    const int64_t  now_us   = esp_timer_get_time();
    const unsigned stall_ds = (unsigned)((now_us - call_us) / 100000);   // tenths of a second
    const unsigned total_ds = (unsigned)((now_us - t0_us) / 100000);

    const int fd = httpd_req_to_sockfd(req);
    int so_err = 0;
    socklen_t so_len = sizeof(so_err);
    if (fd >= 0) getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &so_len);
    // Still connected? After a reset lwIP has dropped the connection and
    // getpeername() fails; after a send timeout the connection is still up.
    struct sockaddr_storage peer;
    socklen_t peer_len = sizeof(peer);
    const bool connected = (fd >= 0) &&
                           (getpeername(fd, (struct sockaddr *)&peer, &peer_len) == 0);

    // ONE read of the STA state for both the reason and the RSSI, so a
    // reconnect in between cannot make the line contradict itself.
    wifi_ap_record_t ap;
    const bool sta_up       = (esp_wifi_sta_get_ap_info(&ap) == ESP_OK);
    const bool wifi_dropped = sta_at_start && !sta_up;   // see the comment block
    char wifi[24];
    if (sta_up) {
        snprintf(wifi, sizeof(wifi), "WiFi rssi=%ddBm", ap.rssi);
    } else {
        snprintf(wifi, sizeof(wifi), "WiFi not connected");
    }

    char why[112];
    if (ret != ESP_ERR_HTTPD_RESP_SEND) {
        snprintf(why, sizeof(why), "send failed before reaching the socket: %s", esp_err_to_name(ret));
    } else if (so_err == ECONNRESET) {
        snprintf(why, sizeof(why), "connection reset by the client");
    } else if (so_err == ECONNABORTED) {
        snprintf(why, sizeof(why), wifi_dropped ? "connection dropped (the node's WiFi went down)"
                                                : "connection aborted (link lost)");
    } else if (so_err != 0 && so_err != EAGAIN && so_err != EWOULDBLOCK) {
        snprintf(why, sizeof(why), "connection closed (socket error %d)", so_err);
    } else if (!connected) {
        snprintf(why, sizeof(why), wifi_dropped ? "connection dropped (the node's WiFi went down)"
                                                : "connection closed or reset by the client");
    } else if (stall_ds >= (HTTPD_SEND_TIMEOUT_S - 1) * 10) {
        // One second under the per-send timeout: a timed-out chunk has spent at
        // least one whole timeout inside it.
        snprintf(why, sizeof(why),
                 "the send stalled for %u.%u s (send timeout: client stopped reading, or link lost)",
                 stall_ds / 10, stall_ds % 10);
    } else {
        snprintf(why, sizeof(why), "send error (errno %d)", err);
    }

    // KB, not bytes: `sent` counts whole chunks only (part of the failing chunk
    // may also have gone out), so byte precision would be false precision.
    ESP_LOGW(TAG, "/log download to %s stopped after %u of %u KB (%u.%u s): %s; %s",
             ipstr, (unsigned)(sent / 1024), (unsigned)(total / 1024),
             total_ds / 10, total_ds % 10, why, wifi);
}

// V2.3.17: streams directly from the ring via applog_stream_begin/end — no
// 60 KB malloc. Pre-V2.3.17 used applog_snapshot which mallocs the entire
// ring as one contiguous buffer (Content-Length-friendly response). Found
// 2026-05-10 via FTP_Investigation log analysis: every browser hit on /log
// caused a 60 KB transient peak; combined with concurrent Radmon retry
// storms or other heap-heavy events, peak demand stacked to ~95 KB and
// momentarily dropped free heap to single-digit-KB territory (min_free=316
// observed). Streaming via chunked Transfer-Encoding eliminates the body
// malloc entirely. Browser doesn't care about missing Content-Length —
// chunked is HTTP/1.1 standard. Memory cost: ~0 KB — httpd_resp_send_chunk
// sends from the caller's pointer; its only buffer is a 10-byte size line.
//
// V2.3.24: snapshot returns up to three segments now (scratch copy of the
// danger zone + tail remainder + newer pre-wrap half) — see applog.h. The
// loop bound just bumped from 2 to 3.
static esp_err_t log_get(httpd_req_t *req) {
    log_access(req, "GET /log");
    // V2.3.33: /log is no longer auth-gated. The ring buffer is diagnostic
    // output (boot banner, WiFi/upload status, sensor readings) — same
    // class of information the device already broadcasts to Madavi /
    // sensor.community / Grafana publicly. Removing the prompt makes it
    // a one-click "view log" link from the unauth'd /status page.

    applog_stream_t s;
    if (!applog_stream_begin(&s)) {
        // V2.8.0: begin() also refuses when another snapshot is in flight —
        // two readers, one shared scratch buffer (the :443 and :80 httpd
        // tasks and the FTPS uploader all call this). Transient, so 503 +
        // Retry-After rather than a 500 that looks like a broken node.
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_set_hdr(req, "Retry-After", "2");
        // charset: the message has a UTF-8 em dash; without it a browser
        // guessed Windows-1252 and showed the dash's three UTF-8 bytes as
        // three separate characters (seen 2026-11-16).
        httpd_resp_set_type(req, "text/plain; charset=utf-8");
        httpd_resp_send(req, "log snapshot busy or applog not initialised — retry\n", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    httpd_resp_set_type(req, "text/plain; charset=utf-8");

    // Send each segment in LOG_CHUNK-sized pieces, in chronological order:
    // seg_a (oldest — V2.3.24 scratch copy when wrapped, ring otherwise),
    // seg_b (tail remainder past the scratch copy when wrapped),
    // seg_c (newer pre-wrap half when wrapped). httpd_resp_send_chunk
    // handles HTTP/1.1 chunked-encoding framing.
    const char  *segs[3]  = { s.seg_a, s.seg_b, s.seg_c };
    const size_t sizes[3] = { s.len_a, s.len_b, s.len_c };
    const size_t total    = sizes[0] + sizes[1] + sizes[2];
    const int64_t t0_us   = esp_timer_get_time();
    char ipstr[48];                        // for the failure line: after a reset
    peer_ipstr(req, ipstr, sizeof(ipstr)); // the socket no longer knows its peer
    wifi_ap_record_t ap0;                  // ...and only a STA that was up can "go down"
    const bool sta_at_start = (esp_wifi_sta_get_ap_info(&ap0) == ESP_OK);
    size_t done = 0;                       // body bytes delivered so far (all segments)
    for (int i = 0; i < 3; i++) {
        size_t sent = 0;
        while (sent < sizes[i]) {
            size_t n = sizes[i] - sent;
            if (n > LOG_CHUNK) n = LOG_CHUNK;
            const int64_t call_us = esp_timer_get_time();
            const esp_err_t sret = httpd_resp_send_chunk(req, segs[i] + sent, n);
            if (sret != ESP_OK) {
                const int err = errno;     // capture before anything else can touch it
                applog_stream_end();       // release first: logging appends to the ring
                log_send_failure(req, ipstr, done, total, t0_us, call_us, sret, err, sta_at_start);
                return ESP_FAIL;
            }
            sent += n;
            done += n;
        }
    }
    // The terminating zero-length chunk no longer reads the ring: release the
    // snapshot first. It can still fail (up to 16 KB of body may sit unsent in
    // lwIP's buffer when the link stalls at the very end), so it gets the same
    // failure line instead of failing silently (V2.8.30).
    applog_stream_end();
    const int64_t end_us = esp_timer_get_time();
    const esp_err_t eret = httpd_resp_send_chunk(req, NULL, 0);
    if (eret != ESP_OK) {
        const int err = errno;
        log_send_failure(req, ipstr, done, total, t0_us, end_us, eret, err, sta_at_start);
        return ESP_FAIL;
    }
    return ESP_OK;
}

// --- /api/env ----------------------------------------------------------------

// V2.7.3: machine-readable environment snapshot for peer nodes. The roof-vent
// controller compares this node's cavity air against another node's outside
// air, and needs a payload whose failure mode is an error rather than a
// plausible float -- `/` is hand-rendered HTML, and a scraper that loses its
// place returns a number, not a fault (design section 3.1).
//
// Unauthenticated, matching status_get and log_get. This is a strict subset of
// what `/` already serves publicly, so it adds no exposure; everything that
// changes state stays authenticated.
static esp_err_t api_env_get(httpd_req_t *req) {
    log_access(req, "GET /api/env");

    main_status_t st;
    main_status_snapshot(&st);

    env_api_t e;
    memset(&e, 0, sizeof(e));
    safe_strcpy(e.id, s_chip_id, sizeof(e.id));
    e.t  = st.env_t;
    e.h  = st.env_h;
    // Pascals, straight through, NO conversion. This is a machine interface,
    // and every other machine interface here publishes Pa -- mqtt.c:505
    // ("env_p":101325.0) and lw_build_port2. Only the HTML status page divides
    // by 100 (format_environment above), because hPa is a human display
    // convention. Converting here would put a unit change on the one boundary
    // that has no reason to have one, which is where a silent "p":null bug
    // lives.
    e.p  = st.env_p;
    e.ts = st.last_cycle_at;   // 0 only until the FIRST cycle completes.
                               // main.c stamps this with time(NULL)
                               // unconditionally, so a node that cycled
                               // before NTP sync publishes a 1970-era
                               // epoch, not 0. Humans and logs only.
                               // Stamped separately from last_cycle_ms in
                               // main.c, so a snapshot can land between the
                               // two stamps and mix adjacent cycles (worst
                               // case: a nonzero ts beside the never-sampled
                               // sentinel, once, at the first cycle). ts is
                               // display-only, so nothing decides on it.

    if (st.last_cycle_ms == 0) {
        // Never sampled since boot. main_status_t is zero-initialised, so
        // env_t/h/p are a valid-looking 0.0 that a consumer checking only age
        // would read as a fresh, perfect sample -- both silent and maximally
        // wrong. Emit the sentinel and clear every flag (design section 3.2).
        e.t_ok = e.h_ok = e.p_ok = false;
        e.age_ms                 = ENV_API_AGE_NEVER;
    } else {
        e.t_ok          = st.have_env_t;
        e.h_ok          = st.have_env_h;
        e.p_ok          = st.have_env_p;
        // Monotonic difference, not a wall-clock one: correct across NTP steps
        // and before the clock is set at all. Both terms come from esp_timer,
        // the same base last_cycle_ms is stamped in, so unsigned wrap at
        // 49.7 days subtracts correctly.
        // Two sentinel edges exist and both are harmless, because the spec
        // requires a consumer to check *_ok AND age, never age alone: a cycle
        // landing exactly on the u32-ms wrap stamps last_cycle_ms = 0 and reads
        // as never-sampled for one cycle (inherited from main.c's "0 = never"
        // convention, same exposure as the uptime row above), and a node
        // serving HTTP but not cycling for exactly 49.7 days could compute an
        // age numerically equal to the sentinel. Both are ~1-in-2^32 events.
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
        e.age_ms        = now_ms - st.last_cycle_ms;
    }

    // 192 bytes on the httpd task's 8 KB stack -- no need for the BSS scratch
    // buffer status_get uses for its 1.6 KB of HTML.
    char buf[ENV_API_BUF_MIN];
    int  n = env_api_format(buf, sizeof(buf), &e);
    if (n < 0) {
        // Only reachable with a malformed chip id, which is hardware-derived.
        // Fail loudly rather than serving half a payload.
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            "env payload format failed");
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, n);
}

// --- /cert.pem (V2.8.0) -------------------------------------------------------
// The device's self-signed certificate, so the user can import it once into
// their OS / browser trust store and stop clicking through the warning.
// Public by design (a certificate is the public half); no auth, no CSRF.
//
// SAFE ON BOTH httpd INSTANCES: reads only tls_cert_pem(), a module static
// that is written before either server starts, and uses no scratch buffer.
// log_access()/peer_ipstr() are stack-only (char ipstr[48] + getpeername), so
// the access line is safe on either task.
//
// A re-issue writes into tls_cert.c's own staging buffers, never into the
// live statics, so this route and the fingerprint on / keep showing exactly
// the certificate :443 is presenting until the deferred reboot swaps both at
// once — and no reader here can catch a half-written PEM.
#if HAL_HAS_HTTPS
static esp_err_t cert_get(httpd_req_t *req) {
    log_access(req, "GET /cert.pem");
    const char *pem = tls_cert_pem();
    if (!pem) {
        return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "no certificate provisioned");
    }
    httpd_resp_set_type(req, "application/x-pem-file");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"multigeiger.pem\"");
    // Length WITHOUT the NUL: esp-tls wants it counted, HTTP bodies do not.
    return httpd_resp_send(req, pem, (ssize_t)(tls_cert_pem_len() - 1));
}

/** @brief 400 with a plain-text body, suppressed on HEAD. httpd_resp_send_err
 *         has no HEAD special-casing, and the caller below is an HTTP_ANY
 *         route, so its body would be read as the next response by a
 *         keep-alive client. */
static esp_err_t send_400(httpd_req_t *req, const char *msg) {
    const bool head = (req->method == HTTP_HEAD);
    httpd_resp_set_status(req, "400 Bad Request");
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_send(req, head ? NULL : msg, head ? 0 : HTTPD_RESP_USE_STRLEN);
}

// V2.8.0: every request on :80 other than /cert.pem, /log and /api/env gets
// a 301 to the same path on https://. Registered with HTTP_ANY so HEAD, PUT
// and DELETE redirect too instead of getting 405. Stateless by construction
// — Host is read into a stack buffer, the Location is built on the stack,
// nothing static is touched — because this runs on the SECOND httpd task
// and must never race the main server's static scratch buffers (see the
// CRITICAL note in http_server_start). 301 rather than 308 on purpose: a
// stale POST from a bookmarked http:// form should become a GET of the
// https:// page, not a replayed POST.
//
// Never read or log the Authorization header here. A browser that logged
// in over plain HTTP on the old firmware still sends its cached Basic
// credential to this port on its first visit; we cannot stop that, but we
// must not make it worse by copying it into /log.
static esp_err_t redirect_to_https(httpd_req_t *req) {
    char host[64];
    if (httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) != ESP_OK) {
        return send_400(req, "Host header missing or too long\n");
    }
    // "https://" + host (<=63) + uri (<= CONFIG_HTTPD_MAX_URI_LEN) + NUL.
    char loc[8 + sizeof(host) + CONFIG_HTTPD_MAX_URI_LEN + 1];
    if (!https_redirect_location(host, req->uri, loc, sizeof(loc))) {
        return send_400(req, "unusable Host header\n");
    }
    // Who knocked on :80 matters as much as what they asked for — a node that
    // suddenly sees plain-HTTP traffic wants the client IP in /log. log_access
    // is stack-only (char ipstr[48] + getpeername) so it is safe on this
    // second httpd task, same as in cert_get above.
    log_access(req, ":80 redirect");
    ESP_LOGI(TAG, ":80 %s -> %s", req->uri, loc);
    httpd_resp_set_status(req, "301 Moved Permanently");
    httpd_resp_set_hdr(req, "Location", loc);
    httpd_resp_set_type(req, "text/plain");
    // RFC 9110 §9.3.2: a HEAD response carries no body. esp_http_server has
    // no HEAD special-casing, and this route is HTTP_ANY, so without this the
    // 15-byte body below would be sent after the 301 headers and a keep-alive
    // client would read it as the start of its NEXT response.
    if (req->method == HTTP_HEAD) {
        return httpd_resp_send(req, NULL, 0);
    }
    return httpd_resp_send(req, "Moved to HTTPS\n", HTTPD_RESP_USE_STRLEN);
}
#endif  // HAL_HAS_HTTPS

// --- Server bring-up ---------------------------------------------------------

void http_server_start(config_t *cfg, const char *chip_id) {
    s_cfg     = cfg;
    s_chip_id = chip_id ? chip_id : "";

    // V2.8.26: validate the login lockout state kept in RTC RAM. A power-on
    // (incl. the reset button) clears it; after a crash, watchdog or software
    // restart an active lock continues with its real remaining time.
    {
        const uint64_t now = esp_rtc_get_time_us();
        auth_lock_on_boot(&s_auth_lock, now, esp_reset_reason() == ESP_RST_POWERON);
        const uint32_t r = auth_lock_remaining_s(&s_auth_lock, now);
        if (r > 0) {
            char d[24];
            auth_lock_fmt_remaining(r, d, sizeof(d));   // V2.8.28: rounded up, "8 h 32 min" style
            ESP_LOGW(TAG, "admin login still LOCKED for %s after the reboot "
                          "(a lock survives crashes, watchdog and software restarts; the reset "
                          "button or a power cycle clears it)", d);
        }
    }

    // STA MAC — burned into eFuse, same across boots. Displayed on / and
    // /config so the user can identify the board without serial access.
    uint8_t mac[6] = {0};
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK) {
        snprintf(s_mac_str, sizeof(s_mac_str),
                 "%02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }

    httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    hc.stack_size  = 8192;               // room for form+base64 on one stack
    // V2.8.34: below measurement and the radio (IDF default 5); see task_prio.h.
    // Copied into the :443 config by `sc.httpd = hc` and used as is by the
    // plain fallback. The :80 instance below sets it on its own config.
    hc.task_priority = TASK_PRIO_HTTPD;
    // Slot count for the main instance's route table (k_routes[] further down;
    // a _Static_assert there keeps the table within it). 11 base routes +
    // /lorawan_reset (HAL_HAS_LORAWAN) + /cert.pem (HAL_HAS_HTTPS): 13 of 14
    // on the two LoRaWAN boards (Heltec V4, XIAO + Wio), which have both.
    hc.max_uri_handlers  = HTTPD_MAIN_URI_SLOTS;
    hc.lru_purge_enable = true;
    // CRITICAL — DO NOT change esp_http_server's threading model without
    // first reverting the static-buffer pattern used in V2.4.20 + V2.4.22.
    // We rely on the IDF default that ONE httpd thread processes all
    // URI handlers serially via select(). Several handlers (status_get,
    // config_get, format_system, applog_vprintf) hold large `static`
    // scratch buffers that are race-free ONLY under that assumption. If
    // a future IDF release introduces per-connection worker threads — or
    // we ever set HTTPD_DEFAULT_CONFIG flags that spawn them — every one
    // of those statics needs to become a mutex-guarded shared buffer or
    // a per-handler heap alloc. See V2.4.22 CHANGELOG for the audit list.
    // V2.4.13: bump per-recv-call timeout 5 s → 30 s for weak-WiFi OTA
    // resilience. The OTA POST streams ~1.2 MB in ~1200 recv calls; the
    // default 5 s window meant a single TCP gap >5 s killed the entire
    // upload mid-flash. 30 s rides through most transient drops while
    // leaving plenty of headroom against a truly dead connection (the
    // retry-on-timeout loop in update_post then waits 5 more timeouts).
    // Harmless for other routes: the timeout only ticks during ACTIVE
    // recv calls (request body reads); idle keep-alive connections don't
    // consume it.
    hc.recv_wait_timeout = HTTPD_RECV_TIMEOUT_S;   // 30 s
    // V2.8.30: send side 5 s (IDF default) -> HTTPD_SEND_TIMEOUT_S. The
    // "responses are tiny" assumption stopped holding with the 4 MB /log
    // rings, and a weak link really cut a download short: a node at -91 dBm
    // lost /log after 320 KB with WiFi still associated (2026-11-16).
    // lwIP's retransmit timer doubles after every unanswered try (from 1.5 s
    // before the first RTT sample, from the measured RTT after it), so a
    // 5 s limit per send() only rode out a few seconds of silence. The limit
    // is per call and a partial write starts a fresh one (see
    // HTTPD_SEND_TIMEOUT_S): at 15 s a client that stopped reading for 25 s
    // still got the whole log, one gone for 60 s was dropped after 46 s.
    // (Measured give-up: ~46 s over TLS, ~31 s over plain HTTP, i.e. about
    // 3x and 2x the limit; a reader that keeps trickling bytes can stretch it
    // further, since every partial write restarts it.) The cost of the longer
    // wait: HTTPS is ONE task, so every other HTTPS request waits that long;
    // the log snapshot stays taken, so a /log on the other port gets 503, an
    // FTP log push in that window is skipped and syslog's one-shot boot replay
    // (it waits only 400 ms) is skipped with a warning. (A failed OTA's short
    // reply is not affected: the node has sent nothing during the upload, so
    // the send buffer has room and the reply never waits.)
    // Inherited by :443 through `sc.httpd = hc` below.
    hc.send_wait_timeout = HTTPD_SEND_TIMEOUT_S;
    // V2.8.2: TCP keepalive on every accepted socket (IDF sets SO_KEEPALIVE +
    // TCP_KEEPIDLE/INTVL/CNT in httpd_accept_conn). Without it a session whose
    // peer vanished without a FIN — a browser on a VPN that dropped, a phone
    // that went to sleep — is never closed: the node only learns a peer is gone
    // when it tries to SEND, and an idle session never sends. Observed
    // 2026-09-15 on two nodes: two such ghosts each, 28.5 KB of TLS buffers
    // apiece, held 26 h until LRU purge (max_open_sockets) happened to need the
    // slot. A live peer answers probes in its kernel, so a healthy idle browser
    // is never dropped; only an unreachable one, after idle + interval x count.
    //   REAP TIME MUST NOT BE BELOW THE OTA WEAK-WIFI BUDGET: update_post
    //   gives up after the first receive timeout plus OTA_RECV_BUDGET_S of
    //   retries — 160 s over TLS, 180 s over plain HTTP. A stalled upload is a
    //   SILENT socket, so a shorter reap would kill an OTA the retry loop was
    //   about to save. 120 + 4 x 15 = 180 s: above TLS, equal to plain HTTP,
    //   where it only decides which of the two failure lines appears at 180 s.
    //   Raise these together with that budget, never independently — a
    //   _Static_assert next to OTA_RECV_BUDGET_S enforces it (V2.8.33).
    // hc is copied wholesale into sc.httpd below, so :443 inherits it too.
    hc.keep_alive_enable   = true;
    hc.keep_alive_idle     = HTTPD_KEEPALIVE_IDLE_S;
    hc.keep_alive_interval = HTTPD_KEEPALIVE_INTERVAL_S;
    hc.keep_alive_count    = HTTPD_KEEPALIVE_COUNT;

#if HAL_HAS_HTTPS
    // V2.8.0: same httpd engine, TLS on top. `sc.httpd` is a full
    // httpd_config_t, so copy `hc` in wholesale — stack, handler count and LRU
    // purge all carry over (httpd_ssl_start overwrites server_port with
    // port_secure; the OTA recv timeout is overridden to 10 s below). The
    // threading model is unchanged too: ONE task, select() over sessions,
    // so the static-buffer pattern warned about above still holds.
    esp_err_t err = ESP_FAIL;
    // Fix wave 5: latch before the TLS attempt so a /config POST later in
    // this boot's life (which writes *s_cfg in place) cannot change what
    // /status reports for THIS boot's transport.
    s_https_cfg_at_boot = s_cfg->https_enable;
    // Design D13: TLS is per-node opt-in. With https_enable off main.c never
    // called tls_cert_ensure(), so there is no PEM to serve and this is the
    // deliberate plain-HTTP path, not a failure.
    if (s_cfg->https_enable && tls_cert_pem() != NULL) {
        httpd_ssl_config_t sc = HTTPD_SSL_CONFIG_DEFAULT();
        sc.httpd = hc;
        // TLS handshakes run on the httpd task BEFORE any handler; 8 KB was
        // sized for plain form parsing. 10 KB is the esp_https_server
        // default; /status reports the measured headroom.
        sc.httpd.stack_size = 10240;
        // Five concurrent TLS sessions is plenty for one browser (page +
        // favicon + XHR) plus a script; LRU purge evicts idle ones beyond.
        sc.httpd.max_open_sockets = TLS_MAX_OPEN_SOCKETS;   // 5; sizes s_tls_sess[]
        // V2.8.0: 30 s (inherited from hc) is too long HERE. httpd_sess_new
        // calls open_fn synchronously on the httpd task, and httpd_ssl_open
        // does the blocking esp_tls_server_session_create on the freshly
        // accepted socket — which carries recv_wait_timeout as SO_RCVTIMEO.
        // A client that connects to :443 and then sends nothing therefore
        // freezes EVERY other HTTPS session for one whole recv timeout,
        // before any handler runs. 10 s bounds that; the OTA keeps its
        // weak-WiFi budget via the transport-aware recv_max_retries above.
        // The plain :80 path (hc) is untouched and stays at 30 s.
        sc.httpd.recv_wait_timeout = HTTPS_RECV_TIMEOUT_S;   // 10 s
        // Bounds the handshake loop itself, not just one recv inside it. Must
        // be BELOW the recv timeout above: esp-tls only tests its handshake
        // deadline after a WANT_READ returns, and with a strict `>`, so a
        // budget equal to the recv timeout still lets a second 10 s recv start
        // (20 s measured on the bench). 9 s makes the true bound one recv.
        sc.tls_handshake_timeout_ms = HTTPS_RECV_TIMEOUT_S * 1000 - 1000;   // 9 s
        // V2.8.1: per-session accounting — see tls_sess_user_cb above.
        sc.user_cb = tls_sess_user_cb;
        sc.servercert     = (const uint8_t *)tls_cert_pem();
        sc.servercert_len = tls_cert_pem_len();      // counted NUL => PEM
        sc.prvtkey_pem    = (const uint8_t *)tls_key_pem();
        sc.prvtkey_len    = tls_key_pem_len();
        sc.transport_mode = HTTPD_SSL_TRANSPORT_SECURE;
        sc.port_secure    = 443;
        err = httpd_ssl_start(&s_server, &sc);
        s_https_up = (err == ESP_OK);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "httpd_ssl_start failed (%s) — falling back to plain HTTP on :80",
                     esp_err_to_name(err));
        }
    } else if (!s_cfg->https_enable) {
        // Static zero-init already gives this; say it explicitly so the branch
        // states what it means rather than relying on the reader knowing.
        // INFO, not ERROR: the operator asked for plain HTTP.
        s_https_up = false;
        ESP_LOGI(TAG, "HTTPS disabled in config — plain HTTP on :80");
    } else {
        // Opted in but no credential — that IS a failure (design D9).
        s_https_up = false;
        ESP_LOGE(TAG, "no TLS credential (tls_cert_ensure failed) — plain HTTP on :80");
    }
    if (!s_https_up) {
        // Design D9: an unreachable node is worse than the pre-V2.8.0 status
        // quo. hc still says port 80. httpd_ssl_start leaves s_server
        // untouched on failure.
        err = httpd_start(&s_server, &hc);
    }
#else
    esp_err_t err = httpd_start(&s_server, &hc);
#endif
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(err));
        s_server = NULL;
        return;
    }

    static const httpd_uri_t uri_favicon = {
        .uri = "/favicon.ico", .method = HTTP_GET, .handler = favicon_get,
    };
    static const httpd_uri_t uri_root = {
        .uri = "/", .method = HTTP_GET, .handler = status_get,
    };
    static const httpd_uri_t uri_config_get = {
        .uri = "/config", .method = HTTP_GET, .handler = config_get,
    };
    static const httpd_uri_t uri_config_post = {
        .uri = "/config", .method = HTTP_POST, .handler = config_post,
    };
    static const httpd_uri_t uri_update_get = {
        .uri = "/update", .method = HTTP_GET, .handler = update_get,
    };
    static const httpd_uri_t uri_update_post = {
        .uri = "/update", .method = HTTP_POST, .handler = update_post,
    };
    static const httpd_uri_t uri_reboot_post = {
        .uri = "/reboot", .method = HTTP_POST, .handler = reboot_post,
    };
    static const httpd_uri_t uri_log_get = {
        .uri = "/log", .method = HTTP_GET, .handler = log_get,
    };
    static const httpd_uri_t uri_api_env = {
        .uri     = "/api/env",
        .method  = HTTP_GET,
        .handler = api_env_get,
    };
    static const httpd_uri_t uri_coredump_get = {
        .uri = "/coredump.elf", .method = HTTP_GET, .handler = coredump_get,
    };
    static const httpd_uri_t uri_coredump_erase = {
        .uri = "/coredump_erase", .method = HTTP_POST, .handler = coredump_erase_post,
    };
#if HAL_HAS_LORAWAN
    static const httpd_uri_t uri_lorawan_reset = {
        .uri = "/lorawan_reset", .method = HTTP_POST, .handler = lorawan_reset_post,
    };
#endif
#if HAL_HAS_HTTPS
    static const httpd_uri_t uri_cert = {
        .uri = "/cert.pem", .method = HTTP_GET, .handler = cert_get,
    };
#endif
    // V2.8.33: one table + a checked loop, like the :80 listener below. Was 13
    // separate unchecked calls: a route beyond max_uri_handlers got only IDF's
    // anonymous "no slots left" warning, while the "routes:" line below still
    // listed it. Order is irrelevant here (exact URI matching, no wildcard).
    // When adding a route: add it here AND to the "routes:" log text below.
    static const httpd_uri_t *const k_routes[] = {
#if HAL_HAS_LORAWAN
        &uri_lorawan_reset,
#endif
        &uri_favicon, &uri_root, &uri_config_get, &uri_config_post,
        &uri_update_get, &uri_update_post, &uri_reboot_post, &uri_log_get,
        &uri_api_env, &uri_coredump_get, &uri_coredump_erase,
#if HAL_HAS_HTTPS
        &uri_cert,
#endif
    };
    _Static_assert(sizeof(k_routes) / sizeof(k_routes[0]) <= HTTPD_MAIN_URI_SLOTS,
                   "main httpd route table exceeds HTTPD_MAIN_URI_SLOTS (max_uri_handlers)");
    for (size_t i = 0; i < sizeof(k_routes) / sizeof(k_routes[0]); i++) {
        esp_err_t e = httpd_register_uri_handler(s_server, k_routes[i]);
        if (e != ESP_OK) {
            ESP_LOGE(TAG, "route %s %s failed to register: %s",
                     k_routes[i]->method == HTTP_POST ? "POST" : "GET",
                     k_routes[i]->uri, esp_err_to_name(e));
        }
    }
#if HAL_HAS_HTTPS
    ESP_LOGI(TAG, "%s server listening on :%d (routes: / /favicon.ico /config /update /reboot /log /api/env /coredump.elf /coredump_erase /cert.pem"
#if HAL_HAS_LORAWAN
                  " /lorawan_reset"
#endif
                  // V2.8.0: distinguish "the operator turned TLS off" (D13)
                  // from "TLS was wanted and failed" (D9) — same port, very
                  // different thing to chase in a log.
                  ")", s_https_up ? "HTTPS"
                                  : (s_cfg->https_enable ? "HTTP (fallback)" : "HTTP (HTTPS off)"),
                  s_https_up ? 443 : 80);
#else
    ESP_LOGI(TAG, "HTTP server listening on :80 (routes: / /favicon.ico /config /update /reboot /log /api/env /coredump.elf /coredump_erase"
#if HAL_HAS_LORAWAN
                  " /lorawan_reset"
#endif
                  ")");
#endif

#if HAL_HAS_HTTPS
    // V2.8.0: minimal :80 instance. Only exists when TLS actually came up —
    // in the fallback case the main server already owns :80.
    if (s_https_up) {
        httpd_config_t rc = HTTPD_DEFAULT_CONFIG();
        rc.server_port      = 80;
        rc.task_priority    = TASK_PRIO_HTTPD;   // V2.8.34: fresh default above is 5
        // Both instances would otherwise bind the same UDP control port
        // (32768) and the second httpd_start would fail with ESP_FAIL.
        // Note HTTPD_SSL_CONFIG_DEFAULT() itself sets ctrl_port to
        // ESP_HTTPD_DEF_CTRL_PORT + 1 for exactly this reason; the main
        // instance is back on 32768 only because `sc.httpd = hc` copies the
        // plain HTTPD_DEFAULT_CONFIG() wholesale over it. If that whole-struct
        // assignment ever becomes a field-by-field copy, :443 keeps the +1 and
        // collides with this instance — move this one to +2 then.
        rc.ctrl_port        = ESP_HTTPD_DEF_CTRL_PORT + 1;
        // log_get sends LOG_CHUNK (32 KB) slices straight from the ring (no
        // copy, so the slice size costs no stack); on a failed send it adds
        // log_send_failure (~0.4 KB of locals, integer-only formatting, one
        // ESP_LOGW) — V2.8.30. api_env_get holds a 192 B buffer; the redirect
        // path holds Host + ~600 B Location plus one ESP_LOGI. 6 KB covers
        // the worst of these with margin; 4 KB is httpd's floor.
        rc.stack_size       = 6144;
        rc.max_uri_handlers = 4;         // /cert.pem /log /api/env + ANY /*
        rc.max_open_sockets = 3;         // scripts polling /log + a redirect round trip
        rc.lru_purge_enable = true;
        rc.uri_match_fn     = httpd_uri_match_wildcard;
        // rc starts from a fresh default, not from hc, so the /log send
        // timeout must be set here too or plain-HTTP /log stays at 5 s.
        rc.send_wait_timeout = HTTPD_SEND_TIMEOUT_S;
        esp_err_t rerr = httpd_start(&s_redirect, &rc);
        if (rerr != ESP_OK) {
            ESP_LOGW(TAG, ":80 instance failed to start (%s) — HTTPS-only", esp_err_to_name(rerr));
            s_redirect = NULL;
        } else {
            // The three machine-readable, unauthenticated routes stay on
            // plain HTTP so scripts and peer nodes need no TLS client.
            // Each was audited for the two-task rule (V2.8.0 plan, Task 5):
            //   cert_get     — immutable module static, no scratch buffer
            //   log_get      — snapshot protected by applog's in-flight guard
            //                  (s_snap_busy): the shared scratch buffer admits
            //                  one reader at a time, a second gets 503
            //   api_env_get  — stack buffer + main_status_snapshot (spinlock
            //                  on the one 64-bit field, torn-tolerant 32-bit)
            // status_get and its format_* helpers are NOT on this list: they
            // hold static scratch buffers and must stay single-task.
            //
            // Registration order matters with the wildcard matcher: the
            // first registered handler whose template AND method match wins,
            // so the exact GET routes must precede the HTTP_ANY "/*".
            static const httpd_uri_t r_cert = {
                .uri = "/cert.pem", .method = HTTP_GET,  .handler = cert_get,
            };
            static const httpd_uri_t r_log = {
                .uri = "/log",      .method = HTTP_GET,  .handler = log_get,
            };
            static const httpd_uri_t r_env = {
                .uri = "/api/env",  .method = HTTP_GET,  .handler = api_env_get,
            };
            static const httpd_uri_t r_any = {
                .uri = "/*",        .method = HTTP_ANY,  .handler = redirect_to_https,
            };
            //
            // Checked, unlike the main instance's: max_uri_handlers is exactly
            // 4 here, so one silent ESP_ERR_HTTPD_HANDLERS_FULL would leave
            // "/*" unregistered and every plain request 404 instead of
            // redirecting — a failure mode that looks like "HTTPS broke the
            // web UI" and has no other trace.
            static const httpd_uri_t *const r_routes[] = {
                &r_cert, &r_log, &r_env, &r_any,
            };
            for (size_t i = 0; i < sizeof(r_routes) / sizeof(r_routes[0]); i++) {
                esp_err_t e = httpd_register_uri_handler(s_redirect, r_routes[i]);
                if (e != ESP_OK) {
                    ESP_LOGE(TAG, ":80 route %s failed to register: %s",
                             r_routes[i]->uri, esp_err_to_name(e));
                }
            }
            ESP_LOGI(TAG, "HTTP listener on :80 (/log /api/env /cert.pem plain; everything else -> https)");
        }
    }
#endif
}

const char *http_server_transport_str(void) {
#if HAL_HAS_HTTPS
    if (s_https_up)          return s_redirect ? "HTTPS :443 + :80 plain/redirect" : "HTTPS :443 only (:80 instance failed)";
    if (!s_https_cfg_at_boot) return "HTTP :80 (HTTPS off in config)";
    return "HTTP :80 (fallback — TLS start failed)";
#else
    return "HTTP :80";
#endif
}

httpd_handle_t http_server_get_handle(void) {
    return s_server;   // NULL before http_server_start() — callers must check
}
