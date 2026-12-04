#pragma once

/** @file
 *  @brief FTP log upload — streams the applog ring directly to a LAN FTP
 *  server (zero-copy via applog_stream_begin/_end since V2.3.16).
 *
 *  Passive-mode FTP. Anonymous when user is empty. Intended for local use
 *  such as a router USB share. The blocking send runs on the main loop task —
 *  a 60 KB upload over LAN finishes in under 3 s and does not meaningfully
 *  perturb the ~150 s TX cycle.
 *
 *  Blocking-safety: all socket reads go through select() with an explicit
 *  deadline, so a half-open TCP connection (WiFi dropped mid-transfer) cannot
 *  wedge the main loop. If a data write stalls, the 226 confirmation read is
 *  skipped and both sockets are closed immediately.
 */

#include <stdint.h>
#include "config.h"

/** @brief Call once at boot. @p chip_id is embedded in the upload filename. */
void log_ftp_init(const char *chip_id, const config_t *cfg);

/** @brief Call from the main loop with the current uptime in ms.
 *
 *  With FTP on at boot, the first upload fires one full interval after boot
 *  (log_ftp_init(), from the interval saved at boot), then every
 *  cfg->ftp_interval_min minutes (60 if unset), counted from each first
 *  attempt. V2.8.40: an interval saved later applies at once (the next due
 *  time is re-based to last attempt + new interval); FTP on with no server
 *  set is treated like FTP off (logged once); and an upload waits
 *  FTP_SETTLE_MS (15 s) after WiFi and the clock become ready (readiness is
 *  sampled once per pass), so it normally does not start in the same pass
 *  as the GOT_IP MQTT reconnect.
 *  V2.8.41: it also waits (up to 25 s) while MQTT is in the middle of a
 *  connect attempt (mqtt_is_connecting()), because stopping MQTT then
 *  blocks this task until the attempt ends; such a wait is not "busy"
 *  (log_ftp_is_busy() stays false), so updates, LoRaWAN and upload rounds
 *  never wait for it.
 *  No-op if not yet due. A due upload is put off (tried again next call)
 *  while the TX worker is busy, a LoRaWAN exchange is on air, (V2.8.38) a
 *  firmware update is in progress, or (V2.8.39) WiFi is not associated or has
 *  no IPv4 address yet, or the clock is not set; these no longer count as a
 *  failed attempt (retries wait the same way), so the upload goes as soon as
 *  WiFi and the clock are back instead of losing its interval. The next
 *  interval then counts from that delayed upload.
 *
 *  V2.8.39: while FTP is switched off the due time is held at "now", so
 *  switching it on in /config (applied without a restart) uploads at once
 *  (once WiFi and the clock are ready), whatever the uptime. Due times that
 *  wait are kept fresh too, so the signed 32-bit due test (millisecond uptime
 *  wraps every 49.7 days) can no longer read a long-passed due time as
 *  "not due" — up to V2.8.38 that could hold uploads back for ~25 days.
 */
void log_ftp_loop(uint32_t now_ms);

/** @brief FTP upload stats snapshot — surfaced on the / status page.
 *
 *  `have_last` is false until the first upload attempt completes.
 *  `last_ok` is the result of that attempt (false = failed). `last_at` is
 *  the unix-epoch wall-clock timestamp of the last attempt (0 = never).
 *  `last_bytes` is the body length of the last *successful* upload (last
 *  failed attempt does not overwrite this). `next_due_ms` is the monotonic
 *  uptime-ms when the next regular upload is scheduled — caller subtracts
 *  current uptime to display "next in X seconds".
 */
/** @brief What the next upload is waiting for (V2.8.40). The status page
 *  shows this instead of a "next in 0s" that never moves while an upload
 *  waits, after a failed firmware update, or without a server. */
typedef enum {
    LOG_FTP_NEXT_SCHEDULED = 0,   ///< due at next_due_ms (in 0s = now / settling)
    LOG_FTP_NEXT_WAIT_WIFI,       ///< due, waiting for WiFi with an IPv4 address
    LOG_FTP_NEXT_WAIT_CLOCK,      ///< due, waiting for the clock (NTP)
    LOG_FTP_NEXT_WAIT_MQTT,       ///< V2.8.41: due, waiting for an MQTT connect attempt to end
    LOG_FTP_NEXT_PAUSED,          ///< paused by a firmware update until restart
    LOG_FTP_NEXT_NO_SERVER,       ///< FTP switched on, but no server set
} log_ftp_next_t;

typedef struct {
    bool     have_last;
    bool     last_ok;
    int64_t  last_at;
    uint32_t last_bytes;
    uint32_t next_due_ms;
    log_ftp_next_t next_state;    ///< V2.8.40: see log_ftp_next_t
} log_ftp_stats_t;

/** @brief Read the current FTP stats snapshot. Safe from any task. */
void log_ftp_get_stats(log_ftp_stats_t *out);

/** @brief True when a scheduled or retry FTPS upload is due to fire.
 *
 *  V2.5.10: lets the main loop defer (re)starting MQTT when an FTPS upload is
 *  imminent — both the 24h PSA refresh and the FTPS prep stop MQTT, and if
 *  they land on adjacent ticks the main loop would otherwise restart MQTT in
 *  the gap (full TLS connect + HA discovery) only for FTP to tear it down
 *  ~180 ms later. Computes uptime internally; safe from the main task.
 *  V2.8.39: also true for the whole time a due upload waits for WiFi or the
 *  clock; the MQTT start needs both of those itself, so it then comes up
 *  right after the upload instead of just before it. V2.8.40: true during
 *  the 15 s settle too (no start-then-stop of MQTT), and always false with
 *  no server set.
 */
bool log_ftp_imminent(void);

/** @brief True while an FTPS log upload runs (V2.8.15). The LoRaWAN worker
 *         doesn't start an exchange meanwhile — see radio_turn_rule.h — and
 *         since V2.8.38 the OTA prep in update_post_inner() waits for it to
 *         end, so the image write does not share the WiFi link and TLS memory
 *         with the upload. Safe from any task (one seq-cst load). */
bool log_ftp_is_busy(void);

/** @brief Pause scheduled + retry FTP uploads until next reboot.
 *
 *  V2.4.13: called by the OTA path before the receive-write loop so a
 *  scheduled FTPS upload (which holds ~15-20 KB of mbedTLS state for the
 *  duration of its connection) can't fire mid-OTA on the Heltec V2.
 *  Effect lasts until reboot — on a successful OTA the new firmware
 *  starts fresh; on a failed OTA the device must be rebooted to resume
 *  FTPS, but the configuration in NVS is unchanged.
 *
 *  Does not stop an upload that is already running. Since V2.8.38 the OTA
 *  prep waits for that one (log_ftp_is_busy()), and log_ftp_loop() stays
 *  off while main_ota_in_progress(); this flag keeps it off after a FAILED
 *  OTA too, when that flag is cleared again.
 */
void log_ftp_pause(void);

/** @brief Clear the FTP-side consecutive-PSA-OOM streak counter.
 *
 *  V2.4.19: called by `periodic.c` after a successful 24h PSA refresh
 *  so the FTP upload code's failure-driven OOM watcher starts each
 *  24h window from a clean slate. Pre-V2.4.19 the reset was inlined
 *  next to the refresh; extracting it preserves behaviour exactly
 *  without exposing the static counter itself.
 *
 *  Safe to call from any task — touches a single int, torn-tolerant
 *  on the 32-bit Xtensa core.
 */
void log_ftp_note_psa_refreshed(void);
