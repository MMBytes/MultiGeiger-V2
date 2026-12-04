#pragma once

/** @file
 *  @brief When is an FTP log upload due (V2.8.39)? Pure functions, free of
 *  FreeRTOS, so the host tests can cover them.
 *
 *  log_ftp.c keeps its due times as uint32_t millisecond uptime, which wraps
 *  every 49.7 days. A due test as a signed 32-bit difference survives that
 *  wrap only while a due time is never more than ~24.9 days in the past:
 *  beyond that the difference turns negative and a long-passed due time reads
 *  "not due" until 49.7 days after it. Up to V2.8.38 a due time could sit
 *  still that long while FTP was switched off, so switching FTP on after a
 *  month of uptime could hold uploads back for ~25 days, silently.
 *  ftp_due_fresh() pulls a passed due time up to "now": it stays exactly as
 *  due, and the difference stays small.
 */

#include <stdbool.h>
#include <stdint.h>

/** @brief True when @p due_ms has been reached at @p now_ms (wrap-safe while
 *         the two are less than ~24.9 days apart). */
static inline bool ftp_due_reached(uint32_t now_ms, uint32_t due_ms) {
    return (int32_t)(now_ms - due_ms) >= 0;
}

/** @brief @p due_ms, or @p now_ms if @p due_ms has already passed.
 *
 *  Call it for a due time that is waiting (FTP off, or a due upload held back
 *  until WiFi and the clock are ready). Applied at least once every ~24.9
 *  days — log_ftp_loop() applies it on every pass while either wait lasts —
 *  it keeps ftp_due_reached() right across any number of uptime wraps. (The
 *  other holds — TX round, LoRaWAN, OTA, paused — are short or end in a
 *  reboot.)
 */
static inline uint32_t ftp_due_fresh(uint32_t now_ms, uint32_t due_ms) {
    return (int32_t)(now_ms - due_ms) > 0 ? now_ms : due_ms;
}
