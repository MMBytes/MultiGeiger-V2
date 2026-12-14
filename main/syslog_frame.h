#pragma once

/** @file
 *  @brief RFC 5424 syslog frame for one log line (V2.8.42).
 *  Pure function, free of ESP-IDF, shared by the UDP sender (syslog.c) and
 *  the RELP sender (relp_batch.c) so both put the same bytes on the wire.
 */

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Build `<PRI>1 TS HOST geiger - - - PREFIX LINE` into @p buf.
 *
 *  Severity comes from the line's first character (ESP_LOG level letter):
 *  E = error, W = warning, D / V = debug, anything else = info; facility
 *  local0. Trailing `\n` / `\r` of @p line are dropped. A frame longer than
 *  @p size is cut to `size - 1` bytes (a cut line beats a missing one).
 *
 *  @param buf      output buffer (NUL-terminated on return when size > 0)
 *  @param size     size of @p buf
 *  @param ts       RFC 3339 time, or "-" (NILVALUE) when the clock is not set
 *  @param hostname HOSTNAME field
 *  @param prefix   text put in front of the line ("" live, "boot " replay)
 *  @param line     log line, not NUL-terminated necessarily
 *  @param len      bytes of @p line
 *  @return frame length in bytes (without the NUL), or 0 when the line is
 *          empty after dropping the newline (no frame to send)
 */
int syslog_frame_format(char *buf, size_t size, const char *ts, const char *hostname,
                        const char *prefix, const char *line, size_t len);

#ifdef __cplusplus
}
#endif
