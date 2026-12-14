#pragma once

/** @file
 *  @brief Turn log-ring bytes into one RELP batch (V2.8.42).
 *  Pure, free of ESP-IDF; host-tested. Each complete line becomes one RFC 5424
 *  frame (syslog_frame_format, same bytes as UDP) wrapped in a RELP `syslog`
 *  command (relp_build_frame).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RELP_BATCH_RING_MAX   2048   ///< ring bytes per batch (one applog read)
#define RELP_BATCH_LINES_MAX  64     ///< frames per batch, overwrite marker included
#define RELP_BATCH_CUT        1024   ///< bytes of a line that has no '\n' in a full read
#define RELP_BATCH_OUT_MAX    9216   ///< wire bytes of a full batch of short lines
#define RELP_FRAME_MAX        1200   ///< one RFC 5424 frame, as the UDP path

/** @brief What one build produced. */
typedef struct {
    size_t   out_len;     ///< wire bytes in the output buffer
    size_t   ring_bytes;  ///< ring bytes the batch covers (advance by this once confirmed)
    uint32_t n_frames;    ///< RELP commands in the batch (TXNR first_txnr .. +n_frames-1)
    bool     has_marker;  ///< first frame is the "bytes overwritten" line
    bool     cut;         ///< a line with no '\n' was cut at RELP_BATCH_CUT
} relp_batch_t;

/** @brief Build one batch from @p bytes (a ring read starting at a line start).
 *
 *  Complete lines only, at most RELP_BATCH_LINES_MAX frames and
 *  RELP_BATCH_RING_MAX ring bytes; the batch ends before the first line whose
 *  frame does not fit @p out_size. When @p pending_lost > 0 the first frame is
 *  `relp: <N> bytes of log were overwritten before they could be sent`.
 *  No '\n' at all: with @p read_full one RELP_BATCH_CUT-byte cut message,
 *  otherwise nothing (the line is still being written). A line that is empty
 *  after dropping its newline gives no frame, but its bytes are counted.
 *
 *  @param out, out_size  wire buffer
 *  @param frame, frame_size scratch for one RFC 5424 frame (RELP_FRAME_MAX; the
 *                        caller's, so it lives in PSRAM with the session)
 *  @param bytes, got     ring bytes read
 *  @param read_full      the read filled its whole buffer
 *  @param pending_lost   overwritten bytes not yet reported to the server
 *  @param first_txnr     TXNR of the first frame
 *  @param ts             header time ("-" before NTP)
 *  @param hostname       HOSTNAME field
 */
relp_batch_t relp_batch_build(char *out, size_t out_size, char *frame, size_t frame_size,
                              const char *bytes, size_t got, bool read_full, uint64_t pending_lost,
                              uint32_t first_txnr, const char *ts, const char *hostname);

#ifdef __cplusplus
}
#endif
