#pragma once

/** @file
 *  @brief Read the log ring from a position in the byte stream (V2.8.42).
 *  Pure arithmetic, free of ESP-IDF, so the host tests can cover the wrap and
 *  overwrite cases; applog.c calls it under its mutex (applog_read_from()).
 *
 *  The stream position counts every byte ever appended to the ring (applog's
 *  s_total). The byte at position p sits at ring[p % ring_size] as long as
 *  p >= total - ring_size; older bytes have been overwritten.
 */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Result of one ring read. */
typedef struct {
    size_t   got;    ///< bytes copied into the caller's buffer (0 = nothing new)
    uint64_t lost;   ///< bytes skipped because they were already overwritten
    uint64_t total;  ///< stream total at the time of the read
} applog_read_t;

/** @brief Copy up to @p max bytes starting at stream position @p *from.
 *
 *  If @p *from is older than the oldest byte still in the ring
 *  (total - ring_size once total >= ring_size, else 0), @p *from is moved to
 *  that oldest byte and the skipped count is reported in `lost`. The copy
 *  itself does NOT move @p *from: the caller advances its own position once
 *  the server has confirmed the bytes. A @p *from beyond @p total is treated
 *  as @p total (nothing to copy).
 *
 *  @param ring      ring buffer
 *  @param ring_size its size in bytes
 *  @param total     bytes ever appended
 *  @param from      in: wanted position; out: moved forward only by a skip
 *  @param dst       destination buffer
 *  @param max       size of @p dst
 */
applog_read_t applog_ring_read(const char *ring, size_t ring_size, uint64_t total,
                               uint64_t *from, char *dst, size_t max);

#ifdef __cplusplus
}
#endif
