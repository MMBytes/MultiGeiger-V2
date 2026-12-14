// V2.8.42: copy log-ring bytes from a stream position — the arithmetic behind
// applog_read_from() (the RELP sender's read), kept pure for the host tests.

#include "applog_ring.h"

#include <string.h>

applog_read_t applog_ring_read(const char *ring, size_t ring_size, uint64_t total,
                               uint64_t *from, char *dst, size_t max) {
    applog_read_t r = { 0, 0, total };
    if (!ring || ring_size == 0 || !from) return r;

    // Oldest byte still in the ring. Skip and copy happen in the same call,
    // which applog.c runs under one mutex hold, so nothing appended in
    // between can move this boundary again.
    const uint64_t oldest = (total >= ring_size) ? total - ring_size : 0;
    if (*from < oldest) {
        r.lost = oldest - *from;
        *from  = oldest;
    }
    if (*from >= total || !dst || max == 0) return r;

    uint64_t avail = total - *from;
    size_t n = (avail < max) ? (size_t)avail : max;
    size_t pos = (size_t)(*from % ring_size);
    size_t first = ring_size - pos;            // bytes until the physical end of the ring
    if (first > n) first = n;
    memcpy(dst, ring + pos, first);
    if (n > first) memcpy(dst + first, ring, n - first);
    r.got = n;
    return r;
}
