// V2.8.42: one RELP batch from log-ring bytes. Pure, host-tested. No static
// buffers: the frame scratch comes from the caller (in PSRAM with the session),
// so this file costs no internal RAM on boards that never use RELP.

#include "relp_batch.h"

#include <stdio.h>
#include <string.h>

#include "relp_proto.h"
#include "syslog_frame.h"

// Frame one line and append it as a RELP `syslog` command. Returns the wire
// bytes added, 0 for an empty line (no frame), -1 if it does not fit.
static int add_line(char *out, size_t out_size, size_t *out_len, char *frame, size_t frame_size,
                    uint32_t txnr, const char *ts, const char *hostname, const char *line, size_t len) {
    const int fl = syslog_frame_format(frame, frame_size, ts, hostname, "", line, len);
    if (fl <= 0) return 0;
    const int w = relp_build_frame(out + *out_len, out_size - *out_len, txnr, "syslog", frame,
                                   (size_t)fl);
    if (w < 0) return -1;
    *out_len += (size_t)w;
    return w;
}

relp_batch_t relp_batch_build(char *out, size_t out_size, char *frame, size_t frame_size,
                              const char *bytes, size_t got, bool read_full, uint64_t pending_lost,
                              uint32_t first_txnr, const char *ts, const char *hostname) {
    relp_batch_t b = { 0, 0, 0, false, false };
    uint32_t txnr = first_txnr;

    if (pending_lost > 0) {
        char m[96];
        const int ml = snprintf(m, sizeof(m),
                                "relp: %llu bytes of log were overwritten before they could be sent",
                                (unsigned long long)pending_lost);
        if (ml > 0 && add_line(out, out_size, &b.out_len, frame, frame_size, txnr, ts, hostname, m,
                               (size_t)ml) > 0) {
            b.has_marker = true;
            b.n_frames++;
            txnr++;
        }
    }

    if (got > RELP_BATCH_RING_MAX) got = RELP_BATCH_RING_MAX;
    const char *first_nl = memchr(bytes, '\n', got);
    if (!first_nl) {
        // No line end at all. A full read means a line longer than the read
        // buffer (cannot happen with normal ESP_LOG lines): send a cut piece so
        // the sender never stalls. Otherwise the line is still being written.
        if (read_full && b.n_frames < RELP_BATCH_LINES_MAX) {
            if (add_line(out, out_size, &b.out_len, frame, frame_size, txnr, ts, hostname, bytes,
                         RELP_BATCH_CUT) > 0) {
                b.n_frames++;
                b.cut = true;
            }
            b.ring_bytes = RELP_BATCH_CUT;     // move on even if the piece gave no frame
        }
        return b;
    }

    size_t pos = 0;
    while (pos < got && b.n_frames < RELP_BATCH_LINES_MAX) {
        const char *nl = memchr(bytes + pos, '\n', got - pos);
        if (!nl) break;                                    // partial tail: next batch
        const size_t line_len = (size_t)(nl - (bytes + pos)) + 1;
        const int w = add_line(out, out_size, &b.out_len, frame, frame_size, txnr, ts, hostname,
                               bytes + pos, line_len);
        if (w < 0) break;                                  // does not fit: starts the next batch
        if (w > 0) {
            b.n_frames++;
            txnr++;
        }
        b.ring_bytes += line_len;                          // empty lines count, but send nothing
        pos += line_len;
    }
    return b;
}
