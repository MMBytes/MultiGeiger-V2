/** @file
 *  @brief Buffered page writer. See page_out.h.
 */
#include "page_out.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/** @brief Hand `len` bytes to the sink; after a failure nothing is sent. */
static void sink_bytes(page_out_t *po, const char *data, size_t len) {
    if (po->failed || len == 0) return;
    if (po->sink(po->ctx, data, len)) {
        po->sent += len;
    } else {
        po->failed = true;
    }
}

/** @brief Send what is in the buffer and empty it. */
static void flush(page_out_t *po) {
    sink_bytes(po, po->buf, po->len);
    po->len = 0;
}

/** @brief Buffer `n` bytes, sending first when they do not fit. */
static void put_bytes(page_out_t *po, const char *s, size_t n) {
    if (po->failed) return;
    if (n > po->cap) {   // no point in copying it through the buffer
        flush(po);
        sink_bytes(po, s, n);
        return;
    }
    if (n > po->cap - po->len) flush(po);
    memcpy(po->buf + po->len, s, n);
    po->len += n;
}

void page_out_init(page_out_t *po, char *buf, size_t cap, page_sink_fn sink, void *ctx) {
    *po = (page_out_t){.sink = sink, .ctx = ctx, .buf = buf, .cap = cap};
}

void page_puts(page_out_t *po, const char *s) {
    put_bytes(po, s, strlen(s));
}

void page_printf(page_out_t *po, const char *fmt, ...) {
    if (po->failed) return;
    va_list ap;
    va_start(ap, fmt);
    va_list again;
    va_copy(again, ap);
    // vsnprintf also writes a NUL, so the text fits only if n < room.
    size_t room = po->cap - po->len;
    const int n = vsnprintf(po->buf + po->len, room, fmt, ap);
    va_end(ap);
    if (n < 0) {
        po->failed = true;
    } else if ((size_t)n < room) {
        po->len += (size_t)n;
    } else {
        flush(po);
        if ((size_t)n < po->cap) {
            vsnprintf(po->buf, po->cap, fmt, again);
            po->len = (size_t)n;
        } else {
            char *big = malloc((size_t)n + 1);
            if (big) {
                vsnprintf(big, (size_t)n + 1, fmt, again);
                sink_bytes(po, big, (size_t)n);
                free(big);
            } else {
                po->failed = true;
            }
        }
    }
    va_end(again);
}

void page_esc(page_out_t *po, const char *s) {
    while (*s) {
        const size_t plain = strcspn(s, "&\"<>");
        put_bytes(po, s, plain);
        s += plain;
        switch (*s) {
            case '&': put_bytes(po, "&amp;", 5); break;
            case '"': put_bytes(po, "&quot;", 6); break;
            case '<': put_bytes(po, "&lt;", 4); break;
            case '>': put_bytes(po, "&gt;", 4); break;
            default: return;   // end of the text
        }
        s++;
    }
}

bool page_out_finish(page_out_t *po) {
    flush(po);
    return !po->failed;
}
