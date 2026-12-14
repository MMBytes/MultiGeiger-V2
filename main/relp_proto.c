// V2.8.42: RELP frame builder and incremental reply reader (client side).
// Pure, host-tested. Frame layout and reply rules: librelp doc/relp.md and
// src/relpframe.c (TXNR and DATALEN at most 9 digits, COMMAND 1–32 letters,
// DATALEN 0 = no SP and no data before the LF).

#include "relp_proto.h"

#include <stdio.h>
#include <string.h>

#define RELP_NUM_MAX_DIGITS  9
#define RELP_CMD_MAX         32

int relp_build_frame(char *buf, size_t size, uint32_t txnr, const char *cmd,
                     const char *data, size_t len) {
    if (!buf || !cmd || (len > 0 && !data)) return -1;
    char head[64];
    const int h = snprintf(head, sizeof(head), "%lu %s %lu", (unsigned long)txnr, cmd,
                           (unsigned long)len);
    if (h <= 0 || (size_t)h >= sizeof(head)) return -1;
    const size_t total = (size_t)h + (len > 0 ? 1 + len : 0) + 1;
    if (total > size) return -1;
    memcpy(buf, head, (size_t)h);
    size_t pos = (size_t)h;
    if (len > 0) {
        buf[pos++] = ' ';
        memcpy(buf + pos, data, len);
        pos += len;
    }
    buf[pos++] = '\n';
    return (int)pos;
}

void relp_reader_reset(relp_reader_t *r) {
    if (r) r->len = 0;
}

typedef enum { PARSE_MORE, PARSE_ERR, PARSE_DONE } parse_t;

typedef struct {
    uint32_t txnr;
    char     cmd[RELP_CMD_MAX + 1];
    size_t   data_off;
    size_t   data_len;
    size_t   frame_len;
} frame_view_t;

// Parse a decimal field starting at *i; stops at the first non-digit.
// MORE if the buffer ended inside the field, ERR if empty or too long.
static parse_t parse_num(const char *b, size_t n, size_t *i, unsigned long *out) {
    size_t start = *i;
    unsigned long v = 0;
    while (*i < n && b[*i] >= '0' && b[*i] <= '9') {
        if (*i - start >= RELP_NUM_MAX_DIGITS) return PARSE_ERR;
        v = v * 10 + (unsigned long)(b[*i] - '0');
        (*i)++;
    }
    if (*i == n) return PARSE_MORE;
    if (*i == start) return PARSE_ERR;
    *out = v;
    return PARSE_DONE;
}

// Try to recognise one complete frame at the start of b[0..n).
static parse_t parse_frame(const char *b, size_t n, size_t max_reply, frame_view_t *f) {
    size_t i = 0;
    unsigned long v = 0;
    parse_t p = parse_num(b, n, &i, &v);
    if (p != PARSE_DONE) return p;
    if (b[i] != ' ') return PARSE_ERR;
    f->txnr = (uint32_t)v;
    i++;

    size_t c = 0;
    while (i < n && ((b[i] >= 'a' && b[i] <= 'z') || (b[i] >= 'A' && b[i] <= 'Z'))) {
        if (c >= RELP_CMD_MAX) return PARSE_ERR;
        f->cmd[c++] = b[i++];
    }
    if (i == n) return PARSE_MORE;
    if (c == 0 || b[i] != ' ') return PARSE_ERR;
    f->cmd[c] = '\0';
    i++;

    p = parse_num(b, n, &i, &v);
    if (p != PARSE_DONE) return p;
    if (v > max_reply) return PARSE_ERR;
    f->data_len = (size_t)v;
    if (v == 0) {
        if (b[i] != '\n') return PARSE_ERR;
        f->data_off  = i;
        f->frame_len = i + 1;
        return PARSE_DONE;
    }
    if (b[i] != ' ') return PARSE_ERR;
    i++;
    f->data_off = i;
    if (n < i + f->data_len + 1) return PARSE_MORE;
    if (b[i + f->data_len] != '\n') return PARSE_ERR;
    f->frame_len = i + f->data_len + 1;
    return PARSE_DONE;
}

static relp_rsp_kind_t classify(const frame_view_t *f, const char *data) {
    if (f->txnr == 0) {
        return strcmp(f->cmd, "serverclose") == 0 ? RELP_RSP_SERVERCLOSE : RELP_RSP_PROTO_ERR;
    }
    if (strcmp(f->cmd, "rsp") != 0) return RELP_RSP_PROTO_ERR;
    // Code = exactly three digits; only 200 is success. Text after it is not fixed.
    const bool ok = f->data_len >= 3 && memcmp(data, "200", 3) == 0 &&
                    (f->data_len == 3 || data[3] == ' ' || data[3] == '\n');
    return ok ? RELP_RSP_OK : RELP_RSP_ERR;
}

relp_rsp_kind_t relp_reader_feed(relp_reader_t *r, const char *in, size_t n, size_t *used,
                                 uint32_t *txnr, const char **data, size_t *data_len,
                                 size_t max_reply) {
    *used = 0;
    if (max_reply > RELP_OPEN_REPLY_MAX) max_reply = RELP_OPEN_REPLY_MAX;
    // Take bytes one at a time: a frame ends exactly at its LF, and the bytes
    // after it belong to the next frame (the caller feeds them again).
    while (*used < n) {
        if (r->len >= sizeof(r->buf)) {
            r->len = 0;
            return RELP_RSP_PROTO_ERR;
        }
        r->buf[r->len++] = in[(*used)++];
        frame_view_t f;
        const parse_t p = parse_frame(r->buf, r->len, max_reply, &f);
        if (p == PARSE_MORE) continue;
        r->len = 0;
        if (p == PARSE_ERR) return RELP_RSP_PROTO_ERR;
        // The frame stays in r->buf until the next feed, so data may point into it.
        *txnr     = f.txnr;
        *data     = r->buf + f.data_off;
        *data_len = f.data_len;
        return classify(&f, r->buf + f.data_off);
    }
    return RELP_RSP_NONE;
}

// Value list "a,b,c" contains exactly @p want.
static bool list_has(const char *v, size_t n, const char *want) {
    const size_t wl = strlen(want);
    size_t i = 0;
    while (i <= n) {
        size_t j = i;
        while (j < n && v[j] != ',') j++;
        if (j - i == wl && memcmp(v + i, want, wl) == 0) return true;
        i = j + 1;
    }
    return false;
}

bool relp_open_reply_ok(const char *data, size_t len) {
    bool version = false, syslog = false;
    size_t i = 0;
    while (i < len) {
        size_t j = i;
        while (j < len && data[j] != '\n') j++;
        const char *line = data + i;
        const size_t ll = j - i;
        if (ll >= 13 && memcmp(line, "relp_version=", 13) == 0) version = true;
        if (ll >= 9 && memcmp(line, "commands=", 9) == 0 && list_has(line + 9, ll - 9, "syslog")) {
            syslog = true;
        }
        i = j + 1;
    }
    return version && syslog;
}
