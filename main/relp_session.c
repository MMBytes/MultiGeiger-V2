// V2.8.42: RELP session — connect, send batches oldest first, collect the
// receipts, back off, drain before a planned restart. Pure: all waiting happens
// in the transport's connect/recv timeouts, all time comes from io->now_ms, so
// the host tests run it against a scripted server with a fake clock.

#include "relp_session.h"

#include <stdio.h>
#include <string.h>

typedef enum { COLLECT_OK, COLLECT_ERR, COLLECT_DRAIN_END } collect_t;

uint32_t relp_backoff_next(uint32_t cur_ms) {
    if (cur_ms < RELP_BACKOFF_MIN_MS) return RELP_BACKOFF_MIN_MS;
    const uint32_t n = cur_ms * 2;
    return n > RELP_BACKOFF_MAX_MS ? RELP_BACKOFF_MAX_MS : n;
}

// Wait before the next connect after `fails` failures in a row (1 → 2 s).
static uint32_t backoff_for(uint32_t fails) {
    uint32_t w = RELP_BACKOFF_MIN_MS;
    for (uint32_t i = 1; i < fails && w < RELP_BACKOFF_MAX_MS; i++) w = relp_backoff_next(w);
    return w;
}

static uint64_t later(uint64_t a, uint64_t b) { return a > b ? a : b; }

bool relp_drain_done(const relp_drain_in_t *d) {
    if (!d->session_up && d->connect_tried) return true;
    if (d->all_confirmed && d->now - later(d->entry, d->last_new_line) >= RELP_DRAIN_QUIET_MS) return true;
    if (d->now - later(d->entry, d->last_receipt) >= RELP_DRAIN_NO_RECEIPT_MS) return true;
    return d->now - d->entry >= RELP_DRAIN_MAX_MS;
}

void relp_sess_init(relp_sess_t *s, const relp_io_t *io, const char *hostname, const char *version) {
    memset(s, 0, sizeof(*s));
    s->io = io;
    s->hostname = hostname;
    s->version = version;
    s->state = RELP_ST_DOWN;
    s->waited = true;          // the first connect after boot goes at once
    s->outage_logged = true;   // the first confirmed batch after boot logs "connected"
    s->st.last_err = "";
}

void relp_sess_request_drain(relp_sess_t *s) {
    if (s->drain) return;
    s->drain = true;
    s->drain_entry = s->io->now_ms(s->io->ctx);
}

bool relp_sess_drain_done(const relp_sess_t *s) { return s->drain_done; }

relp_stats_t relp_sess_stats(const relp_sess_t *s) {
    relp_stats_t st = s->st;
    st.state = (uint32_t)s->state;
    return st;
}

static uint64_t now_ms(const relp_sess_t *s) { return s->io->now_ms(s->io->ctx); }

static void poll_drain(relp_sess_t *s) {
    if (!s->drain && s->io->drain_poll && s->io->drain_poll(s->io->ctx)) relp_sess_request_drain(s);
}

// Refresh the stream total (a zero-byte read) so a line logged just now counts
// as new before the drain rules look at it.
// Returns the bytes still to send that the ring holds (overwritten ones excluded).
static uint64_t refresh_total(relp_sess_t *s) {
    uint64_t from = s->acked_off;
    char dummy;
    const applog_read_t r = s->io->read(s->io->ctx, &from, &dummy, 0);
    if (r.total > s->seen_total) {
        s->seen_total = r.total;
        s->last_new_line = now_ms(s);
    }
    return r.total > from ? r.total - from : 0;
}

static bool drain_check(relp_sess_t *s) {
    refresh_total(s);
    const relp_drain_in_t d = {
        .now = now_ms(s), .entry = s->drain_entry, .last_new_line = s->last_new_line,
        .last_receipt = s->last_receipt, .session_up = s->state != RELP_ST_DOWN,
        .all_confirmed = s->state == RELP_ST_IDLE && s->acked_off >= s->seen_total,
        .connect_tried = s->connect_tried,
    };
    return relp_drain_done(&d);
}

// Connection error: close, remember why, decide the backoff and the log line.
// Only a session that proved stable (a confirmed batch and RELP_STABLE_MS up)
// starts the backoff again and logs "lost"; a server that drops sessions early
// keeps the backoff growing and costs no log lines (they would fill the ring).
static void go_down(relp_sess_t *s, const char *reason, relp_log_req_t *log_req) {
    s->io->close(s->io->ctx);
    s->state = RELP_ST_DOWN;
    s->st.last_err = reason;
    if (s->stable) {
        s->fails = 1;
        if (!s->outage_logged) {
            *log_req = RELP_LOG_LOST;
            s->outage_logged = true;
        }
    } else {
        s->fails++;
    }
    s->had_confirmed = false;
    s->stable = false;
    s->peer_closed = false;
    s->waited = false;
}

// A session that confirmed a batch and has lived RELP_STABLE_MS is working:
// reset the backoff and, after an outage (or at the first one after boot), log
// "connected" once.
static void check_stable(relp_sess_t *s, relp_log_req_t *log_req, uint32_t *log_kb) {
    if (s->stable || !s->had_confirmed || now_ms(s) - s->session_start < RELP_STABLE_MS) return;
    s->stable = true;
    s->fails = 0;
    if (s->outage_logged) {
        *log_req = RELP_LOG_CONNECTED;
        *log_kb = (uint32_t)(s->connect_backlog / 1024);   // what the outage left to send
        s->outage_logged = false;
    }
}

// End of a drain: `close`, drop whatever comes back until EOF or 1 s, close.
static void finish_drain(relp_sess_t *s) {
    if (s->state != RELP_ST_DOWN) {
        char f[32];
        const int n = relp_build_frame(f, sizeof(f), s->txnr_next, "close", "", 0);
        if (n > 0 && s->io->send(s->io->ctx, f, (size_t)n) == n) {
            const uint64_t until = now_ms(s) + RELP_CLOSE_WAIT_MS;
            char rb[256];
            for (uint64_t t = now_ms(s); t < until; t = now_ms(s)) {
                if (s->io->recv(s->io->ctx, rb, sizeof(rb), (uint32_t)(until - t)) < 0) break;
            }
        }
        s->io->close(s->io->ctx);
        s->state = RELP_ST_DOWN;
    }
    s->drain_done = true;
}

// Feed received bytes; counts receipts for TXNR *expect onwards.
// Returns 0 to go on, or an error reason.
static const char *feed(relp_sess_t *s, const char *b, int n, uint32_t *expect, uint32_t *got,
                        uint32_t need, size_t max_reply, bool *open_ok) {
    size_t off = 0;
    // Stop at the last receipt needed: a serverclose right behind it must not
    // throw away a batch the server has confirmed (the closed socket is seen
    // by the next read).
    while (off < (size_t)n && *got < need) {
        size_t used = 0, dl = 0;
        uint32_t tx = 0;
        const char *data = NULL;
        const relp_rsp_kind_t k = relp_reader_feed(&s->rd, b + off, (size_t)n - off, &used, &tx,
                                                   &data, &dl, max_reply);
        off += used;
        if (k == RELP_RSP_NONE) break;
        if (k == RELP_RSP_SERVERCLOSE) {
            s->st.srvclose++;
            return "server closed the session";
        }
        if (k != RELP_RSP_OK) return k == RELP_RSP_ERR ? "server refused" : "bad reply";
        if (tx != *expect) return "reply out of order";
        if (open_ok) *open_ok = relp_open_reply_ok(data, dl);
        (*expect)++;
        (*got)++;
        s->last_receipt = now_ms(s);
    }
    // Anything behind the last receipt needed: a serverclose is counted and ends
    // the session after this batch (which stays confirmed); other bytes cannot
    // belong to a command we sent, so they end it too.
    if (off < (size_t)n && *got >= need) {
        size_t used = 0, dl = 0;
        uint32_t tx = 0;
        const char *data = NULL;
        const relp_rsp_kind_t k = relp_reader_feed(&s->rd, b + off, (size_t)n - off, &used, &tx,
                                                   &data, &dl, max_reply);
        if (k != RELP_RSP_NONE) {
            if (k == RELP_RSP_SERVERCLOSE) s->st.srvclose++;
            s->peer_closed = true;
        }
    }
    return NULL;
}

// Wait for n receipts starting at TXNR first, until `deadline`. The drain rules
// are checked only for batches (check_drain): during `open` the session is not
// up yet, and "no session after the connect attempt" would end the drain in the
// middle of the one connect it exists to make.
static collect_t collect(relp_sess_t *s, uint32_t first, uint32_t n, uint64_t deadline,
                         size_t max_reply, bool check_drain, bool *open_ok, const char **err) {
    uint32_t expect = first, got = 0;
    char rb[512];
    while (got < n) {
        if (check_drain) {
            poll_drain(s);
            if (s->drain && drain_check(s)) return COLLECT_DRAIN_END;
        }
        const uint64_t t = now_ms(s);
        int r;
        if (t >= deadline) {
            // Last look: receipts already in the socket beat the timeout.
            r = s->io->recv(s->io->ctx, rb, sizeof(rb), 0);
            if (r <= 0) {
                *err = r < 0 ? "connection lost" : "no receipt in time";
                return COLLECT_ERR;
            }
        } else {
            uint64_t slice = deadline - t;
            // Batches wait in 1 s slices, so a drain requested meanwhile is seen in
            // time for its 10 s no-receipt rule (not only after the 30 s timeout).
            if (check_drain && slice > 1000) slice = 1000;
            r = s->io->recv(s->io->ctx, rb, sizeof(rb), (uint32_t)slice);
            if (r < 0) {
                *err = "connection lost";
                return COLLECT_ERR;
            }
            if (r == 0) continue;
        }
        const char *e = feed(s, rb, r, &expect, &got, n, max_reply, open_ok);
        if (e) {
            *err = e;
            return COLLECT_ERR;
        }
    }
    return COLLECT_OK;
}

// TCP connect + RELP open. Returns NULL on success, else the reason.
static const char *connect_and_open(relp_sess_t *s) {
    if (s->io->connect(s->io->ctx, RELP_CONNECT_TIMEOUT_MS) != 0) return "connect failed";
    relp_reader_reset(&s->rd);
    char data[96], f[160];
    const int dl = snprintf(data, sizeof(data), "relp_version=0\nrelp_software=MultiGeiger,%s\ncommands=syslog",
                            s->version);
    const int n = (dl > 0 && dl < (int)sizeof(data)) ? relp_build_frame(f, sizeof(f), 1, "open", data, (size_t)dl) : -1;
    if (n < 0 || s->io->send(s->io->ctx, f, (size_t)n) != n) {
        s->io->close(s->io->ctx);
        return "send failed";
    }
    bool ok = false;
    const char *err = "";
    const collect_t c = collect(s, 1, 1, now_ms(s) + RELP_OPEN_TIMEOUT_MS, RELP_OPEN_REPLY_MAX, false, &ok, &err);
    if (c != COLLECT_OK || !ok) {
        s->io->close(s->io->ctx);
        return c == COLLECT_OK ? "server does not offer syslog" : err;
    }
    s->txnr = 2;
    s->txnr_next = 2;
    s->state = RELP_ST_IDLE;
    s->session_start = now_ms(s);
    s->peer_closed = false;
    s->connect_backlog = refresh_total(s);
    s->sessions++;
    if (s->sessions > 1) s->st.reconnects++;
    return NULL;
}

// Connected and nothing to send: look for a serverclose / EOF without waiting.
static uint32_t idle_poll(relp_sess_t *s, relp_log_req_t *log_req) {
    char rb[64];
    const int r = s->io->recv(s->io->ctx, rb, sizeof(rb), 0);
    if (r < 0) {
        go_down(s, "connection lost", log_req);
        return 0;
    }
    if (r > 0) {
        uint32_t expect = s->txnr, got = 0;
        const char *e = feed(s, rb, r, &expect, &got, 1, RELP_REPLY_MAX, NULL);
        if (!e && got == 0) return s->drain ? 50 : RELP_IDLE_WAIT_MS;   // half a frame: read the rest later
        go_down(s, e ? e : "unexpected reply", log_req);
        return 0;
    }
    return s->drain ? 50 : RELP_IDLE_WAIT_MS;
}

uint32_t relp_sess_step(relp_sess_t *s, relp_log_req_t *log_req, uint32_t *log_kb) {
    *log_req = RELP_LOG_NONE;
    poll_drain(s);
    if (s->drain_done) return RELP_IDLE_WAIT_MS;
    if (s->drain && drain_check(s)) {
        finish_drain(s);
        return 0;
    }

    if (s->state == RELP_ST_DOWN) {
        s->st.backlog = (uint32_t)refresh_total(s);   // current while away, capped at the ring
        if (s->drain) {
            s->connect_tried = true;           // one immediate attempt, no backoff
        } else if (!s->waited) {
            s->waited = true;
            return backoff_for(s->fails);
        }
        const char *e = connect_and_open(s);
        if (e) {
            s->st.last_err = e;
            s->fails++;
            s->waited = false;
        }
        return 0;
    }

    // Connected: read the oldest unconfirmed bytes.
    uint64_t from = s->acked_off;
    applog_read_t rd = s->io->read(s->io->ctx, &from, s->read_buf, sizeof(s->read_buf));
    if (rd.lost > 0) {                         // overwritten before they could be sent
        s->acked_off = from;
        s->pending_lost += rd.lost;
        s->st.lost_bytes += (uint32_t)rd.lost;
        s->realign = true;
    }
    if (s->realign && rd.got > 0) {
        // The ring keeps bytes, not lines: the oldest kept byte is usually inside a line.
        // Its tail is counted as lost, so every batch starts at a line start (a byte-exact
        // line start loses that one whole line too - the ring cannot tell them apart).
        const char *nlp = memchr(s->read_buf, '\n', rd.got);
        const size_t skip = nlp ? (size_t)(nlp - s->read_buf) + 1
                                : (rd.got == sizeof(s->read_buf) ? rd.got : 0);   // else: wait for the line end
        if (skip > 0) {
            s->acked_off += skip;
            s->pending_lost += skip;
            s->st.lost_bytes += (uint32_t)skip;
            memmove(s->read_buf, s->read_buf + skip, rd.got - skip);
            rd.got -= skip;
            s->realign = nlp == NULL;          // a full read without a line end: keep skipping
        } else {
            rd.got = 0;                        // the rest of that line is still being written
        }
    }
    if (rd.total > s->seen_total) {
        s->seen_total = rd.total;
        s->last_new_line = now_ms(s);
    }
    s->st.backlog = (uint32_t)(rd.total - s->acked_off);
    if (rd.got == 0 && s->pending_lost == 0) {
        check_stable(s, log_req, log_kb);
        return idle_poll(s, log_req);
    }

    const relp_batch_t b = relp_batch_build(s->out, sizeof(s->out), s->frame, sizeof(s->frame),
                                            s->read_buf, rd.got, rd.got == sizeof(s->read_buf),
                                            s->pending_lost, s->txnr, s->io->timestamp(s->io->ctx),
                                            s->hostname);
    if (b.n_frames == 0) {
        if (b.ring_bytes > 0) {                // only empty lines: nothing to send
            s->acked_off += b.ring_bytes;
            return 0;
        }
        check_stable(s, log_req, log_kb);
        return idle_poll(s, log_req);          // a line still being written
    }
    if (s->txnr + b.n_frames >= RELP_TXNR_LIMIT) {
        s->io->close(s->io->ctx);              // planned reconnect: new session, TXNR 1
        s->state = RELP_ST_DOWN;
        s->waited = true;
        s->had_confirmed = false;
        s->stable = false;
        return 0;
    }
    if (s->io->send(s->io->ctx, s->out, b.out_len) != (int)b.out_len) {
        s->st.resent++;
        go_down(s, "send failed", log_req);
        return 0;
    }
    s->state = RELP_ST_SENDING;
    s->txnr_next = s->txnr + b.n_frames;       // a close during this batch uses the next free TXNR
    const char *err = "";
    const collect_t c = collect(s, s->txnr, b.n_frames, now_ms(s) + RELP_RECEIPT_TIMEOUT_MS,
                                RELP_REPLY_MAX, true, NULL, &err);
    if (c == COLLECT_DRAIN_END) {
        finish_drain(s);
        return 0;
    }
    if (c == COLLECT_ERR) {
        s->st.resent++;
        go_down(s, err, log_req);
        return 0;
    }
    s->state = RELP_ST_IDLE;
    s->acked_off += b.ring_bytes;
    s->txnr = s->txnr_next;
    if (b.has_marker) s->pending_lost = 0;
    if (b.cut) s->st.cut++;
    s->st.batches++;
    s->st.backlog = (uint32_t)(rd.total > s->acked_off ? rd.total - s->acked_off : 0);
    s->had_confirmed = true;
    if (s->peer_closed) {                      // goodbye right behind the receipts
        go_down(s, "server closed the session", log_req);
        return 0;
    }
    check_stable(s, log_req, log_kb);
    return 0;
}
