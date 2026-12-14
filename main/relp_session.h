#pragma once

/** @file
 *  @brief RELP session: connect, send batches, collect receipts, back off,
 *         drain before a restart (V2.8.42).
 *
 *  Pure: every wait goes through the transport callbacks (connect / recv
 *  timeouts) and the caller's clock, so the host tests drive it with a
 *  scripted server and a fake clock. syslog_relp.c supplies lwIP sockets.
 *
 *  One position, oldest first: `acked_off` is the stream position up to which
 *  the server confirmed every line. Each step reads the oldest unconfirmed
 *  bytes, sends them as one batch and moves `acked_off` to the batch end when
 *  every receipt is in. Any error closes the connection; the next session
 *  starts again at `acked_off` (lines of an unconfirmed batch are sent again).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "applog_ring.h"
#include "relp_batch.h"
#include "relp_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RELP_RECEIPT_TIMEOUT_MS  30000u  ///< all receipts of a batch, from its send()
#define RELP_OPEN_TIMEOUT_MS     10000u  ///< reply to `open`
#define RELP_CONNECT_TIMEOUT_MS  10000u  ///< TCP connect (name resolution runs before it, outside this limit)
#define RELP_BACKOFF_MIN_MS      2000u
#define RELP_BACKOFF_MAX_MS      30000u
#define RELP_IDLE_WAIT_MS        1000u
#define RELP_DRAIN_QUIET_MS      300u
#define RELP_DRAIN_NO_RECEIPT_MS 10000u
#define RELP_DRAIN_MAX_MS        60000u
#define RELP_CLOSE_WAIT_MS       1000u
/// How long the restart path waits for a drain: its longest run plus the close.
#define RELP_DRAIN_CALLER_WAIT_MS (RELP_DRAIN_MAX_MS + RELP_CLOSE_WAIT_MS)
#define RELP_TXNR_LIMIT          999999999u
#define RELP_STABLE_MS           60000u  ///< a session counts as working once up this long with a confirmed batch

/** @brief Transport and environment, supplied by the caller.
 *
 *  Contract the session relies on:
 *  - connect(): on failure leaves no open socket behind; may replace an old one.
 *  - send(): one call for the whole buffer; a short count is treated as an error.
 *  - recv(…, 0) never blocks. A timed recv() returns 0 only after its full
 *    timeout has passed (an early 0 would make the session loop at its task
 *    priority); -1 = the peer closed or an error.
 *  - close(): idempotent. Only the sender task calls any of these.
 *  - read(): applog_read_from() semantics (skip + copy in one hold; max 0 only
 *    reports the total).
 *  - drain_poll(): may be read from the sender task at any time. */
typedef struct {
    int (*connect)(void *ctx, uint32_t timeout_ms);              ///< 0 ok, -1 failed
    int (*send)(void *ctx, const char *b, size_t n);             ///< bytes sent or -1
    int (*recv)(void *ctx, char *b, size_t n, uint32_t timeout_ms); ///< bytes, 0 timeout, -1 EOF/error
    void (*close)(void *ctx);
    applog_read_t (*read)(void *ctx, uint64_t *from, char *dst, size_t max);
    uint64_t (*now_ms)(void *ctx);
    const char *(*timestamp)(void *ctx);                         ///< RFC 3339 send time or "-"
    bool (*drain_poll)(void *ctx);                               ///< true once a drain was requested
    void *ctx;
} relp_io_t;

/** @brief What the caller should log after a step. */
typedef enum { RELP_LOG_NONE, RELP_LOG_CONNECTED, RELP_LOG_LOST } relp_log_req_t;

/** @brief Session state, for the stats line. */
typedef enum { RELP_ST_DOWN, RELP_ST_IDLE, RELP_ST_SENDING } relp_state_t;

/** @brief Counters for the stats line (32-bit: read by other tasks without a lock). */
typedef struct {
    uint32_t    state;       ///< relp_state_t
    uint32_t    backlog;     ///< bytes not yet confirmed at the last read
    uint32_t    batches;     ///< batches confirmed
    uint32_t    resent;      ///< batches lost to a connection error (sent again)
    uint32_t    reconnects;  ///< sessions opened after the first
    uint32_t    srvclose;    ///< sessions ended by the server's `serverclose`
    uint32_t    lost_bytes;  ///< log bytes overwritten before they could be sent
    uint32_t    cut;         ///< lines cut at RELP_BATCH_CUT
    const char *last_err;    ///< reason of the last connection error ("" none)
} relp_stats_t;

/** @brief One session. Public so the caller can allocate it (PSRAM); fields are
 *         owned by relp_session.c. */
typedef struct relp_sess {
    const relp_io_t *io;
    const char *hostname;
    const char *version;
    uint64_t acked_off;      ///< everything before is confirmed
    uint64_t pending_lost;   ///< overwritten bytes not yet reported to the server
    bool     realign;        ///< after an overwrite: acked_off may be inside a line, skip to the next one
    uint64_t seen_total;     ///< stream total at the last read
    uint32_t txnr;           ///< TXNR of the next batch's first frame
    uint32_t txnr_next;      ///< next free TXNR (after the batch in flight)
    uint32_t fails;          ///< failures since the last confirmed batch (backoff)
    uint32_t sessions;       ///< sessions opened
    int      state;          ///< relp_state_t
    bool     waited;         ///< the backoff for this DOWN period has been waited
    bool     had_confirmed;  ///< this session confirmed a batch
    bool     stable;         ///< ... and has lived RELP_STABLE_MS: resets the backoff, logs "connected"
    bool     peer_closed;    ///< a serverclose arrived behind the last receipt of a batch
    uint64_t session_start;  ///< clock when this session's `open` was accepted
    uint64_t connect_backlog; ///< bytes waiting when this session came up (for "connected, N KB to send")
    bool     outage_logged;  ///< "lost" logged (or first boot): log "connected" next
    bool     drain;          ///< a drain was requested
    bool     drain_done;
    bool     connect_tried;  ///< drain: the one immediate connect was made
    uint64_t drain_entry;    ///< clock when the drain was requested
    uint64_t last_receipt;   ///< clock of the last receipt (any session)
    uint64_t last_new_line;  ///< clock when the stream total last grew
    relp_reader_t rd;
    char     read_buf[RELP_BATCH_RING_MAX];
    char     out[RELP_BATCH_OUT_MAX];
    char     frame[RELP_FRAME_MAX];   ///< scratch for relp_batch_build (here, so it is in PSRAM)
    relp_stats_t st;
} relp_sess_t;

/** @brief Inputs of the drain end rules (all times in ms of the caller's clock). */
typedef struct {
    uint64_t now, entry, last_new_line, last_receipt;
    bool session_up, all_confirmed, connect_tried;
} relp_drain_in_t;

/** @brief Drain ends: no session after the one connect attempt; or everything
 *  confirmed and no new line for RELP_DRAIN_QUIET_MS (from the later of entry
 *  and the last new line); or no receipt for RELP_DRAIN_NO_RECEIPT_MS (from the
 *  later of entry and the last receipt); or RELP_DRAIN_MAX_MS after entry. */
bool relp_drain_done(const relp_drain_in_t *d);

/** @brief 2000 → 4000 → 8000 → 16000 → 30000 → 30000 ms. */
uint32_t relp_backoff_next(uint32_t cur_ms);

/** @brief Reset @p s: DOWN, first connect at once, the first confirmed batch
 *         logs "connected". @p io, @p hostname, @p version must outlive @p s. */
void relp_sess_init(relp_sess_t *s, const relp_io_t *io, const char *hostname, const char *version);

/** @brief One pass of the session. @return ms to wait before the next step
 *         (0 = at once). Sets @p log_req (and @p log_kb for CONNECTED). */
uint32_t relp_sess_step(relp_sess_t *s, relp_log_req_t *log_req, uint32_t *log_kb);

/** @brief Start a drain now (also done by the step when drain_poll() turns
 *         true). Sender task only — other tasks set the flag drain_poll() reads.
 *         The RELP_DRAIN_MAX_MS limit counts from here (when the sender sees the
 *         request); the caller's own wait (syslog_relp_drain: 61 s) from its request. */
void relp_sess_request_drain(relp_sess_t *s);

/** @brief True once the drain ended (the connection is closed). */
bool relp_sess_drain_done(const relp_sess_t *s);

/** @brief Copy of the counters, with the current state and backlog. */
relp_stats_t relp_sess_stats(const relp_sess_t *s);

#ifdef __cplusplus
}
#endif
