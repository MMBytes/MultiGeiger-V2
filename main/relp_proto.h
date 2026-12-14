#pragma once

/** @file
 *  @brief RELP frames and replies, client side (V2.8.42).
 *  Pure, free of ESP-IDF; host-tested. Spec: librelp doc/relp.md.
 *
 *  Frame: `TXNR SP COMMAND SP DATALEN [SP DATA] LF`. TXNR and DATALEN are
 *  decimal (at most 9 digits); with DATALEN 0 there is no SP and no DATA.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Largest reply the reader accepts after `open` (offers list). */
#define RELP_OPEN_REPLY_MAX  1024
/** @brief Largest reply the reader accepts otherwise. */
#define RELP_REPLY_MAX       256

/** @brief Build one frame into @p buf.
 *  @return bytes written (no NUL counted), or -1 if it does not fit. */
int relp_build_frame(char *buf, size_t size, uint32_t txnr, const char *cmd,
                     const char *data, size_t len);

/** @brief What one complete server frame was. */
typedef enum {
    RELP_RSP_NONE,         ///< no complete frame yet: feed more bytes
    RELP_RSP_OK,           ///< `rsp` whose data starts with "200"
    RELP_RSP_ERR,          ///< `rsp` with any other code
    RELP_RSP_SERVERCLOSE,  ///< hint `0 serverclose 0`: the server ends the session
    RELP_RSP_PROTO_ERR,    ///< malformed, too long, or any other command
} relp_rsp_kind_t;

/** @brief Incremental reader state (bytes of one frame not yet complete). */
typedef struct {
    char   buf[RELP_OPEN_REPLY_MAX + 64];
    size_t len;
} relp_reader_t;

/** @brief Forget any partial frame (new connection). */
void relp_reader_reset(relp_reader_t *r);

/** @brief Feed received bytes; consumes at most one complete frame per call.
 *
 *  @param in, n      received bytes
 *  @param used       out: bytes of @p in consumed (call again with the rest)
 *  @param txnr       out: TXNR of the complete frame
 *  @param data, data_len out: the frame's data (inside @p r, valid until the
 *                    next feed); "" / 0 when DATALEN is 0
 *  @param max_reply  largest DATALEN accepted (RELP_REPLY_MAX or RELP_OPEN_REPLY_MAX)
 */
relp_rsp_kind_t relp_reader_feed(relp_reader_t *r, const char *in, size_t n, size_t *used,
                                 uint32_t *txnr, const char **data, size_t *data_len,
                                 size_t max_reply);

/** @brief True if the `open` reply data offers `relp_version` and lists
 *         `syslog` in its `commands` offer. */
bool relp_open_reply_ok(const char *data, size_t len);

#ifdef __cplusplus
}
#endif
