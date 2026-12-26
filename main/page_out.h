#pragma once

/** @file
 *  @brief Buffered writer for HTML pages that are sent in pieces.
 *
 *  Text goes into a small buffer; a full buffer is handed to a sink callback
 *  (on the node: httpd_resp_send_chunk). A page therefore needs only the
 *  buffer, whatever its length. Pure C without ESP-IDF, tested on the host
 *  (test/test_main.c). V2.8.45: first user is /config (config_page.c).
 */

#include <stdbool.h>
#include <stddef.h>

/** @brief Deliver `len` bytes. Return false to stop the page (send error). */
typedef bool (*page_sink_fn)(void *ctx, const char *data, size_t len);

/** @brief State of one page being written. Set up with page_out_init(). */
typedef struct {
    page_sink_fn sink;
    void        *ctx;      ///< passed to every sink call
    char        *buf;
    size_t       cap;      ///< size of buf, at least 1
    size_t       len;      ///< bytes waiting in buf
    size_t       sent;     ///< bytes the sink has accepted so far
    bool         failed;   ///< stays set after a send error or a failed allocation
} page_out_t;

/** @brief Start a page. `buf` must stay valid until page_out_finish(). */
void page_out_init(page_out_t *po, char *buf, size_t cap, page_sink_fn sink, void *ctx);

/** @brief Write `s` as it is. A text longer than the buffer goes to the sink
 *         directly, without a copy. */
void page_puts(page_out_t *po, const char *s);

/** @brief Write formatted text. Output longer than the buffer still arrives
 *         complete, through a temporary allocation of its exact size. */
void page_printf(page_out_t *po, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/** @brief Write `s` with `&`, `"`, `<` and `>` escaped, exactly as html_esc()
 *         (util.h) does. For every stored value on a page. */
void page_esc(page_out_t *po, const char *s);

/** @brief Send what is left in the buffer.
 *  @return true if the whole page was delivered. */
bool page_out_finish(page_out_t *po);
