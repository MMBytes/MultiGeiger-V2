#pragma once

/** @file
 *  @brief The /config page (GET), sent section by section.
 *
 *  V2.8.45: moved out of http_server.c, where the whole page was built in one
 *  24-32 KB buffer plus about 20 KB for escaped values. Now one small buffer is
 *  filled and sent repeatedly, so the page also works while a node is short of
 *  memory. The other direction, the POST parser, is config_form.c.
 *
 *  To add a setting: put its field into the matching section function in
 *  config_page.c, next to its value. A new section or upload target is one
 *  function plus one line in k_sections[] / k_tx_targets[].
 */

#include "esp_err.h"
#include "esp_http_server.h"
#include "config.h"

/** @brief What the page shows. All pointers must stay valid during the call. */
typedef struct {
    const config_t *cfg;
    const char     *chip_id;
    const char     *mac_str;
} config_page_ctx_t;

/** @brief Send the page. The caller has checked the login and set the response
 *         headers.
 *  @return ESP_OK, ESP_ERR_NO_MEM if there was no buffer (nothing was sent, the
 *          caller can still answer 500), or ESP_FAIL if the page ended early:
 *          return that from the handler, so that httpd closes the connection. */
esp_err_t config_page_send(httpd_req_t *req, const config_page_ctx_t *ctx);
