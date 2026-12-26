/** @file
 *  @brief Host-test shim for <esp_http_server.h> (V2.8.45).
 *
 *  Only what config_page.c uses. The test defines httpd_resp_send_chunk() and
 *  collects the page there. See test/shim/README.md.
 */
#pragma once

#include <sys/types.h>   // ssize_t
#include "esp_err.h"

typedef struct {
    int unused;
} httpd_req_t;

esp_err_t httpd_resp_send_chunk(httpd_req_t *req, const char *buf, ssize_t len);
