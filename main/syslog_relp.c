// V2.8.42: syslog over RELP — the sender task and its lwIP transport.
//
// All protocol, batching, backoff and drain logic is in relp_session.c (pure,
// host-tested); this file only supplies the socket calls, the applog read, the
// clock and the task. Only this task touches the socket, and only it closes it.
// It never logs per line or per failed attempt: its own lines would feed the
// ring it is sending (one "connected" and one "connection lost" per outage).

#include "syslog_relp.h"

#if HAL_HAS_SYSLOG_RELP

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/time.h>     // struct timeval, time_t / suseconds_t (select timeouts)

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"      // CONFIG_FREERTOS_NUMBER_OF_CORES

#include "applog.h"         // applog_read_from
#include "ntp.h"            // ntp_time_valid, ntp_localtime_str
#include "task_prio.h"      // TASK_PRIO_SYSLOG_RELP, TASK_PRIO_LORAWAN
#include "version.h"        // VERSION_STR

static const char *TAG = "syslog relp";

#define RELP_TASK_STACK  6144

static relp_sess_t      *s_sess;
static relp_io_t         s_io;
static TaskHandle_t      s_task;
static SemaphoreHandle_t s_drain_sem;
static volatile bool     s_drain_req;
static int               s_fd = -1;
static char              s_host[64];
static uint16_t          s_port;
static char              s_hostname[64];
static char              s_ts[NTP_LOCALTIME_STR_LEN];

// --- transport (relp_io_t) ------------------------------------------------------

static void io_close(void *ctx) {
    (void)ctx;
    if (s_fd >= 0) {
        close(s_fd);
        s_fd = -1;
    }
}

// Resolve (IPv4 only, as the UDP path since V2.8.26) and connect with a hard
// timeout: non-blocking connect + select + SO_ERROR (pattern of log_ftp.c).
// No log lines here: failed attempts are counted by the session, not logged.
static int io_connect(void *ctx, uint32_t timeout_ms) {
    io_close(ctx);
    struct addrinfo hints = { 0 };
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    char port_s[8];
    snprintf(port_s, sizeof(port_s), "%u", (unsigned)s_port);
    struct addrinfo *res = NULL;
    if (getaddrinfo(s_host, port_s, &hints, &res) != 0 || !res) {
        if (res) freeaddrinfo(res);
        return -1;
    }
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        freeaddrinfo(res);
        return -1;
    }
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
    const int rc = connect(fd, res->ai_addr, res->ai_addrlen);
    freeaddrinfo(res);
    if (rc < 0 && errno != EINPROGRESS) {
        close(fd);
        return -1;
    }
    fd_set ws;
    FD_ZERO(&ws);
    FD_SET(fd, &ws);
    struct timeval tv = { .tv_sec = timeout_ms / 1000, .tv_usec = (timeout_ms % 1000) * 1000 };
    int so_error = 0;
    socklen_t slen = sizeof(so_error);
    if (select(fd + 1, NULL, &ws, NULL, &tv) <= 0 ||
        getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_error, &slen) != 0 || so_error != 0) {
        close(fd);
        return -1;
    }
    const int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));   // a batch goes out at once
    s_fd = fd;
    return 0;
}

// One non-blocking send of the whole batch; anything short is an error for the
// session (≤ ~9 KB into a 16 KB send buffer: short only on a sick connection).
static int io_send(void *ctx, const char *b, size_t n) {
    (void)ctx;
    if (s_fd < 0) return -1;
    const int w = send(s_fd, b, n, MSG_DONTWAIT);
    return w < 0 ? -1 : w;
}

// Contract (relp_session.h): returns 0 only after the whole timeout. A readable
// socket whose recv() then says EAGAIN (spurious wake-up) waits for the rest.
static int io_recv(void *ctx, char *b, size_t n, uint32_t timeout_ms) {
    (void)ctx;
    if (s_fd < 0) return -1;
    const int64_t end_us = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    for (;;) {
        const int64_t left_us = end_us - esp_timer_get_time();
        const int64_t wait_us = left_us > 0 ? left_us : 0;
        fd_set rs;
        FD_ZERO(&rs);
        FD_SET(s_fd, &rs);
        struct timeval tv = { .tv_sec = (time_t)(wait_us / 1000000), .tv_usec = (suseconds_t)(wait_us % 1000000) };
        const int sel = select(s_fd + 1, &rs, NULL, NULL, &tv);
        if (sel < 0) return -1;
        if (sel == 0) return 0;
        const int r = recv(s_fd, b, n, MSG_DONTWAIT);
        if (r > 0) return r;
        if (r == 0) return -1;                 // the server closed
        if (errno != EAGAIN && errno != EWOULDBLOCK) return -1;
        if (wait_us == 0) return 0;            // non-blocking look: nothing there
    }
}

// Run one statement above the LoRaWAN worker's priority. The sender shares core 1 with
// that worker (+6), which busy-waits through a whole exchange (3-25 s). If it
// preempted the sender while it holds a lock every logging task needs - the
// applog mutex, or the C library lock that localtime_r() and every ESP_LOG time
// stamp take - every task that logs, the main task on core 0 too, would block
// until the exchange ends (priority inheritance cannot help: the waiters are
// below the holder). Each use is one short copy, one time stamp or one log line
// (a log line can take some ms on a console), never during an exchange.
// Restores the task's own constant priority (no lock is held around a use).
#define ABOVE_LORAWAN(stmt) do {                                  \
        vTaskPrioritySet(NULL, TASK_PRIO_LORAWAN + 1);            \
        stmt;                                                     \
        vTaskPrioritySet(NULL, TASK_PRIO_SYSLOG_RELP);            \
    } while (0)

static applog_read_t io_read(void *ctx, uint64_t *from, char *dst, size_t max) {
    (void)ctx;
    applog_read_t r;
    ABOVE_LORAWAN(r = applog_read_from(from, dst, max));
    return r;
}

static uint64_t io_now(void *ctx) {
    (void)ctx;
    return (uint64_t)(esp_timer_get_time() / 1000);
}

// Header time = send time, exactly as the UDP path (NILVALUE before NTP).
static const char *io_ts(void *ctx) {
    (void)ctx;
    const char *ts;
    ABOVE_LORAWAN(ts = ntp_time_valid() ? ntp_localtime_str(s_ts, sizeof(s_ts)) : "-");   // localtime_r: C library lock
    return ts;
}

static bool io_drain(void *ctx) {
    (void)ctx;
    return s_drain_req;
}

// --- task -----------------------------------------------------------------------------

static void relp_task(void *arg) {
    (void)arg;
    bool drain_signalled = false;
    for (;;) {
        relp_log_req_t lr = RELP_LOG_NONE;
        uint32_t kb = 0;
        const uint32_t wait = relp_sess_step(s_sess, &lr, &kb);
        if (lr == RELP_LOG_CONNECTED) {
            ABOVE_LORAWAN(ESP_LOGI(TAG, "connected, %lu KB to send", (unsigned long)kb));
        } else if (lr == RELP_LOG_LOST) {
            ABOVE_LORAWAN(ESP_LOGW(TAG, "connection lost (%s)", s_sess->st.last_err));
        }
        if (relp_sess_drain_done(s_sess)) {
            if (!drain_signalled) {
                drain_signalled = true;
                xSemaphoreGive(s_drain_sem);
            }
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   // the restart follows
            continue;
        }
        if (wait == 0) continue;
        if (s_sess->state == RELP_ST_DOWN && !s_drain_req) {
            // Backoff: new log lines (notifies) must not shorten it; a drain does.
            const TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(wait);
            for (TickType_t now = xTaskGetTickCount(); (int32_t)(end - now) > 0 && !s_drain_req;
                 now = xTaskGetTickCount()) {
                ulTaskNotifyTake(pdTRUE, end - now);
            }
        } else {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait));
        }
    }
}

bool syslog_relp_start(const char *host, uint16_t port, const char *hostname) {
    static bool s_fail_logged;
    if (s_task) return true;
    if (!host || !host[0] || port == 0) return false;
    snprintf(s_host, sizeof(s_host), "%s", host);
    // Same HOSTNAME as the UDP path, incl. its "geiger" fallback (syslog.c s_hostname).
    snprintf(s_hostname, sizeof(s_hostname), "%s", (hostname && hostname[0]) ? hostname : "geiger");
    s_port = port;
    // Allocated once: the main loop retries a failed start every pass, so a retry
    // must reuse what an earlier attempt got (no leak) and log the failure once.
    if (!s_sess) s_sess = heap_caps_malloc(sizeof(*s_sess), MALLOC_CAP_SPIRAM);   // ~14 KB of buffers
    if (!s_drain_sem) s_drain_sem = xSemaphoreCreateBinary();
    if (!s_sess || !s_drain_sem) {
        if (!s_fail_logged) ESP_LOGE(TAG, "not started: out of memory");
        s_fail_logged = true;
        return false;
    }
    s_io = (relp_io_t){ io_connect, io_send, io_recv, io_close, io_read, io_now, io_ts, io_drain, NULL };
    relp_sess_init(s_sess, &s_io, s_hostname, VERSION_STR);
#if CONFIG_FREERTOS_NUMBER_OF_CORES == 1
    const BaseType_t ok = xTaskCreate(relp_task, "syslog_relp", RELP_TASK_STACK, NULL,
                                      TASK_PRIO_SYSLOG_RELP, &s_task);
#else
    // Core 1 (with LoRaWAN and the upload worker): core 0 — main task, sensors,
    // I2C — never shares its CPU with the sender (task_prio.h).
    const BaseType_t ok = xTaskCreatePinnedToCore(relp_task, "syslog_relp", RELP_TASK_STACK, NULL,
                                                  TASK_PRIO_SYSLOG_RELP, &s_task, 1);
#endif
    if (ok != pdPASS) {
        s_task = NULL;
        if (!s_fail_logged) ESP_LOGE(TAG, "not started: task create failed");
        s_fail_logged = true;
        return false;
    }
    ESP_LOGI(TAG, "started (%s:%u)", s_host, (unsigned)s_port);
    return true;
}

void syslog_relp_notify(void) {
    if (s_task) xTaskNotifyGive(s_task);
}

bool syslog_relp_running(void) {
    return s_task != NULL;
}

void syslog_relp_drain(void) {
    if (!s_task) return;
    ESP_LOGI(TAG, "restart requested — sending the rest of the log first");
    s_drain_req = true;
    xTaskNotifyGive(s_task);
    xSemaphoreTake(s_drain_sem, pdMS_TO_TICKS(RELP_DRAIN_CALLER_WAIT_MS));
}

relp_stats_t syslog_relp_get_stats(void) {
    if (!s_sess) {
        relp_stats_t z = { 0, 0, 0, 0, 0, 0, 0, 0, "" };
        return z;
    }
    return relp_sess_stats(s_sess);
}

#endif  // HAL_HAS_SYSLOG_RELP
