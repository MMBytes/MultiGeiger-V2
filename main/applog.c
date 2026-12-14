#include "applog.h"
#include "hal.h"
#include "syslog.h"   // V2.4.15: per-line UDP forward in applog_vprintf
#include "applog_asm.h" // V2.8.32: line reassembly (host-tested)
#include "applog_ring.h" // V2.8.42: ring read from a stream position (host-tested)

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"   // V2.5.29: xTaskGetCurrentTaskHandle (line-owner)
#include "esp_log.h"
#include "esp_heap_caps.h"   // V2.3.15: also used for boot-time ring-region log
#if HAL_HAS_PSRAM
#include "esp_psram.h"       // V2.6.10: PSRAM mode/speed line — see applog_init()
#include "sysinfo.h"         // V2.8.6: psram_mode_str / psram_speed_str (shared with syslog banner)
#endif

static const char *TAG = "applog";

// Rolling log buffer. The ESP-IDF vprintf hook captures every ESP_LOGx line
// (our code + WiFi + HTTP + bme280 + ...) without touching call sites. The
// hook runs on whichever task emitted the line, so the ring and its
// bookkeeping are protected by a FreeRTOS mutex.
//
// Buffer size is chosen per-board in hal.h via HAL_LOG_RING_BYTES — small
// boards stay at 60 KB internal DRAM, PSRAM boards size to a fraction of
// available external RAM (4 MB on FeatherS3-D 8 MB, 1 MB on QT Py 2 MB).
// Streaming /log + FTPS (V2.3.16/17) means ring size no longer creates
// transient internal-DRAM peaks, so the only practical cost is FTPS upload
// time scaling with body length (~5 s per MB on the LAN).

#define LOG_RING_SIZE   HAL_LOG_RING_BYTES
#define LOG_LINE_MAX    APPLOG_LINE_MAX

// V2.3.24: snapshot scratch buffer size — sourced from hal.h per board so
// internal-DRAM-only boards (Heltec) can run a tight 6 KB and PSRAM boards
// (FeatherS3-D, QT Py) get a more generous 16 KB. At applog_stream_begin()
// we copy the first SNAP_SCRATCH_BYTES of the oldest-half tail (the segment
// most exposed to writer corruption — see applog.h header). Sized to cover
// realistic cumulative log writes during a 3-30 s FTPS upload: ~1 KB from
// the FTPS handshake itself, plus ~1-3 KB of concurrent TX worker / WiFi /
// status-page activity. Pre-allocated at init so there's no per-snapshot
// heap activity and no malloc-failure path.
#define SNAP_SCRATCH_BYTES HAL_LOG_SNAP_SCRATCH_BYTES

// Heap-allocated rather than static so the PSRAM path can request the
// allocation come from external SPIRAM. Allocated once in applog_init();
// applog_vprintf only runs after init succeeds.
static char             *s_ring        = NULL;
static char             *s_snap_scratch = NULL; // V2.3.24: snapshot scratch (see SNAP_SCRATCH_BYTES)
// V2.8.0: only ONE snapshot may be live at a time. The scratch copy is a
// single shared buffer handed to the caller by pointer and streamed AFTER
// s_mtx is released, so a second begin() would overwrite the bytes the first
// caller is still reading. Three callers can race for it: log_get() now runs
// on two httpd tasks (:443 and :80 since V2.8.0) and the FTPS uploader runs
// on the main task. Guarded by s_mtx; volatile because it is read and written
// from different tasks.
static volatile bool     s_snap_busy    = false; // a snapshot is in flight
static size_t            s_pos         = 0;     // next write offset
// V2.8.17: bytes ever appended (logical stream offset; s_pos == s_total %
// ring size). applog_publish_mark() returns it, so syslog's boot replay knows
// where "everything before syslog went live" ends.
static uint64_t          s_total       = 0;
static bool              s_wrapped     = false; // has the ring wrapped at least once
static size_t            s_valid_end   = 0;     // high-water when not wrapped; == size when wrapped
static SemaphoreHandle_t s_mtx         = NULL;
static bool              s_initialized = false;

// Exclusion list — lines containing any of these substrings are echoed to UART
// but NOT added to the ring buffer, so known-noisy lines don't push useful
// context out. Grow as new offenders appear.
static const char *const s_exclusions[] = {
    "esp-x509-crt-bundle: Certificate validated", // 3x per TX cycle
    NULL,
};

static bool is_excluded(const char *line) {
    for (const char *const *e = s_exclusions; *e; e++) {
        if (strstr(line, *e)) return true;
    }
    return false;
}

// The WiFi driver bypasses ESP_LOGx and prints its own lines via raw printf
// with a boot-relative tick (e.g. "I (82885037) wifi:Set ps type: 0...").
// CONFIG_LOG_TIMESTAMP_SOURCE_SYSTEM_FULL only formats lines that go through
// esp_log_writev, so those driver lines come out uglier than ours. Detect the
// pattern after vsnprintf and rewrite the (digits) segment to wall-clock form
// matching the rest of the log: "(YY-MM-DD HH:MM:SS.mmm)". UART echo is
// untouched (still raw) — only the ring buffer / /log / FTP'd files benefit.
static void rewrite_boot_ts(char *line, size_t bufsz) {
    char level = line[0];
    if (level != 'I' && level != 'W' && level != 'E' && level != 'D' && level != 'V') return;
    if (line[1] != ' ' || line[2] != '(') return;

    size_t i = 3;
    while (line[i] >= '0' && line[i] <= '9') i++;
    if (i == 3 || line[i] != ')' || line[i + 1] != ' ') return;

    // Restrict to known-noisy native modules so we never clobber a legitimate
    // numeric (...) field in someone else's message body. Add tags here as
    // they crop up in logs.
    if (strncmp(line + i + 2, "wifi:", 5) != 0) return;

    struct timeval tv;
    gettimeofday(&tv, NULL);
    if (tv.tv_sec < 1700000000) return;  // pre-2023 — NTP not synced; leave raw

    struct tm tm;
    localtime_r(&tv.tv_sec, &tm);
    char ts[32];
    int ts_len = snprintf(ts, sizeof(ts),
                          "%02d-%02d-%02d %02d:%02d:%02d.%03ld",
                          (tm.tm_year + 1900) % 100, tm.tm_mon + 1, tm.tm_mday,
                          tm.tm_hour, tm.tm_min, tm.tm_sec,
                          (long)(tv.tv_usec / 1000));
    if (ts_len <= 0) return;

    size_t old_paren = (i + 1) - 2;        // length of "(<digits>)"
    size_t new_paren = (size_t)ts_len + 2; // length of "(<ts>)"
    size_t total     = strlen(line);
    if (new_paren > old_paren && total + (new_paren - old_paren) >= bufsz) return;

    // Shift the tail (everything after the closing paren, including the null).
    memmove(line + 2 + new_paren,
            line + 2 + old_paren,
            total - (2 + old_paren) + 1);
    line[2] = '(';
    memcpy(line + 3, ts, ts_len);
    line[3 + ts_len] = ')';
}

// Strip ANSI CSI escape sequences (e.g. "\033[0;32m"). ESP-IDF colorizes log
// levels when CONFIG_LOG_COLORS=y — keep them on UART but drop them from the
// ring so the /log output is plain text. Writes result back into buf.
static void strip_ansi(char *buf) {
    char *r = buf;
    char *w = buf;
    while (*r) {
        if (*r == '\033' && r[1] == '[') {
            r += 2;
            while (*r && *r != 'm' && *r != 'K' && *r != 'H' && *r != 'J') r++;
            if (*r) r++;
        } else {
            *w++ = *r++;
        }
    }
    *w = 0;
}

// Append raw bytes to the ring, maintaining wrap + valid_end.
static void ring_append(const char *data, size_t len) {
    s_total += len;
    while (len > 0) {
        size_t space = LOG_RING_SIZE - s_pos;
        size_t n = (len < space) ? len : space;
        memcpy(s_ring + s_pos, data, n);
        s_pos += n;
        data  += n;
        len   -= n;
        if (s_pos >= LOG_RING_SIZE) {
            s_pos = 0;
            s_wrapped = true;
            s_valid_end = LOG_RING_SIZE;
        } else if (!s_wrapped && s_pos > s_valid_end) {
            s_valid_end = s_pos;
        }
    }
}

// V2.5.29: logical-line reassembly state (see applog_vprintf). ESP-IDF v6
// splits one ESP_LOG into ~3 vprintf fragments; we accumulate them here so a
// COMPLETE line is forwarded to the ring + syslog at once. Touched only under
// s_mtx → single-threaded by construction (same BSS-not-stack justification as
// the old per-call line[] buffer: a 1 KB stack buffer in a logger any task can
// call from any path overflowed the 8 KB httpd stack, V2.4.20).
// V2.8.32: the rules live in applog_asm.h (host-tested).
static char         s_line[LOG_LINE_MAX];
static applog_asm_t s_asm = { .buf = s_line, .sz = sizeof(s_line) };

// Forward one assembled line to the /log ring + UDP syslog. strip_ansi +
// rewrite_boot_ts run on the WHOLE line here (they used to run per fragment).
// Called under s_mtx (from applog_asm_*), on s_line.
static void applog_emit_line(char *line, size_t len) {
    (void)len;   // strip_ansi() may shorten it: measured again below
    strip_ansi(line);                         // drop colour codes from ring/syslog
    rewrite_boot_ts(line, sizeof(s_line));
    if (!is_excluded(line)) {
        size_t n = strlen(line);
        if (n > 0) {
            ring_append(line, n);
            // V2.4.15: also ship to UDP syslog (no-op if disabled or pre-init).
            // Inside applog's mutex but safe — sendto is non-blocking
            // (MSG_DONTWAIT) and syslog_emit's s_in_emit guard + its
            // NEVER-call-ESP_LOG rule prevent any re-entry into vprintf.
            syslog_emit(line, n);
        }
    }
}

static int applog_vprintf(const char *fmt, va_list args) {
    // Without the mutex in place yet (very early boot), fall back to a
    // direct vprintf so the first few log lines still make it to UART.
    if (!s_mtx) return vprintf(fmt, args);

    // Serialise UART echo *and* ring insertion under one mutex. Without this
    // two tasks calling ESP_LOGx concurrently (e.g. main-task FTP + CPU1 TX
    // worker) would interleave character-by-character in the UART stream —
    // observed as mashed-together lines with missing newlines.
    xSemaphoreTake(s_mtx, portMAX_DELAY);

    // va_copy: vprintf-family consumes the va_list, so we need a fresh copy
    // for the subsequent vsnprintf into the ring buffer.
    va_list args_echo;
    va_copy(args_echo, args);
    int rc = vprintf(fmt, args_echo);
    va_end(args_echo);

    // V2.5.29: reassemble the ~3 vprintf fragments IDF v6 emits per ESP_LOG
    // into one logical line in s_line, and forward only the COMPLETE line to
    // the ring + syslog, so a different task logging between our fragments
    // cannot splice its line into the middle of ours. (UART echo above stays
    // per fragment — the mutex prevents char-level interleave there.)
    // A different task interrupting a half line gets that line ended and
    // forwarded first; V2.8.32: ended WITH "\n" (before, the ring glued the
    // next line onto it) and the interrupted task's lone "\n" is dropped —
    // applog_asm.h. Whole-line reassembly across an interruption would need
    // per-task buffers — not worth the RAM on the tight-DRAM Heltec. (Stale-
    // handle corner: if the owner task is deleted mid-line and its TCB
    // address is reused before the next fragment, the interruption is missed
    // once — one mixed line, never a crash.)
    const void *me = xTaskGetCurrentTaskHandle();
    applog_asm_begin(&s_asm, me, applog_emit_line);
    // Append this fragment in place — no second buffer. vsnprintf NUL-
    // terminates within the rest of s_line and returns the would-be length.
    const size_t start = s_asm.len;
    int n = vsnprintf(s_line + start, sizeof(s_line) - start, fmt, args);
    applog_asm_end(&s_asm, me, start, n, applog_emit_line);

    xSemaphoreGive(s_mtx);
    return rc;
}

void applog_init(void) {
    if (s_initialized) return;
#if HAL_HAS_PSRAM
    // Pull from external SPIRAM so the 1 MB ring doesn't eat internal DRAM.
    s_ring = heap_caps_malloc(LOG_RING_SIZE, MALLOC_CAP_SPIRAM);
#else
    s_ring = malloc(LOG_RING_SIZE);
#endif
    if (!s_ring) return;  // caller continues; hook just won't install

    // V2.3.24: pre-allocate snapshot scratch. Same memory class as the ring
    // (PSRAM where available, internal DRAM otherwise). If allocation fails
    // here the streaming snapshot falls back to the V2.3.16-compatible
    // zero-copy path with the known torn-line corruption — degraded but
    // still functional, so don't bail.
#if HAL_HAS_PSRAM
    s_snap_scratch = heap_caps_malloc(SNAP_SCRATCH_BYTES, MALLOC_CAP_SPIRAM);
#else
    s_snap_scratch = malloc(SNAP_SCRATCH_BYTES);
#endif

    s_mtx = xSemaphoreCreateMutex();
    if (!s_mtx) {
        free(s_ring);
        s_ring = NULL;
        if (s_snap_scratch) { free(s_snap_scratch); s_snap_scratch = NULL; }
        return;
    }
    // The previous hook (IDF's default vprintf) is not chained: applog_vprintf
    // writes the console itself, so the return value is not kept.
    (void)esp_log_set_vprintf(applog_vprintf);
    s_initialized = true;

    // V2.3.15: one-shot diagnostic so the boot log explicitly says where the
    // ring landed and how much headroom remains in that region. Lets future-me
    // confirm at a glance (per board) that PSRAM detection worked on FeatherS3-D
    // (or didn't, in which case we'd have silently fallen back to the 60 KB
    // SRAM path with no clue why /log only holds an hour of context).
#if HAL_HAS_PSRAM
    ESP_LOGI(TAG, "ring %u B in PSRAM (free SPIRAM after alloc: %u B)",
             (unsigned)LOG_RING_SIZE,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    // V2.6.10: ESP-IDF itself prints a "found N MB PSRAM, speed X, mode Y"
    // line during esp_psram_init(), which runs before app_main() — before
    // this vprintf hook exists — so it never reaches /log or syslog.
    // Reconstruct the same information from the sdkconfig baked into THIS
    // binary (mode/speed are build-time choices, not runtime-queryable)
    // plus the live total size, so a first-boot /log check can confirm
    // PSRAM config without a serial capture. V2.8.6: mode/speed strings moved
    // to sysinfo.h so the syslog boot banner reports the same values.
    ESP_LOGI(TAG, "psram: %u KB total, mode=%s speed=%s",
             (unsigned)(esp_psram_get_size() / 1024),
             psram_mode_str(), psram_speed_str());
#else
    ESP_LOGI(TAG, "ring %u B in internal DRAM (free heap after alloc: %u B)",
             (unsigned)LOG_RING_SIZE,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
#endif
}

// V2.5.20 (review R11): applog_snapshot() removed — dead since the V2.3.17
// /log + V2.3.16 FTPS streaming rewrites; it was the only API that malloc'd
// the ENTIRE ring as one contiguous buffer (up to 4 MB on PSRAM boards).
// applog_stream_begin() below is the sole snapshot mechanism.

// V2.3.24: snapshot returns up to three segments — see applog.h for the full
// failure-mode write-up. Summary: in the wrapped case, the oldest-half tail
// starts at exactly s_ring + s_pos + skip, which is also where the writer's
// next ring_append() lands. Releasing the mutex with that pointer exposes the
// segment's start to in-flight overwrites. V2.3.24 fixes this by copying the
// first SNAP_SCRATCH_BYTES of the tail into a pre-allocated scratch buffer
// under the mutex; the caller streams scratch + ring-tail-remainder + newer
// pre-wrap half. The first segment is now bit-stable for the entire snapshot
// lifetime (provided cumulative writes during the upload stay below the
// scratch size + skip — ~8 KB, comfortably above realistic worst case).
//
// Degradation if s_snap_scratch is NULL (allocation failed at init): falls
// back to the V2.3.16 behaviour (zero-copy seg_a pointing into the ring,
// torn-line corruption returns) rather than failing the snapshot outright.
bool applog_stream_begin(applog_stream_t *out) {
    out->seg_a = NULL;
    out->len_a = 0;
    out->seg_b = NULL;
    out->len_b = 0;
    out->seg_c = NULL;
    out->len_c = 0;

    if (!s_mtx) return false;

    xSemaphoreTake(s_mtx, portMAX_DELAY);

    // V2.8.0: refuse a second in-flight snapshot. Marked on EVERY successful
    // begin, not just the scratch path — the zero-copy fallback segments read
    // the live ring too, and a symmetric rule is the one callers can reason
    // about. Released by applog_stream_end().
    if (s_snap_busy) {
        xSemaphoreGive(s_mtx);
        return false;
    }
    s_snap_busy = true;

    if (s_wrapped) {
        // Skip to the first newline after s_pos so the snapshot starts on a
        // clean line boundary (the byte at s_pos itself is mid-line: it's
        // where the writer's last ring_append() ended, partway through some
        // log entry that was wrapped over).
        size_t tail_len = LOG_RING_SIZE - s_pos;
        const char *tail = s_ring + s_pos;
        size_t skip = 0;
        while (skip < tail_len && tail[skip] != '\n') skip++;
        if (skip < tail_len) skip++;  // consume the newline itself

        const char *tail_start = tail + skip;
        size_t      tail_avail = tail_len - skip;

        if (s_snap_scratch && tail_avail > 0) {
            // Copy the danger zone (first SNAP_SCRATCH_BYTES of the tail) into
            // scratch. memcpy under the mutex — the writer can't be running
            // ring_append concurrently, so the source bytes are stable for
            // the duration of the copy.
            size_t copy_len = (tail_avail < SNAP_SCRATCH_BYTES) ? tail_avail : SNAP_SCRATCH_BYTES;
            memcpy(s_snap_scratch, tail_start, copy_len);

            out->seg_a = s_snap_scratch;
            out->len_a = copy_len;
            // seg_b is the tail remainder past the danger zone — still in
            // ring memory but safe from writer corruption since writes from
            // s_pos forward have to fill skip + SNAP_SCRATCH_BYTES bytes
            // before reaching this region.
            if (tail_avail > copy_len) {
                out->seg_b = tail_start + copy_len;
                out->len_b = tail_avail - copy_len;
            }
            out->seg_c = s_ring;
            out->len_c = s_pos;
        } else {
            // V2.3.16 fallback: scratch unavailable (init OOM). Zero-copy
            // tail pointer; corruption resumes for files past the first wrap.
            out->seg_a = tail_start;
            out->len_a = tail_avail;
            out->seg_b = s_ring;
            out->len_b = s_pos;
            // seg_c stays NULL/0
        }
    } else {
        // Pre-wrap: writer has only ever appended forward, so the segment
        // is naturally line-aligned at byte 0 and writes during the snapshot
        // go to s_pos which is past s_valid_end. No corruption possible —
        // serve the ring directly with no copy.
        out->seg_a = s_ring;
        out->len_a = s_valid_end;
        // seg_b / seg_c stay NULL/0
    }

    xSemaphoreGive(s_mtx);
    return true;
}

void applog_stream_end(void) {
    // V2.8.0: no longer a no-op — this releases the single in-flight slot
    // taken by applog_stream_begin(). Scratch itself is still reused across
    // snapshots, not freed. A caller that skips end() after a successful
    // begin locks every later snapshot out permanently, so every exit path
    // of every caller must reach here.
    if (!s_mtx) return;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_snap_busy = false;
    xSemaphoreGive(s_mtx);
}

// V2.8.17: boot replay cut-off (see applog.h). Running publish() under the same mutex
// applog_emit_line() runs under while it appends a line and forwards it to
// syslog makes the split exact: every line appended before the returned
// offset was flushed while syslog was still down, every later one was
// forwarded live. A line half-assembled at this moment is appended later,
// so it lands after the mark and goes out live.
uint64_t applog_publish_mark(void (*publish)(const void *arg), const void *arg) {
    if (!s_mtx) {
        publish(arg);
        return 0;
    }
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    publish(arg);
    const uint64_t mark = s_total;
    xSemaphoreGive(s_mtx);
    return mark;
}

applog_read_t applog_read_from(uint64_t *from, char *dst, size_t max) {
    // V2.8.42: the RELP sender's read. Skip (if the position was overwritten) and
    // copy in ONE mutex hold, so no line appended in between can move the oldest
    // byte again; no snapshot slot is used, so /log, FTP and the UDP boot replay
    // are not affected. max is small (2 KB): the hold is one short memcpy.
    applog_read_t r = { 0, 0, 0 };
    if (!s_mtx || !s_ring || !from) return r;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    r = applog_ring_read(s_ring, LOG_RING_SIZE, s_total, from, dst, max);
    xSemaphoreGive(s_mtx);
    return r;
}

size_t applog_ring_size(void) {
    return LOG_RING_SIZE;
}
