// Host-side unit tests for the pure helpers under main/, plus (V2.8.8+)
// firmware .c files compiled unchanged through test/shim/.
//
// Run on a regular host C compiler (gcc on Linux/CI, MSYS2/MinGW or
// WSL on Windows) — no ESP-IDF, no FreeRTOS, no hardware needed.
//
// Build + run locally: `_test.cmd [filter]` from the repo root (Windows) or
// `gcc -I test/shim -I main -DBOARD_HELTEC_V2=1 -Wall -Wextra -Werror -std=c11
// -o test/run test/test_main.c main/history.c main/config_form.c
// main/ota_guard_logic.c main/syslog_frame.c main/applog_ring.c
// main/relp_proto.c main/relp_batch.c main/relp_session.c main/page_out.c
// main/config_page.c main/tube_types.c main/tx_payload.c -lm && ./test/run [filter]`
// (Linux/macOS) — the flags and sources are HOST_TEST_CFLAGS / HOST_TEST_SRCS
// in .github/workflows/_host-test.yml, which CI runs four ways (native,
// valgrind, ASan+UBSan, -m32) for both build.yml and release.yml.
//
// Scope: the pure, header-only modules — main/util.h, main/tube_logic.h,
// main/lorawan_codec.h, (V2.7.3+) main/env_api.h and (V2.8.0+) main/tls_logic.h —
// and (V2.8.8+) main/history.c, whose FreeRTOS / esp_log includes resolve to
// test/shim/ and whose tube counters are faked in this file, and (V2.8.51+)
// main/tx_payload.c, the upload bodies and URLs. The settings
// schema main/config_fields.def is checked as data (review 2.1 C3a): NVS key
// rules, bounds, defaults, and its match with the /config form in
// main/config_page.c, read as text (so run from the repo root).
// Anything else that depends on IDF / FreeRTOS / hardware (NVS, HTTP handlers,
// sensor drivers, transmission orchestrator) is out of scope — would need
// on-target Unity or QEMU, or a shim of its own. Note the boundary this draws for env_api.h: it covers the wire
// format on both sides (format, parse, round-trip), but NEVER the handler
// that fills the struct from main_status_t, so a unit mix-up there is
// bench-caught, not test-caught.
//
// Convention: each test_xxx() returns 1 on pass, 0 on fail. The runner
// prints PASS/FAIL with the test name and tallies the failures. Non-
// zero exit code if any test failed (so CI marks the job red).

#include <ctype.h>
#include <float.h>   // FLT_MAX (V2.8.27 port-2 range test)
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "util.h"
#include "tube_logic.h"   // clamp_u32, gmc_classify, guard_effective_us
#include "lorawan_codec.h"   // lw_hex_decode, lw_eui_from_hex, lw_pack_version, lw_build_port1/2
#include "lorawan_sched.h"   // V2.8.14: lw_sched_interval_ms / _port2_due / _fixed_dr / _frame_is_ours
#include "lorawan_rxobs.h"   // V2.8.21: RX-window observer + rx windows / uplink OK text
#include "lorawan_boot_line.h" // V2.8.21: "boot: LoRaWAN:" summary line
#include "lorawan_pa.h"      // V2.8.22: Heltec V4 PA gain RadioLib subtracts
#include "lorawan_mac.h"     // V2.8.23: MAC commands + answers in plain words
#include "radio_turn_rule.h" // V2.8.15: rt_lorawan/ftps/tx_round_may_start
#include "ftp_due_rule.h"    // V2.8.39: ftp_due_reached / ftp_due_fresh
#include "mqtt_wait_rule.h"  // V2.8.41: mqtt_wait_step / mqtt_retry_due
#include "osm_retry_rule.h"  // V2.8.35: osm_may_retry (openSenseMap time budget)
#include "tx_rc.h"           // V2.8.35: send result codes + round-log classification
#include "env_api.h"         // env_api_format (/api/env wire contract; parse follows)
#include "speaker_logic.h"   // tick_defer_request/poll/clear (V2.7.4 tick defer)
#include "tls_logic.h"       // fingerprint_hex, https_redirect_location, civil_to_epoch (V2.8.0 HTTPS)
#include "history.h"         // V2.8.8: history.c compiled in unchanged (test/shim + fakes below)
#include "tube.h"            // V2.8.8: real prototypes, so the fakes below must match them
#include "tube_pcnt.h"
#include "ota_guard_logic.h"  // V2.8.20: OTA rollback probation rule
#include "auth_lockout.h"     // V2.8.26: admin login lockout rule
#include "applog_asm.h"       // V2.8.32: log-line reassembly
#include "syslog_frame.h"     // V2.8.42: RFC 5424 frame shared by UDP and RELP
#include "applog_ring.h"      // V2.8.42: read the log ring from a stream position
#include "relp_proto.h"       // V2.8.42: RELP frames and replies
#include "relp_batch.h"       // V2.8.42: ring bytes -> one RELP batch
#include "relp_session.h"     // V2.8.42: RELP session, backoff, drain
#include "wifi_outage.h"      // V2.8.49: what to log during a WiFi outage
#include "tx_payload.h"       // V2.8.51: upload bodies and URLs
#include "golden_payloads.h"  // V2.8.51: the texts they must produce
#include "tube_types.h"       // V2.8.52: counts_to_usvph

static int g_failures = 0;

// V2.8.8 (review 2.1 A): every failure message names the source line and the
// expression that failed, so a FAIL in a long test points at the exact check
// instead of only the test function. EXPECT_INT compares as long long (was
// long): on the ILP32 -m32 leg and on 64-bit Windows `long` is 32 bits, and a
// uint32_t value above INT32_MAX must not wrap negative before the compare.
#define EXPECT_STREQ(actual, expected)                                       \
    do {                                                                     \
        if (strcmp((actual), (expected)) != 0) {                             \
            printf("    line %d: EXPECT_STREQ(%s, %s)\n"                     \
                   "      expected '%s', got '%s'\n",                        \
                   __LINE__, #actual, #expected, (expected), (actual));      \
            return 0;                                                        \
        }                                                                    \
    } while (0)

#define EXPECT_INT(actual, expected)                                         \
    do {                                                                     \
        long long _a = (long long)(actual);                                  \
        long long _e = (long long)(expected);                                \
        if (_a != _e) {                                                      \
            printf("    line %d: EXPECT_INT(%s, %s)\n"                       \
                   "      expected %lld, got %lld\n",                        \
                   __LINE__, #actual, #expected, _e, _a);                    \
            return 0;                                                        \
        }                                                                    \
    } while (0)

// V2.8.8: boolean check with the same line/expression report, for conditions
// that are not a value compare (e.g. "no raw '<' in the output").
#define EXPECT_TRUE(cond)                                                    \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("    line %d: EXPECT_TRUE(%s) failed\n", __LINE__, #cond);\
            return 0;                                                        \
        }                                                                    \
    } while (0)

// V2.7.3: float compare for the env_api wire values. Absolute tolerance, not
// relative — the payload carries 2-dp fixed-point, so the error budget is a
// constant half-centi-unit regardless of magnitude.
#define EXPECT_FLOAT_NEAR(actual, expected, tol)                          \
    do {                                                                  \
        double _a = (double)(actual);                                     \
        double _e = (double)(expected);                                   \
        double _d = _a - _e;                                              \
        if (_d < 0) _d = -_d;                                             \
        if (_d > (double)(tol)) {                                         \
            printf("    line %d: EXPECT_FLOAT_NEAR(%s, %s, %s)\n"         \
                   "      expected %.4f +/- %.4f, got %.4f\n",            \
                   __LINE__, #actual, #expected, #tol,                    \
                   _e, (double)(tol), _a);                                \
            return 0;                                                     \
        }                                                                 \
    } while (0)

// V2.7.3: format into `buf` and fail the calling test if the formatter
// rejected the input. The cases below probe the rendered payload with
// strstr(), and env_api_format()'s reject paths return before writing a single
// byte — so a regression that made one of these inputs invalid would leave the
// test reading an uninitialised stack buffer. That surfaces in CI as a
// valgrind uninitialised-read (the host-test job runs
// --errors-for-leak-kinds=all) plus a garbage-dependent strstr result, exactly
// when a clean named FAIL is most useful. Check the return instead.
#define EXPECT_FORMAT_OK(buf, e)                                             \
    do {                                                                     \
        int _n = env_api_format((buf), sizeof(buf), &(e));                   \
        if (_n < 0) {                                                        \
            printf("    line %d: env_api_format rejected the input "         \
                   "(returned -1)\n", __LINE__);                             \
            return 0;                                                        \
        }                                                                    \
    } while (0)

// ----------------------------------------------------------------------------
// safe_strcpy
// ----------------------------------------------------------------------------

static int test_safe_strcpy_basic(void) {
    char dst[16] = "XXXXXXXXXXXXXXX";
    safe_strcpy(dst, "hello", sizeof(dst));
    EXPECT_STREQ(dst, "hello");
    return 1;
}

static int test_safe_strcpy_truncates(void) {
    char dst[6] = {0};
    safe_strcpy(dst, "hello world", sizeof(dst));
    EXPECT_STREQ(dst, "hello");   // 5 chars + NUL
    EXPECT_INT(dst[5], 0);
    return 1;
}

static int test_safe_strcpy_empty_src(void) {
    char dst[8] = "XXX";
    safe_strcpy(dst, "", sizeof(dst));
    EXPECT_STREQ(dst, "");
    return 1;
}

static int test_safe_strcpy_zero_dstsz(void) {
    // Must not write anything (no buffer to terminate).
    char dst[4] = "abc";
    safe_strcpy(dst, "X", 0);
    EXPECT_STREQ(dst, "abc");   // unmodified
    return 1;
}

static int test_safe_strcpy_dstsz_1(void) {
    // Only room for the NUL.
    char dst[4] = "abc";
    safe_strcpy(dst, "hello", 1);
    EXPECT_INT(dst[0], 0);
    return 1;
}

// V2.7.3: the implementation stopped using strncpy (GCC 16 raises
// -Wstringop-truncation on it). strncpy zero-PADS the whole remainder of the
// destination, and callers such as main.c's wifi_config_t copies hand the
// buffer straight to an IDF driver, so that padding is behaviour, not an
// accident. Pin it rather than trusting the rewrite to have preserved it.
static int test_safe_strcpy_zero_fills_tail(void) {
    char dst[16];
    memset(dst, 'Z', sizeof(dst));   // poison every byte
    safe_strcpy(dst, "abc", sizeof(dst));
    EXPECT_STREQ(dst, "abc");
    for (size_t i = 3; i < sizeof(dst); i++) {
        if (dst[i] != 0) {
            printf("    dst[%u] = 0x%02X, expected 0x00\n",
                   (unsigned)i, (unsigned char)dst[i]);
            return 0;
        }
    }
    // Exact-fit truncation: 15 chars + the forced NUL, no byte left poisoned.
    memset(dst, 'Z', sizeof(dst));
    safe_strcpy(dst, "0123456789abcdefghij", sizeof(dst));
    EXPECT_STREQ(dst, "0123456789abcde");
    EXPECT_INT(dst[15], 0);
    return 1;
}

// V2.8.33: util.h buf_append() — the one shared bounded append (was four
// file-local copies). Normal append, exact fill, truncation clamps to sz and
// later calls are no-ops, out-of-range n, always NUL-terminated.
static int test_buf_append_basic_and_clamp(void) {
    char b[8];
    int n = 0;
    n = buf_append(b, sizeof(b), n, "ab");
    n = buf_append(b, sizeof(b), n, "%d", 12);
    EXPECT_TRUE(n == 4);
    EXPECT_STREQ(b, "ab12");
    n = buf_append(b, sizeof(b), n, "XYZ");          // 7 chars + NUL = exact fit
    EXPECT_TRUE(n == 7);
    EXPECT_STREQ(b, "ab12XYZ");
    n = buf_append(b, sizeof(b), n, "Q");            // full: truncates, clamps to sz
    EXPECT_TRUE(n == (int)sizeof(b));
    EXPECT_STREQ(b, "ab12XYZ");                      // still NUL-terminated, in bounds
    n = buf_append(b, sizeof(b), n, "more");         // further calls are no-ops
    EXPECT_TRUE(n == (int)sizeof(b));
    EXPECT_STREQ(b, "ab12XYZ");
    EXPECT_TRUE(buf_append(b, sizeof(b), -1, "x") == (int)sizeof(b));   // bad n
    EXPECT_TRUE(buf_append(b, sizeof(b), 99, "x") == (int)sizeof(b));
    char t[4];
    EXPECT_TRUE(buf_append(t, sizeof(t), 0, "%s", "longer") == (int)sizeof(t));
    EXPECT_STREQ(t, "lon");                          // one truncating call
    return 1;
}

// ----------------------------------------------------------------------------
// ct_memcmp
// ----------------------------------------------------------------------------

static int test_ct_memcmp_equal(void) {
    const uint8_t a[] = { 0x12, 0x34, 0x56, 0x78 };
    const uint8_t b[] = { 0x12, 0x34, 0x56, 0x78 };
    EXPECT_INT(ct_memcmp(a, b, sizeof(a)), 0);
    return 1;
}

static int test_ct_memcmp_diff_first_byte(void) {
    const uint8_t a[] = { 0x00, 0x34, 0x56, 0x78 };
    const uint8_t b[] = { 0x12, 0x34, 0x56, 0x78 };
    int r = ct_memcmp(a, b, sizeof(a));
    if (r == 0) { printf("    expected non-zero\n"); return 0; }
    return 1;
}

static int test_ct_memcmp_diff_last_byte(void) {
    const uint8_t a[] = { 0x12, 0x34, 0x56, 0x00 };
    const uint8_t b[] = { 0x12, 0x34, 0x56, 0x78 };
    int r = ct_memcmp(a, b, sizeof(a));
    if (r == 0) { printf("    expected non-zero\n"); return 0; }
    return 1;
}

static int test_ct_memcmp_zero_length(void) {
    // Zero-length compare must return 0 (equal) regardless of buffers.
    const uint8_t a[] = { 0xFF };
    const uint8_t b[] = { 0x00 };
    EXPECT_INT(ct_memcmp(a, b, 0), 0);
    return 1;
}

static int test_ct_memcmp_realistic_base64(void) {
    // The actual auth-compare use case from http_server.c: two base64
    // strings of the same length, differing in one byte.
    const char *a = "YWRtaW46RVNQMzJHZWlnZXI=";
    const char *b = "YWRtaW46RVNQMzJHZWlnZVI=";   // differs at index 21 (e/E)
    int r = ct_memcmp(a, b, strlen(a));
    if (r == 0) { printf("    expected non-zero for differing creds\n"); return 0; }
    EXPECT_INT(ct_memcmp(a, a, strlen(a)), 0);   // same buffer = 0
    return 1;
}

// ----------------------------------------------------------------------------
// hex_nibble
// ----------------------------------------------------------------------------

static int test_hex_nibble_digits(void) {
    for (int i = 0; i < 10; i++) {
        char c = (char)('0' + i);
        EXPECT_INT(hex_nibble(c), i);
    }
    return 1;
}

static int test_hex_nibble_lower(void) {
    EXPECT_INT(hex_nibble('a'), 10);
    EXPECT_INT(hex_nibble('f'), 15);
    return 1;
}

static int test_hex_nibble_upper(void) {
    EXPECT_INT(hex_nibble('A'), 10);
    EXPECT_INT(hex_nibble('F'), 15);
    return 1;
}

static int test_hex_nibble_invalid(void) {
    EXPECT_INT(hex_nibble('g'), -1);
    EXPECT_INT(hex_nibble('G'), -1);
    EXPECT_INT(hex_nibble('/'), -1);
    EXPECT_INT(hex_nibble(':'), -1);
    EXPECT_INT(hex_nibble(0), -1);
    EXPECT_INT(hex_nibble(' '), -1);
    return 1;
}

// ----------------------------------------------------------------------------
// url_decode
// ----------------------------------------------------------------------------

static int test_url_decode_plain(void) {
    char s[] = "hello";
    url_decode(s);
    EXPECT_STREQ(s, "hello");
    return 1;
}

static int test_url_decode_plus_to_space(void) {
    char s[] = "hello+world+again";
    url_decode(s);
    EXPECT_STREQ(s, "hello world again");
    return 1;
}

static int test_url_decode_percent_hex(void) {
    char s[] = "a%20b%2Fc%3D";   // " ", "/", "="
    url_decode(s);
    EXPECT_STREQ(s, "a b/c=");
    return 1;
}

static int test_url_decode_lowercase_hex(void) {
    char s[] = "a%2fb%3dc";
    url_decode(s);
    EXPECT_STREQ(s, "a/b=c");
    return 1;
}

static int test_url_decode_mixed(void) {
    char s[] = "name=John+Doe&val=100%25";
    url_decode(s);
    EXPECT_STREQ(s, "name=John Doe&val=100%");
    return 1;
}

static int test_url_decode_malformed_drops_percent(void) {
    // V2.4.1 (B6) behaviour: malformed %XY drops the lone %, keeps XY.
    char s[] = "hello%G5world";
    url_decode(s);
    EXPECT_STREQ(s, "helloG5world");
    return 1;
}

static int test_url_decode_truncated_percent_2(void) {
    // V2.4.1 (B6): %2 with no following hex char → drop %, keep "2".
    char s[] = "abc%2";
    url_decode(s);
    EXPECT_STREQ(s, "abc2");
    return 1;
}

static int test_url_decode_lone_percent_at_end(void) {
    // V2.4.1 (B6): % at very end → drop entirely.
    char s[] = "abc%";
    url_decode(s);
    EXPECT_STREQ(s, "abc");
    return 1;
}

static int test_url_decode_empty(void) {
    char s[] = "";
    url_decode(s);
    EXPECT_STREQ(s, "");
    return 1;
}

static int test_url_decode_only_plus(void) {
    char s[] = "+++";
    url_decode(s);
    EXPECT_STREQ(s, "   ");
    return 1;
}

static int test_url_decode_zero_byte(void) {
    // %00 should decode to a NUL — and that NUL becomes the new string
    // terminator. Anything after it is ignored by strcmp but the bytes
    // are still written.
    char s[] = "abc%00def";
    url_decode(s);
    EXPECT_STREQ(s, "abc");   // strcmp stops at the NUL we wrote
    EXPECT_INT(s[3], 0);
    EXPECT_INT(s[4], 'd');    // d was still written past the NUL
    return 1;
}

// V2.4.1+ (T4-lite): property-based fuzz. Generates ~10k random byte
// strings with a bias toward `%` and `+` (the special-handling chars)
// and asserts three invariants of url_decode:
//   (1) output length ≤ input length (decoding never expands)
//   (2) guard bytes immediately before/after the working buffer are
//       untouched (no out-of-bounds write)
//   (3) the decoder terminates (no infinite loop) for any input
// Seeded with a fixed PRNG state so a failure is reproducible.
// Worth the ~50 ms per CI run as an automated catch for the class of
// bug where some new edge-case input breaks the parser.
static int test_url_decode_fuzz_invariants(void) {
    srand(0xDEADBEEF);
    // enum constants (not `const size_t`) so they're integer constant
    // expressions usable in array dimensions without VLA semantics.
    enum {
        FUZZ_N       = 10000,
        FUZZ_MAX_LEN = 256,
        FUZZ_GUARD   = 8,
        FUZZ_CANARY  = 0xAB,
    };

    // Layout: [GUARD][work, MAX_LEN bytes][GUARD]
    uint8_t buf[FUZZ_GUARD + FUZZ_MAX_LEN + FUZZ_GUARD];
    char   *work = (char *)(buf + FUZZ_GUARD);

    for (size_t i = 0; i < FUZZ_N; i++) {
        memset(buf, FUZZ_CANARY, sizeof(buf));

        // Random length 0..MAX_LEN-1 (leave room for the NUL we'll add).
        size_t len = (size_t)rand() % (FUZZ_MAX_LEN - 1);

        for (size_t j = 0; j < len; j++) {
            int r = rand() & 0xFF;
            char c;
            // Heavy bias toward special chars + ambiguous hex-like input
            // to maximise the chance of hitting parser corner cases.
            if      (r < 32)  c = '%';
            else if (r < 64)  c = '+';
            else if (r < 96)  c = (char)('0' + (r & 0x0F));   // includes :;<=>? near top
            else if (r < 128) c = (char)('a' + (r % 6));      // a..f hex
            else if (r < 160) c = (char)('A' + (r % 6));      // A..F hex
            else if (r < 200) c = (char)('g' + (r % 8));      // non-hex letters
            else              c = (char)(0x20 + (r & 0x3F));  // printable mix
            if (c == 0) c = 'x';   // never plant a mid-string NUL
            work[j] = c;
        }
        work[len] = 0;

        size_t input_len = strlen(work);
        url_decode(work);
        size_t output_len = strlen(work);

        // Invariant 1: never expand.
        if (output_len > input_len) {
            printf("    fuzz iter %zu: output_len=%zu > input_len=%zu\n",
                   i, output_len, input_len);
            return 0;
        }

        // Invariant 2: guard bytes untouched.
        for (size_t k = 0; k < FUZZ_GUARD; k++) {
            if (buf[k] != FUZZ_CANARY) {
                printf("    fuzz iter %zu: pre-guard corrupted at offset %zu\n",
                       i, k);
                return 0;
            }
            if (buf[FUZZ_GUARD + FUZZ_MAX_LEN + k] != FUZZ_CANARY) {
                printf("    fuzz iter %zu: post-guard corrupted at offset %zu\n",
                       i, k);
                return 0;
            }
        }
        // Invariant 3 (termination) is implicit — if we got here, we didn't
        // hang or crash. A real infinite-loop bug would time out the CI job.
    }
    printf("    %d fuzz iterations OK\n", FUZZ_N);
    return 1;
}

// ----------------------------------------------------------------------------
// html_esc
// ----------------------------------------------------------------------------

static int test_html_esc_plain(void) {
    char out[32] = {0};
    html_esc("hello", out, sizeof(out));
    EXPECT_STREQ(out, "hello");
    return 1;
}

static int test_html_esc_ampersand(void) {
    char out[32] = {0};
    html_esc("A&B", out, sizeof(out));
    EXPECT_STREQ(out, "A&amp;B");
    return 1;
}

static int test_html_esc_quote(void) {
    char out[32] = {0};
    html_esc("A\"B", out, sizeof(out));
    EXPECT_STREQ(out, "A&quot;B");
    return 1;
}

static int test_html_esc_angles(void) {
    char out[32] = {0};
    html_esc("<b>x</b>", out, sizeof(out));
    EXPECT_STREQ(out, "&lt;b&gt;x&lt;/b&gt;");
    return 1;
}

static int test_html_esc_all_metas(void) {
    char out[64] = {0};
    html_esc("&<>\"", out, sizeof(out));
    EXPECT_STREQ(out, "&amp;&lt;&gt;&quot;");
    return 1;
}

static int test_html_esc_empty(void) {
    char out[8] = "XXXXXXX";
    html_esc("", out, sizeof(out));
    EXPECT_STREQ(out, "");
    return 1;
}

static int test_html_esc_truncates_safely(void) {
    // bufsz=11 with "AAAA&BBBB". Plain "AAAA" fits (4 bytes + NUL),
    // then the loop's conservative `o + 7 < bufsz` guard (sized for
    // the worst-case 6-char escape `&quot;` + NUL) refuses to start
    // the `&amp;` expansion at o=4 because 4+7 = 11 = bufsz, not <.
    // Result: out[0..3] = "AAAA", out[4] = '\0'. Function never
    // writes past out[bufsz-1] for any non-zero bufsz.
    char out[11];
    memset(out, 'X', sizeof(out));
    html_esc("AAAA&BBBB", out, sizeof(out));
    EXPECT_STREQ(out, "AAAA");
    EXPECT_INT(out[4], 0);
    return 1;
}

static int test_html_esc_tiny_buffer(void) {
    // bufsz=1: loop condition `0 + 7 < 1` is FALSE immediately, so the
    // loop body never runs. out[0] = 0. Result: empty string.
    char out[1];
    out[0] = 'X';
    html_esc("hello", out, sizeof(out));
    EXPECT_INT(out[0], 0);
    return 1;
}

// ----------------------------------------------------------------------------
// url_encode_query_value  (V2.5.20 R2 — was shipped with NO regression test)
// ----------------------------------------------------------------------------

static int test_urlenc_unreserved_passthrough(void) {
    // RFC 3986 §2.3 unreserved set passes through verbatim.
    char out[80] = {0};
    url_encode_query_value(out, sizeof(out),
                           "AZaz09-._~");
    EXPECT_STREQ(out, "AZaz09-._~");
    return 1;
}

static int test_urlenc_reserved_chars(void) {
    // The exact chars that broke the raw Radmon submit URL (& = + %) plus space.
    char out[80] = {0};
    url_encode_query_value(out, sizeof(out), "a&b=c+d%e f");
    EXPECT_STREQ(out, "a%26b%3Dc%2Bd%25e%20f");
    return 1;
}

static int test_urlenc_empty(void) {
    char out[8] = "XXXXXXX";
    url_encode_query_value(out, sizeof(out), "");
    EXPECT_STREQ(out, "");
    return 1;
}

static int test_urlenc_high_byte(void) {
    // Bytes >= 0x80 must encode as upper-case hex %XX (cast-to-unsigned path).
    char out[16] = {0};
    char src[2] = { (char)0xC3, 0 };
    url_encode_query_value(out, sizeof(out), src);
    EXPECT_STREQ(out, "%C3");
    return 1;
}

static int test_urlenc_truncates_on_full_buffer(void) {
    // dstsz too small to hold a full %XX escape → stop early, stay terminated,
    // never write past dst[dstsz-1]. "&" needs 3 bytes; with dstsz=3 the
    // `o + 3 >= dstsz` guard refuses to start it, so output is empty.
    char out[3] = { 'Z', 'Z', 'Z' };
    url_encode_query_value(out, sizeof(out), "&");
    EXPECT_STREQ(out, "");
    EXPECT_INT(out[0], 0);
    return 1;
}

static int test_urlenc_partial_then_truncate(void) {
    // "ab&" into dstsz=4: 'a','b' fit (o=2), then '&' needs o+3=5 >= 4 → stop.
    char out[4];
    memset(out, 'X', sizeof(out));
    url_encode_query_value(out, sizeof(out), "ab&");
    EXPECT_STREQ(out, "ab");
    EXPECT_INT(out[2], 0);
    return 1;
}

static int test_urlenc_zero_dstsz(void) {
    // dstsz == 0 must be a no-op (no buffer to terminate).
    char out[2] = { 'Q', 'Q' };
    url_encode_query_value(out, 0, "hello");
    EXPECT_INT(out[0], 'Q');   // untouched
    return 1;
}

// ----------------------------------------------------------------------------
// clamp_u32  (V2.5.31 — saturating uint64->uint32 µs-delta cast, tube_logic.h)
// ----------------------------------------------------------------------------

// V2.8.8: expected values are plain UINT32_MAX, no longer (long)UINT32_MAX —
// where `long` is 32 bits (64-bit Windows, the ILP32 -m32 leg, the target)
// that cast wrapped to -1, and the old long-typed EXPECT_INT wrapped the
// actual value identically, so the compare only matched by accident.
static int test_clamp_u32_below_max(void) {
    EXPECT_INT(clamp_u32(0), 0);
    EXPECT_INT(clamp_u32(190), 190);
    EXPECT_INT(clamp_u32(UINT32_MAX - 1), UINT32_MAX - 1);
    return 1;
}

static int test_clamp_u32_at_max(void) {
    EXPECT_INT(clamp_u32((uint64_t)UINT32_MAX), UINT32_MAX);
    return 1;
}

static int test_clamp_u32_above_max_saturates(void) {
    // The >71.6-min wrap case: a bare (uint32_t) cast would wrap to a small
    // value; clamp_u32 must saturate to UINT32_MAX so the edge reads as
    // "maximally separated" and never spuriously trips the dead-time guard.
    EXPECT_INT(clamp_u32((uint64_t)UINT32_MAX + 1), UINT32_MAX);
    EXPECT_INT(clamp_u32((uint64_t)UINT32_MAX + 1000000), UINT32_MAX);
    EXPECT_INT(clamp_u32(0xFFFFFFFFFFFFFFFFull), UINT32_MAX);
    return 1;
}

// ----------------------------------------------------------------------------
// counts_to_cpm / counts_to_usvph  (V2.8.52)
// ----------------------------------------------------------------------------

static int test_counts_to_cpm(void) {
    EXPECT_INT(counts_to_cpm(384, 240090), 96);          // 95.96; was cut off to 95
    EXPECT_INT(counts_to_cpm(237, 150000), 95);          // 94.8
    EXPECT_INT(counts_to_cpm(1, 120000), 1);             // exactly 0.5 goes up
    EXPECT_INT(counts_to_cpm(1, 150000), 0);             // 0.4
    EXPECT_INT(counts_to_cpm(5, 0), 0);                  // no time yet: no division
    EXPECT_INT(counts_to_cpm(100000, 60000), 100000);    // 6e9 needs 64 bits
    EXPECT_INT(counts_to_cpm(UINT32_MAX, 1), UINT32_MAX);   // saturates
    return 1;
}

static int test_counts_to_usvph(void) {
    EXPECT_TRUE(fabsf(counts_to_usvph(237, 150000, TUBE_TYPE_SI22G) - 0.12867f) < 1e-4f);
    EXPECT_TRUE(counts_to_usvph(1, 150000, TUBE_TYPE_SI22G) > 0.0f);   // 0.4 CPM still has a dose
    EXPECT_TRUE(counts_to_usvph(237, 150000, TUBE_TYPE_UNKNOWN) <= 0.0f);
    EXPECT_TRUE(counts_to_usvph(5, 0, TUBE_TYPE_SI22G) <= 0.0f);
    return 1;
}

// ----------------------------------------------------------------------------
// gmc_classify  (V2.5.30 dead-time-guard decision, extracted V2.5.31)
// ----------------------------------------------------------------------------

static int test_gmc_guard_off_counts_when_past_gate(void) {
    // guard_us==0 disables the guard: past_gate decides count vs reject.
    EXPECT_INT(gmc_classify(100, true,  0), GMC_COUNT);
    EXPECT_INT(gmc_classify(100, false, 0), GMC_REJECT);
    return 1;
}

static int test_gmc_first_edge_never_guarded(void) {
    // First-ever edge: edt == UINT32_MAX → never <= any guard window → counts.
    EXPECT_INT(gmc_classify(UINT32_MAX, true, 3000), GMC_COUNT);
    return 1;
}

static int test_gmc_guard_blocks_inside_window(void) {
    // Edge inside the guard window AND past the 190µs gate = a real count the
    // guard cost us → GUARD_REMOVED (the guard's true marginal effect).
    EXPECT_INT(gmc_classify(2000, true, 3000), GMC_GUARD_REMOVED);
    // Boundary: edt == guard_us is INSIDE the window (<=), so still blocked.
    EXPECT_INT(gmc_classify(3000, true, 3000), GMC_GUARD_REMOVED);
    return 1;
}

static int test_gmc_guard_block_subgate_is_reject_not_removed(void) {
    // Inside the guard window but NOT past the gate (sub-190µs afterpulse): the
    // fixed gate already owns it, so it's a plain REJECT, not GUARD_REMOVED —
    // this is exactly the "don't double-credit" fix from review #1.
    EXPECT_INT(gmc_classify(120, false, 3000), GMC_REJECT);
    return 1;
}

static int test_gmc_outside_window_counts(void) {
    // edt beyond the guard window and past the gate → normal count.
    EXPECT_INT(gmc_classify(3001, true, 3000), GMC_COUNT);
    return 1;
}

// ----------------------------------------------------------------------------
// guard_effective_us  (V2.5.30 mutual-exclusion policy; pcnt_filter wins)
// ----------------------------------------------------------------------------

static int test_guard_eff_disabled_is_zero(void) {
    EXPECT_INT(guard_effective_us(false, false, 3000), 0);
    return 1;
}

static int test_guard_eff_pcnt_wins(void) {
    // Enabled but pcnt_filter on → guard suppressed (pcnt is authoritative).
    EXPECT_INT(guard_effective_us(true, true, 3000), 0);
    return 1;
}

static int test_guard_eff_enabled_returns_window(void) {
    EXPECT_INT(guard_effective_us(true, false, 3000), 3000);
    EXPECT_INT(guard_effective_us(true, false, 200), 200);
    return 1;
}

// ----------------------------------------------------------------------------
// hv_blank_hit  (V2.6.29 HV blanking window — phantom-pulse suppression)
// ----------------------------------------------------------------------------

static int test_blank_off_never_hits(void) {
    // blank_us==0 disables the window — even a gap of 0 (edge exactly at the
    // FET turn-off instant) must not be blanked.
    EXPECT_INT(hv_blank_hit(0, 0), 0);
    EXPECT_INT(hv_blank_hit(10, 0), 0);
    return 1;
}

static int test_blank_hits_inside_window(void) {
    // The measured phantom delay band (3-16µs after FET turn-off) falls inside
    // the default 30µs window. Boundary: gap == blank_us is INSIDE (<=), same
    // convention as the dead-time guard's edt <= guard_us.
    EXPECT_INT(hv_blank_hit(10, 30), 1);
    EXPECT_INT(hv_blank_hit(3, 30), 1);
    EXPECT_INT(hv_blank_hit(30, 30), 1);
    return 1;
}

static int test_blank_misses_outside_window(void) {
    // A genuine tube pulse arriving after the window must count normally.
    EXPECT_INT(hv_blank_hit(31, 30), 0);
    EXPECT_INT(hv_blank_hit(1000000, 30), 0);
    return 1;
}

static int test_blank_no_hv_pulse_yet_never_hits(void) {
    // Before the first HV pulse the ISR passes UINT32_MAX (same first-edge
    // convention as edt), which can never be <= any window in range.
    EXPECT_INT(hv_blank_hit(UINT32_MAX, 1000), 0);
    return 1;
}

// ----------------------------------------------------------------------------
// tube_count_pin_for  (V2.8.10 Rev C V2/V3 carrier select)
// ----------------------------------------------------------------------------

static int test_count_pin_for_carrier(void) {
    // 3 selects the V3 pad; every other value, including garbage that could
    // only come from a corrupted NVS byte, keeps the V2 pin every deployed
    // carrier uses. A board without a V3 pin (-1) never moves.
    EXPECT_INT(tube_count_pin_for(2, 14, 7), 14);
    EXPECT_INT(tube_count_pin_for(3, 14, 7), 7);
    EXPECT_INT(tube_count_pin_for(3, 14, -1), 14);
    EXPECT_INT(tube_count_pin_for(0, 14, 7), 14);
    EXPECT_INT(tube_count_pin_for(255, 14, 7), 14);
    EXPECT_INT(tube_count_pin_for(3, 7, 44), 44);   // XIAO ESP32-S3 pair
    return 1;
}

static int test_blank_eff_disabled_is_zero(void) {
    EXPECT_INT(blank_effective_us(false, false, 30), 0);
    EXPECT_INT(blank_effective_us(false, true, 30), 0);
    return 1;
}

static int test_blank_eff_pcnt_composes(void) {
    // THE policy pin of the V2.6.29 subtract-mode rework (Fable review
    // MINOR-2): unlike the guard, blanking is NOT suppressed by pcnt_filter —
    // it composes via the subtract mode. The first V2.6.29 cut routed
    // config_effective_blank_us through guard_effective_us (pcnt-superseded);
    // a regression back to that policy fails this case.
    EXPECT_INT(blank_effective_us(true, true, 30), 30);
    EXPECT_INT(blank_effective_us(true, false, 30), 30);
    return 1;
}

// ----------------------------------------------------------------------------
// pcnt_blank_wide  (V2.6.31 width-aware subtract — phantom width is
// temperature-dependent, see tube_logic.h; numbers below are real field-node cycles)
// ----------------------------------------------------------------------------

static int test_bwide_cool_phantoms_wide(void) {
    // Cool tube: width filter removed nothing, all 18 phantoms passed it and
    // sit inside the PCNT count → subtract all 18 (V2.6.29 behavior preserved).
    // (field-node night cycle: pcnt=230, isr=212, blanked=18 → removed 0 → wide 18.)
    EXPECT_INT(pcnt_blank_wide(230, 212, 18), 18);
    return 1;
}

static int test_bwide_warm_phantoms_narrow(void) {
    // Warm tube: phantoms shrank under the 4 µs tooth, the width filter
    // already dropped all 18 → nothing left in pcnt to subtract. This is the
    // double-subtract case the V2.6.29 code got wrong (−6 CPM warm afternoons).
    // (field-node afternoon cycle: pcnt=212, isr=212, blanked=18 → removed 18 → wide 0.)
    EXPECT_INT(pcnt_blank_wide(212, 212, 18), 0);
    return 1;
}

static int test_bwide_mixed_proportional(void) {
    // Shoulder-hours cycle: 8 of 18 phantoms narrow (removed), 10 still wide.
    EXPECT_INT(pcnt_blank_wide(222, 212, 18), 10);
    return 1;
}

static int test_bwide_removed_exceeds_blanked_clamps(void) {
    // Width filter removed MORE than the phantom tally (real narrow pulses /
    // glitch floor on top, the XIAO-class population): wide clamps to 0, never
    // wraps — the subtraction must not manufacture negative counts.
    EXPECT_INT(pcnt_blank_wide(200, 212, 18), 0);
    return 1;
}

static int test_bwide_pcnt_exceeds_isr_pileup(void) {
    // PCNT sees pulses the ISR's 190 µs gate absorbed (pileup): pcnt > isr+B,
    // removed clamps to 0 → subtract the full blanked tally, exactly the
    // V2.6.29 behavior (and no uint32 underflow in the removed term).
    EXPECT_INT(pcnt_blank_wide(235, 212, 18), 18);
    return 1;
}

static int test_bwide_blanking_off_is_noop(void) {
    // blanked==0 (blanking disabled or clean board) → nothing to subtract,
    // whatever the width filter did.
    EXPECT_INT(pcnt_blank_wide(230, 212, 0), 0);
    EXPECT_INT(pcnt_blank_wide(212, 230, 0), 0);
    return 1;
}

static int test_bwide_zero_cycle(void) {
    // Dead-quiet cycle (tube fault / startup): all zeros must yield zero.
    EXPECT_INT(pcnt_blank_wide(0, 0, 0), 0);
    return 1;
}

// ----------------------------------------------------------------------------
// lorawan_codec  (V2.6.23-dev T3 — pure payload/hex helpers, V1.9 byte-compat)
// ----------------------------------------------------------------------------

static int test_lw_hex_decode(void) {
    uint8_t b[4];
    if (!lw_hex_decode("DeadBeef", b, 4)) return 0;
    if (b[0] != 0xDE || b[3] != 0xEF) return 0;
    if (lw_hex_decode("DEADBEE", b, 4))  return 0;  // too short
    if (lw_hex_decode("DEADBEEFAA", b, 4)) return 0; // too long
    if (lw_hex_decode("DEADBEEG", b, 4)) return 0;  // bad char
    return 1;
}

static int test_lw_eui_from_hex(void) {
    uint64_t v = 0;
    if (!lw_eui_from_hex("70B3D57ED0001234", &v)) return 0;
    if (v != 0x70B3D57ED0001234ULL) return 0;
    if (lw_eui_from_hex("70B3", &v)) return 0;      // wrong length
    return 1;
}

static int test_lw_pack_version(void) {
    if (lw_pack_version("V2.6.23") != ((2u<<12)|(6u<<4)|15u)) return 0; // patch clamped
    if (lw_pack_version("V2.6.7")  != ((2u<<12)|(6u<<4)|7u))  return 0;
    if (lw_pack_version("garbage") != 0) return 0;
    return 1;
}

static int test_lw_build_port1(void) {
    uint8_t p[10];
    lw_build_port1(p, 0x01020304u, 0x00A0B0C0u & 0xFFFFFFu, 0x2617u, 3);
    if (p[0]!=0x01||p[1]!=0x02||p[2]!=0x03||p[3]!=0x04) return 0; // counts BE
    if (p[4]!=0xA0||p[5]!=0xB0||p[6]!=0xC0) return 0;             // dt u24 BE
    if (p[7]!=0x26||p[8]!=0x17) return 0;                          // version BE
    if (p[9]!=3) return 0;                                         // tube nbr
    // Saturation: dt_ms >= 2^24 must clamp to 0xFFFFFF (V2 clamps where
    // V1.9 silently wrapped — see lorawan_codec.h).
    lw_build_port1(p, 1, 0x2000000u, 0x2617u, 3);
    if (p[4] != 0xFF || p[5] != 0xFF || p[6] != 0xFF) return 0;
    return 1;
}

static int test_lw_build_port2(void) {
    uint8_t p[5];
    // 21.7 C, 48.5 %, 101325 Pa -> temp*10=217, hum*2=97, 101325/10=10132
    if (!lw_build_port2(p, 21.7f, 48.5f, 101325.0f)) return 0;
    if (p[0]!=(217>>8) || p[1]!=(217&0xFF)) return 0;
    if (p[2]!=97) return 0;
    if (p[3]!=(10132>>8) || p[4]!=(10132&0xFF)) return 0;
    // negative temperature: -5.5 C -> -55 as s16 BE
    if (!lw_build_port2(p, -5.5f, 10.0f, 90000.0f)) return 0;
    if (p[0]!=0xFF || p[1]!=(uint8_t)(-55)) return 0;
    // Saturation: pressure/10 >= 65536 must clamp to 0xFFFF (700000 Pa
    // -> 70000 > 65535).
    if (!lw_build_port2(p, 0.0f, 0.0f, 700000.0f)) return 0;
    if (p[3] != 0xFF || p[4] != 0xFF) return 0;
    return 1;
}

// V2.8.27: NaN / infinity are refused (no port 2, `out` untouched); finite
// values beyond the field saturate instead of wrapping; every physical value
// keeps the V1.9 bytes.
static int test_lw_build_port2_nonfinite_and_range(void) {
    uint8_t p[5];
    const float bad[][3] = {
        {NAN, 50.0f, 101325.0f}, {20.0f, NAN, 101325.0f}, {20.0f, 50.0f, NAN},
        {20.0f, INFINITY, 101325.0f}, {-INFINITY, 50.0f, 101325.0f},
    };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        memset(p, 0xAA, sizeof p);
        EXPECT_TRUE(!lw_build_port2(p, bad[i][0], bad[i][1], bad[i][2]));
        for (int k = 0; k < 5; k++) EXPECT_INT(p[k], 0xAA);
    }
    // temp saturates at the s16 limits (1e30f and FLT_MAX overflow the product)
    EXPECT_TRUE(lw_build_port2(p, 1e30f, 50.0f, 101325.0f));
    EXPECT_INT(p[0], 0x7F); EXPECT_INT(p[1], 0xFF);
    EXPECT_TRUE(lw_build_port2(p, FLT_MAX, 50.0f, 101325.0f));
    EXPECT_INT(p[0], 0x7F); EXPECT_INT(p[1], 0xFF);
    EXPECT_TRUE(lw_build_port2(p, -1e30f, 50.0f, 101325.0f));
    EXPECT_INT(p[0], 0x80); EXPECT_INT(p[1], 0x00);
    // hum saturates to one byte instead of wrapping (130 % was 0x04, -5 % was 0xF6)
    EXPECT_TRUE(lw_build_port2(p, 20.0f, 1e30f, 101325.0f));  EXPECT_INT(p[2], 0xFF);
    EXPECT_TRUE(lw_build_port2(p, 20.0f, FLT_MAX, 101325.0f)); EXPECT_INT(p[2], 0xFF);
    EXPECT_TRUE(lw_build_port2(p, 20.0f, 130.0f, 101325.0f)); EXPECT_INT(p[2], 0xFF);
    EXPECT_TRUE(lw_build_port2(p, 20.0f, -5.0f, 101325.0f));  EXPECT_INT(p[2], 0x00);
    // physical values: unchanged bytes
    EXPECT_TRUE(lw_build_port2(p, 21.7f, 0.0f, 101325.0f));
    EXPECT_INT(p[0], 0x00); EXPECT_INT(p[1], 0xD9); EXPECT_INT(p[2], 0x00);
    EXPECT_TRUE(lw_build_port2(p, -40.0f, 48.5f, 101325.0f));
    EXPECT_INT(p[0], 0xFE); EXPECT_INT(p[1], 0x70); EXPECT_INT(p[2], 0x61);
    EXPECT_TRUE(lw_build_port2(p, 3276.75f, 127.5f, 101325.0f));
    EXPECT_INT(p[0], 0x7F); EXPECT_INT(p[1], 0xFF); EXPECT_INT(p[2], 0xFF);
    return 1;
}

// ----------------------------------------------------------------------------
// lorawan_sched  (V2.8.14 — SF interval table, port-2 cadence, fixed DR,
// Class A frame filter)
// ----------------------------------------------------------------------------

static int test_lw_sched_interval(void) {
    // The user's table: SF7 4, SF8 7, SF9 12, SF10 22, SF11/SF12 30 min.
    EXPECT_INT(lw_sched_interval_ms(7),  240000);
    EXPECT_INT(lw_sched_interval_ms(8),  420000);
    EXPECT_INT(lw_sched_interval_ms(9),  720000);
    EXPECT_INT(lw_sched_interval_ms(10), 1320000);
    EXPECT_INT(lw_sched_interval_ms(11), 1800000);
    EXPECT_INT(lw_sched_interval_ms(12), 1800000);
    // Edges: no SF (FSK, 0) -> SF7 row; above 12 -> SF12 row.
    EXPECT_INT(lw_sched_interval_ms(0),  240000);
    EXPECT_INT(lw_sched_interval_ms(5),  240000);
    EXPECT_INT(lw_sched_interval_ms(13), 1800000);
    // Every row stays inside the 24-bit dt field of the port-1 frame.
    for (unsigned sf = 0; sf < 16; sf++) {
        EXPECT_TRUE(lw_sched_interval_ms((uint8_t)sf) < 0xFFFFFFu);
    }
    return 1;
}

static int test_lw_sched_port2_due(void) {
    // Environment-only node: every cycle, whatever the gap.
    EXPECT_TRUE(lw_sched_port2_due(false, true, 100, 99));
    EXPECT_TRUE(lw_sched_port2_due(false, false, 0, 0));
    // Geiger + environment: the first one is due ...
    EXPECT_TRUE(lw_sched_port2_due(true, false, 50, 0));
    // ... then at most once per hour (with 2 min of slack).
    EXPECT_TRUE(!lw_sched_port2_due(true, true, 1000 + 1800, 1000));   // 30 min: no
    EXPECT_TRUE(!lw_sched_port2_due(true, true, 1000 + 3479, 1000));   // 58 min - 1 s: no
    EXPECT_TRUE(lw_sched_port2_due(true, true, 1000 + 3480, 1000));    // 58 min: yes
    EXPECT_TRUE(lw_sched_port2_due(true, true, 1000 + 3599, 1000));    // a 30-min cycle a few s early
    // Across the 32-bit uptime wrap (unsigned difference).
    EXPECT_TRUE(lw_sched_port2_due(true, true, 3000u, 0xFFFFFFFFu - 1000u));
    EXPECT_TRUE(!lw_sched_port2_due(true, true, 100u, 0xFFFFFFFFu - 100u));
    return 1;
}

static int test_lw_sched_fixed_dr(void) {
    uint8_t dr = 99;
    EXPECT_TRUE(!lw_sched_fixed_dr(0, &dr));   // ADR
    EXPECT_INT(dr, 99);                        // untouched
    EXPECT_TRUE(lw_sched_fixed_dr(1, &dr));
    EXPECT_INT(dr, 0);                         // setting 1 = DR0
    EXPECT_TRUE(lw_sched_fixed_dr(6, &dr));
    EXPECT_INT(dr, 5);                         // setting 6 = DR5
    EXPECT_TRUE(!lw_sched_fixed_dr(7, &dr));   // out of range (corrupt NVS) -> ADR
    EXPECT_TRUE(!lw_sched_fixed_dr(255, &dr));
    EXPECT_TRUE(!lw_sched_fixed_dr(3, NULL));
    return 1;
}

// V2.8.15 radio-turn rule: no WiFi upload (round or FTPS) while a LoRaWAN
// exchange is on air, and no exchange while one runs.
static int test_radio_turn_rule(void) {
    // LoRaWAN exchange: needs no round running/queued and no FTPS
    EXPECT_TRUE(rt_lorawan_may_start(true, false));
    EXPECT_TRUE(!rt_lorawan_may_start(false, false));   // round running or queued
    EXPECT_TRUE(!rt_lorawan_may_start(true, true));     // FTPS running
    EXPECT_TRUE(!rt_lorawan_may_start(false, true));
    // FTPS: the old tx_is_idle() rule plus no exchange on air
    EXPECT_TRUE(rt_ftps_may_start(true, false, false));
    EXPECT_TRUE(!rt_ftps_may_start(false, false, false));   // unchanged pre-V2.8.15 rule
    EXPECT_TRUE(!rt_ftps_may_start(true, true, false));     // exchange on air
    // V2.8.38: and no firmware update in progress, even with everything else
    // idle — the case that let an upload start during the OTA's wait.
    EXPECT_TRUE(!rt_ftps_may_start(true, false, true));
    EXPECT_TRUE(!rt_ftps_may_start(false, true, true));
    // WiFi upload round: only an exchange on air holds it back
    EXPECT_TRUE(rt_tx_round_may_start(false));
    EXPECT_TRUE(!rt_tx_round_may_start(true));
    return 1;
}

// V2.8.39 FTP due times across the 32-bit millisecond uptime wrap: a due
// time that waits (FTP off, or held back until WiFi and the clock are ready)
// must still read "due" after any length of wait once ftp_due_fresh() is
// applied each pass; without it, more than ~24.9 days of waiting read
// "not due" (the V2.8.38 bug).
static int test_ftp_due_rule(void) {
    // Basics, incl. across the wrap
    EXPECT_TRUE(ftp_due_reached(1000u, 1000u));
    EXPECT_TRUE(ftp_due_reached(1001u, 1000u));
    EXPECT_TRUE(!ftp_due_reached(999u, 1000u));
    EXPECT_TRUE(ftp_due_reached(5u, 0xFFFFFFF0u));            // due just before the wrap
    EXPECT_TRUE(!ftp_due_reached(0xFFFFFFF0u, 5u));           // due just after it
    EXPECT_TRUE(ftp_due_fresh(2000u, 1000u) == 2000u);        // passed -> now
    EXPECT_TRUE(ftp_due_fresh(500u, 1000u) == 1000u);         // ahead -> unchanged
    EXPECT_TRUE(ftp_due_fresh(1000u, 1000u) == 1000u);
    // 30 days of waiting in 1-minute passes, from a start uptime chosen so
    // the wait crosses the 49.7-day wrap.
    const uint32_t step = 60u * 1000u;
    uint32_t now = 0xC0000000u;                    // ~37 days of uptime
    uint32_t due_fresh = now, due_old = now;
    for (int i = 0; i < 30 * 24 * 60; i++) {
        now += step;                               // wraps past 0xFFFFFFFF
        due_fresh = ftp_due_fresh(now, due_fresh);
        EXPECT_TRUE(ftp_due_reached(now, due_fresh));   // due on every pass
    }
    EXPECT_TRUE(ftp_due_reached(now, due_fresh));
    // Old behaviour (due time left frozen): after 30 days it reads "not due"
    EXPECT_TRUE(!ftp_due_reached(now, due_old));
    // V2.8.40 interval change: last attempt at 10 h uptime, 1440 min -> due
    // 34 h; switched to 60 min it is due at 11 h (already passed at 12 h).
    const uint32_t h = 3600u * 1000u;
    const uint32_t due_1440 = 10u * h + 1440u * 60000u;
    EXPECT_TRUE(ftp_due_rebase(due_1440, 1440u, 60u) == 11u * h);
    EXPECT_TRUE(ftp_due_reached(12u * h, ftp_due_rebase(due_1440, 1440u, 60u)));
    EXPECT_TRUE(!ftp_due_reached(12u * h, due_1440));          // without the re-base
    EXPECT_TRUE(ftp_due_rebase(11u * h, 60u, 1440u) == 34u * h); // and back
    EXPECT_TRUE(ftp_due_rebase(due_1440, 1440u, 1440u) == due_1440);
    // Across the wrap: last attempt 1 h before it, 60 -> 120 min
    const uint32_t last = 0u - h;
    EXPECT_TRUE(ftp_due_rebase(last + 60u * 60000u, 60u, 120u) == last + 2u * h);
    EXPECT_TRUE(!ftp_due_reached(last + 90u * 60000u, ftp_due_rebase(last + h, 60u, 120u)));
    return 1;
}

// --- wifi_outage.h (V2.8.49) -------------------------------------------------

// A real 9.9 min outage of a node on a weak link: ms since the previous
// disconnect and its reason code. It holds an association without an IP address
// (the 104 s step) and one failed key handshake (15).
static const struct { uint32_t step_ms; uint8_t reason; } k_real_outage[] = {
    {0,200},{2411,201},{2413,201},{2413,201},{2412,201},{2414,201},{2412,201},{2413,201},
    {2413,201},{2413,201},{8788,2},{2413,201},{2413,201},{2413,201},{2413,201},{2413,201},
    {2412,201},{2413,201},{2413,201},{2413,201},{2413,201},{2413,201},{2413,201},{2413,201},
    {2413,201},{2412,201},{2413,201},{2413,201},{2413,201},{2413,201},{2413,201},{2412,201},
    {2413,201},{2413,201},{2413,201},{2413,201},{2413,201},{6670,2},{3915,4},{2413,201},
    {2413,201},{104087,200},{2413,201},{2412,201},{2413,201},{2413,201},{2413,201},{2412,201},
    {2413,201},{2414,201},{2414,201},{2413,201},{2413,201},{2413,201},{2413,201},{2412,201},
    {2413,201},{2413,201},{2413,201},{2413,201},{2412,201},{2413,201},{2413,201},{2413,201},
    {2413,201},{2413,201},{2413,201},{2413,201},{2412,201},{2413,201},{2413,201},{2413,201},
    {2413,201},{2412,201},{2413,201},{2413,201},{2413,201},{2413,201},{2413,201},{2412,201},
    {2413,201},{2413,201},{2413,201},{2413,201},{2413,201},{2413,201},{2412,201},{2413,201},
    {2413,201},{2413,201},{6417,2},{6674,2},{2413,201},{2412,201},{2413,201},{2413,201},
    {4918,2},{2412,201},{2413,201},{2413,201},{2413,201},{2413,201},{2413,201},{7991,15},
    {6673,2},{2413,201},{2413,201},{2413,201},{2412,201},{2413,201},{2413,201},{2413,201},
    {2413,201},{6672,2},{2413,201},{2413,201},{2413,201},{2413,201},{2412,201},{2413,201},
    {2412,201},{2413,201},{2413,201},{2413,201},{6676,2},{2413,201},{4921,2},{6669,2},
    {2413,201},{2412,201},{2413,201},{2413,201},{2413,201},{6680,2},{6672,2},{2413,201},
    {2413,201},{2413,201},{2412,201},{6670,2},{2413,201},{2413,201},{2412,201},{6672,2},
    {2413,201},{2413,201},{6673,2},{2413,201},{6671,2},{2413,201},{2412,201},{2413,201},
    {6672,2},
};

// Replay of that outage: which disconnects are logged, and the summary lines.
static int test_wifi_outage_real_replay(void) {
    static const uint32_t k_detail[] = {1, 2, 3, 11, 39, 104};
    static const char *const k_summary[] = {
        "WiFi still down: 1 min, 24 disconnects (201: 22, 200: 1, 2: 1)",
        "WiFi still down: 3 min, 42 disconnects (201: 37, 200: 2, 2: 2, 4: 1)",
        "WiFi still down: 4 min, 67 disconnects (201: 62, 200: 2, 2: 2, 4: 1)",
        "WiFi still down: 5 min, 91 disconnects (201: 85, 2: 3, 200: 2, 4: 1)",
        "WiFi still down: 6 min, 109 disconnects (201: 99, 2: 6, 200: 2, 4: 1, 15: 1)",
        "WiFi still down: 7 min, 128 disconnects (201: 114, 2: 10, 200: 2, 4: 1, 15: 1)",
        "WiFi still down: 8 min, 146 disconnects (201: 128, 2: 14, 200: 2, 4: 1, 15: 1)",
    };
    const size_t n_detail  = sizeof k_detail / sizeof k_detail[0];
    const size_t n_summary = sizeof k_summary / sizeof k_summary[0];
    const size_t n_all     = sizeof k_real_outage / sizeof k_real_outage[0];
    wifi_outage_t o = {0};
    char line[WIFI_OUTAGE_LINE_MAX];
    int64_t now = 7200 * 1000000LL;   // two hours after boot
    size_t d = 0, s = 0;
    for (size_t i = 0; i < n_all; i++) {
        now += k_real_outage[i].step_ms * 1000LL;
        const wifi_outage_log_t log = wifi_outage_disconnect(&o, now, k_real_outage[i].reason);
        if (log.detail) {
            EXPECT_TRUE(d < n_detail);
            EXPECT_INT(i + 1, k_detail[d]);
            d++;
        }
        if (log.summary) {
            EXPECT_TRUE(s < n_summary);
            wifi_outage_line(&o, now, line, sizeof line);
            EXPECT_STREQ(line, k_summary[s]);
            s++;
        }
    }
    EXPECT_INT(d, n_detail);
    EXPECT_INT(s, n_summary);
    now += 48863 * 1000LL;            // last disconnect to GOT_IP
    EXPECT_TRUE(wifi_outage_end(&o));
    wifi_outage_line(&o, now, line, sizeof line);
    EXPECT_STREQ(line, "WiFi back after 9.9 min, 153 disconnects "
                       "(201: 132, 2: 17, 200: 2, 4: 1, 15: 1)");
    return 1;
}

// Start and end of outages: GOT_IP without an outage, and a second outage that
// must not inherit anything from the first.
static int test_wifi_outage_start_and_end(void) {
    wifi_outage_t o = {0};
    char line[WIFI_OUTAGE_LINE_MAX];
    EXPECT_TRUE(!wifi_outage_end(&o));          // first GOT_IP after boot
    EXPECT_INT(o.number, 0);

    int64_t now = 5 * 1000000LL;
    EXPECT_TRUE(wifi_outage_disconnect(&o, now, 200).detail);
    EXPECT_INT(o.number, 1);
    // Exactly 60 s after the start: the first summary, 1 us earlier not yet.
    EXPECT_TRUE(!wifi_outage_disconnect(&o, now + WIFI_OUTAGE_SUMMARY_US - 1, 200).summary);
    EXPECT_TRUE(wifi_outage_disconnect(&o, now + WIFI_OUTAGE_SUMMARY_US, 200).summary);
    EXPECT_TRUE(!wifi_outage_disconnect(&o, now + WIFI_OUTAGE_SUMMARY_US + 1, 200).detail);
    EXPECT_TRUE(wifi_outage_disconnect(&o, now + WIFI_OUTAGE_SUMMARY_US + 2, 15).detail);
    EXPECT_TRUE(wifi_outage_end(&o));
    EXPECT_TRUE(!wifi_outage_end(&o));          // DHCP renewed the address

    now += 3600 * 1000000LL;
    const wifi_outage_log_t log = wifi_outage_disconnect(&o, now, 200);
    EXPECT_TRUE(log.detail && !log.summary);    // the first three are logged again
    EXPECT_INT(o.number, 2);
    EXPECT_TRUE(wifi_outage_end(&o));
    wifi_outage_line(&o, now + 24 * 1000000LL, line, sizeof line);
    EXPECT_STREQ(line, "WiFi back after 24 s, 1 disconnect (200: 1)");
    // Seconds up to just below a minute, then minutes.
    wifi_outage_line(&o, now + 60 * 1000000LL - 1, line, sizeof line);
    EXPECT_STREQ(line, "WiFi back after 59 s, 1 disconnect (200: 1)");
    wifi_outage_line(&o, now + 60 * 1000000LL, line, sizeof line);
    EXPECT_STREQ(line, "WiFi back after 1.0 min, 1 disconnect (200: 1)");

    // A code known from an earlier outage is new again, also after the first three.
    now += 3600 * 1000000LL;
    for (int i = 0; i < 4; i++) wifi_outage_disconnect(&o, now, 200);
    EXPECT_TRUE(wifi_outage_disconnect(&o, now, 15).detail);
    EXPECT_TRUE(!wifi_outage_disconnect(&o, now, 15).detail);
    return 1;
}

// More reason codes than the table holds, and the longest possible line.
static int test_wifi_outage_table_full_and_line_max(void) {
    wifi_outage_t o = {0};
    char line[WIFI_OUTAGE_LINE_MAX];
    for (unsigned r = 0; r < WIFI_OUTAGE_REASONS_MAX; r++) {
        EXPECT_TRUE(wifi_outage_disconnect(&o, 0, (uint8_t)(248u + r)).detail);
    }
    // A ninth code: counted as "other", no line of its own, neither time.
    EXPECT_TRUE(!wifi_outage_disconnect(&o, 0, 1).detail);
    EXPECT_TRUE(!wifi_outage_disconnect(&o, 0, 1).detail);
    wifi_outage_line(&o, 0, line, sizeof line);
    EXPECT_STREQ(line, "WiFi still down: 0 min, 10 disconnects (248: 1, 249: 1, 250: 1, "
                       "251: 1, 252: 1, 253: 1, 254: 1, 255: 1, other: 2)");
    // Longest line: 10-digit counts everywhere (8 x 10^9 wraps the total, which
    // only matters for its digits) and the longest time.
    for (unsigned i = 0; i < WIFI_OUTAGE_REASONS_MAX; i++) o.count[i] = 4000000000u;
    o.disconnects = 3000000000u;
    EXPECT_TRUE(wifi_outage_end(&o));
    wifi_outage_line(&o, 4294967295LL * 6000000LL, line, sizeof line);
    EXPECT_TRUE(strlen(line) < sizeof line - 1u);
    EXPECT_TRUE(line[strlen(line) - 1] == ')');
    EXPECT_TRUE(strstr(line, ", other: ") != NULL);
    // A small buffer truncates and stays terminated.
    char small[16];
    wifi_outage_line(&o, 0, small, sizeof small);
    EXPECT_STREQ(small, "WiFi back after");
    return 1;
}

// V2.8.50: step in only if nobody tries to connect any more.
static int test_wifi_reconnect_stalled(void) {
    const uint32_t t = 1000000u;
    // Offline and quiet: exactly from the limit on.
    EXPECT_TRUE(!wifi_reconnect_stalled(true, false, t + WIFI_STALL_MS - 1u, t));
    EXPECT_TRUE(wifi_reconnect_stalled(true, false, t + WIFI_STALL_MS, t));
    // Never while linked (waiting for DHCP) or without an outage.
    EXPECT_TRUE(!wifi_reconnect_stalled(true, true, t + 10u * WIFI_STALL_MS, t));
    EXPECT_TRUE(!wifi_reconnect_stalled(false, false, t + 10u * WIFI_STALL_MS, t));
    // A time slightly ahead of now counts as "just now".
    EXPECT_TRUE(!wifi_reconnect_stalled(true, false, t, t + 5u));
    // Across the 32-bit wrap: 50 s are not enough, 120 s are.
    const uint32_t before_wrap = UINT32_MAX - 9999u;
    EXPECT_TRUE(!wifi_reconnect_stalled(true, false, 40000u, before_wrap));
    EXPECT_TRUE(wifi_reconnect_stalled(true, false, 110000u, before_wrap));
    // A long outage with a failed attempt every 66 s (longest gap seen).
    for (uint32_t last = 0; last < 3600000u; last += 66000u) {
        EXPECT_TRUE(!wifi_reconnect_stalled(true, false, last + 66000u, last));
    }
    return 1;
}

// V2.8.41 "wait while MQTT is connecting" (FTP upload, PSA refresh) and the
// 30 s retry check.
static int test_mqtt_wait_rule(void) {
    mqtt_wait_t w = {0};
    bool started = false;
    const uint32_t cap = 25000u;
    // Not connecting: go ahead, no wait.
    EXPECT_TRUE(mqtt_wait_step(&w, false, 1000u, cap, &started) == MQTT_WAIT_NO);
    EXPECT_TRUE(!started && !w.active);
    // Connecting: hold, and the first call starts the wait.
    EXPECT_TRUE(mqtt_wait_step(&w, true, 2000u, cap, &started) == MQTT_WAIT_HOLD);
    EXPECT_TRUE(started);
    // Checked every second: hold up to the cap, then capped, and it stays
    // capped (no fresh wait) while the caller keeps checking.
    uint32_t t = 2000u;
    for (int i = 0; i < 24; i++) {
        t += 1000u;
        EXPECT_TRUE(mqtt_wait_step(&w, true, t, cap, &started) == MQTT_WAIT_HOLD);
        EXPECT_TRUE(!started);
    }
    t += 1000u;                                       // 25 s after the start
    EXPECT_TRUE(mqtt_wait_step(&w, true, t, cap, &started) == MQTT_WAIT_CAPPED);
    t += 1000u;
    EXPECT_TRUE(mqtt_wait_step(&w, true, t, cap, &started) == MQTT_WAIT_CAPPED);
    // Interrupted (not checked for 10 s, e.g. held by another gate), then a
    // new attempt: a fresh wait, not the old used-up cap (review finding 4).
    t += 10000u;
    EXPECT_TRUE(mqtt_wait_step(&w, true, t, cap, &started) == MQTT_WAIT_HOLD);
    EXPECT_TRUE(started);
    // Attempt over: go ahead, wait cleared.
    EXPECT_TRUE(mqtt_wait_step(&w, false, t + 1000u, cap, &started) == MQTT_WAIT_NO);
    EXPECT_TRUE(!w.active);
    // NULL "started" is allowed.
    EXPECT_TRUE(mqtt_wait_step(&w, true, t + 2000u, cap, NULL) == MQTT_WAIT_HOLD);
    // Retry check: 30 s after the reference (unsigned; up to 60 s ahead = not yet).
    EXPECT_TRUE(!mqtt_retry_due(1000u, 1000u, 30000u));
    EXPECT_TRUE(!mqtt_retry_due(30999u, 1000u, 30000u));
    EXPECT_TRUE(mqtt_retry_due(31000u, 1000u, 30000u));
    // Reference stored just after the caller read the time (review finding
    // 3): "not yet", not ~49 days.
    EXPECT_TRUE(!mqtt_retry_due(1000u, 1005u, 30000u));
    // Across the uptime wrap.
    EXPECT_TRUE(mqtt_retry_due(29000u, 0xFFFFFFFFu - 999u, 30000u));
    // A reference of any age is due — also older than ~24.9 days, the
    // half-range a signed difference got wrong (review B1: a node connected
    // for a month froze its retry).
    EXPECT_TRUE(mqtt_retry_due(0x80000000u, 0u, 30000u));
    EXPECT_TRUE(mqtt_retry_due(0xC0000000u, 0u, 30000u));
    EXPECT_TRUE(mqtt_retry_due(0xFFFF0000u, 0u, 30000u));
    // Up to 60 s ahead counts as "just happened"; beyond that it is old.
    EXPECT_TRUE(!mqtt_retry_due(1000u, 61000u, 30000u));       // 60000 ahead
    EXPECT_TRUE(mqtt_retry_due(1000u, 61001u, 30000u));        // 60001 ahead: old
    EXPECT_TRUE(mqtt_retry_due(1000u, 61002u, 30000u));
    return 1;
}

// V2.8.35 openSenseMap budget: another attempt only if the 2 s pause plus a
// full 25 s timeout still fit in 90 s.
static int test_osm_may_retry(void) {
    EXPECT_TRUE(osm_may_retry(0));
    EXPECT_TRUE(osm_may_retry(26000));       // after one slow connect failure (~26 s)
    EXPECT_TRUE(osm_may_retry(54000));       // after two (26 + 2 + 26 s): a third fits
    EXPECT_TRUE(osm_may_retry(63000));       // boundary: that attempt ends at exactly 90 s
    EXPECT_TRUE(!osm_may_retry(63001));
    EXPECT_TRUE(!osm_may_retry(82000));      // after three: no fourth
    // the budget arithmetic must not overflow or wrap for a huge elapsed time
    EXPECT_TRUE(!osm_may_retry((int64_t)1 << 40));
    return 1;
}

// V2.8.35: the send result codes stay distinct, and only a transport failure
// trips the breaker. rc6 gave "no answer" the value -3 that the "not
// configured, skipped" returns already used: a node with an empty Radmon
// password would have logged "Radmon: no answer, probably stored" every round.
static int test_tx_rc_classification(void) {
    EXPECT_TRUE(TX_RC_SKIPPED != TX_RC_NO_ANSWER);
    EXPECT_TRUE(TX_RC_SKIPPED != -1 && TX_RC_SKIPPED != -2);
    EXPECT_TRUE(TX_RC_NO_ANSWER != -1 && TX_RC_NO_ANSWER != -2);
    EXPECT_TRUE(strcmp(tx_rc_word(201, true), "ok") == 0);
    EXPECT_TRUE(strcmp(tx_rc_word(TX_RC_NO_ANSWER, false), "no answer, probably stored") == 0);
    EXPECT_TRUE(strcmp(tx_rc_word(TX_RC_SKIPPED, false), "error") == 0);
    EXPECT_TRUE(strcmp(tx_rc_word(-1, false), "error") == 0);
    EXPECT_TRUE(strcmp(tx_rc_word(502, false), "error") == 0);
    EXPECT_TRUE(tx_rc_counts_to_breaker(-1, false));
    EXPECT_TRUE(!tx_rc_counts_to_breaker(TX_RC_NO_ANSWER, false));
    EXPECT_TRUE(!tx_rc_counts_to_breaker(TX_RC_SKIPPED, false));
    EXPECT_TRUE(!tx_rc_counts_to_breaker(-2, false));
    EXPECT_TRUE(!tx_rc_counts_to_breaker(502, false));
    EXPECT_TRUE(!tx_rc_counts_to_breaker(200, true));
    return 1;
}

static int test_lw_sched_frame_is_ours(void) {
    // Unconfirmed data down (MHDR 0x60) for DevAddr 0x0A0B0C0D (made up), 12 B minimum frame.
    uint8_t f[33] = { 0x60, 0x0D, 0x0C, 0x0B, 0x0A, 0x00, 0x01, 0x00, 0, 0, 0, 0 };
    EXPECT_TRUE(lw_sched_frame_is_ours(true, 0x0A0B0C0Du, f, 12));
    f[0] = 0xA0;                                                     // confirmed data down
    EXPECT_TRUE(lw_sched_frame_is_ours(true, 0x0A0B0C0Du, f, 12));
    EXPECT_TRUE(!lw_sched_frame_is_ours(true, 0x0A0B0C0Cu, f, 12));  // one bit off: not ours
    EXPECT_TRUE(!lw_sched_frame_is_ours(true, 0x0A0B0C0Du, f, 11));  // shorter than any data frame
    f[0] = 0x40;                                                     // unconfirmed data UP
    EXPECT_TRUE(!lw_sched_frame_is_ours(true, 0x0A0B0C0Du, f, 12));
    f[0] = 0x61;                                                     // Major != 0: RadioLib 8.0 has no Major check
    EXPECT_TRUE(lw_sched_frame_is_ours(true, 0x0A0B0C0Du, f, 12));
    f[0] = 0x60;
    f[5] = 0x03;                                                     // FCtrl: FOptsLen 3
    EXPECT_TRUE(!lw_sched_frame_is_ours(true, 0x0A0B0C0Du, f, 14));  // 12 + 3 needed
    EXPECT_TRUE(lw_sched_frame_is_ours(true, 0x0A0B0C0Du, f, 15));
    EXPECT_TRUE(!lw_sched_frame_is_ours(true, 0x0A0B0C0Du, f, 5));   // no FCtrl byte
    f[5] = 0x00;
    // While joining: only a join accept (MHDR 0x20) of 17 or 33 B.
    f[0] = 0x20;
    EXPECT_TRUE(lw_sched_frame_is_ours(false, 0, f, 17));
    EXPECT_TRUE(lw_sched_frame_is_ours(false, 0, f, 33));
    EXPECT_TRUE(!lw_sched_frame_is_ours(false, 0, f, 18));
    EXPECT_TRUE(!lw_sched_frame_is_ours(true, 0x0A0B0C0Du, f, 17));  // joined: no join accepts
    f[0] = 0x60;
    EXPECT_TRUE(!lw_sched_frame_is_ours(false, 0x0A0B0C0Du, f, 12)); // joining: no data frames
    EXPECT_TRUE(!lw_sched_frame_is_ours(true, 0x0A0B0C0Du, NULL, 12));
    return 1;
}

// lorawan_rxobs.h (V2.8.21) — the RX-window observer and its "rx windows:" /
// "uplink OK:" text, driven with the SPI sequences RadioLib 8.0 sends (ported
// from the rxobs harness; expectations follow RadioLib 8.0: a foreign or
// unread frame never ends an exchange). DevAddrs made up.
#define RXT_OWN     0x260B1234u
#define RXT_FOREIGN 0x66492766u
static int64_t g_rxt_now = 1000000;   // 0 would read as "no TX seen yet"
static rxobs_t g_rxt;
static char    g_rxt_buf[LW_RXOBS_LINE_MAX];

static void rxt_spi(const uint8_t *o, size_t n, const uint8_t *i) { rxobs_note(&g_rxt, g_rxt_now, o, n, i); }
static uint32_t rxt_raw(double mhz) { return (uint32_t)(mhz * 33554432.0 / 32.0 + 0.5); }
static void rxt_freq(double mhz) {
    const uint32_t r = rxt_raw(mhz);
    const uint8_t o[5] = { OBS_CMD_SET_FREQ, (uint8_t)(r >> 24), (uint8_t)(r >> 16), (uint8_t)(r >> 8), (uint8_t)r };
    rxt_spi(o, 5, NULL);
}
static void rxt_sf(uint8_t sf) { const uint8_t o[2] = { OBS_CMD_SET_MOD, sf }; rxt_spi(o, 2, NULL); }
static void rxt_rx(uint32_t ms) {
    const uint32_t t = ms * 64u;
    const uint8_t o[4] = { OBS_CMD_SET_RX, (uint8_t)(t >> 16), (uint8_t)(t >> 8), (uint8_t)t };
    rxt_spi(o, 4, NULL);
}
static void rxt_irq(uint16_t f) {
    const uint8_t o[4] = { OBS_CMD_GET_IRQ, 0, 0, 0 };
    const uint8_t i[4] = { 0, 0, (uint8_t)(f >> 8), (uint8_t)f };
    rxt_spi(o, 4, i);
}
static void rxt_frame(uint8_t mhdr, uint32_t addr, size_t len) {
    uint8_t o[64] = { OBS_CMD_READ_BUFFER }, i[64] = { 0 };
    i[3] = mhdr;
    i[4] = (uint8_t)addr; i[5] = (uint8_t)(addr >> 8); i[6] = (uint8_t)(addr >> 16); i[7] = (uint8_t)(addr >> 24);
    rxt_spi(o, 3 + len, i);   // i[8] = FCtrl 0 (no FOpts)
}
// One TX as RadioLib 8.0 drives it. rx1/rx2: 0 = window not opened, 1 = timeout,
// 2 = our frame, 3 = foreign frame (read, then dropped), 4 = RX_DONE not read,
// 5 = our address with one bit flipped, 6 = with five bits flipped (both read, then dropped).
static void rxt_tx(double mhz, int rx1, int rx2) {
    rxt_sf(12); rxt_freq(mhz);
    const uint8_t tx[4] = { OBS_CMD_SET_TX, 0, 0, 0 };
    rxt_spi(tx, 4, NULL);
    g_rxt_now += 1482000;
    rxt_irq(0x0001);   // checkIrq(TX_DONE)
    const uint8_t c[3] = { OBS_CMD_CLEAR_IRQ, 0, 0 };
    rxt_spi(c, 3, NULL);
    rxt_spi(c, 3, NULL);
    const int rx[2] = { rx1, rx2 };
    for (int w = 0; w < 2; w++) {
        if (!rx[w]) continue;
        if (w == 0) { g_rxt_now += 4991000; rxt_freq(mhz); rxt_rx(2996); }
        else        { g_rxt_now += 1000000; rxt_freq(869.525); rxt_sf(9); rxt_rx(708); }
        g_rxt_now += 50000;
        if (rx[w] == 1) { rxt_irq(OBS_IRQ_TIMEOUT); continue; }
        rxt_irq(OBS_IRQ_RX_DONE | OBS_IRQ_HEADER_VALID);
        if (rx[w] != 4) {
            const uint32_t a = rx[w] == 2   ? RXT_OWN
                               : rx[w] == 5 ? (RXT_OWN ^ 0x10u)
                               : rx[w] == 6 ? (RXT_OWN ^ 0x1Fu)
                                            : RXT_FOREIGN;
            rxt_frame(0x60, a, w ? 18 : 14);
        }
    }
    g_rxt_now += 3000000;
}
static void rxt_begin(uint8_t nb_trans) {
    g_rxt.own_addr = RXT_OWN;
    rxobs_begin(&g_rxt, nb_trans);
}
// Assert the "rx windows:" text and the "uplink OK:" freqs / TX parts.
static int rxt_check(int16_t st, const char *windows, const char *freqs, const char *tx) {
    char f[OBS_MAX_REP * 7 + 8], t[48];
    rxobs_format(&g_rxt, g_rxt_buf, sizeof(g_rxt_buf), st);
    EXPECT_STREQ(g_rxt_buf, windows);
    rxobs_uplink_tx(&g_rxt, st, 1127, f, sizeof(f), t, sizeof(t));
    EXPECT_STREQ(f, freqs);
    EXPECT_STREQ(t, tx);
    return 1;
}
#define RXT_LAST_BOTH(f) " | last TX: RX1 " f " MHz SF12 opened +4991 ms (open for up to 2996 ms); RX2 869.525 MHz SF9 " \
                         "opened +6041 ms (open for up to 708 ms)"
#define RXT_LAST_RX1(f)  " | last TX: RX1 " f " MHz SF12 opened +4991 ms (open for up to 2996 ms); RX2 not opened"
// V2.8.32: RX2 skipped because RX1 delivered the valid downlink that ended the exchange.
#define RXT_LAST_RX1_DL(f) " | last TX: RX1 " f " MHz SF12 opened +4991 ms (open for up to 2996 ms); RX2 not needed"
#define RXT_TT "RX1 nothing received; RX2 nothing received"
#define RXT_FOREIGN14 "received: downlink for another device (66492766), 14 B — ignored, repeats go on"
#define RXT_UNREAD "received: frame not read (too long or too short for RadioLib) — ignored, repeats go on"

static int test_rxobs_all_timeouts(void) {   // A
    rxt_begin(3); rxt_tx(867.1, 1, 1); rxt_tx(868.5, 1, 1); rxt_tx(867.3, 1, 1);
    return rxt_check(0, "NbTrans 3 (set by network) | all 3 sent | #1 867.100, #2 868.500, #3 867.300: " RXT_TT
                     RXT_LAST_BOTH("867.300"), "867.1/868.5/867.3", "3/3");
}
static int test_rxobs_own_dl_rx1_first_repeat(void) {   // B
    rxt_begin(3); rxt_tx(867.9, 2, 0);
    return rxt_check(1, "NbTrans 3 (set by network) | stopped after 1 of 3: valid downlink in RX1 of #1 — a downlink "
                     "ends the repeats (LoRaWAN) | #1 867.900: RX1 received: downlink for this node (260b1234), 14 B; "
                     "RX2 not needed" RXT_LAST_RX1_DL("867.900"), "867.9", "1/3");
}
static int test_rxobs_foreign_frame_repeats_go_on(void) {   // C (RadioLib 8.0: dropped, st 0)
    rxt_begin(3); rxt_tx(867.9, 1, 1); rxt_tx(868.3, 3, 1); rxt_tx(868.1, 1, 1);
    return rxt_check(0, "NbTrans 3 (set by network) | all 3 sent | #1 867.900: " RXT_TT " | #2 868.300: RX1 "
                     RXT_FOREIGN14 "; RX2 nothing received | #3 868.100: " RXT_TT RXT_LAST_BOTH("868.100"),
                     "867.9/868.3/868.1", "3/3");
}
static int test_rxobs_foreign_then_own_dl(void) {   // C2: the later repeat is named
    rxt_begin(3); rxt_tx(867.9, 3, 1); rxt_tx(868.3, 2, 0);
    return rxt_check(1, "NbTrans 3 (set by network) | stopped after 2 of 3: valid downlink in RX1 of #2 — a downlink "
                     "ends the repeats (LoRaWAN) | #1 867.900: RX1 " RXT_FOREIGN14 "; RX2 nothing received | "
                     "#2 868.300: RX1 received: downlink for this node (260b1234), 14 B; RX2 not needed"
                     RXT_LAST_RX1_DL("868.300"), "867.9/868.3", "2/3");
}
static int test_rxobs_own_malformed_ends_exchange(void) {   // C3: the -1102 left on RadioLib 8.0
    rxt_begin(3); rxt_tx(867.9, 1, 1); rxt_tx(868.3, 2, 0);
    return rxt_check(-1102, "NbTrans 3 (set by network) | stopped after 2 of 3: unusable frame in RX1 of #2, -1102 "
                     "(downlink addressed to us but malformed (bad FPort or FOpts), dropped), ended them early — "
                     "LoRaWAN says only a valid downlink ends the repeats | #1 867.900: " RXT_TT " | #2 868.300: RX1 "
                     "received: downlink for this node (260b1234), 14 B; RX2 not opened" RXT_LAST_RX1("868.300"),
                     "867.9/868.3", "2/3");
}
static int test_rxobs_own_dl_rx2_last_repeat(void) {   // D
    rxt_begin(3); rxt_tx(867.9, 1, 1); rxt_tx(868.3, 1, 1); rxt_tx(868.1, 1, 2);
    return rxt_check(2, "NbTrans 3 (set by network) | all 3 sent, valid downlink in RX2 of #3 | #1 867.900, "
                     "#2 868.300: " RXT_TT " | #3 868.100: RX1 nothing received; RX2 received: downlink for "
                     "this node (260b1234), 18 B" RXT_LAST_BOTH("868.100"), "867.9/868.3/868.1", "3/3");
}
static int test_rxobs_single_tx(void) {   // E
    rxt_begin(1); rxt_tx(867.5, 1, 1);
    return rxt_check(0, "RX1 867.500 MHz SF12 opened +4991 ms after TX (open for up to 2996 ms): nothing received | "
                     "RX2 869.525 MHz SF9 opened +6041 ms (open for up to 708 ms): nothing received", "867.5", "1");
}
static int test_rxobs_single_tx_foreign(void) {   // F (RadioLib 8.0: dropped, RX2 opens, st 0)
    rxt_begin(1); rxt_tx(867.5, 3, 1);
    return rxt_check(0, "RX1 867.500 MHz SF12 opened +4991 ms after TX (open for up to 2996 ms): received: downlink for "
                     "another device (66492766), 14 B — ignored (RadioLib dropped it, the window counts as empty) | "
                     "RX2 869.525 MHz SF9 opened +6041 ms (open for up to 708 ms): nothing received", "867.5", "1");
}
// V2.8.32: the single-TX form says "RX2 not needed" only after a valid downlink
// in RX1; a kept frame that then failed its checks (here -1112 MIC) also makes
// RadioLib skip RX2, and that reads "not opened".
static int test_rxobs_single_tx_own_dl(void) {   // F2
    rxt_begin(1); rxt_tx(867.5, 2, 0);
    return rxt_check(1, "RX1 867.500 MHz SF12 opened +4991 ms after TX (open for up to 2996 ms): received: downlink for "
                     "this node (260b1234), 14 B | RX2 not needed", "867.5", "1");
}
static int test_rxobs_single_tx_own_dl_unusable(void) {   // F3
    rxt_begin(1); rxt_tx(867.5, 2, 0);
    return rxt_check(-1112, "RX1 867.500 MHz SF12 opened +4991 ms after TX (open for up to 2996 ms): received: downlink for "
                     "this node (260b1234), 14 B | RX2 not opened", "867.5", "1");
}
// V2.8.32: a DevAddr one bit off our own reads as our frame with bit errors.
static int test_rxobs_single_tx_own_bit_error(void) {   // F4 (RadioLib drops it, RX2 opens, st 0)
    rxt_begin(1); rxt_tx(867.5, 5, 1);
    return rxt_check(0, "RX1 867.500 MHz SF12 opened +4991 ms after TX (open for up to 2996 ms): received: downlink for "
                     "260b1224, possibly this node (260b1234) with bit errors, 14 B — ignored (RadioLib dropped it, "
                     "the window counts as empty) | RX2 869.525 MHz SF9 opened +6041 ms (open for up to 708 ms): "
                     "nothing received", "867.5", "1");
}
// V2.8.32: five bits off is past the 4-bit threshold: another device.
static int test_rxobs_single_tx_five_bits_off(void) {   // F5
    rxt_begin(1); rxt_tx(867.5, 6, 1);
    return rxt_check(0, "RX1 867.500 MHz SF12 opened +4991 ms after TX (open for up to 2996 ms): received: downlink for "
                     "another device (260b122b), 14 B — ignored (RadioLib dropped it, the window counts as "
                     "empty) | RX2 869.525 MHz SF9 opened +6041 ms (open for up to 708 ms): nothing received",
                     "867.5", "1");
}
// V2.8.32: a truncated line never ends in half a "—" (3 bytes in UTF-8).
static int test_rxobs_truncation_keeps_utf8_whole(void) {
    rxt_begin(1); rxt_tx(867.5, 6, 1);
    char full[LW_RXOBS_LINE_MAX], cut[LW_RXOBS_LINE_MAX];
    rxobs_format(&g_rxt, full, sizeof(full), 0);
    const char *dash = strstr(full, "\xe2\x80\x94");
    EXPECT_TRUE(dash != NULL);
    const size_t pos = (size_t)(dash - full);
    for (size_t extra = 1; extra <= 2; extra++) {   // 1 or 2 of the dash's 3 bytes would fit
        rxobs_format(&g_rxt, cut, pos + extra + 1, 0);
        EXPECT_TRUE(strlen(cut) == pos);
        EXPECT_TRUE(strncmp(cut, full, pos) == 0);
    }
    rxobs_format(&g_rxt, cut, pos + 4, 0);   // the whole dash fits: kept
    EXPECT_TRUE(strlen(cut) == pos + 3);
    return 1;
}
static int test_rxobs_rx_window_missed(void) {   // G
    rxt_begin(3); rxt_tx(867.9, 1, 1); rxt_tx(868.3, 1, 0);
    return rxt_check(-1105, "NbTrans 3 (set by network) | stopped at TX 2 of 3: -1105 (RX window missed: RX1 held "
                     "open past RX2, or too late) | #1 867.900: " RXT_TT " | #2 868.300: RX1 nothing received; "
                     "RX2 not opened" RXT_LAST_RX1("868.300"), "867.9/868.3", "2/3");
}
static int test_rxobs_nested_mac_only(void) {   // K
    rxt_begin(3); rxt_tx(867.9, 2, 0); rxt_tx(868.3, 1, 1); rxt_tx(868.5, 1, 1); rxt_tx(867.1, 1, 1);
    return rxt_check(1, "NbTrans 3 (set by network) | stopped after 1 of 3: valid downlink in RX1 of #1 — a downlink "
                     "ends the repeats (LoRaWAN); then 3 TX of a MAC-only uplink (M1..: RadioLib sends MAC answers "
                     "that do not fit the next frame on their own) | #1 867.900: RX1 received: downlink for this node "
                     "(260b1234), 14 B; RX2 not needed | M1 868.300, M2 868.500, M3 867.100: " RXT_TT
                     RXT_LAST_BOTH("867.100"), "867.9", "1/3 +3 MAC-only (from FCnt 1128)");
}
static int test_rxobs_nested_mac_only_nbtrans1(void) {   // K2
    rxt_begin(1); rxt_tx(867.9, 2, 0); rxt_tx(868.3, 1, 1);
    return rxt_check(1, "NbTrans 1 | all 1 sent, valid downlink in RX1 of #1; then 1 TX of a MAC-only uplink (M1..: "
                     "RadioLib sends MAC answers that do not fit the next frame on their own) | #1 867.900: RX1 "
                     "received: downlink for this node (260b1234), 14 B; RX2 not needed | M1 868.300: " RXT_TT
                     RXT_LAST_BOTH("868.300"), "867.9", "1 +1 MAC-only (from FCnt 1128)");
}
static int test_rxobs_foreign_on_last_repeat(void) {   // L (RadioLib 8.0: st 0)
    rxt_begin(3); rxt_tx(867.9, 1, 1); rxt_tx(868.3, 1, 1); rxt_tx(868.1, 3, 1);
    return rxt_check(0, "NbTrans 3 (set by network) | all 3 sent | #1 867.900, #2 868.300: " RXT_TT " | #3 868.100: "
                     "RX1 " RXT_FOREIGN14 "; RX2 nothing received" RXT_LAST_BOTH("868.100"),
                     "867.9/868.3/868.1", "3/3");
}
static int test_rxobs_unread_frame_repeats_go_on(void) {   // M2
    rxt_begin(3); rxt_tx(867.9, 4, 1); rxt_tx(868.3, 1, 1); rxt_tx(868.1, 1, 1);
    return rxt_check(0, "NbTrans 3 (set by network) | all 3 sent | #1 867.900: RX1 " RXT_UNREAD "; RX2 nothing "
                     "received | #2 868.300, #3 868.100: " RXT_TT RXT_LAST_BOTH("868.100"), "867.9/868.3/868.1",
                     "3/3");
}
static int test_rxobs_unread_frames_two_repeats(void) {   // P (formatter robustness; st 0 on RadioLib 8.0)
    rxt_begin(3); rxt_tx(867.9, 4, 1); rxt_tx(868.3, 1, 4);
    return rxt_check(0, "NbTrans 3 (set by network) | stopped after 2 of 3, no downlink (cause not seen) | #1 867.900: "
                     "RX1 " RXT_UNREAD "; RX2 nothing received | #2 868.300: RX1 nothing received; RX2 "
                     RXT_UNREAD RXT_LAST_BOTH("868.300"), "867.9/868.3", "2/3");
}
static int test_rxobs_tx_timeout(void) {   // N
    rxt_begin(3); rxt_tx(867.9, 1, 1);
    const uint8_t tx[4] = { OBS_CMD_SET_TX, 0, 0, 0 };
    rxt_spi(tx, 4, NULL);   // second TX, no TX end, no windows
    return rxt_check(-5, "NbTrans 3 (set by network) | stopped at TX 2 of 3: -5 (TX timeout (the radio did not report the end of the transmission)) | #1 867.900: " RXT_TT
                     " | #2 869.525: RX1 not opened; RX2 not opened | last TX: RX1 not opened; RX2 not opened",
                     "867.9/869.5", "2/3");
}
static int test_rxobs_unread_both_windows(void) {   // Q (formatter robustness; st 0 on RadioLib 8.0)
    rxt_begin(3); rxt_tx(867.9, 4, 4);
    return rxt_check(0, "NbTrans 3 (set by network) | stopped after 1 of 3, no downlink (cause not seen) | #1 867.900: "
                     "RX1 " RXT_UNREAD "; RX2 " RXT_UNREAD RXT_LAST_BOTH("867.900"), "867.9", "1/3");
}
#define RXT_I_LINE "NbTrans 15 (set by network) | all 15 sent | #1 867.100: RX1 nothing received; RX2 received" \
    ": downlink for another device (66492766), 18 B — ignored, repeats go on | #2 867.300: " RXT_TT " | #3 867.500: RX1 "      \
    "nothing received; RX2 received: downlink for another device (66492766), 18 B — ignored, repeats go on | #4 867.700: " \
    RXT_TT " | +11 more TX not listed" RXT_LAST_BOTH("868.300")
static void rxt_fifteen(void) {
    rxt_begin(15);
    for (int k = 0; k < 15; k++) rxt_tx(867.1 + 0.2 * (k % 8), 1, (k % 2) ? 1 : 3);
}
static int test_rxobs_nbtrans_above_max_rep(void) {   // I: OBS_MAX_REP 4, no overflow
    rxt_fifteen();
    return rxt_check(0, RXT_I_LINE, "867.1/867.3/867.5/867.7/...", "15/15");
}
static int test_rxobs_truncation_keeps_verdict(void) {   // J
    char small[100];
    rxt_fifteen();
    rxobs_format(&g_rxt, small, sizeof(small), 0);
    EXPECT_INT(strlen(small), 99);
    EXPECT_TRUE(strncmp(small, RXT_I_LINE, 99) == 0);
    return 1;
}
// lw_err_text (V2.8.21): every RadioLib status code the LoRaWAN code paths can
// return has plain words; unknown codes get the fallback. Values from RadioLib
// 8.0 TypeDef.h (cross-checked against RadioLib in lorawan.cpp).
static int test_lw_err_text(void) {
    static const int16_t known[] = {
        -1, -2, -4, -5, -6, -7, -12, -13, -16, -20, -24, -28, -501,
        -703, -705, -706, -707,
        -1101, -1102, -1103, -1104, -1105, -1106, -1108, -1109, -1111, -1112,
        -1114, -1115, -1116, -1119, -1120, -1123, -1124,
    };
    const char *fallback = lw_err_text(-32000);
    EXPECT_STREQ(fallback, "RadioLib error, see RadioLib TypeDef.h");
    for (size_t i = 0; i < sizeof(known) / sizeof(known[0]); i++) {
        const char *s = lw_err_text(known[i]);
        if (s == NULL || s[0] == '\0' || strcmp(s, fallback) == 0) {
            printf("    code %d has no words\n", (int)known[i]);
            return 0;
        }
    }
    // The -1102 wording must not claim "not for us": on RadioLib 8.0 a foreign
    // frame is dropped silently; -1102 means our DevAddr, malformed.
    EXPECT_TRUE(strstr(lw_err_text(-1102), "not for us") == NULL);
    EXPECT_STREQ(lw_err_text(-4), "payload too long for this data rate, even without MAC answers");
    EXPECT_STREQ(lw_err_text(-1124), "payload fits, but not together with the queued MAC answers");
    // Re-review 2: setDatarate()'s only error; -1115 is a corrupt/empty blob, not
    // a key mismatch (-1119); -7 on a LoRaWAN downlink is a bit error (no PHY CRC).
    EXPECT_STREQ(lw_err_text(-501), "no channel in this region allows this data rate");
    EXPECT_STREQ(lw_err_text(-1115), "saved data corrupt or empty (checksum mismatch)");
    EXPECT_STREQ(lw_err_text(-7), "frame corrupted (integrity check failed)");
    return 1;
}

// V2.8.21 (user): every upload round says when the next LoRaWAN round comes.
// V2.8.35 (user): main.c's lines name the ROUND (the after-round one with a
// "round started" lead), only the worker's duty-cycle line names the UPLINK.
static int test_lw_next_uplink_line(void) {
    char out[160];   // as main.c's line buffer (the worker's is 128, checked below)
    // main.c, interval change between rounds (no lead)
    lw_next_uplink_line(out, sizeof(out), 1800, 12, 41, 7, 12, 0, false);
    EXPECT_STREQ(out, "next LoRaWAN round at about 12:41:07 (in 30 min, SF12 schedule)");
    lw_next_uplink_line(out, sizeof(out), 1800, -1, 0, 0, 12, 0, false);   // clock not set yet
    EXPECT_STREQ(out, "next LoRaWAN round in about 30 min (SF12 schedule; clock not set yet)");
    lw_next_uplink_line(out, sizeof(out), 239, 9, 5, 0, 7, 0, false);      // rounds to whole minutes
    EXPECT_STREQ(out, "next LoRaWAN round at about 09:05:00 (in 4 min, SF7 schedule)");
    lw_next_uplink_line(out, sizeof(out), 45, 9, 5, 0, 7, 0, false);       // under a minute: seconds
    EXPECT_STREQ(out, "next LoRaWAN round at about 09:05:00 (in 45 s, SF7 schedule)");
    lw_next_uplink_line(out, sizeof(out), 600, 23, 59, 59, 0, 0, false);   // SF not known: no schedule tail
    EXPECT_STREQ(out, "next LoRaWAN round at about 23:59:59 (in 10 min)");
    // main.c, right after a round was queued: the "round started" lead
    lw_next_uplink_line(out, sizeof(out), 240, 10, 45, 54, 7, 0, true);
    EXPECT_STREQ(out, "LoRaWAN transmission round started (data handed to the radio) - next round at about "
                      "10:45:54 (in 4 min, SF7 schedule)");
    // longest main.c text (lead + clock-not-set tail) must fit the 160-byte buffer untruncated
    const int len = lw_next_uplink_line(out, sizeof(out), 1800, -1, 0, 0, 12, 0, true);
    EXPECT_STREQ(out, "LoRaWAN transmission round started (data handed to the radio) - next round in about "
                      "30 min (SF12 schedule; clock not set yet)");
    EXPECT_TRUE(len > 0 && len < (int)sizeof(out));
    lw_next_uplink_line(out, sizeof(out), 600, 23, 59, 59, 0, 0, true);   // lead without SF: no schedule tail
    EXPECT_STREQ(out, "LoRaWAN transmission round started (data handed to the radio) - next round at about "
                      "23:59:59 (in 10 min)");
    // rc3: RadioLib's duty-cycle limiter holds the uplink past the next round —
    // the time is the later moment (caller's job), the line names why. The
    // round-start flag is ignored for this (worker) text.
    lw_next_uplink_line(out, sizeof(out), 180, 15, 8, 10, 12, 500, false);
    EXPECT_STREQ(out, "next LoRaWAN uplink at about 15:08:10 (in 8 min: duty-cycle wait; upload round in 3 min, "
                      "SF12 schedule)");
    lw_next_uplink_line(out, sizeof(out), 180, 15, 8, 10, 12, 500, true);
    EXPECT_STREQ(out, "next LoRaWAN uplink at about 15:08:10 (in 8 min: duty-cycle wait; upload round in 3 min, "
                      "SF12 schedule)");
    const int dlen = lw_next_uplink_line(out, sizeof(out), 180, -1, 0, 0, 12, 500, false);
    EXPECT_STREQ(out, "next LoRaWAN uplink in about 8 min (duty-cycle wait; upload round in 3 min, SF12 schedule; "
                      "clock not set yet)");
    EXPECT_TRUE(dlen > 0 && dlen < 128);   // a long worker text fits lorawan.cpp's 128-byte buffer with room
    lw_next_uplink_line(out, sizeof(out), 1800, 12, 41, 7, 12, 500, false);   // wait shorter than the round: no mention
    EXPECT_STREQ(out, "next LoRaWAN round at about 12:41:07 (in 30 min, SF12 schedule)");
    return 1;
}

// Review fix 1: receive-side-only errors after a real TX are "sent, no usable
// downlink" — incl. -1104 (our DevAddr, FPort rejected by parseDownlink()).
static int test_lw_downlink_unusable(void) {
    EXPECT_TRUE(lw_downlink_unusable(-1102));
    EXPECT_TRUE(lw_downlink_unusable(-1104));
    EXPECT_TRUE(lw_downlink_unusable(-1105));
    EXPECT_TRUE(lw_downlink_unusable(-1112));
    EXPECT_TRUE(!lw_downlink_unusable(-4));
    EXPECT_TRUE(!lw_downlink_unusable(-5));
    EXPECT_TRUE(!lw_downlink_unusable(-1124));
    EXPECT_TRUE(!lw_downlink_unusable(0));
    return 1;
}

// Review fix 2: which restore line fits. loadBuffers() restores the
// persistence buffer first and stops there on failure (the session callback
// is then never called).
static int test_lw_restore_verdict(void) {
    EXPECT_INT(lw_restore_verdict(0, true, true, true, false), LW_RESTORE_OK);
    EXPECT_INT(lw_restore_verdict(-1101, false, false, false, false), LW_RESTORE_NO_PERS);   // new board
    EXPECT_INT(lw_restore_verdict(-1119, true, false, false, false), LW_RESTORE_PERS_BAD);   // keys changed
    EXPECT_INT(lw_restore_verdict(-1101, true, true, false, false), LW_RESTORE_NO_SESS);
    EXPECT_INT(lw_restore_verdict(-1120, true, true, true, false), LW_RESTORE_SESS_BAD);
    // Session saved right after a join, before its first uplink: withheld from
    // RadioLib (handed over all-zero -> -1115), own line instead of "corrupt".
    EXPECT_INT(lw_restore_verdict(-1115, true, true, true, true), LW_RESTORE_SESS_UNFINISHED);
    EXPECT_INT(lw_restore_verdict(-1115, true, true, true, false), LW_RESTORE_SESS_BAD);
    return 1;
}

// lw_boot_line (V2.8.21): the "boot: LoRaWAN:" summary, verdict first.
// DevAddrs made up.
static lw_boot_t lwb(lw_boot_kind_t kind) {
    lw_boot_t b;
    memset(&b, 0, sizeof(b));
    b.kind = kind;
    b.region = "AU915";
    b.subband = 2;
    b.dev_addr = 0x260B1234u;
    b.adr = true;
    b.ok_dr = 0xFF;
    b.pwr_min = 2;
    b.pwr_max = 33;
    return b;
}
static int test_lw_boot_line_states(void) {
    char out[200];
    lw_boot_t b = lwb(LW_BOOT_OFF);
    lw_boot_line(out, sizeof(out), &b);
    EXPECT_STREQ(out, "off (disabled in /config)");
    b = lwb(LW_BOOT_NO_CONFIG);
    lw_boot_line(out, sizeof(out), &b);
    EXPECT_STREQ(out, "not started: DevEUI, JoinEUI or AppKey missing or malformed in /config");
    b = lwb(LW_BOOT_HW_FAIL);
    lw_boot_line(out, sizeof(out), &b);
    EXPECT_STREQ(out, "not started: radio init failed (see the \"SX1262 begin failed\" line)");
    b = lwb(LW_BOOT_RESUMED);
    lw_boot_line(out, sizeof(out), &b);
    EXPECT_STREQ(out, "session resumed — DevAddr 260b1234, region AU915 sub-band 2, ADR, TX power 2..33 dBm");
    b = lwb(LW_BOOT_JOINED);
    b.ok_window = 1; b.ok_dr = 3; b.ok_sf = 9; b.ok_khz = 867700;
    lw_boot_line(out, sizeof(out), &b);
    EXPECT_STREQ(out, "joined via RX1 at DR3 (SF9, 867.7 MHz) — DevAddr 260b1234, region AU915 sub-band 2, ADR, "
                      "TX power 2..33 dBm");
    b = lwb(LW_BOOT_JOINING);
    b.attempts = 3; b.last_error = -1116;
    lw_boot_line(out, sizeof(out), &b);
    EXPECT_STREQ(out, "joining — attempt 3, last error -1116 (no join accept received), region AU915 sub-band 2, ADR, "
                      "TX power 2..33 dBm");
    return 1;
}
static int test_lw_boot_line_variants(void) {
    char out[200];
    lw_boot_t b = lwb(LW_BOOT_JOINING);   // before the first attempt finished
    lw_boot_line(out, sizeof(out), &b);
    EXPECT_STREQ(out, "joining — first attempt pending, region AU915 sub-band 2, ADR, TX power 2..33 dBm");
    b = lwb(LW_BOOT_RESUMED);             // fixed DR, no PA (no power range), EU868 without sub-band
    b.adr = false; b.fixed_dr = 3; b.pwr_min = 0; b.pwr_max = 0; b.region = "EU868"; b.subband = 0;
    lw_boot_line(out, sizeof(out), &b);
    EXPECT_STREQ(out, "session resumed — DevAddr 260b1234, region EU868, fixed DR3");
    b = lwb(LW_BOOT_JOINED);              // fixed plan: DR from the channel, window unknown
    b.ok_sf = 10; b.ok_khz = 917800;
    lw_boot_line(out, sizeof(out), &b);
    EXPECT_STREQ(out, "joined (SF10, 917.8 MHz) — DevAddr 260b1234, region AU915 sub-band 2, ADR, TX power 2..33 dBm");
    char small[40];                       // truncated, terminated, verdict kept
    b = lwb(LW_BOOT_RESUMED);
    lw_boot_line(small, sizeof(small), &b);
    EXPECT_INT(strlen(small), 39);
    EXPECT_TRUE(strncmp(small, "session resumed — DevAddr", strlen("session resumed — DevAddr")) == 0);
    return 1;
}

static int test_rxobs_join_accept_not_ignored(void) {   // joining: own_addr 0
    g_rxt.own_addr = 0;
    rxobs_begin(&g_rxt, 1);
    rxt_sf(12); rxt_freq(868.1);
    const uint8_t tx[4] = { OBS_CMD_SET_TX, 0, 0, 0 };
    rxt_spi(tx, 4, NULL);
    g_rxt_now += 1482000;
    const uint8_t c[3] = { OBS_CMD_CLEAR_IRQ, 0, 0 };
    rxt_spi(c, 3, NULL);
    g_rxt_now += 4991000; rxt_rx(2996);
    g_rxt_now += 50000; rxt_irq(OBS_IRQ_RX_DONE | OBS_IRQ_HEADER_VALID);
    rxt_frame(0x20, 0, 17);
    rxobs_format(&g_rxt, g_rxt_buf, sizeof(g_rxt_buf), 0);
    EXPECT_STREQ(g_rxt_buf, "RX1 868.100 MHz SF12 opened +4991 ms after TX (open for up to 2996 ms): received: join accept, "
                            "17 B | RX2 not needed");
    EXPECT_TRUE(!g_rxt.rep[0].w[0].ignored);   // V2.8.33: per-repeat record (win[] = timing only)
    return 1;
}

// V2.8.33: the join-accept window check in lorawan.cpp reads the join TX's own
// window records (rxobs_hit) through rxobs_clean_frame(): a CRC-error RX1 must
// not count, a clean RX2 must (accept_win = 2).
static int test_rxobs_join_accept_in_rx2(void) {
    g_rxt.own_addr = 0;
    rxobs_begin(&g_rxt, 1);
    rxt_sf(12); rxt_freq(868.1);
    const uint8_t tx[4] = { OBS_CMD_SET_TX, 0, 0, 0 };
    rxt_spi(tx, 4, NULL);
    g_rxt_now += 1482000;
    const uint8_t c[3] = { OBS_CMD_CLEAR_IRQ, 0, 0 };
    rxt_spi(c, 3, NULL);
    g_rxt_now += 4991000; rxt_rx(2996);
    g_rxt_now += 50000; rxt_irq(OBS_IRQ_RX_DONE | OBS_IRQ_HEADER_VALID | OBS_IRQ_CRC_ERR);
    g_rxt_now += 950000; rxt_rx(2996);
    g_rxt_now += 50000; rxt_irq(OBS_IRQ_RX_DONE | OBS_IRQ_HEADER_VALID);
    rxt_frame(0x20, 0, 17);
    EXPECT_TRUE(g_rxt.n_win == 2);
    const rxobs_hit_t *h1 = rxobs_hit(&g_rxt, 0);
    const rxobs_hit_t *h2 = rxobs_hit(&g_rxt, 1);
    EXPECT_TRUE(h1 != NULL && h2 != NULL);
    EXPECT_TRUE(!rxobs_clean_frame(h1->irq));
    EXPECT_TRUE(rxobs_clean_frame(h2->irq) && !h2->ignored && h2->rx_seen);
    return 1;
}
// V2.8.32: a data frame while joining (no session address yet) says so.
static int test_rxobs_data_frame_while_joining(void) {
    g_rxt.own_addr = 0;
    rxobs_begin(&g_rxt, 1);
    rxt_sf(12); rxt_freq(868.1);
    const uint8_t tx[4] = { OBS_CMD_SET_TX, 0, 0, 0 };
    rxt_spi(tx, 4, NULL);
    g_rxt_now += 1482000;
    const uint8_t c[3] = { OBS_CMD_CLEAR_IRQ, 0, 0 };
    rxt_spi(c, 3, NULL);
    g_rxt_now += 4991000; rxt_rx(2996);
    g_rxt_now += 50000; rxt_irq(OBS_IRQ_RX_DONE | OBS_IRQ_HEADER_VALID);
    rxt_frame(0x60, RXT_FOREIGN, 14);
    rxobs_format(&g_rxt, g_rxt_buf, sizeof(g_rxt_buf), 0);
    EXPECT_STREQ(g_rxt_buf, "RX1 868.100 MHz SF12 opened +4991 ms after TX (open for up to 2996 ms): received: data downlink "
                            "for 66492766 while joining, 14 B — ignored (RadioLib dropped it, the window counts as "
                            "empty) | RX2 not opened");
    return 1;
}

// ----------------------------------------------------------------------------
// applog_asm (V2.8.32): log-line reassembly across task interruptions
// ----------------------------------------------------------------------------
static char g_asm_out[512];
static int  g_asm_bad_len;
static void asm_emit(char *line, size_t len) {
    if (len != strlen(line)) g_asm_bad_len++;
    strncat(g_asm_out, line, sizeof(g_asm_out) - strlen(g_asm_out) - 1);
}
static const int g_task_a = 1, g_task_b = 2;
static void asm_frag(applog_asm_t *a, const void *me, const char *text) {   // one vprintf fragment
    applog_asm_begin(a, me, asm_emit);
    const size_t start = a->len;
    const int n = snprintf(a->buf + start, a->sz - start, "%s", text);
    applog_asm_end(a, me, start, n, asm_emit);
}
static void asm_reset(applog_asm_t *a, char *buf, size_t sz) {
    g_asm_out[0] = 0; g_asm_bad_len = 0;
    buf[0] = 0;
    applog_asm_t z = { .buf = buf, .sz = sz };
    *a = z;
}
static int test_applog_asm_whole_line(void) {
    char buf[128]; applog_asm_t a; asm_reset(&a, buf, sizeof(buf));
    asm_frag(&a, &g_task_a, "I (1) a: "); asm_frag(&a, &g_task_a, "one"); asm_frag(&a, &g_task_a, "\n");
    EXPECT_STREQ(g_asm_out, "I (1) a: one\n");
    EXPECT_TRUE(a.len == 0 && g_asm_bad_len == 0);
    return 1;
}
// The case seen at boot: B logs between A's text and A's "\n". Up to V2.8.31
// this gave "I (1) a: oneI (2) b: two\n\n".
static int test_applog_asm_cut_after_text(void) {
    char buf[128]; applog_asm_t a; asm_reset(&a, buf, sizeof(buf));
    asm_frag(&a, &g_task_a, "I (1) a: "); asm_frag(&a, &g_task_a, "one");
    asm_frag(&a, &g_task_b, "I (2) b: "); asm_frag(&a, &g_task_b, "two"); asm_frag(&a, &g_task_b, "\n");
    asm_frag(&a, &g_task_a, "\n");   // A's late newline: dropped
    asm_frag(&a, &g_task_a, "I (3) a: "); asm_frag(&a, &g_task_a, "three"); asm_frag(&a, &g_task_a, "\n");
    EXPECT_STREQ(g_asm_out, "I (1) a: one\nI (2) b: two\nI (3) a: three\n");
    EXPECT_TRUE(g_asm_bad_len == 0);
    return 1;
}
// B logs between A's prefix and A's text: the prefix stub is a line of its
// own and A's text follows as one (never mixed, never glued).
static int test_applog_asm_cut_after_prefix(void) {
    char buf[128]; applog_asm_t a; asm_reset(&a, buf, sizeof(buf));
    asm_frag(&a, &g_task_a, "I (1) a: ");
    asm_frag(&a, &g_task_b, "I (2) b: "); asm_frag(&a, &g_task_b, "two"); asm_frag(&a, &g_task_b, "\n");
    asm_frag(&a, &g_task_a, "one"); asm_frag(&a, &g_task_a, "\n");
    EXPECT_STREQ(g_asm_out, "I (1) a: \nI (2) b: two\none\n");
    return 1;
}
// A line longer than the buffer: its head is forwarded ending in "\n", the
// line's own "\n" is dropped, the next line is unaffected.
static int test_applog_asm_overflow(void) {
    char buf[16]; applog_asm_t a; asm_reset(&a, buf, sizeof(buf));
    asm_frag(&a, &g_task_a, "0123456789abcdefXYZ"); asm_frag(&a, &g_task_a, "\n");
    asm_frag(&a, &g_task_a, "ok"); asm_frag(&a, &g_task_a, "\n");
    EXPECT_STREQ(g_asm_out, "0123456789abcd\nok\n");
    EXPECT_TRUE(g_asm_bad_len == 0);
    return 1;
}
// An empty fragment changes nothing (and leaves no owner behind).
static int test_applog_asm_empty_fragment(void) {
    char buf[64]; applog_asm_t a; asm_reset(&a, buf, sizeof(buf));
    asm_frag(&a, &g_task_a, "");
    EXPECT_TRUE(a.len == 0 && a.owner == NULL);
    asm_frag(&a, &g_task_b, "x"); asm_frag(&a, &g_task_b, ""); asm_frag(&a, &g_task_b, "\n");
    EXPECT_STREQ(g_asm_out, "x\n");
    return 1;
}

// The drop is one-shot: after the dropped "\n", a further lone "\n" from the
// same task is a real (empty) line; and a task whose first fragment after the
// cut is text keeps its own "\n".
static int test_applog_asm_drop_is_one_shot(void) {
    char buf[128]; applog_asm_t a; asm_reset(&a, buf, sizeof(buf));
    asm_frag(&a, &g_task_a, "I (1) a: "); asm_frag(&a, &g_task_a, "one");
    asm_frag(&a, &g_task_b, "I (2) b: two\n");
    asm_frag(&a, &g_task_a, "\n");   // dropped
    asm_frag(&a, &g_task_a, "\n");   // kept
    EXPECT_STREQ(g_asm_out, "I (1) a: one\nI (2) b: two\n\n");
    asm_reset(&a, buf, sizeof(buf));
    asm_frag(&a, &g_task_a, "I (1) a: ");
    asm_frag(&a, &g_task_b, "I (2) b: two\n");
    asm_frag(&a, &g_task_a, "x"); asm_frag(&a, &g_task_a, "\n");
    asm_frag(&a, &g_task_a, "\n");   // not the late one: kept
    EXPECT_STREQ(g_asm_out, "I (1) a: \nI (2) b: two\nx\n\n");
    return 1;
}
// Double interruption: A's late "\n" itself cuts B's half line; both late
// newlines are still recognised (more than one interrupted task remembered).
static int test_applog_asm_double_interruption(void) {
    char buf[128]; applog_asm_t a; asm_reset(&a, buf, sizeof(buf));
    asm_frag(&a, &g_task_a, "I (1) a: "); asm_frag(&a, &g_task_a, "one");
    asm_frag(&a, &g_task_b, "I (2) b: ");
    asm_frag(&a, &g_task_a, "\n");
    asm_frag(&a, &g_task_b, "two"); asm_frag(&a, &g_task_b, "\n");
    EXPECT_STREQ(g_asm_out, "I (1) a: one\nI (2) b: \ntwo\n");
    // Two tasks taking turns fragment by fragment: no empty line, nothing glued.
    asm_reset(&a, buf, sizeof(buf));
    asm_frag(&a, &g_task_a, "I (1) a: "); asm_frag(&a, &g_task_b, "I (2) b: ");
    asm_frag(&a, &g_task_a, "one");       asm_frag(&a, &g_task_b, "two");
    asm_frag(&a, &g_task_a, "\n");        asm_frag(&a, &g_task_b, "\n");
    EXPECT_STREQ(g_asm_out, "I (1) a: \nI (2) b: \none\ntwo\n");
    EXPECT_TRUE(a.len == 0 && g_asm_bad_len == 0);
    return 1;
}
// Overflow boundaries: sz-2 characters plus "\n" fit whole; a line that
// overflows over two fragments loses only its own "\n".
static int test_applog_asm_overflow_boundaries(void) {
    char buf[16]; applog_asm_t a; asm_reset(&a, buf, sizeof(buf));
    asm_frag(&a, &g_task_a, "0123456789abcd"); asm_frag(&a, &g_task_a, "\n");
    EXPECT_STREQ(g_asm_out, "0123456789abcd\n");
    asm_reset(&a, buf, sizeof(buf));
    asm_frag(&a, &g_task_a, "0123456789"); asm_frag(&a, &g_task_a, "abcdefgh"); asm_frag(&a, &g_task_a, "\n");
    asm_frag(&a, &g_task_a, "\n");
    EXPECT_STREQ(g_asm_out, "0123456789abcd\n\n");
    return 1;
}

// ----------------------------------------------------------------------------
// env_api_format
// ----------------------------------------------------------------------------

// A fully valid sample, reused by several cases below.
static env_api_t sample_typical(void) {
    env_api_t e;
    memset(&e, 0, sizeof(e));
    strcpy(e.id, "esp32-1234567");
    e.t      = 18.42f;
    e.t_ok   = true;
    e.h      = 63.1f;
    e.h_ok   = true;
    e.p      = 101325.0f;
    e.p_ok   = true;   // Pa, as main_status_t holds it
    e.age_ms = 41230u;
    e.ts     = 1755500000LL;
    return e;
}

static int test_env_api_format_typical(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t e = sample_typical();
    EXPECT_FORMAT_OK(buf, e);
    EXPECT_STREQ(buf,
                 "{\"id\":\"esp32-1234567\",\"t\":18.42,\"h\":63.10,\"p\":101325.00,"
                 "\"t_ok\":true,\"h_ok\":true,\"p_ok\":true,"
                 "\"age_ms\":41230,\"ts\":1755500000}");
    // The formatter is pure, so a second call is free: assert its return
    // value is the rendered length (the contract the handler relies on).
    EXPECT_INT(env_api_format(buf, sizeof(buf), &e), (int)strlen(buf));
    return 1;
}

static int test_env_api_format_invalid_field_is_null(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t e = sample_typical();
    e.h_ok      = false;   // no humidity sensor fitted
    EXPECT_FORMAT_OK(buf, e);
    // null, not 0.0: a consumer that forgets h_ok gets a parse error, not a
    // plausible reading. Design section 3.1's whole argument.
    if (strstr(buf, "\"h\":null,") == NULL) return 0;
    if (strstr(buf, "\"h_ok\":false") == NULL) return 0;
    if (strstr(buf, "\"t\":18.42,") == NULL) return 0;   // neighbours intact
    return 1;
}

static int test_env_api_format_nan_is_null_and_clears_flag(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t e = sample_typical();
    e.t         = NAN;   // flag still says true -- the formatter must not believe it
    EXPECT_FORMAT_OK(buf, e);
    if (strstr(buf, "nan") != NULL) return 0;   // never valid JSON
    if (strstr(buf, "\"t\":null,") == NULL) return 0;
    if (strstr(buf, "\"t_ok\":false") == NULL) return 0;
    return 1;
}

static int test_env_api_format_inf_is_null(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t e = sample_typical();
    e.p         = INFINITY;
    EXPECT_FORMAT_OK(buf, e);
    if (strstr(buf, "inf") != NULL) return 0;
    if (strstr(buf, "\"p\":null,") == NULL) return 0;
    if (strstr(buf, "\"p_ok\":false") == NULL) return 0;
    return 1;
}

// The magnitude cap is a WIDTH guard, not a plausibility guard -- it exists so
// ENV_API_BUF_MIN's arithmetic holds, and deciding whether a reading is
// believable is the consumer's job, not the wire format's.
static int test_env_api_format_over_width_cap_is_null(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t e = sample_typical();
    e.t         = 2.0e6f;   // finite, but wider than the derivation allows
    EXPECT_FORMAT_OK(buf, e);
    if (strstr(buf, "\"t\":null,") == NULL) return 0;
    if (strstr(buf, "\"t_ok\":false") == NULL) return 0;
    return 1;
}

// Pressure is carried in PASCALS, unconverted, exactly as main_status_t holds
// it (env_sensor.h:70) and exactly as mqtt.c:505 and lw_build_port2 publish it.
// Only the HTML status page converts to hPa (http_server.c:691), because that
// is a human interface. Pinning this here is what stops someone "helpfully"
// adding a /100 to match the status page and silently changing the contract.
static int test_env_api_format_pressure_is_pascals(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t e = sample_typical();
    e.p         = 101325.0f;   // standard sea level
    EXPECT_FORMAT_OK(buf, e);
    if (strstr(buf, "\"p\":101325.00,") == NULL) return 0;
    if (strstr(buf, "\"p_ok\":true") == NULL) return 0;
    // The realistic atmospheric extremes must both survive the width cap.
    e.p = 87000.0f;
    EXPECT_FORMAT_OK(buf, e);
    if (strstr(buf, "\"p\":87000.00,") == NULL) return 0;
    e.p = 108500.0f;
    EXPECT_FORMAT_OK(buf, e);
    if (strstr(buf, "\"p\":108500.00,") == NULL) return 0;
    return 1;
}

static int test_env_api_format_never_sampled_sentinel(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t e;
    memset(&e, 0, sizeof(e));
    strcpy(e.id, "esp32-1");
    e.age_ms = ENV_API_AGE_NEVER;   // all *_ok false, all values zero
    EXPECT_FORMAT_OK(buf, e);
    if (strstr(buf, "\"age_ms\":4294967295") == NULL) return 0;
    if (strstr(buf, "\"t\":null,") == NULL) return 0;
    if (strstr(buf, "\"h\":null,") == NULL) return 0;
    if (strstr(buf, "\"p\":null,") == NULL) return 0;
    return 1;
}

static int test_env_api_format_rejects_small_buffer(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t e = sample_typical();
    EXPECT_INT(env_api_format(buf, ENV_API_BUF_MIN - 1, &e), -1);
    EXPECT_INT(env_api_format(NULL, sizeof(buf), &e), -1);
    EXPECT_INT(env_api_format(buf, sizeof(buf), NULL), -1);
    return 1;
}

// The buffer floor is a derivation, not a guess. Prove it with the widest
// payload the type system permits.
static int test_env_api_format_worst_case_fits(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t e;
    memset(&e, 0, sizeof(e));
    memset(e.id, 'X', ENV_API_ID_MAX - 1);   // longest id the field can hold
    // Widest float the magnitude cap admits. NOT -999999.99f: in this binade a
    // float's ULP is 0.0625, so that literal snaps UP to exactly -1000000.0f,
    // which env_api_sane() rejects (the bound is strict) -- every field would
    // come out "null" and the case would measure 144, not the ceiling.
    // -999999.9375 is 15999999/16, exactly representable, and prints as
    // "-999999.94" -- the 10 characters the derivation assumes.
    e.t      = -999999.9375f;
    e.t_ok   = true;
    e.h      = -999999.9375f;
    e.h_ok   = true;
    e.p      = -999999.9375f;
    e.p_ok   = true;
    e.age_ms = 0xFFFFFFFFu;   // widest u32: 10 digits
    e.ts     = INT64_MIN;     // widest i64: 20 chars
    int n    = env_api_format(buf, sizeof(buf), &e);
    if (n < 0) return 0;
    EXPECT_INT(n, 159);
    if ((size_t)n + 1 > ENV_API_BUF_MIN) return 0;
    return 1;
}

static int test_env_api_format_rejects_bad_id(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t e = sample_typical();

    strcpy(e.id, "bad\"id");   // a quote would break the JSON string
    EXPECT_INT(env_api_format(buf, sizeof(buf), &e), -1);

    strcpy(e.id, "bad\\id");   // so would a backslash
    EXPECT_INT(env_api_format(buf, sizeof(buf), &e), -1);

    strcpy(e.id, "bad\nid");   // a raw control character is not legal in JSON
    EXPECT_INT(env_api_format(buf, sizeof(buf), &e), -1);

    // Non-ASCII. Written as an explicit byte rather than a UTF-8 literal so the
    // case does not depend on this file's encoding. This is also the one place
    // `char` signedness could matter: on the host char is signed, so 0xC3 reads
    // as negative and trips the `< 0x20` bound, while on Xtensa char is
    // unsigned and it trips `> 0x7E`. Rejected either way -- pin that, because
    // a rewrite using an int without a cast could reject only on one of them.
    strcpy(e.id, "bad?id");
    e.id[3] = (char)0xC3;
    EXPECT_INT(env_api_format(buf, sizeof(buf), &e), -1);

    e.id[0] = 0;   // empty id is not a node identity
    EXPECT_INT(env_api_format(buf, sizeof(buf), &e), -1);

    memset(e.id, 'X', ENV_API_ID_MAX);   // unterminated
    EXPECT_INT(env_api_format(buf, sizeof(buf), &e), -1);
    return 1;
}

// ----------------------------------------------------------------------------
// env_api_parse
// ----------------------------------------------------------------------------

#define TYPICAL_JSON                                                     \
    "{\"id\":\"esp32-1234567\",\"t\":18.42,\"h\":63.10,\"p\":101325.00," \
    "\"t_ok\":true,\"h_ok\":true,\"p_ok\":true,"                         \
    "\"age_ms\":41230,\"ts\":1755500000}"

static int test_env_api_parse_typical(void) {
    env_api_t e;
    if (!env_api_parse(TYPICAL_JSON, &e)) return 0;
    EXPECT_STREQ(e.id, "esp32-1234567");
    EXPECT_FLOAT_NEAR(e.t, 18.42, 0.001);
    EXPECT_FLOAT_NEAR(e.h, 63.10, 0.001);
    EXPECT_FLOAT_NEAR(e.p, 101325.00, 0.001);
    EXPECT_INT(e.t_ok, 1);
    EXPECT_INT(e.h_ok, 1);
    EXPECT_INT(e.p_ok, 1);
    EXPECT_INT(e.age_ms, 41230);
    EXPECT_INT(e.ts, 1755500000);
    return 1;
}

static int test_env_api_parse_null_clears_flag(void) {
    // A hostile or buggy peer sends null alongside a true flag. The value is
    // absent, so the flag must lose -- never the other way round.
    env_api_t e;
    if (!env_api_parse(
            "{\"id\":\"esp32-1\",\"t\":18.42,\"h\":null,\"p\":101325.00,"
            "\"t_ok\":true,\"h_ok\":true,\"p_ok\":true,"
            "\"age_ms\":100,\"ts\":0}",
            &e)) return 0;
    EXPECT_INT(e.h_ok, 0);
    EXPECT_FLOAT_NEAR(e.h, 0.0, 0.0001);
    EXPECT_INT(e.t_ok, 1);
    return 1;
}

static int test_env_api_parse_false_flag_zeroes_value(void) {
    // The mirror image: a real number alongside a false flag. Same rule.
    env_api_t e;
    if (!env_api_parse(
            "{\"id\":\"esp32-1\",\"t\":18.42,\"h\":63.10,\"p\":101325.00,"
            "\"t_ok\":true,\"h_ok\":false,\"p_ok\":true,"
            "\"age_ms\":100,\"ts\":0}",
            &e)) return 0;
    EXPECT_INT(e.h_ok, 0);
    EXPECT_FLOAT_NEAR(e.h, 0.0, 0.0001);
    return 1;
}

static int test_env_api_parse_missing_key_fails(void) {
    env_api_t e;
    // "p" absent entirely -- must be detectably missing, never a misread
    // neighbour (design section 3.5).
    if (env_api_parse(
            "{\"id\":\"esp32-1\",\"t\":18.42,\"h\":63.10,"
            "\"t_ok\":true,\"h_ok\":true,\"p_ok\":true,"
            "\"age_ms\":100,\"ts\":0}",
            &e)) return 0;
    // "age_ms" absent
    if (env_api_parse(
            "{\"id\":\"esp32-1\",\"t\":18.42,\"h\":63.10,\"p\":101325.00,"
            "\"t_ok\":true,\"h_ok\":true,\"p_ok\":true,\"ts\":0}",
            &e)) return 0;
    return 1;
}

static int test_env_api_parse_truncated_fails(void) {
    env_api_t e;
    char      trunc[sizeof(TYPICAL_JSON)];
    // Every truncation point must be rejected, not partially accepted.
    for (size_t cut = 1; cut < strlen(TYPICAL_JSON); cut++) {
        memcpy(trunc, TYPICAL_JSON, cut);
        trunc[cut] = 0;
        if (env_api_parse(trunc, &e)) return 0;
    }
    return 1;
}

static int test_env_api_parse_garbage_fails(void) {
    env_api_t e;
    if (env_api_parse("", &e)) return 0;
    if (env_api_parse("not json at all", &e)) return 0;
    if (env_api_parse("<html><body>404</body></html>", &e)) return 0;
    if (env_api_parse("{}", &e)) return 0;
    return 1;
}

// The whole reason the parser is keyed by name: key order is not a contract,
// and "t" must not be confused with its neighbours "t_ok" or "ts".
static int test_env_api_parse_reordered_keys(void) {
    env_api_t e;
    if (!env_api_parse(
            "{\"ts\":1755500000,\"t_ok\":true,\"age_ms\":41230,\"t\":18.42,"
            "\"p_ok\":true,\"h\":63.10,\"h_ok\":true,\"p\":101325.00,"
            "\"id\":\"esp32-1234567\"}",
            &e)) return 0;
    EXPECT_FLOAT_NEAR(e.t, 18.42, 0.001);
    EXPECT_INT(e.ts, 1755500000);
    EXPECT_INT(e.age_ms, 41230);
    EXPECT_STREQ(e.id, "esp32-1234567");
    return 1;
}

// Adding fields to the endpoint later must not break an older consumer
// (design section 3.5). "ts" is documented optional; unknown keys are ignored.
static int test_env_api_parse_tolerates_extra_and_missing_ts(void) {
    env_api_t e;
    if (!env_api_parse(
            "{\"id\":\"esp32-1\",\"t\":18.42,\"h\":63.10,\"p\":101325.00,"
            "\"t_ok\":true,\"h_ok\":true,\"p_ok\":true,"
            "\"age_ms\":100,\"lux\":123.4,\"cpm\":17}",
            &e)) return 0;
    EXPECT_INT(e.ts, 0);   // absent ts defaults, does not fail
    EXPECT_FLOAT_NEAR(e.t, 18.42, 0.001);
    return 1;
}

static int test_env_api_parse_never_sampled_sentinel(void) {
    env_api_t e;
    if (!env_api_parse(
            "{\"id\":\"esp32-1\",\"t\":null,\"h\":null,\"p\":null,"
            "\"t_ok\":false,\"h_ok\":false,\"p_ok\":false,"
            "\"age_ms\":4294967295,\"ts\":0}",
            &e)) return 0;
    EXPECT_INT(e.age_ms == ENV_API_AGE_NEVER, 1);
    EXPECT_INT(e.t_ok, 0);
    EXPECT_INT(e.h_ok, 0);
    EXPECT_INT(e.p_ok, 0);
    return 1;
}

static int test_env_api_parse_rejects_oversize_id(void) {
    env_api_t e;
    // 40 chars -- longer than ENV_API_ID_MAX. Reject rather than silently
    // truncate: a truncated identity is a different node.
    if (env_api_parse(
            "{\"id\":\"esp32-0000000000000000000000000000000000\","
            "\"t\":18.42,\"h\":63.10,\"p\":101325.00,"
            "\"t_ok\":true,\"h_ok\":true,\"p_ok\":true,"
            "\"age_ms\":100,\"ts\":0}",
            &e)) return 0;
    return 1;
}

static int test_env_api_parse_rejects_over_width_cap_number(void) {
    env_api_t e;
    // env_api_sane() is the SAME predicate on both sides: it rejects NaN/inf
    // and anything wider than the buffer derivation allows. 99999.0 is legal
    // here -- the cap is |v| < 1.0e6, and pressure in Pa lives at ~101325, so
    // a tight "plausible" bound would reject real readings. Judging whether a
    // number is believable belongs to the consumer (vent_logic, Phase 3).
    if (env_api_parse(
            "{\"id\":\"esp32-1\",\"t\":2000000.0,\"h\":63.10,\"p\":101325.00,"
            "\"t_ok\":true,\"h_ok\":true,\"p_ok\":true,"
            "\"age_ms\":100,\"ts\":0}",
            &e)) return 0;
    // ... and the far side of the same boundary must still be accepted.
    if (!env_api_parse(
            "{\"id\":\"esp32-1\",\"t\":18.42,\"h\":63.10,\"p\":108500.00,"
            "\"t_ok\":true,\"h_ok\":true,\"p_ok\":true,"
            "\"age_ms\":100,\"ts\":0}",
            &e)) return 0;
    return 1;
}

static int test_env_api_parse_rejects_negative_age(void) {
    env_api_t e;
    // strtoul would happily wrap "-1" to 4294967295 -- the never-sampled
    // sentinel. Reject the sign explicitly.
    if (env_api_parse(
            "{\"id\":\"esp32-1\",\"t\":18.42,\"h\":63.10,\"p\":101325.00,"
            "\"t_ok\":true,\"h_ok\":true,\"p_ok\":true,"
            "\"age_ms\":-1,\"ts\":0}",
            &e)) return 0;
    return 1;
}

// ----------------------------------------------------------------------------
// env_api round-trip -- the reason format and parse share a file
// ----------------------------------------------------------------------------

static int env_api_same(const env_api_t *a, const env_api_t *b) {
    if (strcmp(a->id, b->id) != 0) return 0;
    if (a->t_ok != b->t_ok) return 0;
    if (a->h_ok != b->h_ok) return 0;
    if (a->p_ok != b->p_ok) return 0;
    if (a->age_ms != b->age_ms) return 0;
    if (a->ts != b->ts) return 0;
    // 2-dp on the wire, so a float survives to within half a centi-unit.
    if (fabs((double)a->t - (double)b->t) > 0.005) return 0;
    if (fabs((double)a->h - (double)b->h) > 0.005) return 0;
    if (fabs((double)a->p - (double)b->p) > 0.005) return 0;
    return 1;
}

static int test_env_api_roundtrip_typical(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t in = sample_typical(), out;
    if (env_api_format(buf, sizeof(buf), &in) < 0) return 0;
    if (!env_api_parse(buf, &out)) return 0;
    EXPECT_INT(env_api_same(&in, &out), 1);
    return 1;
}

static int test_env_api_roundtrip_mixed_validity(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t in = sample_typical(), out;
    in.h_ok      = false;
    in.h         = 0.0f;   // formatter zeroes it via null; match that
    in.p_ok      = false;
    in.p         = 0.0f;
    if (env_api_format(buf, sizeof(buf), &in) < 0) return 0;
    if (!env_api_parse(buf, &out)) return 0;
    EXPECT_INT(env_api_same(&in, &out), 1);
    return 1;
}

static int test_env_api_roundtrip_never_sampled(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t in, out;
    memset(&in, 0, sizeof(in));
    strcpy(in.id, "esp32-1");
    in.age_ms = ENV_API_AGE_NEVER;
    if (env_api_format(buf, sizeof(buf), &in) < 0) return 0;
    if (!env_api_parse(buf, &out)) return 0;
    EXPECT_INT(env_api_same(&in, &out), 1);
    return 1;
}

// A NaN reading must survive the round trip as "no reading", not as a NaN.
static int test_env_api_roundtrip_nan_becomes_invalid(void) {
    char      buf[ENV_API_BUF_MIN];
    env_api_t in = sample_typical(), out;
    in.t         = NAN;
    if (env_api_format(buf, sizeof(buf), &in) < 0) return 0;
    if (!env_api_parse(buf, &out)) return 0;
    EXPECT_INT(out.t_ok, 0);
    EXPECT_FLOAT_NEAR(out.t, 0.0, 0.0001);
    EXPECT_INT(out.h_ok, 1);
    return 1;
}

// ----------------------------------------------------------------------------
// speaker_logic  (V2.7.4 tick defer)
// ----------------------------------------------------------------------------

static int test_tick_defer_zero_periods_fires_next_poll(void) {
    // periods == 0 must reproduce the pre-V2.7.4 shipped behaviour exactly:
    // the tick fires on the very next audio period after the request.
    tick_defer_state_t s = {0};
    tick_defer_request(&s, 0);
    EXPECT_INT(tick_defer_poll(&s), 1);
    return 1;
}

static int test_tick_defer_one_period_holds_then_fires(void) {
    // periods == 1 (the shipped setting) holds for exactly one poll, then fires
    // on the second -- so the tick lands 1-2 ms after the count, not 0-1 ms.
    tick_defer_state_t s = {0};
    tick_defer_request(&s, 1);
    EXPECT_INT(tick_defer_poll(&s), 0);
    EXPECT_INT(tick_defer_poll(&s), 1);
    return 1;
}

static int test_tick_defer_does_not_refire_without_request(void) {
    // The seed-in-poll regression. The bench prototype used "left == 0" as its
    // needs-seeding test INSIDE the poll, so the poll that zeroed the counter
    // re-seeded it and the tick NEVER fired -- a failure invisible downstream,
    // because a silent tick and a working defer produce the SAME phantom count.
    // (test_..._one_period_holds_then_fires also fails against that design; the
    // UNIQUE value here is the three trailing quiet polls, which additionally
    // pin the opposite failure -- a fire that does not clear pending and so
    // auto-refires every period. No other test covers that.)
    tick_defer_state_t s = {0};
    tick_defer_request(&s, 1);
    EXPECT_INT(tick_defer_poll(&s), 0);
    EXPECT_INT(tick_defer_poll(&s), 1);   // fires once
    EXPECT_INT(tick_defer_poll(&s), 0);   // and then stays quiet
    EXPECT_INT(tick_defer_poll(&s), 0);
    EXPECT_INT(tick_defer_poll(&s), 0);
    return 1;
}

static int test_tick_defer_idle_state_never_fires(void) {
    // A poll with no request outstanding must be a no-op, not a fire.
    tick_defer_state_t s = {0};
    EXPECT_INT(tick_defer_poll(&s), 0);
    EXPECT_INT(tick_defer_poll(&s), 0);
    return 1;
}

static int test_tick_defer_n_periods_fires_on_n_plus_one(void) {
    // General case: N periods held, fires on poll N+1. Guards an off-by-one if
    // TICK_DEFER_PERIODS is ever raised.
    tick_defer_state_t s = {0};
    tick_defer_request(&s, 3);
    EXPECT_INT(tick_defer_poll(&s), 0);
    EXPECT_INT(tick_defer_poll(&s), 0);
    EXPECT_INT(tick_defer_poll(&s), 0);
    EXPECT_INT(tick_defer_poll(&s), 1);
    return 1;
}

static int test_tick_defer_request_restarts_countdown(void) {
    // Each request RESTARTS the countdown -- deliberate, because the invariant
    // being protected is "no tick within the recovery window of the most recent
    // count", not "of the first count". Consequence, derived in speaker_logic.h:
    // closely spaced counts MERGE to one tick at the burst's first quiet audio
    // period. Nothing is dropped -- pending persists until it fires. Harmless at
    // ambient rates (~1.5 counts/s -> 99.85% fire at once); see the rate table.
    tick_defer_state_t s = {0};
    tick_defer_request(&s, 1);
    EXPECT_INT(tick_defer_poll(&s), 0);
    tick_defer_request(&s, 1);            // second count arrives mid-defer
    EXPECT_INT(tick_defer_poll(&s), 0);
    EXPECT_INT(tick_defer_poll(&s), 1);
    // ONE tick for the burst, not one per count -- pin the "not a queue" half.
    EXPECT_INT(tick_defer_poll(&s), 0);
    EXPECT_INT(tick_defer_poll(&s), 0);
    return 1;
}

static int test_tick_defer_reusable_after_clear(void) {
    // tick_defer_clear() must leave the block USABLE, not just quiet: the melody
    // path clears mid-playback and real ticks must work again afterwards. Pins
    // the "a stale counter would delay the NEXT tick" claim in the clear doc.
    tick_defer_state_t s = {0};
    tick_defer_request(&s, 1);
    tick_defer_clear(&s);
    tick_defer_request(&s, 1);            // the first count after the melody
    EXPECT_INT(tick_defer_poll(&s), 0);
    EXPECT_INT(tick_defer_poll(&s), 1);   // normal timing, no stale carry-over
    return 1;
}

static int test_tick_defer_sustained_requests_starve_the_tick(void) {
    // Pins the worst case explicitly so it is a known property rather than a
    // surprise: a request before EVERY poll means the tick never fires. Needs
    // deterministic sub-period spacing, which Poisson arrivals never sustain.
    tick_defer_state_t s = {0};
    for (int i = 0; i < 20; i++) {
        tick_defer_request(&s, 1);
        EXPECT_INT(tick_defer_poll(&s), 0);
    }
    // One quiet period is all it takes to recover.
    EXPECT_INT(tick_defer_poll(&s), 1);
    return 1;
}

static int test_tick_defer_clear_cancels_pending(void) {
    // speaker_set_modes() and the melody end-of-sequence path both drop any
    // queued tick. The defer countdown must go with it, or a stale counter
    // survives into the next request.
    tick_defer_state_t s = {0};
    tick_defer_request(&s, 1);
    tick_defer_clear(&s);
    EXPECT_INT(tick_defer_poll(&s), 0);
    EXPECT_INT(tick_defer_poll(&s), 0);
    EXPECT_INT(s.defer_left, 0);
    EXPECT_INT(s.pending, 0);
    return 1;
}

// --- tls_logic.h: fingerprint_hex ------------------------------------------
// V2.8.0: the /status "Certificate" line and the boot log both print the
// SHA-256 fingerprint of the self-signed cert. 32 bytes -> 95 chars + NUL.

static int test_fingerprint_hex_32_bytes(void) {
    uint8_t d[32];
    for (int i = 0; i < 32; i++) d[i] = (uint8_t)(i * 8 + 1);   // 01 09 11 ... F9
    char out[96];
    EXPECT_INT(fingerprint_hex(d, sizeof(d), out, sizeof(out)), 1);
    EXPECT_INT((int)strlen(out), 95);
    EXPECT_INT(strncmp(out, "01:09:11:19:", 12), 0);
    EXPECT_STREQ(out + 93, "F9");
    return 1;
}

static int test_fingerprint_hex_uppercase_and_colons(void) {
    uint8_t d[3] = { 0xAB, 0x00, 0xFF };
    char out[16];
    EXPECT_INT(fingerprint_hex(d, 3, out, sizeof(out)), 1);
    EXPECT_STREQ(out, "AB:00:FF");
    return 1;
}

static int test_fingerprint_hex_exact_fit(void) {
    uint8_t d[2] = { 0x12, 0x34 };
    char out[6];   // "12:34" + NUL = 6 = n*3 exactly
    EXPECT_INT(fingerprint_hex(d, 2, out, sizeof(out)), 1);
    EXPECT_STREQ(out, "12:34");
    return 1;
}

static int test_fingerprint_hex_too_small_fails_and_empties(void) {
    uint8_t d[2] = { 0x12, 0x34 };
    char out[5] = "junk";
    EXPECT_INT(fingerprint_hex(d, 2, out, sizeof(out)), 0);
    EXPECT_STREQ(out, "");
    return 1;
}

static int test_fingerprint_hex_zero_len_fails(void) {
    uint8_t d[1] = { 0 };
    char out[4] = "x";
    EXPECT_INT(fingerprint_hex(d, 0, out, sizeof(out)), 0);
    EXPECT_STREQ(out, "");
    return 1;
}

// --- tls_logic.h: https_redirect_location ----------------------------------
// V2.8.0: the :80 instance answers every non-plain request with
// "301 Location: https://<Host without :port><uri>". Host is attacker-
// controlled text from the request, so the builder must fail closed on
// anything odd rather than emit a half-formed URL.

static int test_redirect_basic(void) {
    char out[128];
    EXPECT_INT(https_redirect_location("10.0.0.7", "/config", out, sizeof(out)), 1);
    EXPECT_STREQ(out, "https://10.0.0.7/config");
    return 1;
}

static int test_redirect_strips_port(void) {
    char out[128];
    EXPECT_INT(https_redirect_location("10.0.0.7:80", "/", out, sizeof(out)), 1);
    EXPECT_STREQ(out, "https://10.0.0.7/");
    return 1;
}

static int test_redirect_keeps_query(void) {
    char out[128];
    EXPECT_INT(https_redirect_location("geiger.lan", "/log?tail=1", out, sizeof(out)), 1);
    EXPECT_STREQ(out, "https://geiger.lan/log?tail=1");
    return 1;
}

static int test_redirect_rejects_empty_host(void) {
    char out[128] = "junk";
    EXPECT_INT(https_redirect_location("", "/", out, sizeof(out)), 0);
    EXPECT_STREQ(out, "");
    return 1;
}

static int test_redirect_rejects_port_only_host(void) {
    char out[128] = "junk";
    EXPECT_INT(https_redirect_location(":80", "/", out, sizeof(out)), 0);
    EXPECT_STREQ(out, "");
    return 1;
}

static int test_redirect_rejects_ipv6_literal(void) {
    char out[128] = "junk";
    EXPECT_INT(https_redirect_location("[fe80::1]:80", "/", out, sizeof(out)), 0);
    EXPECT_STREQ(out, "");
    return 1;
}

static int test_redirect_rejects_uri_without_slash(void) {
    char out[128] = "junk";
    EXPECT_INT(https_redirect_location("10.0.0.7", "config", out, sizeof(out)), 0);
    EXPECT_STREQ(out, "");
    return 1;
}

static int test_redirect_truncation_fails_and_empties(void) {
    char out[20] = "junk";   // "https://10.0.0.7/config" is 23 chars
    EXPECT_INT(https_redirect_location("10.0.0.7", "/config", out, sizeof(out)), 0);
    EXPECT_STREQ(out, "");
    return 1;
}

static int test_redirect_exact_fit(void) {
    char out[24];   // 23 chars + NUL
    EXPECT_INT(https_redirect_location("10.0.0.7", "/config", out, sizeof(out)), 1);
    EXPECT_STREQ(out, "https://10.0.0.7/config");
    return 1;
}

// The three below document what the builder deliberately does NOT do: it
// strips the port and rejects an empty/IPv6-literal host, but it does not
// validate the remaining characters. A trailing dot is a legal FQDN; a space
// or an "@" makes a URL the browser refuses to follow, which is an acceptable
// outcome for a Host header that was already nonsense.

static int test_redirect_host_trailing_dot_passes_through(void) {
    char out[128];
    EXPECT_INT(https_redirect_location("node.lan.", "/", out, sizeof(out)), 1);
    EXPECT_STREQ(out, "https://node.lan./");
    return 1;
}

static int test_redirect_host_with_space_passes_through(void) {
    char out[128];
    EXPECT_INT(https_redirect_location("bad host", "/", out, sizeof(out)), 1);
    EXPECT_STREQ(out, "https://bad host/");
    return 1;
}

static int test_redirect_host_with_at_passes_through(void) {
    char out[128];
    EXPECT_INT(https_redirect_location("user@evil", "/", out, sizeof(out)), 1);
    EXPECT_STREQ(out, "https://user@evil/");
    return 1;
}

static int test_redirect_null_args_fail(void) {
    char out[8] = "junk";
    EXPECT_INT(https_redirect_location(NULL, "/", out, sizeof(out)), 0);
    EXPECT_INT(https_redirect_location("h", NULL, out, sizeof(out)), 0);
    EXPECT_INT(https_redirect_location("h", "/", NULL, 8), 0);
    EXPECT_INT(https_redirect_location("h", "/", out, 0), 0);
    return 1;
}

// --- tls_logic.h: civil_to_epoch / epoch_to_generalized_time -----------------
// V2.8.0: certificate validity is written as X.509 GeneralizedTime in UTC and
// read back from mbedtls_x509_time fields. The device's TZ is user-set (ntp.c
// calls setenv("TZ")), so mktime()/localtime() are unusable here; these two
// are TZ-free by construction. Reference values from `date -u -d @N`.

static int test_civil_epoch_origin(void) {
    EXPECT_INT(civil_to_epoch(1970, 1, 1, 0, 0, 0), 0);
    return 1;
}

static int test_civil_epoch_2026_01_01(void) {
    EXPECT_INT((long)civil_to_epoch(2026, 1, 1, 0, 0, 0), 1767225600L);
    return 1;
}

static int test_civil_epoch_leap_day(void) {
    // 2000-03-01 00:00Z = 951868800; the day before is 2000-02-29.
    EXPECT_INT((long)civil_to_epoch(2000, 2, 29, 0, 0, 0), 951868800L - 86400L);
    return 1;
}

static int test_civil_epoch_time_of_day(void) {
    EXPECT_INT((long)civil_to_epoch(2026, 1, 1, 12, 34, 56), 1767225600L + 12L * 3600 + 34L * 60 + 56);
    return 1;
}

static int test_generalized_time_format(void) {
    char out[15];
    EXPECT_INT(epoch_to_generalized_time(1767225600LL, out, sizeof(out)), 1);
    EXPECT_STREQ(out, "20260101000000");
    return 1;
}

static int test_generalized_time_800_days_later(void) {
    // 2026-01-01 + 800 d = 2028-03-11 (2026: 365, 2027: 365, 2028 is leap:
    // Jan 31 + Feb 29 + Mar 10 = 70 -> day 800 lands on Mar 11).
    char out[15];
    EXPECT_INT(epoch_to_generalized_time(1767225600LL + 800LL * 86400, out, sizeof(out)), 1);
    EXPECT_STREQ(out, "20280311000000");
    return 1;
}

static int test_generalized_time_roundtrip(void) {
    const int64_t t = civil_to_epoch(2031, 12, 31, 23, 59, 59);
    char out[15];
    EXPECT_INT(epoch_to_generalized_time(t, out, sizeof(out)), 1);
    EXPECT_STREQ(out, "20311231235959");
    return 1;
}

static int test_generalized_time_buffer_too_small(void) {
    char out[14] = "junk";
    EXPECT_INT(epoch_to_generalized_time(0, out, sizeof(out)), 0);
    EXPECT_STREQ(out, "");
    return 1;
}

static int test_generalized_time_negative_fails(void) {
    // Pre-1970 has no GeneralizedTime here (the era maths would still produce
    // a year, but a certificate that old is a bug, not a date).
    char out[15] = "junk";
    EXPECT_INT(epoch_to_generalized_time(-1, out, sizeof(out)), 0);
    EXPECT_STREQ(out, "");
    return 1;
}

// --- util.h: copy_fixed_field (V2.8.27) ---------------------------------------

// IDF's WiFi SSID/password fields are exact-size byte arrays: a 32-char SSID
// and a 64-char PSK must arrive complete, not cut to 31/63.
static int test_copy_fixed_field(void) {
    uint8_t b32[32];
    char s32[33];
    memset(s32, 'S', 32); s32[32] = 0;
    memset(b32, 0, sizeof b32);
    EXPECT_INT((int)copy_fixed_field(b32, sizeof b32, s32), 32);
    EXPECT_TRUE(memcmp(b32, s32, 32) == 0);

    memset(b32, 0, sizeof b32);
    EXPECT_INT((int)copy_fixed_field(b32, sizeof b32, "ten-chars!"), 10);
    EXPECT_TRUE(memcmp(b32, "ten-chars!", 10) == 0 && b32[10] == 0);   // short = still terminated

    uint8_t b64[64];
    char s64[65];
    memset(s64, 'a', 64); s64[64] = 0;
    memset(b64, 0, sizeof b64);
    EXPECT_INT((int)copy_fixed_field(b64, sizeof b64, s64), 64);
    EXPECT_TRUE(memcmp(b64, s64, 64) == 0);

    memset(b32, 0, sizeof b32);
    EXPECT_INT((int)copy_fixed_field(b32, sizeof b32, ""), 0);
    for (size_t i = 0; i < sizeof b32; i++) EXPECT_INT(b32[i], 0);

    // A source longer than the field stops at the field: the byte behind it
    // (a canary inside a larger array) must stay untouched.
    uint8_t guard[33];
    memset(guard, 0, sizeof guard);
    guard[32] = 0xC5;
    char s40[41];
    memset(s40, 'L', 40); s40[40] = 0;
    EXPECT_INT((int)copy_fixed_field(guard, 32, s40), 32);
    EXPECT_INT(guard[32], 0xC5);
    return 1;
}

// --- util.h: url_log_len (V2.8.26) --------------------------------------------

// An upload URL may carry a credential in its query (Radmon, ThingSpeak) or in
// its path (aqi.eco /update/<token>); the logged part must stop before both.
static int test_url_log_len(void) {
    static const char radmon[] = "https://radmon.org/radmon.php?user=a&password=b";
    EXPECT_INT(url_log_len(radmon), (int)(strstr(radmon, "?") - radmon));
    static const char aqi[] = "https://api.aqi.eco/update/SECRETTOKEN";
    EXPECT_INT(url_log_len(aqi), (int)strlen("https://api.aqi.eco/update/"));
    static const char plain[] = "https://api.example.org/push";
    EXPECT_INT(url_log_len(plain), (int)strlen(plain));
    static const char q_first[] = "https://x.org/a?next=/update/zz";   // '?' before /update/
    EXPECT_INT(url_log_len(q_first), (int)(strstr(q_first, "?") - q_first));
    EXPECT_INT(url_log_len(""), 0);
    EXPECT_INT(url_log_len(NULL), 0);
    return 1;
}

// --- util.h: V2.8.5 helpers -------------------------------------------------
// parse_long_strict / parse_float_strict replace strtol(val, NULL, 10) in the
// /config schema dispatch, where "abc" used to store 0.

static int test_parse_long_strict_accepts_numbers(void) {
    long v = -1;
    EXPECT_INT(parse_long_strict("150000", &v), 1);  EXPECT_INT(v, 150000);
    EXPECT_INT(parse_long_strict("-7", &v), 1);      EXPECT_INT(v, -7);
    EXPECT_INT(parse_long_strict("+3", &v), 1);      EXPECT_INT(v, 3);
    EXPECT_INT(parse_long_strict(" 42", &v), 1);     EXPECT_INT(v, 42);
    EXPECT_INT(parse_long_strict("0", &v), 1);       EXPECT_INT(v, 0);
    return 1;
}

static int test_parse_long_strict_rejects_garbage(void) {
    long v = 99;
    EXPECT_INT(parse_long_strict("abc", &v), 0);
    EXPECT_INT(parse_long_strict("12abc", &v), 0);
    EXPECT_INT(parse_long_strict("", &v), 0);
    EXPECT_INT(parse_long_strict("0x10", &v), 0);
    EXPECT_INT(parse_long_strict("1.5", &v), 0);
    EXPECT_INT(parse_long_strict("4 ", &v), 0);
    EXPECT_INT(parse_long_strict(NULL, &v), 0);
    EXPECT_INT(parse_long_strict("5", NULL), 0);
    EXPECT_INT(v, 99);   // never written on failure
    return 1;
}

static int test_parse_float_strict(void) {
    float f = -1.0f;
    EXPECT_INT(parse_float_strict("2.47", &f), 1);
    if (fabsf(f - 2.47f) > 1e-6f) return 0;
    EXPECT_INT(parse_float_strict("-0.5", &f), 1);
    if (fabsf(f + 0.5f) > 1e-6f) return 0;
    f = 7.0f;
    EXPECT_INT(parse_float_strict("abc", &f), 0);
    EXPECT_INT(parse_float_strict("1.5x", &f), 0);
    EXPECT_INT(parse_float_strict("", &f), 0);
    if (f != 7.0f) return 0;   // untouched on failure
    // nan / inf parse, but no range check can accept them.
    EXPECT_INT(parse_float_strict("nan", &f), 1);
    if (f >= 0.0f && f <= 100.0f) return 0;
    EXPECT_INT(parse_float_strict("inf", &f), 1);
    if (f >= 0.0f && f <= 100.0f) return 0;
    return 1;
}

static int test_tick_interval_plain(void) {
    EXPECT_INT(tick_interval_elapsed(1000, 0, 1000), 1);
    EXPECT_INT(tick_interval_elapsed(999, 0, 1000), 0);
    EXPECT_INT(tick_interval_remaining(400, 0, 1000), 600);
    EXPECT_INT(tick_interval_remaining(1500, 0, 1000), 0);
    return 1;
}

static int test_tick_interval_across_wrap(void) {
    // The cycle ran 100 ticks before the counter wraps; interval 15000
    // (150 s at 100 Hz). From `last` to 0 is exactly 100 ticks.
    const uint32_t last = UINT32_MAX - 99u;
    EXPECT_INT(tick_interval_elapsed(5u, last, 15000u), 0);        // 105 elapsed
    EXPECT_INT(tick_interval_remaining(5u, last, 15000u), 15000 - 105);
    EXPECT_INT(tick_interval_elapsed(14899u, last, 15000u), 0);    // 14999 elapsed
    EXPECT_INT(tick_interval_elapsed(14900u, last, 15000u), 1);    // 15000 elapsed
    // The old `now >= next` form, with next = last + interval computed
    // before the wrap: next wraps to 14900, so every tick still BEFORE the
    // wrap compares true and the cycle fires back to back. The new form
    // sees only 49 ticks elapsed there.
    const uint32_t old_next   = last + 15000u;         // wrapped to 14900
    const uint32_t pre_wrap   = UINT32_MAX - 50u;
    EXPECT_INT(pre_wrap >= old_next, 1);               // the bug
    EXPECT_INT(tick_interval_elapsed(pre_wrap, last, 15000u), 0);
    return 1;
}

static int test_fmt_kilo4_bands(void) {
    char b[8];
    fmt_kilo4(b, sizeof(b), 0.0f);      EXPECT_STREQ(b, "   0");
    fmt_kilo4(b, sizeof(b), 234.4f);    EXPECT_STREQ(b, " 234");
    fmt_kilo4(b, sizeof(b), 999.6f);    EXPECT_STREQ(b, "1000");
    fmt_kilo4(b, sizeof(b), 3420.0f);   EXPECT_STREQ(b, "3.4k");
    fmt_kilo4(b, sizeof(b), 9949.0f);   EXPECT_STREQ(b, "9.9k");
    fmt_kilo4(b, sizeof(b), 150000.0f); EXPECT_STREQ(b, "99k ");
    return 1;
}

static int test_fmt_kilo4_9950_boundary_stays_4_chars(void) {
    // 9950..9999 used to print "10.0k" (5 chars) and overflow the OLED row.
    char b[8];
    const float vals[] = { 9950.0f, 9975.0f, 9999.9f, 10000.0f, 10499.0f };
    for (size_t i = 0; i < sizeof(vals) / sizeof(vals[0]); i++) {
        fmt_kilo4(b, sizeof(b), vals[i]);
        EXPECT_INT(strlen(b), 4);
        EXPECT_STREQ(b, "10k ");
    }
    return 1;
}

static int test_tz_offset_add_colon(void) {
    char b[40] = "2026-06-13T20:45:50+1000";
    EXPECT_INT(tz_offset_add_colon(b, strlen(b), sizeof(b)), 25);
    EXPECT_STREQ(b, "2026-06-13T20:45:50+10:00");
    char m[40] = "2026-01-01T00:00:00-0330";
    tz_offset_add_colon(m, strlen(m), sizeof(m));
    EXPECT_STREQ(m, "2026-01-01T00:00:00-03:30");
    return 1;
}

static int test_tz_offset_add_colon_refuses_unsafe(void) {
    // No room for the extra byte: unchanged.
    char tight[25] = "2026-06-13T20:45:50+1000";   // 24 chars + NUL, exactly full
    EXPECT_INT(tz_offset_add_colon(tight, 24, sizeof(tight)), 24);
    EXPECT_STREQ(tight, "2026-06-13T20:45:50+1000");
    // Tail is not an offset: unchanged.
    char z[40] = "2026-06-13T20:45:50Z";
    EXPECT_INT(tz_offset_add_colon(z, strlen(z), sizeof(z)), strlen("2026-06-13T20:45:50Z"));
    EXPECT_STREQ(z, "2026-06-13T20:45:50Z");
    char shortb[8] = "+10";
    EXPECT_INT(tz_offset_add_colon(shortb, 3, sizeof(shortb)), 3);
    return 1;
}

static int test_html_esc_zero_bufsz_writes_nothing(void) {
    char guard[2] = { 'X', 'Y' };
    html_esc("a&b", guard, 0);
    EXPECT_INT(guard[0], 'X');
    EXPECT_INT(guard[1], 'Y');
    return 1;
}

// ----------------------------------------------------------------------------
// Runner
// ----------------------------------------------------------------------------

// ----------------------------------------------------------------------------
// html_esc contract  (V2.8.8, review 2.1 C1)
// ----------------------------------------------------------------------------
// ESC_WORST(n) (util.h) is how every /status and /config escape buffer is
// sized. These pin the two halves of its contract — n all-quote chars fit in
// ESC_WORST(n) bytes, one byte less drops exactly the last char — and fuzz the
// general promise: never write past bufsz, always terminate, never emit a raw
// metacharacter, and only ever stop BETWEEN input chars (no half entity).

#define ESC_CANARY 0x5A

// Reverse html_esc for the checks below. Returns the decoded length, or -1 if
// `s` holds a raw metacharacter or an '&' that starts none of the 4 entities.
static int html_unesc(const char *s, char *out, size_t outsz) {
    static const struct { const char *ent; char c; } map[] = {
        { "&amp;", '&' }, { "&quot;", '"' }, { "&lt;", '<' }, { "&gt;", '>' },
    };
    size_t o = 0;
    while (*s) {
        if (*s == '<' || *s == '>' || *s == '"') return -1;
        if (*s == '&') {
            size_t k;
            for (k = 0; k < sizeof(map) / sizeof(map[0]); k++) {
                size_t len = strlen(map[k].ent);
                if (strncmp(s, map[k].ent, len) == 0) { s += len; break; }
            }
            if (k == sizeof(map) / sizeof(map[0])) return -1;
            if (o + 1 >= outsz) return -1;
            out[o++] = map[k].c;
            continue;
        }
        if (o + 1 >= outsz) return -1;
        out[o++] = *s++;
    }
    out[o] = 0;
    return (int)o;
}

static int test_html_esc_worst_case_fits(void) {
    for (size_t n = 1; n <= 64; n++) {
        char in[65];
        char out[ESC_WORST(64) + 8];
        memset(in, '"', n);
        in[n] = 0;
        memset(out, ESC_CANARY, sizeof(out));
        html_esc(in, out, ESC_WORST(n));
        EXPECT_INT(strlen(out), 6 * n);                       // every quote kept
        for (size_t i = 0; i < n; i++) EXPECT_TRUE(strncmp(out + 6 * i, "&quot;", 6) == 0);
        for (size_t i = ESC_WORST(n); i < sizeof(out); i++)   // nothing past bufsz
            EXPECT_INT((unsigned char)out[i], ESC_CANARY);
    }
    return 1;
}

static int test_html_esc_one_byte_short_drops_last_char(void) {
    // ESC_WORST(n) - 1 = 6n+1: the documented reason for the "+2". The last
    // quote no longer fits; the output is the first n-1, cleanly terminated.
    for (size_t n = 1; n <= 64; n++) {
        char in[65];
        char out[ESC_WORST(64) + 8];
        memset(in, '"', n);
        in[n] = 0;
        memset(out, ESC_CANARY, sizeof(out));
        html_esc(in, out, ESC_WORST(n) - 1);
        EXPECT_INT(strlen(out), 6 * (n - 1));
        for (size_t i = ESC_WORST(n) - 1; i < sizeof(out); i++)
            EXPECT_INT((unsigned char)out[i], ESC_CANARY);
    }
    return 1;
}

static int test_html_esc_fuzz_contract(void) {
    // Deterministic LCG so a failure reproduces. Alphabet: the 4 metas, plain
    // ASCII, control chars and high bytes (UTF-8 lead/continuation bytes).
    static const char alpha[] = "&\"<>aZ9 =;'/\t\x01\x7f\x80\xc3\xa9\xff";
    uint32_t seed = 0x2B992DDFu;
    for (int iter = 0; iter < 20000; iter++) {
        char in[81], out[600], dec[90];
        seed = seed * 1664525u + 1013904223u;
        size_t len = (seed >> 8) % 81;
        for (size_t i = 0; i < len; i++) {
            seed = seed * 1664525u + 1013904223u;
            in[i] = alpha[(seed >> 16) % (sizeof(alpha) - 1)];
        }
        in[len] = 0;
        seed = seed * 1664525u + 1013904223u;
        size_t bufsz = 1 + (seed >> 8) % (sizeof(out) - 16);
        memset(out, ESC_CANARY, sizeof(out));
        html_esc(in, out, bufsz);
        for (size_t i = bufsz; i < sizeof(out); i++)          // no write past bufsz
            EXPECT_INT((unsigned char)out[i], ESC_CANARY);
        EXPECT_TRUE(memchr(out, 0, bufsz) != NULL);           // terminated inside
        int d = html_unesc(out, dec, sizeof(dec));
        EXPECT_TRUE(d >= 0);                                  // no raw meta, no half entity
        EXPECT_TRUE(strncmp(dec, in, (size_t)d) == 0);        // a prefix of the input
        if (bufsz >= ESC_WORST(len)) EXPECT_INT(d, len);      // ...and all of it when sized
    }
    return 1;
}

// ----------------------------------------------------------------------------
// config schema  (review 2.1 C3a)
// ----------------------------------------------------------------------------
// main/config_fields.def is the single list of runtime settings: config.h and
// config.c expand it with their own X_* macros into the struct, the defaults,
// the NVS load/save loops and the POST pre-clear + per-field dispatch that
// http_server.c's config_post() calls. Nothing
// checked the list itself, so a mistake in a new line (a 16-char key, a
// duplicate, a default outside its own bounds) compiled cleanly and surfaced
// on a node: NVS rejects the key, or the setting can never be saved. The rows
// below are expanded from the same file, so these tests follow every edit.
// The /config form side is checked against the source text of config_page.c,
// which also covers fields that the board of this host build does not have.

#include "config.h"   // config_t + CFG_*_MAX; its esp_err.h resolves to test/shim/

/** @brief One X_* line of config_fields.def, as data. */
typedef struct {
    const char *key;      ///< NVS key, which is also the HTML form field name
    char        type;     ///< 'S' string, 'B' bool, 'U' u32, 'F' f32, '8' u8
    size_t      size;     ///< declared buffer size (strings only)
    size_t      member;   ///< sizeof the generated config_t member (strings only)
    const char *sdef;     ///< string default (strings only)
    double      def;      ///< numeric / bool default
    double      lo, hi;   ///< validation bounds the POST dispatch applies
} schema_row_t;

static const schema_row_t k_schema[] = {
#define X_STR(name, size, key, def) \
    { key, 'S', (size), sizeof(((config_t *)0)->name), def, 0, 0, 0 },
#define X_BOOL(name, key, def)        { key, 'B', 0, 0, NULL, (def), 0, 1 },
#define X_U32(name, key, def, lo, hi) { key, 'U', 0, 0, NULL, (def), (lo), (hi) },
#define X_F32(name, key, def, lo, hi) { key, 'F', 0, 0, NULL, (def), (lo), (hi) },
#define X_U8(name, key, def, lo, hi)  { key, '8', 0, 0, NULL, (def), (lo), (hi) },
#include "config_fields.def"
#undef X_STR
#undef X_BOOL
#undef X_U32
#undef X_F32
#undef X_U8
};
#define SCHEMA_N (sizeof(k_schema) / sizeof(k_schema[0]))

// Form keys POSTed by the /config page (and its LoRa re-join form) that are
// deliberately NOT settings: the two submit buttons config_post() reads, and
// the DevNonce wipe checkbox of the separate re-join POST.
static const char *const k_form_control_keys[] = { "save", "save_restart", "wipe_nonces" };

static bool schema_has_key(const char *k) {
    for (size_t i = 0; i < SCHEMA_N; i++)
        if (strcmp(k_schema[i].key, k) == 0) return true;
    return false;
}

/** @brief Read a whole text file into a malloc'd NUL-terminated buffer, or NULL. */
static char *read_text_file(const char *path) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    char *buf = NULL;
    if (fseek(f, 0, SEEK_END) == 0) {
        long len = ftell(f);
        if (len > 0 && fseek(f, 0, SEEK_SET) == 0) {
            buf = malloc((size_t)len + 1);
            if (buf && fread(buf, 1, (size_t)len, f) != (size_t)len) {
                free(buf);
                buf = NULL;
            }
            if (buf) buf[len] = '\0';
        }
    }
    fclose(f);
    return buf;
}

// The tests run from the repo root (CI checkout, _test.cmd cd's there).
#define HTTP_SERVER_SRC "main/http_server.c"
#define CONFIG_PAGE_SRC "main/config_page.c"   // V2.8.45: the /config form

/** Both web page sources as one text: the scans below must see the form and
 *  every other place that could show a setting. */
static char *read_web_sources(void) {
    char *a = read_text_file(HTTP_SERVER_SRC);
    char *b = read_text_file(CONFIG_PAGE_SRC);
    char *both = NULL;
    if (a && b) {
        const size_t la = strlen(a), lb = strlen(b);
        both = malloc(la + lb + 1);
        if (both) {
            memcpy(both, a, la);
            memcpy(both + la, b, lb + 1);
        }
    }
    free(a);
    free(b);
    return both;
}

static int test_schema_expands(void) {
    // A broken expansion (an X_* macro swallowing lines) would make every
    // per-row test below pass vacuously. 91 fields today; the bound is loose
    // so removing a setting does not need a test edit.
    EXPECT_TRUE(SCHEMA_N > 50);
    return 1;
}

static int test_schema_keys_fit_nvs_and_form(void) {
    // NVS_KEY_NAME_MAX_SIZE is 16 including the NUL, so 15 characters at most;
    // a longer key fails every nvs_set_* at runtime and the setting never
    // persists. The key is also the form field name, and config_post() does
    // not URL-decode keys, so only characters a browser sends unencoded work;
    // the house convention is lowercase, digits and '_'.
    for (size_t i = 0; i < SCHEMA_N; i++) {
        const char *k = k_schema[i].key;
        size_t len = strlen(k);
        if (len == 0 || len > 15) {
            printf("    key '%s': %u chars, NVS allows 1..15\n", k, (unsigned)len);
            return 0;
        }
        for (const char *c = k; *c; c++) {
            if (!((*c >= 'a' && *c <= 'z') || (*c >= '0' && *c <= '9') || *c == '_')) {
                printf("    key '%s': character '%c' outside [a-z0-9_]\n", k, *c);
                return 0;
            }
        }
    }
    return 1;
}

static int test_schema_keys_unique(void) {
    // Two fields on one key would share one NVS slot (last save wins on both)
    // and the POST dispatch would only ever reach the first.
    for (size_t i = 0; i < SCHEMA_N; i++) {
        for (size_t j = i + 1; j < SCHEMA_N; j++) {
            if (strcmp(k_schema[i].key, k_schema[j].key) == 0) {
                printf("    key '%s' used by rows %u and %u\n", k_schema[i].key,
                       (unsigned)i, (unsigned)j);
                return 0;
            }
        }
    }
    return 1;
}

static int test_schema_numeric_defaults_within_bounds(void) {
    // The POST dispatch rejects values outside [lo, hi]. A default outside
    // them is a setting the user cannot save back unchanged: the untouched
    // form re-POSTs it and /config reports it as rejected.
    for (size_t i = 0; i < SCHEMA_N; i++) {
        const schema_row_t *r = &k_schema[i];
        if (r->type == 'S' || r->type == 'B') continue;
        if (!(isfinite(r->def) && isfinite(r->lo) && isfinite(r->hi)) ||
            r->lo > r->hi || r->def < r->lo || r->def > r->hi) {
            printf("    key '%s': default %g outside [%g, %g]\n", r->key, r->def, r->lo, r->hi);
            return 0;
        }
    }
    return 1;
}

static int test_schema_integer_bounds_fit_target_types(void) {
    // The integer dispatch parses into a `long` and compares with (long)lo /
    // (long)hi. On the target `long` is 32 bits, so a bound above INT32_MAX
    // wraps negative and rejects every value; a negative lo would let a
    // negative number through to a uint32_t / uint8_t store, where it wraps
    // huge. U8 fields must also fit their uint8_t.
    for (size_t i = 0; i < SCHEMA_N; i++) {
        const schema_row_t *r = &k_schema[i];
        if (r->type != 'U' && r->type != '8') continue;
        double top = (r->type == '8') ? 255.0 : 2147483647.0;
        if (r->lo < 0 || r->hi > top) {
            printf("    key '%s': bounds [%g, %g] do not fit %s on a 32-bit target\n",
                   r->key, r->lo, r->hi, r->type == '8' ? "uint8_t" : "uint32_t via long");
            return 0;
        }
    }
    return 1;
}

static int test_schema_string_defaults_fit(void) {
    // config_defaults() copies the default with safe_strcpy(.., size), which
    // truncates silently, so an over-long default would ship cut short.
    for (size_t i = 0; i < SCHEMA_N; i++) {
        const schema_row_t *r = &k_schema[i];
        if (r->type != 'S') continue;
        EXPECT_INT(r->member, r->size);   // struct member generated at the declared size
        if (strlen(r->sdef) >= r->size) {
            printf("    key '%s': default is %u chars, buffer holds %u\n", r->key,
                   (unsigned)strlen(r->sdef), (unsigned)(r->size - 1));
            return 0;
        }
    }
    return 1;
}

static int test_schema_every_key_on_config_form(void) {
    // A setting with no form field cannot be changed from /config, and the
    // pre-clear in config_post() turns every bool absent from the POST off on
    // each save, so a missing checkbox silently resets its setting.
    char *src = read_web_sources();
    if (!src) {
        printf("    cannot read the page sources (run the tests from the repo root)\n");
        return 0;
    }
    int ok = 1;
    for (size_t i = 0; i < SCHEMA_N; i++) {   // report every missing key, not just the first
        char needle[64];
        // In the C source the attribute is written name=\"key\".
        snprintf(needle, sizeof(needle), "name=\\\"%s\\\"", k_schema[i].key);
        if (!strstr(src, needle)) {
            printf("    key '%s' has no form field (%s)\n", k_schema[i].key, needle);
            ok = 0;
        }
    }
    free(src);
    return ok;
}

#include "config_form.h"   // V2.8.26: k_config_secret_keys for the scans below (#pragma once)

// V2.8.26: every secret field on /config is an empty password field whose
// placeholder (not its value) says whether a secret is stored.
static int test_config_form_no_secret_values(void) {
    char *src = read_web_sources();
    if (!src) {
        printf("    cannot read the page sources (run the tests from the repo root)\n");
        return 0;
    }
    int ok = 1;
    for (size_t i = 0; i < k_config_secret_keys_n; i++) {
        char needle[64];
        snprintf(needle, sizeof(needle), "name=\\\"%s\\\"", k_config_secret_keys[i]);
        const char *at = strstr(src, needle);
        if (!at) { printf("    %s: no form field\n", k_config_secret_keys[i]); ok = 0; continue; }
        // The <input …> element around the needle: attributes may come before name=.
        const char *start = at;
        while (start > src && strncmp(start, "<input", 6) != 0) start--;
        const char *end = strchr(at, '>');
        if (!end || start == src) { printf("    %s: no <input>\n", k_config_secret_keys[i]); ok = 0; continue; }
        size_t len = (size_t)(end - start);
        char elem[512];
        if (len >= sizeof elem) len = sizeof elem - 1;
        memcpy(elem, start, len);
        elem[len] = 0;
        if (!strstr(elem, "type=\\\"password\\\"") || !strstr(elem, "value=\\\"\\\"") ||
            !strstr(elem, "placeholder=\\\"%s\\\"")) {
            printf("    %s: not an empty password field with a placeholder: %.120s\n",
                   k_config_secret_keys[i], elem);
            ok = 0;
        }
    }
    free(src);
    return ok;
}

// V2.8.26: a stored secret may only reach the page through secret_placeholder()
// (which prints a fixed text); the one other use is the login check.
static int test_config_form_secret_members_only_as_placeholder(void) {
    static const char *const members[] = {
        "wifi_password", "ap_password", "lorawan_appkey", "radmon_password",
        "osm_access_token", "osm_staging_token", "thingspeak_api_key",
        "thingspeak_pm_api_key", "ftp_password", "mqtt_password", "aqi_token",
    };
    char *src = read_web_sources();
    if (!src) {
        printf("    cannot read the page sources (run the tests from the repo root)\n");
        return 0;
    }
    int ok = 1;
    EXPECT_INT((int)(sizeof members / sizeof members[0]), (int)k_config_secret_keys_n);
    for (size_t m = 0; m < sizeof members / sizeof members[0]; m++) {
        char needle[64];
        snprintf(needle, sizeof needle, "->%s", members[m]);   // through any pointer
        const size_t nl = strlen(needle);
        int seen = 0;
        for (const char *at = strstr(src, needle); at; at = strstr(at + 1, needle)) {
            const char nx = at[nl];
            const char *p = at;   // back to the start of the pointer's name
            while (p > src && (isalnum((unsigned char)p[-1]) || p[-1] == '_')) p--;
            seen++;
            if (nx == '_' || (nx >= 'a' && nx <= 'z') || (nx >= '0' && nx <= '9')) continue;  // longer name
            static const char via[]   = "secret_placeholder(";
            static const char login[] = "\"admin:%s\", ";
            const bool ok_via   = (size_t)(p - src) >= sizeof via - 1 &&
                                  strncmp(p - (sizeof via - 1), via, sizeof via - 1) == 0;
            const bool ok_login = strcmp(members[m], "ap_password") == 0 &&
                                  (size_t)(p - src) >= sizeof login - 1 &&
                                  strncmp(p - (sizeof login - 1), login, sizeof login - 1) == 0;
            // V2.8.29: the default/short warning reads the admin password but
            // prints only fixed texts.
            static const char warn[] = "config_form_admin_pw_warning(";
            const bool ok_warn  = strcmp(members[m], "ap_password") == 0 &&
                                  (size_t)(p - src) >= sizeof warn - 1 &&
                                  strncmp(p - (sizeof warn - 1), warn, sizeof warn - 1) == 0;
            if (!ok_via && !ok_login && !ok_warn) {
                printf("    %s used outside secret_placeholder(): %.60s\n", needle, p - 20);
                ok = 0;
            }
        }
        if (seen == 0) {   // the scan must find the form, or it proves nothing
            printf("    %s not found in the page sources\n", needle);
            ok = 0;
        }
    }
    free(src);
    return ok;
}

// V2.8.26: a password field that is not in the secret list would echo its value.
static int test_config_form_every_password_input_is_secret(void) {
    char *src = read_web_sources();
    if (!src) {
        printf("    cannot read the page sources (run the tests from the repo root)\n");
        return 0;
    }
    int ok = 1;
    static const char ty[] = "type=\\\"password\\\"";
    for (const char *p = strstr(src, ty); p; p = strstr(p + 1, ty)) {
        const char *start = p;
        while (start > src && strncmp(start, "<input", 6) != 0) start--;
        const char *end = strchr(p, '>');
        const char *nm = strstr(start, "name=\\\"");
        if (start == src || !end || !nm || nm > end) continue;   // CSS selector etc., not an <input>
        nm += 7;
        const char *q = strstr(nm, "\\\"");
        char key[48] = {0};
        if (q && (size_t)(q - nm) < sizeof key) memcpy(key, nm, (size_t)(q - nm));
        if (!config_form_is_secret_key(key)) {
            printf("    password field '%s' is not in k_config_secret_keys\n", key);
            ok = 0;
        }
    }
    free(src);
    return ok;
}

static int test_config_form_fields_are_schema_keys(void) {
    // The reverse direction: a form field whose name is not a schema key is
    // ignored by config_post(), so the user's input is dropped without a
    // message. Only the control keys listed above are allowed to be extra.
    char *src = read_web_sources();
    if (!src) {
        printf("    cannot read the page sources (run the tests from the repo root)\n");
        return 0;
    }
    int ok = 1, seen = 0;
    const char *open = "name=\\\"";
    for (const char *p = strstr(src, open); p; p = strstr(p, open)) {   // report all
        // Whole attribute only: skip the tail of e.g. filename=\"..\" (the
        // coredump download's Content-Disposition header). Any non-identifier
        // character before it counts, so a field at the start of a string
        // literal ("name=\"..) is still scanned.
        char before = (p == src) ? ' ' : p[-1];
        bool attr = !(isalnum((unsigned char)before) || before == '_' || before == '-');
        p += strlen(open);
        if (!attr) continue;
        const char *end = strstr(p, "\\\"");
        if (!end || end - p == 0 || end - p > 31) continue;   // not a field name
        char name[32];
        memcpy(name, p, (size_t)(end - p));
        name[end - p] = '\0';
        seen++;
        bool control = false;
        for (size_t c = 0; c < sizeof(k_form_control_keys) / sizeof(k_form_control_keys[0]); c++)
            if (strcmp(name, k_form_control_keys[c]) == 0) control = true;
        if (!control && !schema_has_key(name)) {
            printf("    form field '%s' is not in config_fields.def\n", name);
            ok = 0;
        }
    }
    free(src);
    EXPECT_TRUE(seen > 50);   // the scan really found the form, not nothing
    return ok;
}

// ----------------------------------------------------------------------------
// page_out.c  (V2.8.45)
// ----------------------------------------------------------------------------
// The buffered page writer behind /config. The sink below collects the page
// and can fail on a chosen call, like a browser that closes the tab.

#include "page_out.h"

typedef struct {
    char   data[65536];
    size_t len;
    int    calls;
    int    fail_on;   // 0 = never, n = the n-th call fails
} page_capture_t;
static page_capture_t g_page_cap;

static bool page_capture_sink(void *ctx, const char *data, size_t len) {
    page_capture_t *c = ctx;
    c->calls++;
    if (c->fail_on && c->calls >= c->fail_on) return false;
    if (c->len + len >= sizeof(c->data)) return false;
    memcpy(c->data + c->len, data, len);
    c->len += len;
    c->data[c->len] = '\0';
    return true;
}

static void page_capture_reset(int fail_on) {
    g_page_cap.len = 0;
    g_page_cap.data[0] = '\0';
    g_page_cap.calls = 0;
    g_page_cap.fail_on = fail_on;
}

static int test_page_out_equals_concat_any_cap(void) {
    // Whatever the buffer size, every piece must arrive complete and in order,
    // also an escape or a UTF-8 character that falls on the buffer's edge.
    static const char want[] = "<p>a&quot;b&lt;c&gt;&amp;d\xE2\x80\x94" "e42|12.5|x</p>";
    for (size_t cap = 1; cap <= 64; cap++) {
        char buf[64];
        page_out_t po;
        page_capture_reset(0);
        page_out_init(&po, buf, cap, page_capture_sink, &g_page_cap);
        page_puts(&po, "<p>");
        page_esc(&po, "a\"b<c>&d\xE2\x80\x94" "e");
        page_printf(&po, "%lu|%.1f|%s", 42UL, 12.5, "x");
        page_puts(&po, "</p>");
        EXPECT_TRUE(page_out_finish(&po));
        EXPECT_STREQ(g_page_cap.data, want);
        EXPECT_INT((int)po.sent, (int)strlen(want));
    }
    return 1;
}

static int test_page_esc_matches_html_esc(void) {
    // The page must show a stored value exactly as html_esc() did before.
    enum { N = 2400 };   // the longest value on /config, the MQTT CA certificate
    static char in[4][N + 1], want[ESC_WORST(N)];
    memset(in[0], '"', N);
    memset(in[1], '&', N);
    for (size_t i = 0; i < N; i++) in[2][i] = "MIIB+/=\n<>\"&"[i % 12];
    in[3][0] = '\0';
    for (size_t t = 0; t < 4; t++) {
        char buf[100];
        page_out_t po;
        html_esc(in[t], want, sizeof(want));
        page_capture_reset(0);
        page_out_init(&po, buf, sizeof(buf), page_capture_sink, &g_page_cap);
        page_esc(&po, in[t]);
        EXPECT_TRUE(page_out_finish(&po));
        EXPECT_STREQ(g_page_cap.data, want);
    }
    return 1;
}

static int test_page_printf_larger_than_buffer(void) {
    char longer[301], buf[16], want[310];
    memset(longer, 'y', 300);
    longer[300] = '\0';
    snprintf(want, sizeof(want), "ab%s", longer);
    page_out_t po;
    page_capture_reset(0);
    page_out_init(&po, buf, sizeof(buf), page_capture_sink, &g_page_cap);
    page_puts(&po, "ab");
    page_printf(&po, "%s", longer);
    EXPECT_TRUE(page_out_finish(&po));
    EXPECT_STREQ(g_page_cap.data, want);
    return 1;
}

static int test_page_puts_larger_than_buffer(void) {
    char longer[1001], buf[16], want[1010];
    memset(longer, 'z', 1000);
    longer[1000] = '\0';
    snprintf(want, sizeof(want), "ab%scd", longer);
    page_out_t po;
    page_capture_reset(0);
    page_out_init(&po, buf, sizeof(buf), page_capture_sink, &g_page_cap);
    page_puts(&po, "ab");
    page_puts(&po, longer);
    page_puts(&po, "cd");
    EXPECT_TRUE(page_out_finish(&po));
    EXPECT_STREQ(g_page_cap.data, want);
    return 1;
}

static int test_page_out_sink_failure_stops(void) {
    // After a send error nothing more may be sent, or the browser would get a
    // page with a hole in it.
    char buf[8];
    page_out_t po;
    page_capture_reset(2);
    page_out_init(&po, buf, sizeof(buf), page_capture_sink, &g_page_cap);
    for (int i = 0; i < 20; i++) {
        page_puts(&po, "12345");
        page_esc(&po, "<&>");
        page_printf(&po, "%d and a longer text", i);
    }
    EXPECT_TRUE(!page_out_finish(&po));
    EXPECT_TRUE(po.failed);
    EXPECT_INT(g_page_cap.calls, 2);
    EXPECT_INT((int)po.sent, (int)g_page_cap.len);
    return 1;
}

static int test_page_out_finish_empty(void) {
    // An empty chunk ends an HTTP response, so it must never be sent.
    char buf[8];
    page_out_t po;
    page_capture_reset(0);
    page_out_init(&po, buf, sizeof(buf), page_capture_sink, &g_page_cap);
    page_puts(&po, "");
    page_esc(&po, "");
    page_printf(&po, "%s", "");
    EXPECT_TRUE(page_out_finish(&po));
    EXPECT_INT(g_page_cap.calls, 0);
    return 1;
}

// ----------------------------------------------------------------------------
// config_form.c  (V2.8.10, review 2.1 C3b)
// ----------------------------------------------------------------------------
// main/config_form.c is the /config POST parser and its cross-field rules,
// moved out of http_server.c::config_post() so it runs here unchanged. Each
// test starts from the compiled-in defaults as the "saved" config (prev), hands
// the parser a copy of it (next, exactly what config_post() does) plus a form
// body, and checks what would be stored. Board capabilities come in as a
// struct, so both sides of every board-dependent rule run on the host even
// though this binary is built as a Heltec V2.

#include "config_form.h"

static config_t g_form_prev, g_form_next;
static config_form_result_t g_form_res;

/** @brief Defaults into prev, next = prev — the state config_post() starts from. */
static void form_reset(void) {
    // memset first so struct padding is identical in both copies and the
    // round-trip memcmp below compares only fields.
    memset(&g_form_prev, 0, sizeof g_form_prev);
    config_defaults(&g_form_prev);
    memcpy(&g_form_next, &g_form_prev, sizeof g_form_next);
    memset(&g_form_res, 0xA5, sizeof g_form_res);   // the parser must set every field
}

/** @brief Capabilities with every board-dependent feature off (a bare board). */
static config_form_caps_t form_caps_none(void) {
    config_form_caps_t c;
    memset(&c, 0, sizeof c);
    return c;
}

/** @brief Run the parser on a copy of `body` (it is decoded in place). */
static void form_apply(const char *body, const config_form_caps_t *caps) {
    char buf[1024];
    safe_strcpy(buf, body, sizeof buf);
    config_apply_form(&g_form_next, &g_form_prev, buf, caps, &g_form_res);
}

/** @brief True if `key` appears in the result's rejected list. */
static bool form_rejected_has(const char *key) {
    return strstr(g_form_res.rejected, key) != NULL;
}

// ----------------------------------------------------------------------------
// config_page.c  (V2.8.45)
// ----------------------------------------------------------------------------
// The real page, rendered here as on a Heltec V2 (test/shim/esp_http_server.h).
// The source scans above cover the fields of the other boards.

#include "config_page.h"

esp_err_t httpd_resp_send_chunk(httpd_req_t *req, const char *buf, ssize_t len) {
    (void)req;
    if (len == 0) return ESP_OK;   // end of the page
    return page_capture_sink(&g_page_cap, buf, (size_t)len) ? ESP_OK : ESP_FAIL;
}

static int test_config_page_escapes_values_and_hides_secrets(void) {
    static config_t cfg;
    config_defaults(&cfg);
#define X_STR(name, size, key, def) \
    snprintf(cfg.name, sizeof(cfg.name), "%s", config_form_is_secret_key(key) ? "SECRET-42" : "q\"<&>q");
#define X_U32(name, key, def, lo, hi)
#define X_U8(name, key, def, lo, hi)
#define X_F32(name, key, def, lo, hi)
#define X_BOOL(name, key, def)
#include "config_fields.def"
#undef X_STR
#undef X_U32
#undef X_U8
#undef X_F32
#undef X_BOOL
    httpd_req_t req = {0};
    const config_page_ctx_t ctx = {.cfg = &cfg, .chip_id = "q\"<&>q", .mac_str = "00:11"};
    page_capture_reset(0);
    EXPECT_INT(config_page_send(&req, &ctx), ESP_OK);
    EXPECT_TRUE(strstr(g_page_cap.data, "</body></html>") != NULL);
    EXPECT_TRUE(strstr(g_page_cap.data, "SECRET-42") == NULL);
    EXPECT_TRUE(strstr(g_page_cap.data, "q\"<") == NULL);
    int shown = 0;
    static const char esc[] = "q&quot;&lt;&amp;&gt;q";
    for (const char *p = strstr(g_page_cap.data, esc); p; p = strstr(p + 1, esc)) shown++;
    EXPECT_INT(shown, 21);   // 20 text settings on this board and the chip ID

    page_capture_reset(3);   // the connection breaks on the third piece
    EXPECT_INT(config_page_send(&req, &ctx), ESP_FAIL);
    EXPECT_INT(g_page_cap.calls, 3);
    return 1;
}

/** @brief True if the /config page renders the checkbox `key` on a board with `caps`.
 *
 *  Mirrors the board gates in config_page.c: the LoRaWAN block
 *  (lora_en, lora_hp) exists only with a LoRa radio, and the LNA box only on a
 *  board with the Heltec front end. lora_hp is greyed (not POSTed) without the
 *  front end; it defaults to false, so that does not matter for a defaults
 *  body. https_en and sd_stand are gated by
 *  HAL_HAS_HTTPS / HAL_HAS_SD_CARD, which the caps do not carry; both default
 *  to false, so a defaults body never contains them anyway. roam_en exists only
 *  with the roaming app; it defaults to false too, so its line matters only if
 *  that default changes. Keep this in step
 *  with the page: a box missing here but shown there hides a real POST.
 */
static bool form_page_shows(const char *key, const config_form_caps_t *caps) {
    if (strcmp(key, "lora_en") == 0 || strcmp(key, "lora_hp") == 0) return caps->has_lorawan;
    if (strcmp(key, "lora_lna") == 0) return caps->has_lorawan && caps->has_lora_fem;
    if (strcmp(key, "roam_en") == 0) return caps->has_wifi_roaming;
    return true;
}

/** @brief Re-submit the stored defaults exactly as the page would on a board with `caps`. */
static int form_roundtrip_check(const config_form_caps_t *caps) {
    form_reset();
    char body[1024];
    int n = 0;
    for (size_t i = 0; i < SCHEMA_N; i++) {
        if (k_schema[i].type == 'B' && k_schema[i].def != 0 && form_page_shows(k_schema[i].key, caps))
            n += snprintf(body + n, sizeof body - (size_t)n, "%s=on&", k_schema[i].key);
    }
    snprintf(body + n, sizeof body - (size_t)n, "save=1");
    form_apply(body, caps);
    EXPECT_TRUE(memcmp(&g_form_next, &g_form_prev, sizeof g_form_next) == 0);
    EXPECT_STREQ(g_form_res.rejected, "");
    EXPECT_TRUE(!g_form_res.restart_requested);
    return 1;
}

static int test_form_roundtrip_unchanged(void) {
    // The page POSTs every ticked box and every value. Re-submitting the
    // defaults (default-true bools ticked, nothing else) must store exactly
    // what was saved: no rule may move a field that the user did not touch.
    // V2.8.37: once per board class, with only the boxes that board's page
    // shows. Until then the body ticked every default-true box on a bare board,
    // including lora_lna, which no page without the front end can send; the
    // first real save on those boards turned lorawan_lna off unnoticed.
    config_form_caps_t caps = form_caps_none();             // no LoRa (S3D, QT Py, ...)
    if (!form_roundtrip_check(&caps)) return 0;
    caps.has_lorawan = true;                                // XIAO + Wio: bare SX1262
    if (!form_roundtrip_check(&caps)) return 0;
    caps.has_lora_fem = true;                               // Heltec V4: front end
    if (!form_roundtrip_check(&caps)) return 0;
    caps.has_wifi_roaming = true;                           // V2.8.47: every PSRAM board
    return form_roundtrip_check(&caps);
}

// V2.8.47: search for a stronger access point (roam_en, roam_rssi, roam_int, roam_diff).

static int test_form_roam_defaults(void) {
    form_reset();
    EXPECT_TRUE(!g_form_prev.wifi_roam_enable);       // most networks have one access point
    EXPECT_INT(g_form_prev.wifi_roam_weak_dbm, 72);   // stored without the minus sign
    EXPECT_INT(g_form_prev.wifi_roam_interval_s, 240);
    EXPECT_INT(g_form_prev.wifi_roam_min_gain_db, 10);
    return 1;
}

static int test_form_roam_values_kept(void) {
    config_form_caps_t caps = form_caps_none();
    caps.has_wifi_roaming = true;
    form_reset();
    form_apply("roam_en=on&roam_rssi=80&roam_int=120&roam_diff=6", &caps);
    EXPECT_TRUE(g_form_next.wifi_roam_enable);
    EXPECT_INT(g_form_next.wifi_roam_weak_dbm, 80);
    EXPECT_INT(g_form_next.wifi_roam_interval_s, 120);
    EXPECT_INT(g_form_next.wifi_roam_min_gain_db, 6);
    EXPECT_STREQ(g_form_res.rejected, "");
    form_reset();
    form_apply("roam_rssi=80&roam_int=120", &caps);   // box unticked
    EXPECT_TRUE(!g_form_next.wifi_roam_enable);
    return 1;
}

static int test_form_roam_out_of_range_rejected(void) {
    // ESP-IDF keeps the interval in 8 bits: 256 and more must never be stored.
    config_form_caps_t caps = form_caps_none();
    caps.has_wifi_roaming = true;
    static const char *const bad[] = {"roam_int=59", "roam_int=251", "roam_int=600", "roam_rssi=49", "roam_rssi=91",
                                      "roam_diff=0", "roam_diff=4", "roam_diff=21"};
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        form_reset();
        form_apply(bad[i], &caps);
        EXPECT_INT(g_form_next.wifi_roam_interval_s, 240);
        EXPECT_INT(g_form_next.wifi_roam_weak_dbm, 72);
        EXPECT_INT(g_form_next.wifi_roam_min_gain_db, 10);
        EXPECT_TRUE(g_form_res.rejected[0] != '\0');
    }
    return 1;
}

static int test_form_roam_kept_without_roaming(void) {
    // The page of such a board does not show the settings: a save must not change them.
    const config_form_caps_t caps = form_caps_none();
    form_reset();
    g_form_prev.wifi_roam_enable = true;
    form_apply("save=1", &caps);
    EXPECT_TRUE(g_form_next.wifi_roam_enable);
    form_reset();
    form_apply("roam_rssi=80&roam_int=120&roam_diff=6", &caps);
    EXPECT_INT(g_form_next.wifi_roam_min_gain_db, 10);
    EXPECT_INT(g_form_next.wifi_roam_weak_dbm, 72);
    EXPECT_INT(g_form_next.wifi_roam_interval_s, 240);
    return 1;
}

static int test_form_preclears_bools(void) {
    // An unticked checkbox is simply absent from the body, so absent = false.
    form_reset();
    g_form_prev.send_madavi = true;
    g_form_next.send_madavi = true;
    config_form_caps_t caps = form_caps_none();
    form_apply("save=1", &caps);
    EXPECT_TRUE(!g_form_next.send_madavi);
    return 1;
}

static int test_form_url_decodes(void) {
    form_reset();
    config_form_caps_t caps = form_caps_none();
    form_apply("wifi_ssid=a%20b", &caps);
    EXPECT_STREQ(g_form_next.wifi_ssid, "a b");
    return 1;
}

static int test_form_oled_step(void) {
    // oled_bright accepts 0 (off) or 10..100 in steps of 10, tighter than the
    // schema's generic [0,100]; an off-step value keeps the saved one.
    config_form_caps_t caps = form_caps_none();
    form_reset();
    form_apply("oled_bright=55", &caps);
    EXPECT_INT(g_form_next.oled_brightness_pct, g_form_prev.oled_brightness_pct);
    EXPECT_TRUE(form_rejected_has("oled_bright"));
    form_reset();
    form_apply("oled_bright=50", &caps);
    EXPECT_INT(g_form_next.oled_brightness_pct, 50);
    EXPECT_STREQ(g_form_res.rejected, "");
    form_reset();
    form_apply("oled_bright=0", &caps);
    EXPECT_INT(g_form_next.oled_brightness_pct, 0);
    return 1;
}

static int test_form_strict_numeric(void) {
    // "abc" must not be read as 0 (V2.8.5 strict parse): rejected, value kept.
    form_reset();
    config_form_caps_t caps = form_caps_none();
    form_apply("ftp_int=abc", &caps);
    EXPECT_INT(g_form_next.ftp_interval_min, g_form_prev.ftp_interval_min);
    EXPECT_TRUE(form_rejected_has("ftp_int"));
    return 1;
}

static int test_form_save_restart(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    form_apply("save_restart=1", &caps);
    EXPECT_TRUE(g_form_res.restart_requested);
    form_reset();
    form_apply("save=1", &caps);
    EXPECT_TRUE(!g_form_res.restart_requested);
    return 1;
}

static int test_form_11bg_forces_ht20(void) {
    // 802.11b/g has no HT40, so 11bg-only implies 20 MHz even when the
    // (disabled, therefore not POSTed) ht20 box is absent.
    form_reset();
    config_form_caps_t caps = form_caps_none();
    form_apply("wifi_11bg=on", &caps);
    EXPECT_TRUE(g_form_next.wifi_ht20_only);
    return 1;
}

static int test_form_caps_force_off(void) {
    // Each board-dependent checkbox is forced off where the hardware is
    // missing and kept where it exists: both sides of each rule.
    const char *body = "wifi_ext_a=on&i2c_pinout=on&batt_present=on";
    config_form_caps_t caps = form_caps_none();
    form_reset();
    form_apply(body, &caps);
    EXPECT_TRUE(!g_form_next.use_external_antenna);
    EXPECT_TRUE(!g_form_next.i2c_pinout);
    EXPECT_TRUE(!g_form_next.batt_present);
    caps.has_antenna_switch = true;
    caps.has_i2c_pinout_switch = true;
    caps.has_fuel_gauge = true;
    form_reset();
    form_apply(body, &caps);
    EXPECT_TRUE(g_form_next.use_external_antenna);
    EXPECT_TRUE(g_form_next.i2c_pinout);
    EXPECT_TRUE(g_form_next.batt_present);
    return 1;
}

static int test_form_ftp_ps_preserved(void) {
    // With global power save off, the greyed FTP box is not POSTed; the
    // saved choice must survive instead of being cleared.
    form_reset();
    g_form_prev.ftp_ps_disabled = true;
    g_form_next.ftp_ps_disabled = true;
    config_form_caps_t caps = form_caps_none();
    form_apply("wifi_ps_dis=on", &caps);
    EXPECT_TRUE(g_form_next.ftp_ps_disabled);
    return 1;
}

static int test_form_tube_off_clears(void) {
    // No tube: the radiation-only targets and the count-path filters go off.
    form_reset();
    config_form_caps_t caps = form_caps_none();
    form_apply("send_rad=on&send_gmc=on&send_ts=on&pcnt_filt=on&dt_guard=on&hv_blank=on",
               &caps);
    EXPECT_TRUE(!g_form_next.tube_enabled);
    EXPECT_TRUE(!g_form_next.send_radmon);
    EXPECT_TRUE(!g_form_next.send_gmc);
    EXPECT_TRUE(!g_form_next.send_thingspeak);
    EXPECT_TRUE(!g_form_next.pcnt_filter);
    EXPECT_TRUE(!g_form_next.deadtime_guard);
    EXPECT_TRUE(!g_form_next.hv_blank);
    return 1;
}

static int test_form_pcnt_beats_guard(void) {
    form_reset();
    config_form_caps_t caps = form_caps_none();
    form_apply("tube_en=on&pcnt_filt=on&dt_guard=on", &caps);
    EXPECT_TRUE(g_form_next.pcnt_filter);
    EXPECT_TRUE(!g_form_next.deadtime_guard);
    return 1;
}

static int test_form_mqtt_mode_b_needs_ca(void) {
    // Mode B (custom CA) with an empty CA is refused: previous mode and CA
    // kept, and the reason reported.
    form_reset();
    // Saved mode 2 (not the default 0), so restoring "the saved mode" is told
    // apart from merely resetting to 0.
    g_form_prev.mqtt_tls_mode = 2;
    safe_strcpy(g_form_prev.mqtt_tls_ca, "OLD-CA", sizeof g_form_prev.mqtt_tls_ca);
    memcpy(&g_form_next, &g_form_prev, sizeof g_form_next);
    config_form_caps_t caps = form_caps_none();
    form_apply("mqtt_tls=on&mqtt_tls_m=1&mqtt_tls_ca=", &caps);
    EXPECT_INT(g_form_next.mqtt_tls_mode, 2);
    EXPECT_STREQ(g_form_next.mqtt_tls_ca, "OLD-CA");
    EXPECT_TRUE(form_rejected_has("mqtt_tls_m (Mode B needs a CA certificate)"));
    return 1;
}

static int test_form_rejected_list_truncates(void) {
    // Thirty bad values: the report is cut at its buffer, never past it
    // (the ASan leg turns an overrun into a failure).
    form_reset();
    char body[1024];
    int n = 0;
    for (int i = 0; i < 30; i++)
        n += snprintf(body + n, sizeof body - (size_t)n, "ftp_int=x&");
    snprintf(body + n, sizeof body - (size_t)n, "save=1");
    config_form_caps_t caps = form_caps_none();
    form_apply(body, &caps);
    // Thirty keys joined with ", " would be 268 characters: the list must stop at exactly 159
    // characters + NUL, starting with the first keys in order.
    EXPECT_INT((int)strlen(g_form_res.rejected), (int)sizeof g_form_res.rejected - 1);
    EXPECT_TRUE(strncmp(g_form_res.rejected, "ftp_int, ftp_int", 16) == 0);
    return 1;
}

static int test_form_lora_hex(void) {
    // LoRaWAN boards validate the EUIs/key as exact-length hex; other boards
    // take the generic string copy (the fields exist in every build).
    config_form_caps_t caps = form_caps_none();
    caps.has_lorawan = true;
    form_reset();
    form_apply("lora_deveui=0011223344556677", &caps);
    EXPECT_STREQ(g_form_next.lorawan_deveui, "0011223344556677");
    EXPECT_STREQ(g_form_res.rejected, "");
    form_reset();
    safe_strcpy(g_form_prev.lorawan_deveui, "AAAAAAAAAAAAAAAA", sizeof g_form_prev.lorawan_deveui);
    memcpy(&g_form_next, &g_form_prev, sizeof g_form_next);
    form_apply("lora_deveui=xyz", &caps);
    EXPECT_STREQ(g_form_next.lorawan_deveui, "AAAAAAAAAAAAAAAA");
    EXPECT_TRUE(form_rejected_has("lora_deveui"));
    form_apply("lora_deveui=", &caps);
    EXPECT_STREQ(g_form_next.lorawan_deveui, "");
    form_reset();
    form_apply("lora_appkey=0123456789abcdef0123456789abcde", &caps);   // 31 hex chars
    EXPECT_TRUE(form_rejected_has("lora_appkey"));
    caps.has_lorawan = false;
    form_reset();
    form_apply("lora_deveui=xyz", &caps);
    EXPECT_STREQ(g_form_next.lorawan_deveui, "xyz");
    EXPECT_STREQ(g_form_res.rejected, "");
    return 1;
}

static int test_form_revc_forced_v2_without_switch(void) {
    // Only the Rev C socket boards may move the pulse input; a hand-crafted
    // POST on any other board must still store V2.
    form_reset();
    config_form_caps_t caps = form_caps_none();
    form_apply("revc_carrier=3", &caps);
    EXPECT_INT(g_form_next.revc_carrier, 2);
    return 1;
}

static int test_form_revc_v3_with_switch(void) {
    config_form_caps_t caps = form_caps_none();
    caps.has_carrier_rev_switch = true;
    form_reset();
    EXPECT_INT(g_form_prev.revc_carrier, 2);   // default = V2, every deployed carrier
    form_apply("revc_carrier=3", &caps);
    EXPECT_INT(g_form_next.revc_carrier, 3);
    EXPECT_STREQ(g_form_res.rejected, "");
    form_apply("revc_carrier=2", &caps);
    EXPECT_INT(g_form_next.revc_carrier, 2);
    return 1;
}

// V2.8.42: syslog transport. RELP only where the board has it (PSRAM boards); a stored 1 on any
// other board runs UDP, and the form cannot store 1 there.
static int test_form_syslog_proto_default_udp(void) {
    form_reset();
    EXPECT_INT(g_form_prev.syslog_proto, 0);
    return 1;
}

static int test_form_syslog_proto_forced_udp_without_relp(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    form_apply("syslog_pr=1", &caps);
    EXPECT_INT(g_form_next.syslog_proto, 0);
    config_t c = g_form_prev;
    c.syslog_proto = 1;                        // e.g. NVS from an S3 node
    EXPECT_INT(syslog_effective_proto(&c, &caps), 0);
    return 1;
}

static int test_form_syslog_proto_kept_with_relp(void) {
    config_form_caps_t caps = form_caps_none();
    caps.has_syslog_relp = true;
    form_reset();
    form_apply("syslog_pr=1", &caps);
    EXPECT_INT(g_form_next.syslog_proto, 1);
    EXPECT_INT(syslog_effective_proto(&g_form_next, &caps), 1);
    form_apply("syslog_pr=0", &caps);
    EXPECT_INT(g_form_next.syslog_proto, 0);
    return 1;
}

// V2.8.44: security mode of the setup AP (0 WPA2, 1 WPA2/WPA3, 2 WPA3 only). Boards without
// PSRAM always run WPA2; a password too short for WPA leaves the AP open on every board.

/** @brief Mode a node runs with this stored value, board capability and AP password. */
static ap_auth_t ap_mode_for(uint8_t stored, bool wpa3, const char *pw) {
    config_form_caps_t caps = form_caps_none();
    caps.has_ap_wpa3 = wpa3;
    form_reset();
    g_form_prev.ap_auth = stored;
    safe_strcpy(g_form_prev.ap_password, pw, sizeof g_form_prev.ap_password);
    return ap_auth_effective(&g_form_prev, &caps);
}

static int test_form_ap_auth_default_mixed(void) {
    form_reset();
    EXPECT_INT(g_form_prev.ap_auth, AP_AUTH_WPA2_WPA3);
    return 1;
}

static int test_form_ap_auth_values_kept(void) {
    config_form_caps_t caps = form_caps_none();
    caps.has_ap_wpa3 = true;
    form_reset();
    form_apply("ap_auth=2", &caps);
    EXPECT_INT(g_form_next.ap_auth, AP_AUTH_WPA3);
    form_apply("ap_auth=0", &caps);
    EXPECT_INT(g_form_next.ap_auth, AP_AUTH_WPA2);
    EXPECT_STREQ(g_form_res.rejected, "");
    return 1;
}

static int test_form_ap_auth_bad_rejected(void) {
    config_form_caps_t caps = form_caps_none();
    caps.has_ap_wpa3 = true;
    form_reset();
    form_apply("ap_auth=3", &caps);
    EXPECT_INT(g_form_next.ap_auth, AP_AUTH_WPA2_WPA3);
    EXPECT_TRUE(form_rejected_has("ap_auth"));
    return 1;
}

static int test_form_ap_auth_kept_without_psram(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    g_form_prev.ap_auth = 0;   // not the default, so "keep" and "force the default" differ
    g_form_next.ap_auth = 0;
    form_apply("ap_auth=2", &caps);
    EXPECT_INT(g_form_next.ap_auth, 0);
    return 1;
}

static int test_ap_auth_no_psram_stays_wpa2(void) {
    for (uint8_t v = 0; v <= 2; v++) EXPECT_INT(ap_mode_for(v, false, "12345678"), AP_AUTH_WPA2);
    EXPECT_INT(ap_mode_for(1, false, "1234567"), AP_AUTH_OPEN);
    return 1;
}

static int test_ap_auth_modes(void) {
    EXPECT_INT(ap_mode_for(0, true, "12345678"), AP_AUTH_WPA2);
    EXPECT_INT(ap_mode_for(1, true, "12345678"), AP_AUTH_WPA2_WPA3);
    EXPECT_INT(ap_mode_for(2, true, "12345678"), AP_AUTH_WPA3);
    EXPECT_STREQ(ap_auth_name(AP_AUTH_WPA2), "WPA2");
    EXPECT_STREQ(ap_auth_name(AP_AUTH_WPA2_WPA3), "WPA2/WPA3");
    EXPECT_STREQ(ap_auth_name(AP_AUTH_WPA3), "WPA3 only");
    EXPECT_STREQ(ap_auth_name(AP_AUTH_OPEN), "open");
    return 1;
}

static int test_ap_auth_short_password_open(void) {
    for (uint8_t v = 0; v <= 2; v++) EXPECT_INT(ap_mode_for(v, true, "1234567"), AP_AUTH_OPEN);
    return 1;
}

static int test_ap_auth_bad_value_runs_default(void) {
    // config_load() does no range check, so a corrupt NVS value reaches this rule.
    // 255 is AP_AUTH_OPEN: one bad byte must never open the AP.
    EXPECT_INT(ap_mode_for(3, true, "12345678"), AP_AUTH_WPA2_WPA3);
    EXPECT_INT(ap_mode_for(255, true, "12345678"), AP_AUTH_WPA2_WPA3);
    return 1;
}

static int test_form_revc_out_of_range_rejected(void) {
    // Only 2 and 3 exist; anything else keeps the saved value and is reported.
    static const char *const bad[] = { "revc_carrier=0", "revc_carrier=1",
                                       "revc_carrier=4", "revc_carrier=abc" };
    config_form_caps_t caps = form_caps_none();
    caps.has_carrier_rev_switch = true;
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        form_reset();
        g_form_prev.revc_carrier = 3;
        g_form_next.revc_carrier = 3;
        form_apply(bad[i], &caps);
        EXPECT_INT(g_form_next.revc_carrier, 3);
        EXPECT_TRUE(form_rejected_has("revc_carrier"));
    }
    return 1;
}

static int test_form_revc_fixed_board_stores_3(void) {
    // V2.8.11: a board built for one carrier (XIAO + Wio, V3 only) has no
    // switch, but must store the carrier it really uses, not V2.
    config_form_caps_t caps = form_caps_none();
    caps.carrier_rev_fixed = 3;
    form_reset();
    form_apply("revc_carrier=2", &caps);
    EXPECT_INT(g_form_next.revc_carrier, 3);
    form_reset();
    form_apply("save=1", &caps);
    EXPECT_INT(g_form_next.revc_carrier, 3);
    return 1;
}

static int test_form_lora_hp_forced_off_without_fem(void) {
    // V2.8.11: high-power mode drives the Heltec's GC1109 amplifier. A LoRa board
    // without one (XIAO + Wio) must never store it, even from a ticked box or
    // a config saved on a Heltec.
    config_form_caps_t caps = form_caps_none();
    caps.has_lorawan = true;
    form_reset();
    g_form_prev.lorawan_high_power = true;
    g_form_next.lorawan_high_power = true;
    form_apply("lora_en=on&lora_hp=on", &caps);
    EXPECT_TRUE(!g_form_next.lorawan_high_power);
    EXPECT_TRUE(g_form_next.lorawan_enabled);
    return 1;
}

// V2.8.22: whenever a PA is in the TX path its gain goes to RadioLib, so the
// stack's power (= the band's EIRP limit) is what reaches the antenna. Before,
// a V4.2 with high power on got no offset and sent ~11 dB above the limit.
static int test_lw_pa_offset(void) {
    EXPECT_INT(lw_pa_offset_db(false, false), 0);              // V4.2, PA bypassed
    EXPECT_INT(lw_pa_offset_db(false, true), LW_PA_GAIN_DB);   // V4.2, PA on (the fix)
    EXPECT_INT(lw_pa_offset_db(true, false), LW_PA_GAIN_DB);   // V4.3: PA always in TX
    EXPECT_INT(lw_pa_offset_db(true, true), LW_PA_GAIN_DB);    //   setting has no effect
    // EU868: the stack asks 16 dBm EIRP; the radio gets 16 - 11 = 5 dBm, which
    // Heltec's table (868 MHz, PA on) puts at 15.8 dBm at the antenna port.
    EXPECT_INT(16 - lw_pa_offset_db(false, true), 5);
    return 1;
}

// lorawan_mac.h (V2.8.23) — MAC commands and answers in plain words. Vectors:
// a DevStatusReq/Ans pair seen on air (gateway record: downlink FOpts "06",
// then uplink FOpts "06 ff 09"), the rest built from LoRaWAN 1.0.4 §5.
static char g_mac_buf[LW_MAC_LINE_MAX];

static int test_lw_mac_dev_status_pair(void) {
    const uint8_t down[] = { 0x06 };
    lw_mac_format_down(down, sizeof(down), true, g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "DevStatusReq (asks for battery level and link margin)");
    const uint8_t up[] = { 0x06, 0xFF, 0x09 };
    lw_mac_format_up(up, sizeof(up), g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "DevStatusAns — battery not measured (0xFF), margin +9 dB (SNR of the downlink as received)");
    const uint8_t up2[] = { 0x06, 0x00, 0x3B };   // external power, margin 6-bit -5
    lw_mac_format_up(up2, sizeof(up2), g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "DevStatusAns — battery external power (0), margin -5 dB (SNR of the downlink as received)");
    const uint8_t up3[] = { 0x06, 127, 0x00 };
    lw_mac_format_up(up3, sizeof(up3), g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "DevStatusAns — battery 127 of 254 (50 %), margin +0 dB (SNR of the downlink as received)");
    return 1;
}

static int test_lw_mac_link_adr_fixed_plan(void) {
    // AU915 two-block form: all 125 kHz off + 500 kHz ch 65, then ch 8-15 on;
    // DR5, power index 2, NbTrans 1 in the last block.
    const uint8_t down[] = { 0x03, 0x5F, 0x02, 0x00, 0x70, 0x03, 0x52, 0x00, 0xFF, 0x01 };
    lw_mac_format_down(down, sizeof(down), true, g_mac_buf, sizeof(g_mac_buf));
    // RadioLib applies the run as one block: masks in order, DR/power/NbTrans of the last.
    EXPECT_STREQ(g_mac_buf, "LinkADRReq (2 blocks, applied together) — DR5, TX power index 2 (max EIRP - 4 dB), all "
                 "125 kHz channels off, 500 kHz channels set to: 65, then 125 kHz channels 0-15 set to: 8-15, "
                 "NbTrans 1 (each uplink sent 1 time)");
    const uint8_t sub[] = { 0x03, 0xF0, 0x02, 0x00, 0x53 };   // ChMaskCntl 5: sub-band 2, NbTrans 3
    lw_mac_format_down(sub, sizeof(sub), true, g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "LinkADRReq — data rate unchanged, TX power index 0 (max EIRP), adds channels 8-15 and "
                 "500 kHz channel 65, NbTrans 3 (each uplink sent 3 times)");
    const uint8_t ans[] = { 0x03, 0x07, 0x03, 0x06 };
    lw_mac_format_up(ans, sizeof(ans), g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "LinkADRAns — TX power accepted, data rate accepted, channel mask accepted; LinkADRAns — "
                 "TX power accepted, data rate accepted, channel mask REJECTED");
    return 1;
}

static int test_lw_mac_dynamic_plan_settings(void) {
    // EU868: channels 0-2 + 4, RX2 back to 869.525 MHz DR3, RX1 delay 1 s.
    const uint8_t down[] = { 0x03, 0x00, 0x17, 0x00, 0x00, 0x05, 0x03, 0xD2, 0xAD, 0x84, 0x08, 0x00 };
    lw_mac_format_down(down, sizeof(down), false, g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "LinkADRReq — DR0, TX power index 0 (max EIRP), channels 0-15 set to: 0-2, 4, NbTrans 0 = "
                 "back to the default of 1 transmission per uplink; "
                 "RXParamSetupReq — RX1 DR offset 0, RX2 DR3 at 869.525 MHz; RXTimingSetupReq — RX1 opens 1 s after "
                 "the uplink");
    const uint8_t ch[] = { 0x07, 0x03, 0x18, 0x4F, 0x84, 0x50, 0x07, 0x04, 0x00, 0x00, 0x00, 0x00 };
    lw_mac_format_down(ch, sizeof(ch), false, g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "NewChannelReq — channel 3 at 867.1 MHz, DR0-DR5; NewChannelReq — channel 4 removed");
    const uint8_t up[] = { 0x05, 0x07, 0x08 };
    lw_mac_format_up(up, sizeof(up), g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "RXParamSetupAns — RX1 DR offset accepted, RX2 DR accepted, RX2 frequency accepted "
                 "(repeated in every uplink until the next downlink); RXTimingSetupAns (applied) (repeated in every "
                 "uplink until the next downlink)");
    return 1;
}

static int test_lw_mac_time_duty_tx_param(void) {
    // DeviceTimeAns for 2026-11-09 00:08:56.500 UTC: GPS 1478218154 s + 128/256 s.
    const uint8_t down[] = { 0x0D, 0xAA, 0xD1, 0x1B, 0x58, 0x80, 0x04, 0x07, 0x09, 0x3D, 0x02, 0x0C, 0x01 };
    lw_mac_format_down(down, sizeof(down), true, g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "DeviceTimeAns — network time 2026-11-09 00:08:56.500 UTC at the end of our uplink; "
                 "DutyCycleReq — on air at most 1/128 of the time (MaxDCycle 7); TxParamSetupReq — max EIRP 30 dBm, "
                 "uplink dwell time 400 ms limit, downlink dwell time 400 ms limit; LinkCheckAns — our uplink arrived "
                 "12 dB above the demodulation floor, heard by 1 gateway");
    const uint8_t dc0[] = { 0x04, 0x00 };
    lw_mac_format_down(dc0, sizeof(dc0), false, g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "DutyCycleReq — no extra limit from the network, only the band's own (MaxDCycle 0)");
    return 1;
}

static int test_lw_mac_unknown_incomplete_truncated(void) {
    const uint8_t unk[] = { 0x06, 0x55, 0x01 };   // RadioLib stops at an unknown CID
    lw_mac_format_down(unk, sizeof(unk), true, g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "DevStatusReq (asks for battery level and link margin); unknown MAC command 0x55 — the "
                 "rest is not decoded (RadioLib skips it too): 5501");
    const uint8_t inc[] = { 0x03, 0x52 };
    lw_mac_format_down(inc, sizeof(inc), true, g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "03: incomplete (1 of 4 bytes) — not applied by RadioLib");
    lw_mac_format_down(inc, 0, true, g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "");
    // Fifteen 1-byte commands into a small buffer: cut, terminated, no overrun.
    uint8_t many[15];
    memset(many, 0x06, sizeof(many));
    char small[40];
    memset(small, 'x', sizeof(small));
    lw_mac_format_down(many, sizeof(many), true, small, 32);
    EXPECT_INT(strlen(small), 31);
    for (size_t k = 32; k < sizeof(small); k++) EXPECT_TRUE(small[k] == 'x');   // nothing past the limit
    lw_mac_utc(0, small, sizeof(small));   // the epoch and a leap day render
    EXPECT_STREQ(small, "1970-01-01 00:00:00");
    lw_mac_utc(1709208000u, small, sizeof(small));
    EXPECT_STREQ(small, "2024-02-29 12:00:00");
    return 1;
}

static int test_lw_mac_dynamic_cntl_answerless_mhz(void) {
    // EU868 ChMaskCntl 6 (all on), 5 (banks, no 500 kHz on a dynamic plan),
    // 7 (reserved: RadioLib rejects the mask), and an empty block.
    const uint8_t down[] = { 0x03, 0x5F, 0x00, 0x00, 0x60, 0x03, 0x5F, 0x01, 0x00, 0x50,
                             0x03, 0x5F, 0x00, 0x00, 0x70 };
    lw_mac_format_down(down, sizeof(down), false, g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "LinkADRReq (3 blocks, applied together) — DR5, TX power unchanged, all defined channels "
                 "on, then adds channels 0-7, then ChMaskCntl 7 (reserved in this region, so the node rejects the "
                 "channel mask), NbTrans 0 = back to the default of 1 transmission per uplink");
    const uint8_t empty[] = { 0x03, 0x5F, 0x00, 0x00, 0x01 };
    lw_mac_format_down(empty, sizeof(empty), true, g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "LinkADRReq — DR5, TX power unchanged, 125 kHz channels 0-15 set to: none, NbTrans 1 "
                 "(each uplink sent 1 time)");
    // A LinkADRReq cut short after one full block: the full block alone.
    const uint8_t cut[] = { 0x03, 0x5F, 0x00, 0x00, 0x01, 0x03, 0x5F };
    lw_mac_format_down(cut, sizeof(cut), true, g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "LinkADRReq — DR5, TX power unchanged, 125 kHz channels 0-15 set to: none, NbTrans 1 "
                 "(each uplink sent 1 time); 03: incomplete (1 of 4 bytes) — not applied by RadioLib");
    // A second LinkADRReq after another command: rejected by RadioLib, not applied.
    const uint8_t two[] = { 0x03, 0x5F, 0x00, 0x00, 0x01, 0x06, 0x03, 0x2F, 0x00, 0x00, 0x01 };
    lw_mac_format_down(two, sizeof(two), true, g_mac_buf, sizeof(g_mac_buf));
    EXPECT_STREQ(g_mac_buf, "LinkADRReq — DR5, TX power unchanged, 125 kHz channels 0-15 set to: none, NbTrans 1 "
                 "(each uplink sent 1 time); DevStatusReq (asks for battery level and link margin); LinkADRReq (a "
                 "second, separate one) — not applied: the node rejects it, only one LinkADRReq block per downlink "
                 "counts");
    // Empty answer queue: explained only by answerless commands.
    const uint8_t lc[] = { 0x02, 0x0C, 0x01, 0x0D, 1, 2, 3, 4, 5 };
    EXPECT_TRUE(lw_mac_down_answerless(lc, sizeof(lc)));
    const uint8_t mixed[] = { 0x02, 0x0C, 0x01, 0x06 };
    EXPECT_TRUE(!lw_mac_down_answerless(mixed, sizeof(mixed)));
    EXPECT_TRUE(!lw_mac_down_answerless(lc, 2));   // incomplete
    EXPECT_TRUE(!lw_mac_down_answerless(lc, 0));
    char f[48];
    lw_mac_mhz(8680000u, f, sizeof(f));
    EXPECT_STREQ(f, "868.0");
    lw_mac_mhz(9233000u, f, sizeof(f));
    EXPECT_STREQ(f, "923.3");
    return 1;
}

static int test_rxobs_note_mac_frames(void) {
    rxobs_hit_t h;
    memset(&h, 0, sizeof(h));
    // A MAC-only downlink: MHDR 0x60, DevAddr 260b1234 (made up), FCtrl FOptsLen 1, FCnt 128, FOpts 06, MIC.
    const uint8_t f1[] = { 0x60, 0x34, 0x12, 0x0B, 0x26, 0x01, 0x80, 0x00, 0x06, 1, 2, 3, 4 };
    rxobs_note_mac(&h, f1, sizeof(f1));
    EXPECT_TRUE(h.mac_seen);
    EXPECT_INT(h.fopts_len, 1);
    EXPECT_INT(h.fopts[0], 0x06);
    EXPECT_INT(h.fport, -1);
    // Confirmed down, no FOpts, FPort 1 + 1 byte payload (a test downlink).
    const uint8_t f2[] = { 0xA0, 0x34, 0x12, 0x0B, 0x26, 0x20, 0x81, 0x00, 0x01, 0x01, 1, 2, 3, 4 };
    rxobs_note_mac(&h, f2, sizeof(f2));
    EXPECT_TRUE(h.mac_seen);
    EXPECT_INT(h.fopts_len, 0);
    EXPECT_INT(h.fport, 1);
    EXPECT_INT(h.frm_len, 1);
    // FPort 0: MAC commands in the encrypted payload (3 bytes).
    const uint8_t f3[] = { 0x60, 0x34, 0x12, 0x0B, 0x26, 0x00, 0x82, 0x00, 0x00, 9, 9, 9, 1, 2, 3, 4 };
    rxobs_note_mac(&h, f3, sizeof(f3));
    EXPECT_INT(h.fport, 0);
    EXPECT_INT(h.frm_len, 3);
    // Join accept, and a FOptsLen longer than the frame: nothing kept.
    const uint8_t f4[] = { 0x20, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
    rxobs_note_mac(&h, f4, sizeof(f4));
    EXPECT_TRUE(!h.mac_seen);
    const uint8_t f5[] = { 0x60, 0x34, 0x12, 0x0B, 0x26, 0x0F, 0x80, 0x00, 0x06, 1, 2, 3, 4 };
    rxobs_note_mac(&h, f5, sizeof(f5));
    EXPECT_TRUE(!h.mac_seen);
    return 1;
}

// V2.8.25: rxobs_dl_kind() — the "downlink (RXn): …" wording. The empty case
// is the 12-byte frame TTN sent the XIAO on 2026-11-11 to answer ADRACKReq
// (FCntDown 353), which V2.8.24 logged as "MAC commands only".
static int test_rxobs_dl_kind(void) {
    rxobs_hit_t h;
    memset(&h, 0, sizeof(h));
    EXPECT_INT(rxobs_dl_kind(NULL), RXOBS_DL_UNKNOWN);
    EXPECT_INT(rxobs_dl_kind(&h), RXOBS_DL_UNKNOWN);   // mac_seen false
    // Empty: MHDR 0x60, DevAddr, FCtrl ADR bit only (FOptsLen 0), FCnt 353, MIC — 12 bytes.
    const uint8_t e[] = { 0x60, 0x34, 0x12, 0x0B, 0x26, 0x80, 0x61, 0x01, 1, 2, 3, 4 };
    rxobs_note_mac(&h, e, sizeof(e));
    EXPECT_INT(rxobs_dl_kind(&h), RXOBS_DL_EMPTY);
    // FPort 0 with nothing after it: RadioLib skips it, so still empty.
    const uint8_t e0[] = { 0x60, 0x34, 0x12, 0x0B, 0x26, 0x80, 0x62, 0x01, 0x00, 1, 2, 3, 4 };
    rxobs_note_mac(&h, e0, sizeof(e0));
    EXPECT_INT(rxobs_dl_kind(&h), RXOBS_DL_EMPTY);
    // FOpts DevStatusReq (06).
    const uint8_t m[] = { 0x60, 0x34, 0x12, 0x0B, 0x26, 0x01, 0x63, 0x01, 0x06, 1, 2, 3, 4 };
    rxobs_note_mac(&h, m, sizeof(m));
    EXPECT_INT(rxobs_dl_kind(&h), RXOBS_DL_MAC);
    // FPort 0 with a 3-byte (encrypted) MAC payload.
    const uint8_t m0[] = { 0x60, 0x34, 0x12, 0x0B, 0x26, 0x00, 0x64, 0x01, 0x00, 9, 9, 9, 1, 2, 3, 4 };
    rxobs_note_mac(&h, m0, sizeof(m0));
    EXPECT_INT(rxobs_dl_kind(&h), RXOBS_DL_MAC);
    // FPort 1, 0 bytes of data.
    const uint8_t p[] = { 0x60, 0x34, 0x12, 0x0B, 0x26, 0x00, 0x65, 0x01, 0x01, 1, 2, 3, 4 };
    rxobs_note_mac(&h, p, sizeof(p));
    EXPECT_INT(rxobs_dl_kind(&h), RXOBS_DL_PORT_NO_DATA);
    // FPort 1, 1 byte (the port-1 test downlink).
    const uint8_t d[] = { 0x60, 0x34, 0x12, 0x0B, 0x26, 0x00, 0x66, 0x01, 0x01, 0x01, 1, 2, 3, 4 };
    rxobs_note_mac(&h, d, sizeof(d));
    EXPECT_INT(rxobs_dl_kind(&h), RXOBS_DL_DATA);
    // FOpts AND data: MAC wins (the "MAC from network:" line follows either way).
    const uint8_t md[] = { 0x60, 0x34, 0x12, 0x0B, 0x26, 0x01, 0x67, 0x01, 0x06, 0x01, 0x01, 1, 2, 3, 4 };
    rxobs_note_mac(&h, md, sizeof(md));
    EXPECT_INT(rxobs_dl_kind(&h), RXOBS_DL_MAC);
    // Confirmed (MHDR 0xA0) empty frame: still empty.
    const uint8_t ce[] = { 0xA0, 0x34, 0x12, 0x0B, 0x26, 0x80, 0x68, 0x01, 1, 2, 3, 4 };
    rxobs_note_mac(&h, ce, sizeof(ce));
    EXPECT_INT(rxobs_dl_kind(&h), RXOBS_DL_EMPTY);
    // FPort 200 (>= 128) with 1 byte: data, not a negative port read as empty.
    const uint8_t hp[] = { 0x60, 0x34, 0x12, 0x0B, 0x26, 0x00, 0x69, 0x01, 0xC8, 0x01, 1, 2, 3, 4 };
    rxobs_note_mac(&h, hp, sizeof(hp));
    EXPECT_INT(rxobs_dl_kind(&h), RXOBS_DL_DATA);
    // A join accept on a reused record: mac_seen cleared -> unknown, not the stale kind.
    const uint8_t ja[] = { 0x20, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
    rxobs_note_mac(&h, ja, sizeof(ja));
    EXPECT_INT(rxobs_dl_kind(&h), RXOBS_DL_UNKNOWN);
    return 1;
}

static int test_rxobs_accepted_hit(void) {
    // Foreign frame in #1 RX1 (dropped), ours in #2 RX1: the accepted one is #2's.
    rxt_begin(3); rxt_tx(867.9, 3, 1); rxt_tx(868.3, 2, 0);
    const rxobs_hit_t *h = rxobs_accepted_hit(&g_rxt, 1);
    EXPECT_TRUE(h == &g_rxt.rep[1].w[0]);
    EXPECT_INT(h->rx_addr, RXT_OWN);
    EXPECT_TRUE(rxobs_accepted_hit(&g_rxt, 0) == NULL);         // no downlink
    EXPECT_TRUE(rxobs_accepted_hit(&g_rxt, -1112) == NULL);     // unusable frame
    // Ours in RX2 of the only TX: st 2 picks RX2.
    rxt_begin(1); rxt_tx(867.1, 1, 2);
    EXPECT_TRUE(rxobs_accepted_hit(&g_rxt, 2) == &g_rxt.rep[0].w[1]);
    // Ours in #1 RX1, then a MAC-only TX whose RX1 gets another frame of ours:
    // the accepted frame is the FIRST kept one, the nested one is found after it.
    rxt_begin(1); rxt_tx(867.1, 2, 0); rxt_tx(868.1, 2, 0);
    EXPECT_TRUE(rxobs_accepted_hit(&g_rxt, 1) == &g_rxt.rep[0].w[0]);
    EXPECT_INT(rxobs_split(&g_rxt, 1).own_tx, 1);
    EXPECT_TRUE(rxobs_nested_hit(&g_rxt, 1) == &g_rxt.rep[1].w[0]);
    rxt_begin(1); rxt_tx(867.1, 2, 0); rxt_tx(868.1, 1, 1);   // MAC-only TX heard nothing
    EXPECT_TRUE(rxobs_nested_hit(&g_rxt, 1) == NULL);
    // st 1 but no frame recorded (RX_DONE never read out): nothing to decode.
    rxt_begin(1); rxt_tx(867.1, 4, 0);
    EXPECT_TRUE(rxobs_accepted_hit(&g_rxt, 1) == NULL);
    return 1;
}

static int test_form_lora_hp_kept_with_fem(void) {
    config_form_caps_t caps = form_caps_none();
    caps.has_lorawan  = true;
    caps.has_lora_fem = true;
    form_reset();
    form_apply("lora_hp=on", &caps);
    EXPECT_TRUE(g_form_next.lorawan_high_power);
    form_reset();
    g_form_prev.lorawan_high_power = true;
    g_form_next.lorawan_high_power = true;
    form_apply("save=1", &caps);   // unticked box = off, as for every bool
    EXPECT_TRUE(!g_form_next.lorawan_high_power);
    return 1;
}

static int test_form_lora_lna_kept_without_fem(void) {
    // V2.8.37: the LNA box exists only on the Heltec page. Elsewhere a save
    // must keep the stored value, whatever the body says: before, the bool
    // pre-clear turned the default (on) off at the first save of every board
    // without the front end, and the result page reported "Changed: lora_lna".
    config_form_caps_t caps = form_caps_none();
    for (int lora = 0; lora < 2; lora++) {          // no radio, then XIAO + Wio
        caps.has_lorawan = (lora == 1);
        form_reset();                               // stored: default on
        form_apply("save=1", &caps);
        EXPECT_TRUE(g_form_next.lorawan_lna);
        form_reset();
        g_form_prev.lorawan_lna = false;            // stored off (flipped by an older save)
        g_form_next.lorawan_lna = false;
        form_apply("lora_lna=on", &caps);           // hand-made POST: still no change
        EXPECT_TRUE(!g_form_next.lorawan_lna);
    }
    return 1;
}

static int test_form_lora_lna_follows_box_with_fem(void) {
    // On the Heltec the box is on the page, so it behaves like every bool:
    // ticked = on, absent = off (the "LNA bypass" choice).
    config_form_caps_t caps = form_caps_none();
    caps.has_lorawan  = true;
    caps.has_lora_fem = true;
    form_reset();
    form_apply("save=1", &caps);
    EXPECT_TRUE(!g_form_next.lorawan_lna);
    form_reset();
    g_form_prev.lorawan_lna = false;
    g_form_next.lorawan_lna = false;
    form_apply("lora_lna=on", &caps);
    EXPECT_TRUE(g_form_next.lorawan_lna);
    return 1;
}

// --- V2.8.26: secret fields (empty = keep, "-" = clear) ---------------------

/** @brief Put the same value into a string field of both prev and next. */
#define FORM_SEED(field, val)                                                 \
    do {                                                                      \
        safe_strcpy(g_form_prev.field, (val), sizeof g_form_prev.field);      \
        safe_strcpy(g_form_next.field, (val), sizeof g_form_next.field);      \
    } while (0)

static const char k_hex32[] = "00112233445566778899aabbccddeeff";

// An empty secret field keeps the stored value.
static int test_form_secret_empty_keeps(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    FORM_SEED(mqtt_password, "old");
    form_apply("mqtt_pw=&save=1", &caps);
    EXPECT_STREQ(g_form_next.mqtt_password, "old");
    EXPECT_STREQ(g_form_res.rejected, "");
    return 1;
}

// Exactly "-" (also URL-encoded) clears a secret.
static int test_form_secret_dash_clears(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    FORM_SEED(mqtt_password, "old");
    form_apply("mqtt_pw=-&save=1", &caps);
    EXPECT_STREQ(g_form_next.mqtt_password, "");
    form_reset();
    FORM_SEED(mqtt_password, "old");
    form_apply("mqtt_pw=%2D&save=1", &caps);
    EXPECT_STREQ(g_form_next.mqtt_password, "");
    EXPECT_STREQ(g_form_res.rejected, "");
    return 1;
}

// Anything else is the new secret; only an exact "-" clears.
static int test_form_secret_new_value_sets(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    FORM_SEED(mqtt_password, "old");
    form_apply("mqtt_pw=new1&save=1", &caps);
    EXPECT_STREQ(g_form_next.mqtt_password, "new1");
    form_reset();
    FORM_SEED(mqtt_password, "old");
    form_apply("mqtt_pw=-x&save=1", &caps);
    EXPECT_STREQ(g_form_next.mqtt_password, "-x");
    return 1;
}

// Long secrets are stored complete (a 64-char token, a 32-hex AppKey).
static int test_form_secret_long_values_complete(void) {
    static const char tok64[] =
        "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
    config_form_caps_t caps = form_caps_none();
    caps.has_lorawan = true;
    form_reset();
    char body[256];
    snprintf(body, sizeof body, "osm_tok=%s&lora_appkey=%s&save=1", tok64, k_hex32);
    form_apply(body, &caps);
    EXPECT_STREQ(g_form_next.osm_access_token, tok64);
    EXPECT_STREQ(g_form_next.lorawan_appkey, k_hex32);
    EXPECT_STREQ(g_form_res.rejected, "");
    return 1;
}

// The admin password cannot be cleared; empty keeps it as for every secret.
static int test_form_ap_pw_clear_rejected(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    form_apply("ap_pw=-&save=1", &caps);
    EXPECT_STREQ(g_form_next.ap_password, g_form_prev.ap_password);
    EXPECT_TRUE(form_rejected_has("ap_pw"));
    form_reset();
    form_apply("ap_pw=&save=1", &caps);
    EXPECT_STREQ(g_form_next.ap_password, g_form_prev.ap_password);
    EXPECT_STREQ(g_form_res.rejected, "");
    return 1;
}

// V2.8.29: which warning /config shows for a stored admin password.
static int test_admin_pw_warning(void) {
    EXPECT_INT(config_form_admin_pw_warning("ESP32Geiger"), ADMIN_PW_DEFAULT);
    EXPECT_INT(config_form_admin_pw_warning("esp32geiger"), ADMIN_PW_OK);
    EXPECT_INT(config_form_admin_pw_warning("1234567"), ADMIN_PW_SHORT);
    EXPECT_INT(config_form_admin_pw_warning(""), ADMIN_PW_SHORT);
    EXPECT_INT(config_form_admin_pw_warning("12345678"), ADMIN_PW_OK);
    return 1;
}

// V2.8.29: a new admin password shorter than 8 is rejected with its reason;
// the other fields of the same save are still applied.
static int test_form_ap_pw_short_rejected_others_saved(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    form_apply("ap_pw=1234567&ftp_int=30&save=1", &caps);
    EXPECT_STREQ(g_form_next.ap_password, g_form_prev.ap_password);
    EXPECT_TRUE(form_rejected_has("ap_pw (needs at least 8 characters)"));
    EXPECT_INT(g_form_next.ftp_interval_min, 30);
    return 1;
}

// V2.8.29: exactly 8 characters is accepted.
static int test_form_ap_pw_eight_accepted(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    form_apply("ap_pw=12345678&save=1", &caps);
    EXPECT_STREQ(g_form_next.ap_password, "12345678");
    EXPECT_STREQ(g_form_res.rejected, "");
    return 1;
}

// V2.8.29: an empty field still keeps a stored password that is too short
// (pre-V2.8.29 nodes) — a plain save must not fail on it.
static int test_form_ap_pw_empty_keeps_short_stored(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    FORM_SEED(ap_password, "short");
    form_apply("ap_pw=&save=1", &caps);
    EXPECT_STREQ(g_form_next.ap_password, "short");
    EXPECT_STREQ(g_form_res.rejected, "");
    return 1;
}

// V2.8.29: region or sub-band differ → the saved LoRaWAN session must go.
static int test_form_lw_plan_changed(void) {
    form_reset();
    EXPECT_TRUE(!config_form_lorawan_plan_changed(&g_form_prev, &g_form_next));
    g_form_next.lorawan_subband = (uint8_t)(g_form_prev.lorawan_subband + 1);
    EXPECT_TRUE(config_form_lorawan_plan_changed(&g_form_prev, &g_form_next));
    form_reset();
    g_form_next.lorawan_region = (uint8_t)(g_form_prev.lorawan_region + 1);
    EXPECT_TRUE(config_form_lorawan_plan_changed(&g_form_prev, &g_form_next));
    return 1;
}

// V2.8.29: other LoRaWAN fields do not count as a channel-plan change.
static int test_form_lw_plan_unchanged_other_lora_fields(void) {
    form_reset();
    safe_strcpy(g_form_next.lorawan_deveui, "0011223344556677", sizeof g_form_next.lorawan_deveui);
    g_form_next.lorawan_dr = (uint8_t)(g_form_prev.lorawan_dr + 1);
    EXPECT_TRUE(!config_form_lorawan_plan_changed(&g_form_prev, &g_form_next));
    return 1;
}

// A secret longer than its field is rejected, never silently cut (a cut admin
// password would be unknown to the owner).
static int test_form_secret_too_long_rejected(void) {
    config_form_caps_t caps = form_caps_none();
    char body[256];
    char v[100];

    form_reset();
    memset(v, 'a', 33); v[33] = 0;                       // CFG_AP_PW_MAX + 1
    snprintf(body, sizeof body, "ap_pw=%s&save=1", v);
    form_apply(body, &caps);
    EXPECT_STREQ(g_form_next.ap_password, g_form_prev.ap_password);
    EXPECT_TRUE(form_rejected_has("ap_pw"));

    form_reset();
    memset(v, 'b', 32); v[32] = 0;                       // exactly CFG_AP_PW_MAX: fits
    snprintf(body, sizeof body, "ap_pw=%s&save=1", v);
    form_apply(body, &caps);
    EXPECT_STREQ(g_form_next.ap_password, v);
    EXPECT_STREQ(g_form_res.rejected, "");

    form_reset();
    FORM_SEED(mqtt_password, "old");
    memset(v, 'c', 65); v[65] = 0;                       // CFG_PASSWORD_MAX + 1
    snprintf(body, sizeof body, "mqtt_pw=%s&save=1", v);
    form_apply(body, &caps);
    EXPECT_STREQ(g_form_next.mqtt_password, "old");
    EXPECT_TRUE(form_rejected_has("mqtt_pw"));

    form_reset();
    memset(v, 'd', 64); v[64] = 0;                       // 64-hex WPA PSK: fits
    snprintf(body, sizeof body, "wifi_pw=%s&save=1", v);
    form_apply(body, &caps);
    EXPECT_STREQ(g_form_next.wifi_password, v);
    return 1;
}

// AppKey: empty keeps, "-" unconfigures, bad hex is still rejected.
static int test_form_appkey_keep_clear(void) {
    config_form_caps_t caps = form_caps_none();
    caps.has_lorawan = true;
    form_reset();
    FORM_SEED(lorawan_appkey, k_hex32);
    form_apply("lora_appkey=&save=1", &caps);
    EXPECT_STREQ(g_form_next.lorawan_appkey, k_hex32);
    EXPECT_STREQ(g_form_res.rejected, "");
    form_reset();
    FORM_SEED(lorawan_appkey, k_hex32);
    form_apply("lora_appkey=-&save=1", &caps);
    EXPECT_STREQ(g_form_next.lorawan_appkey, "");
    form_reset();
    FORM_SEED(lorawan_appkey, k_hex32);
    form_apply("lora_appkey=xyz&save=1", &caps);
    EXPECT_STREQ(g_form_next.lorawan_appkey, k_hex32);
    EXPECT_TRUE(form_rejected_has("lora_appkey"));
    return 1;
}

// A kept secret first in the body must not stop the fields after it.
static int test_form_secret_first_then_fields(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    FORM_SEED(mqtt_password, "old");
    g_form_prev.send_madavi = false;
    g_form_next.send_madavi = false;
    form_apply("mqtt_pw=&mqtt_user=bob&send_mad=on&save_restart=1", &caps);
    EXPECT_STREQ(g_form_next.mqtt_user, "bob");
    EXPECT_TRUE(g_form_next.send_madavi);
    EXPECT_TRUE(g_form_res.restart_requested);
    EXPECT_STREQ(g_form_next.mqtt_password, "old");
    return 1;
}

/** @brief Seed all 11 secrets with distinct values. */
static void form_seed_all_secrets(void) {
    FORM_SEED(wifi_password, "wifi-secret-1");
    FORM_SEED(ap_password, "admin-secret-2");
    FORM_SEED(lorawan_appkey, k_hex32);
    FORM_SEED(radmon_password, "radmon-3");
    FORM_SEED(osm_access_token, "osmtok-4");
    FORM_SEED(osm_staging_token, "osmst-5");
    FORM_SEED(thingspeak_api_key, "ts-6");
    FORM_SEED(thingspeak_pm_api_key, "tspm-7");
    FORM_SEED(ftp_password, "ftp-8");
    FORM_SEED(mqtt_password, "mqtt-9");
    FORM_SEED(aqi_token, "aqi-10");
}

/** @brief Re-save with every secret EMPTY, interleaved with the ticked bools. */
static int form_roundtrip_empty_secrets(bool has_lorawan) {
    config_form_caps_t caps = form_caps_none();
    caps.has_lorawan = has_lorawan;
    form_reset();
    form_seed_all_secrets();
    char body[1024];
    int n = 0;
    size_t s = 0;
    for (size_t i = 0; i < SCHEMA_N; i++) {
        if (k_schema[i].type != 'B' || k_schema[i].def == 0) continue;
        if (s < k_config_secret_keys_n)
            n += snprintf(body + n, sizeof body - (size_t)n, "%s=&", k_config_secret_keys[s++]);
        n += snprintf(body + n, sizeof body - (size_t)n, "%s=on&", k_schema[i].key);
    }
    while (s < k_config_secret_keys_n)
        n += snprintf(body + n, sizeof body - (size_t)n, "%s=&", k_config_secret_keys[s++]);
    n += snprintf(body + n, sizeof body - (size_t)n, "save=1");
    EXPECT_TRUE(n > 0 && (size_t)n < sizeof body);   // form_apply copies into 1024 B
    form_apply(body, &caps);
    EXPECT_TRUE(memcmp(&g_form_next, &g_form_prev, sizeof g_form_next) == 0);
    EXPECT_STREQ(g_form_res.rejected, "");
    return 1;
}

// A plain re-save (all secret fields empty) changes no stored byte.
static int test_form_secret_roundtrip_empty(void) {
    EXPECT_TRUE(form_roundtrip_empty_secrets(false));
    EXPECT_TRUE(form_roundtrip_empty_secrets(true));
    return 1;
}

// Non-secret fields keep today's behaviour: "-" is a value, empty clears.
static int test_form_non_secret_dash_and_empty(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    form_apply("mqtt_user=-&save=1", &caps);
    EXPECT_STREQ(g_form_next.mqtt_user, "-");
    form_reset();
    FORM_SEED(mqtt_user, "bob");
    form_apply("mqtt_user=&save=1", &caps);
    EXPECT_STREQ(g_form_next.mqtt_user, "");
    return 1;
}

// The secret key list names 11 real form keys.
static int test_form_secret_keys_exist(void) {
    EXPECT_INT((int)k_config_secret_keys_n, 11);
    for (size_t i = 0; i < k_config_secret_keys_n; i++) {
        bool found = false;
        for (size_t j = 0; j < SCHEMA_N; j++)
            if (strcmp(k_schema[j].key, k_config_secret_keys[i]) == 0) found = true;
        if (!found) printf("    unknown secret key %s\n", k_config_secret_keys[i]);
        EXPECT_TRUE(found);
        EXPECT_TRUE(config_form_is_secret_key(k_config_secret_keys[i]));
    }
    EXPECT_TRUE(!config_form_is_secret_key("mqtt_user"));
    return 1;
}

// The change summary names secrets only, never their values.
static int test_form_secret_changes_summary(void) {
    char out[128];
    form_reset();
    config_form_secret_changes(&g_form_prev, &g_form_next, out, sizeof out);
    EXPECT_STREQ(out, "");
    FORM_SEED(mqtt_password, "a");
    FORM_SEED(wifi_password, "x");
    safe_strcpy(g_form_next.mqtt_password, "", sizeof g_form_next.mqtt_password);
    safe_strcpy(g_form_next.wifi_password, "y", sizeof g_form_next.wifi_password);
    config_form_secret_changes(&g_form_prev, &g_form_next, out, sizeof out);
    EXPECT_STREQ(out, "changed: wifi_pw; cleared: mqtt_pw");
    EXPECT_TRUE(strchr(out, 'x') == NULL && strchr(out, 'y') == NULL);   // no values
    char small[16];
    config_form_secret_changes(&g_form_prev, &g_form_next, small, sizeof small);
    EXPECT_TRUE(strlen(small) < sizeof small);
    form_reset();
    safe_strcpy(g_form_next.mqtt_user, "bob", sizeof g_form_next.mqtt_user);
    config_form_secret_changes(&g_form_prev, &g_form_next, out, sizeof out);
    EXPECT_STREQ(out, "");
    return 1;
}

// --- V2.8.27: character rules for MQTT prefix, openSenseMap box IDs, aqi token ---

/** @brief Post `key=<encoded>`; true if the key was accepted (not in the rejected list). */
static bool form_post_one(const char *key, const char *encoded) {
    config_form_caps_t caps = form_caps_none();
    char body[256];
    snprintf(body, sizeof body, "%s=%s&save=1", key, encoded);
    form_apply(body, &caps);
    return !form_rejected_has(key);
}

// MQTT prefix: letters, digits and _ - . / only (topic- and JSON-safe).
static int test_form_mqtt_prefix_charset(void) {
    static const char *const bad[] = {"a%22b", "a+b", "a%2Bb", "a%23b", "a%5Cb", "a%C3%BCb", "a%24b"};
    form_reset();
    EXPECT_TRUE(form_post_one("mqtt_pfx", "home/geiger_1.a-b"));
    EXPECT_STREQ(g_form_next.mqtt_topic_prefix, "home/geiger_1.a-b");
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        form_reset();
        FORM_SEED(mqtt_topic_prefix, "geiger");
        if (form_post_one("mqtt_pfx", bad[i])) printf("    accepted %s\n", bad[i]);
        EXPECT_TRUE(form_rejected_has("mqtt_pfx"));
        EXPECT_STREQ(g_form_next.mqtt_topic_prefix, "geiger");
    }
    return 1;
}

// openSenseMap box IDs: letters and digits (staging IDs are alphanumeric).
static int test_form_osm_box_charset(void) {
    static const char *const keys[] = {"osm_box", "osm_st_box"};
    for (size_t k = 0; k < 2; k++) {
        form_reset();
        EXPECT_TRUE(form_post_one(keys[k], "5f2b56f4263bf1001b0d5c2e"));
        form_reset();
        EXPECT_TRUE(form_post_one(keys[k], "xkwy3b925w783phvpy21vand"));
        static const char *const bad[] = {"ab/cd", "ab%3Fx", "a+b"};
        for (size_t i = 0; i < 3; i++) {
            form_reset();
            EXPECT_TRUE(!form_post_one(keys[k], bad[i]));
        }
    }
    EXPECT_STREQ(g_form_next.osm_staging_box_id, "");   // last bad post kept the default
    return 1;
}

// aqi.eco token: letters/digits; still a secret (empty = keep, "-" = clear).
static int test_form_aqi_token_charset(void) {
    form_reset();
    EXPECT_TRUE(form_post_one("aqi_tok", "abc123XYZ"));
    EXPECT_STREQ(g_form_next.aqi_token, "abc123XYZ");
    form_reset();
    FORM_SEED(aqi_token, "abc123");
    EXPECT_TRUE(!form_post_one("aqi_tok", "ab%2Fcd"));
    EXPECT_STREQ(g_form_next.aqi_token, "abc123");
    form_reset();
    FORM_SEED(aqi_token, "abc123");
    EXPECT_TRUE(!form_post_one("aqi_tok", "ab%3Fcd"));
    form_reset();
    FORM_SEED(aqi_token, "abc123");
    EXPECT_TRUE(form_post_one("aqi_tok", ""));          // keep
    EXPECT_STREQ(g_form_next.aqi_token, "abc123");
    form_reset();
    FORM_SEED(aqi_token, "abc123");
    EXPECT_TRUE(form_post_one("aqi_tok", "-"));         // clear
    EXPECT_STREQ(g_form_next.aqi_token, "");
    return 1;
}

// A stored value that breaks the new rule is refused on re-save; the rest of
// the same save still goes through.
static int test_form_charset_unchanged_value_resaved(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    FORM_SEED(mqtt_topic_prefix, "bad\"x");
    form_apply("mqtt_pfx=bad%22x&mqtt_user=bob&save=1", &caps);
    EXPECT_TRUE(form_rejected_has("mqtt_pfx"));
    EXPECT_STREQ(g_form_next.mqtt_topic_prefix, "bad\"x");
    EXPECT_STREQ(g_form_next.mqtt_user, "bob");
    return 1;
}

// --- V2.8.28: change list + unknown field names ------------------------------

/** @brief The body a browser posts for an unchanged default config, plus `extra`. */
static void form_defaults_body(char *body, size_t sz, const char *extra) {
    int n = 0;
    for (size_t i = 0; i < SCHEMA_N; i++) {
        if (k_schema[i].type == 'B' && k_schema[i].def != 0)
            n += snprintf(body + n, sz - (size_t)n, "%s=on&", k_schema[i].key);
    }
    snprintf(body + n, sz - (size_t)n, "%ssave=1", extra);
}

/** @brief config_form_changes() of the harness configs into a buffer. */
static const char *form_changes(void) {
    static char out[CONFIG_CHANGES_BUF];
    config_form_changes(&g_form_prev, &g_form_next, out, sizeof out);
    return out;
}

/** @brief config_form_unknown_text() of the last parse. */
static const char *form_unknown(void) {
    static char out[CONFIG_UNKNOWN_TEXT_BUF];
    config_form_unknown_text(&g_form_res, out, sizeof out);
    return out;
}

// Changed fields come in schema order, comma separated.
static int test_form_changes_lists_in_schema_order(void) {
    form_reset();
    g_form_next.ftp_interval_min = 30;
    g_form_next.send_madavi = !g_form_prev.send_madavi;
    EXPECT_STREQ(form_changes(), "send_mad, ftp_int");
    return 1;
}

// A browser save that changes nothing lists nothing (bools are pre-cleared and
// re-set to the same value: "arrived" is not "changed").
static int test_form_changes_none_when_same_form(void) {
    config_form_caps_t caps = form_caps_none();
    char body[1024];
    form_reset();
    form_defaults_body(body, sizeof body, "ftp_int=60&");
    form_apply(body, &caps);
    EXPECT_STREQ(form_changes(), "");
    return 1;
}

// A rejected value is kept, so it is not a change.
static int test_form_changes_rejected_not_listed(void) {
    config_form_caps_t caps = form_caps_none();
    char body[1024];
    form_reset();
    form_defaults_body(body, sizeof body, "ftp_int=999999999&");
    form_apply(body, &caps);
    EXPECT_STREQ(form_changes(), "");
    EXPECT_TRUE(form_rejected_has("ftp_int"));
    return 1;
}

// Secrets have their own line; they never appear in the change list.
static int test_form_changes_skips_secrets(void) {
    form_reset();
    safe_strcpy(g_form_next.mqtt_password, "x", sizeof g_form_next.mqtt_password);
    safe_strcpy(g_form_next.wifi_password, "y", sizeof g_form_next.wifi_password);
    EXPECT_STREQ(form_changes(), "");
    return 1;
}

// A secret skipped in front of a normal field leaves no stray separator.
static int test_form_changes_secret_before_normal(void) {
    form_reset();
    safe_strcpy(g_form_next.wifi_password, "x", sizeof g_form_next.wifi_password);
    safe_strcpy(g_form_next.wifi_hostname, "h", sizeof g_form_next.wifi_hostname);
    EXPECT_STREQ(form_changes(), "wifi_host");
    return 1;
}

// A field changed by a cross-field rule (tube off clears a radiation upload) is
// listed although no key named it.
static int test_form_changes_cross_field(void) {
    config_form_caps_t caps = form_caps_none();
    char body[1024];
    form_reset();
    g_form_prev.send_radmon = true;
    g_form_next.send_radmon = true;
    form_defaults_body(body, sizeof body, "send_rad=on&");
    char *t = strstr(body, "tube_en=on&");   // untick the tube
    EXPECT_TRUE(t != NULL);
    memmove(t, t + strlen("tube_en=on&"), strlen(t + strlen("tube_en=on&")) + 1);
    form_apply(body, &caps);
    const char *c = form_changes();
    EXPECT_TRUE(strstr(c, "tube_en") != NULL);
    EXPECT_TRUE(strstr(c, "send_rad") != NULL);
    return 1;
}

// Float fields are compared too.
static int test_form_changes_float(void) {
    form_reset();
    g_form_next.station_altitude_m = 123.0f;
    EXPECT_STREQ(form_changes(), "alt_m");
    return 1;
}

/** @brief A body that changes almost every non-secret value (bools all cleared). */
static void form_change_everything(void) {
    config_form_caps_t caps = form_caps_none();
    char body[3072];
    int n = 0;
    for (size_t i = 0; i < SCHEMA_N; i++) {
        const schema_row_t *r = &k_schema[i];
        if (config_form_is_secret_key(r->key)) continue;
        if (r->type == 'S')
            n += snprintf(body + n, sizeof body - (size_t)n, "%s=zz&", r->key);
        else if (r->type != 'B')
            n += snprintf(body + n, sizeof body - (size_t)n, "%s=%g&", r->key,
                          r->def != r->lo ? r->lo : r->hi);
    }
    snprintf(body + n, sizeof body - (size_t)n, "save=1");
    form_reset();
    config_apply_form(&g_form_next, &g_form_prev, body, &caps, &g_form_res);
}

/** @brief Checks a capped list: whole schema keys, no secrets, suffix count. */
static int check_capped(const char *out, size_t min_total, size_t *total) {
    const char *suf = strstr(out, "\xE2\x80\xA6 (+");
    EXPECT_TRUE(suf != NULL);
    unsigned more = 0;
    EXPECT_TRUE(sscanf(suf + 6, "%u more)", &more) == 1);
    EXPECT_TRUE(more >= 1);
    char list[CONFIG_CHANGES_BUF];
    size_t len = (size_t)(suf - out);
    if (len > 0) {
        EXPECT_TRUE(out[len - 1] == ' ');   // a list is followed by one space
        len--;
    }
    memcpy(list, out, len);
    list[len] = 0;
    size_t listed = 0;
    for (char *k = strtok(list, ", "); k; k = strtok(NULL, ", ")) {
        EXPECT_TRUE(schema_has_key(k));
        EXPECT_TRUE(!config_form_is_secret_key(k));
        listed++;
    }
    EXPECT_TRUE(listed + more >= min_total);
    *total = listed + more;
    return 1;
}

// A huge change set stays inside the cap, cuts only between whole keys and
// counts the rest.
static int test_form_changes_capped(void) {
    form_change_everything();
    const char *out = form_changes();
    EXPECT_TRUE(strlen(out) < CONFIG_CHANGES_BUF);
    EXPECT_TRUE(strlen(out) > CONFIG_CHANGES_MAX - 30);
    size_t total = 0;
    return check_capped(out, 40, &total);
}

// A small buffer: still terminated, suffix intact, nothing written past it.
static int test_form_changes_small_buffer(void) {
    form_change_everything();
    char out[33];
    out[32] = 0x5A;
    config_form_changes(&g_form_prev, &g_form_next, out, 32);
    EXPECT_INT(out[32], 0x5A);
    EXPECT_TRUE(strlen(out) < 32);
    EXPECT_TRUE(strstr(out, "more)") != NULL);
    size_t total = 0;
    return check_capped(out, 40, &total);
}

// The count after the cut is right: full and small buffer describe the same
// number of changed fields (listed + more).
static int test_form_changes_count_consistent(void) {
    form_change_everything();
    char full[CONFIG_CHANGES_BUF], small[33];
    config_form_changes(&g_form_prev, &g_form_next, full, sizeof full);
    config_form_changes(&g_form_prev, &g_form_next, small, 32);
    size_t t_full = 0, t_small = 0;
    if (!check_capped(full, 40, &t_full)) return 0;
    if (!check_capped(small, 40, &t_small)) return 0;
    EXPECT_INT((int)t_full, (int)t_small);
    return 1;
}

// A buffer too small for any key: the text is only the count, no leading space.
static int test_form_changes_tiny_buffer_no_leading_space(void) {
    form_change_everything();
    char out[25];
    config_form_changes(&g_form_prev, &g_form_next, out, sizeof out);
    EXPECT_TRUE(strncmp(out, "\xE2\x80\xA6 (+", 6) == 0);
    return 1;
}

// An unknown name is listed; the submit keys are not unknown.
static int test_form_unknown_listed(void) {
    config_form_caps_t caps = form_caps_none();
    char body[1024];
    form_reset();
    form_defaults_body(body, sizeof body, "send_mda=on&");
    form_apply(body, &caps);
    EXPECT_STREQ(form_unknown(), "send_mda");
    return 1;
}

// Names outside [A-Za-z0-9_]{1,24} are only counted (incl. an empty key).
static int test_form_unknown_odd_counted(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    form_apply("a%3Cb=1&<script>=1&abcdefghijklmnopqrstuvwxyzabcd=1&ok_name=1&=1&save=1", &caps);
    EXPECT_STREQ(form_unknown(), "ok_name (+4 with other characters)");
    return 1;
}

// Valid names that do not fit are counted as "more".
static int test_form_unknown_more(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    form_apply("aaaaaaaaaaaaaaaaaaaaaaa1=1&aaaaaaaaaaaaaaaaaaaaaaa2=1&aaaaaaaaaaaaaaaaaaaaaaa3=1&"
               "aaaaaaaaaaaaaaaaaaaaaaa4=1&aaaaaaaaaaaaaaaaaaaaaaa5=1&aaaaaaaaaaaaaaaaaaaaaaa6=1&"
               "aaaaaaaaaaaaaaaaaaaaaaa7=1&save=1", &caps);
    const char *u = form_unknown();
    EXPECT_TRUE(strstr(u, "aaaaaaaaaaaaaaaaaaaaaaa6") != NULL);
    EXPECT_TRUE(strstr(u, "aaaaaaaaaaaaaaaaaaaaaaa7") == NULL);
    size_t ul = strlen(u), sl = strlen(" (+1 more)");
    EXPECT_TRUE(ul > sl && strcmp(u + ul - sl, " (+1 more)") == 0);
    return 1;
}

// The counters saturate instead of wrapping.
static int test_form_unknown_saturates(void) {
    config_form_caps_t caps = form_caps_none();
    char body[256 * 4 + 1];   // 256 x "%=1&" + NUL
    body[0] = 0;
    for (int i = 0; i < 256; i++) strcat(body, "%=1&");
    form_reset();
    form_apply(body, &caps);
    EXPECT_STREQ(form_unknown(), "(+255 with other characters)");
    return 1;
}

// A normal save has no unknown names.
static int test_form_unknown_none(void) {
    config_form_caps_t caps = form_caps_none();
    form_reset();
    form_apply("ftp_int=30&save_restart=1", &caps);
    EXPECT_STREQ(form_unknown(), "");
    return 1;
}

// A board without LoRaWAN: "-" still clears a stored AppKey (plain text copy).
static int test_form_appkey_clear_without_lorawan(void) {
    config_form_caps_t caps = form_caps_none();   // has_lorawan = false
    form_reset();
    FORM_SEED(lorawan_appkey, k_hex32);
    form_apply("lora_appkey=-&save=1", &caps);
    EXPECT_STREQ(g_form_next.lorawan_appkey, "");
    EXPECT_STREQ(g_form_res.rejected, "");
    return 1;
}
#undef FORM_SEED

// ----------------------------------------------------------------------------
// history.c  (V2.8.8, review 2.1 C2)
// ----------------------------------------------------------------------------
// main/history.c is compiled into this binary unchanged. Its FreeRTOS/esp_log
// includes resolve to test/shim/; the four tube.h / tube_pcnt.h functions it
// reads are faked here, so each test drives the monotonic counters and the ms
// clock directly. Filtered source = pcnt total - wide-blanked total, exactly
// as source_total() composes it.

#include "freertos/semphr.h"   // the shim's declaration, so the definition below is type-checked
int shim_mutex_create_fails = 0;

static bool     g_fake_tube_on = true;
static uint32_t g_fake_raw     = 0;   // tube_get_total_counts()
static uint32_t g_fake_pcnt    = 0;   // tube_pcnt_filtered_total()
static uint32_t g_fake_bw      = 0;   // tube_get_blanked_wide_total()

bool     tube_is_enabled(void)             { return g_fake_tube_on; }
uint32_t tube_get_total_counts(void)       { return g_fake_raw; }
uint32_t tube_pcnt_filtered_total(void)    { return g_fake_pcnt; }
uint32_t tube_get_blanked_wide_total(void) { return g_fake_bw; }

static void hist_fresh(void) {
    g_fake_tube_on = true;
    g_fake_raw = g_fake_pcnt = g_fake_bw = 0;
    shim_mutex_create_fails = 0;
    history_init();
}

// One 60 s sample on the raw source: `cpm` counts arrive, the clock advances.
static void hist_minute(uint32_t *t, uint32_t cpm) {
    g_fake_raw += cpm;
    *t += 60000u;
    history_tick(*t, false);
}

static int test_history_first_tick_only_primes(void) {
    history_snapshot_t s;
    uint32_t t = 1000;
    hist_fresh();
    g_fake_raw = 5000;                    // counts since boot: not a minute's worth
    history_tick(t, false);
    history_get(&s);
    EXPECT_INT(s.min_count, 0);
    hist_minute(&t, 42);
    history_get(&s);
    EXPECT_INT(s.min_count, 1);
    EXPECT_INT(s.cpm_now, 42);            // the delta, not the 5042 total
    EXPECT_INT(s.cpm_min[1], HIST_EMPTY); // unfilled slots carry the sentinel
    return 1;
}

static int test_history_samples_every_60s_not_sooner(void) {
    history_snapshot_t s;
    hist_fresh();
    history_tick(0, false);
    g_fake_raw = 30;
    history_tick(59999, false);
    history_get(&s);
    EXPECT_INT(s.min_count, 0);
    history_tick(60000, false);
    history_get(&s);
    EXPECT_INT(s.min_count, 1);
    EXPECT_INT(s.cpm_now, 30);
    return 1;
}

static int test_history_cpm5_cpm15_ramp(void) {
    history_snapshot_t s;
    uint32_t t = 0;
    hist_fresh();
    history_tick(t, false);
    for (uint32_t m = 1; m <= 15; m++) hist_minute(&t, m * 10);   // 10, 20 … 150
    history_get(&s);
    EXPECT_INT(s.cpm_now, 150);
    EXPECT_INT(s.cpm5, (110 + 120 + 130 + 140 + 150) / 5);       // newest 5
    EXPECT_INT(s.cpm15, (10 + 150) * 15 / 2 / 15);               // all 15
    hist_fresh();                                                // fewer than 5 held:
    t = 0;                                                       // mean of what exists
    history_tick(t, false);
    hist_minute(&t, 10);
    hist_minute(&t, 21);
    history_get(&s);
    EXPECT_INT(s.cpm5, 16);                                      // (10+21)/2 = 15.5, rounded
    EXPECT_INT(s.cpm15, 16);
    return 1;
}

static int test_history_minute_uses_real_time(void) {
    // V2.8.52: a sample is taken at least 60 s after the last one, in practice a
    // little later. It is the rate over that real time, not the raw count.
    history_snapshot_t s;
    hist_fresh();
    history_tick(0, false);
    g_fake_raw = 61;
    history_tick(61000, false);
    history_get(&s);
    EXPECT_INT(s.cpm_now, 60);
    g_fake_raw += 300;                    // main task held up for 3 minutes
    history_tick(61000 + 180000, false);
    history_get(&s);
    EXPECT_INT(s.min_count, 2);
    EXPECT_INT(s.cpm_now, 100);
    return 1;
}

static int test_history_hour_mean_rounds(void) {
    history_snapshot_t s;
    uint32_t t = 0;
    hist_fresh();
    history_tick(t, false);
    for (int m = 0; m < 59; m++) hist_minute(&t, 20);
    hist_minute(&t, 50);
    history_get(&s);
    EXPECT_INT(s.hour_count, 1);
    EXPECT_INT(s.cpm_hour[0], 21);        // 20.5, rounded
    return 1;
}

static int test_history_clamps_huge_minute(void) {
    history_snapshot_t s;
    uint32_t t = 0;
    hist_fresh();
    history_tick(t, false);
    hist_minute(&t, 70000);
    history_get(&s);
    EXPECT_INT(s.cpm_now, 0xFFFE);        // clamped below the 0xFFFF sentinel
    return 1;
}

static int test_history_top_bit_delta_reads_zero(void) {
    // V2.6.29/V2.6.31: the composed filtered total can fall within a minute
    // (the wide-phantom subtrahend lands as a lump). The unsigned delta then
    // wraps to a top-bit value, which must read as 0, never as 65534.
    history_snapshot_t s;
    hist_fresh();
    g_fake_pcnt = 1000;
    history_tick(0, true);
    g_fake_pcnt = 1010;                   // +10 counts...
    g_fake_bw   = 18;                     // ...but an 18-count lump subtracted
    history_tick(60000, true);
    history_get(&s);
    EXPECT_INT(s.min_count, 1);
    EXPECT_INT(s.cpm_now, 0);
    return 1;
}

static int test_history_source_switch_reprimes(void) {
    history_snapshot_t s;
    uint32_t t = 0;
    hist_fresh();
    history_tick(t, false);
    hist_minute(&t, 50);
    g_fake_pcnt = 9;                      // filtered total: a different magnitude
    t += 60000u;
    history_tick(t, true);                // switch: re-prime, no garbage minute
    history_get(&s);
    EXPECT_INT(s.min_count, 1);
    g_fake_pcnt += 33;
    t += 60000u;
    history_tick(t, true);
    history_get(&s);
    EXPECT_INT(s.min_count, 2);
    EXPECT_INT(s.cpm_now, 33);
    return 1;
}

static int test_history_hourly_rollup(void) {
    history_snapshot_t s;
    uint32_t t = 0;
    hist_fresh();
    history_tick(t, false);
    for (int m = 0; m < 59; m++) hist_minute(&t, (m % 2) ? 40 : 20);
    history_get(&s);
    EXPECT_INT(s.hour_count, 0);          // 59 samples: no hour yet
    hist_minute(&t, 40);
    history_get(&s);
    EXPECT_INT(s.hour_count, 1);
    EXPECT_INT(s.cpm_hour[0], 30);        // mean of 30 × 20 and 30 × 40
    for (int m = 0; m < 60; m++) hist_minute(&t, 7);
    history_get(&s);
    EXPECT_INT(s.hour_count, 2);
    EXPECT_INT(s.cpm_hour[1], 7);         // oldest..newest order
    return 1;
}

static int test_history_minute_ring_wraps_oldest_first(void) {
    history_snapshot_t s;
    uint32_t t = 0;
    hist_fresh();
    history_tick(t, false);
    for (uint32_t m = 1; m <= HIST_MIN_DEPTH + 5; m++) hist_minute(&t, m);
    history_get(&s);
    EXPECT_INT(s.min_count, HIST_MIN_DEPTH);
    EXPECT_INT(s.cpm_min[0], 6);                       // 1..5 overwritten
    EXPECT_INT(s.cpm_min[HIST_MIN_DEPTH - 1], HIST_MIN_DEPTH + 5);
    return 1;
}

static int test_history_ms_clock_wrap(void) {
    // 49.7-day uint32 ms rollover: the 60 s gate is an unsigned difference.
    history_snapshot_t s;
    uint32_t t = 0xFFFFFFFFu - 20000u;
    hist_fresh();
    history_tick(t, false);
    hist_minute(&t, 12);                  // t wraps past 0 here
    history_get(&s);
    EXPECT_INT(s.min_count, 1);
    EXPECT_INT(s.cpm_now, 12);
    return 1;
}

static int test_history_inert_when_disabled(void) {
    history_snapshot_t s;
    uint32_t t = 0, cpm = 777;
    hist_fresh();
    g_fake_tube_on = false;
    history_tick(t, false);
    hist_minute(&t, 99);
    history_get(&s);
    EXPECT_INT(s.min_count, 0);
    EXPECT_TRUE(!history_live_cpm(t, false, &cpm));
    EXPECT_INT(cpm, 777);                 // untouched on false
    hist_fresh();
    shim_mutex_create_fails = 1;          // "mutex alloc failed — history disabled"
    history_init();
    shim_mutex_create_fails = 0;
    t = 0;
    history_tick(t, false);
    hist_minute(&t, 99);
    history_get(&s);
    EXPECT_INT(s.min_count, 0);
    EXPECT_INT(s.cpm_min[0], HIST_EMPTY);
    return 1;
}

// --- live 60 s window (history_live_cpm, V2.8.3) ---

// Call the live window once per second from `*t` for `secs` seconds, adding
// `per_s` counts to the given source each second. Returns the last result.
static bool live_run(uint32_t *t, uint32_t secs, uint32_t per_s, bool filt, uint32_t *cpm) {
    bool ok = false;
    for (uint32_t i = 0; i < secs; i++) {
        *t += 1000u;
        if (filt) g_fake_pcnt += per_s; else g_fake_raw += per_s;
        ok = history_live_cpm(*t, filt, cpm);
    }
    return ok;
}

static int test_live_needs_10s_span(void) {
    uint32_t t = 0, cpm = 777;
    hist_fresh();
    EXPECT_TRUE(!history_live_cpm(t, false, &cpm));          // first sample
    EXPECT_TRUE(!live_run(&t, 9, 2, false, &cpm));           // 9 s span
    EXPECT_INT(cpm, 777);
    EXPECT_TRUE(live_run(&t, 1, 2, false, &cpm));            // 10 s span
    EXPECT_INT(cpm, 120);                                     // 2 counts/s
    return 1;
}

static int test_live_window_is_60s(void) {
    uint32_t t = 0, cpm = 0;
    hist_fresh();
    history_live_cpm(t, false, &cpm);
    live_run(&t, 60, 1, false, &cpm);                         // 60 CPM for a minute
    EXPECT_TRUE(live_run(&t, 60, 3, false, &cpm));            // then 180 CPM
    EXPECT_INT(cpm, 180);                                     // only the last 60 s
    return 1;
}

static int test_live_stall_keeps_prestall_base(void) {
    // Main-task stall > 60 s (daily FTPS upload): the window must stretch back
    // to the last pre-stall sample, not blank or shrink to a seconds-old base.
    uint32_t t = 0, cpm = 0;
    hist_fresh();
    history_live_cpm(t, false, &cpm);
    live_run(&t, 100, 1, false, &cpm);
    t += 100000u;                                             // 100 s, no calls
    g_fake_raw += 100;                                        // counts kept coming
    EXPECT_TRUE(history_live_cpm(t, false, &cpm));
    EXPECT_INT(cpm, 60);                                      // 100 counts / 100 s
    EXPECT_TRUE(live_run(&t, 1, 1, false, &cpm));             // still the old base
    EXPECT_INT(cpm, 60);
    return 1;
}

static int test_live_high_rate_no_overflow(void) {
    // The rate is d * 60000 / span in 64 bits. At 2000 counts/s the 60 s
    // window holds d = 120000, and d * 60000 = 7.2e9 > 2^32: a 32-bit
    // intermediate (e.g. `unsigned long` on the ILP32 target / -m32 leg)
    // wraps to 2905032704 and reads 48417 CPM instead of 120000. Pins the
    // 64-bit maths; on an LP64 host only the -m32 leg can see the difference.
    uint32_t t = 0, cpm = 0;
    hist_fresh();
    history_live_cpm(t, false, &cpm);
    EXPECT_TRUE(live_run(&t, 60, 2000, false, &cpm));
    EXPECT_INT(cpm, 120000);
    return 1;
}

static int test_live_ring_holds_60s_at_900ms_cadence(void) {
    // LIVE_SLOTS (72) must exceed 60 s / LIVE_SAMPLE_MS (67 samples) so the
    // sample ~60 s back is still in the ring at the fastest legal cadence.
    // 80 calls of +10 counts every 900 ms, then 66 silent calls (59.4 s):
    // the 72-slot ring still holds the sample 60.3 s back (the second-last
    // counting call), so the window spans only the last counting call's +10
    // and reads 10 CPM (9.95). A ring of 67 or fewer samples spans < 60 s here
    // and would read 0.
    uint32_t t = 0, cpm = 0;
    hist_fresh();
    history_live_cpm(t, false, &cpm);
    for (int i = 0; i < 80; i++) { t += 900u; g_fake_raw += 10; history_live_cpm(t, false, &cpm); }
    bool ok = false;
    for (int i = 0; i < 66; i++) { t += 900u; ok = history_live_cpm(t, false, &cpm); }
    EXPECT_TRUE(ok);
    EXPECT_INT(cpm, 10);
    return 1;
}

static int test_live_cpm_rounds(void) {
    // One call per second up to 60 s, then one at 60.5 s: the window is 60.5 s.
    static const struct { uint32_t counts, cpm; } k[] = { { 50, 50 },      // 49.59
                                                          { 97, 96 } };    // 96.20
    for (size_t i = 0; i < sizeof k / sizeof k[0]; i++) {
        uint32_t t = 0, cpm = 0;
        hist_fresh();
        history_live_cpm(t, false, &cpm);
        g_fake_raw += k[i].counts;
        EXPECT_TRUE(live_run(&t, 60, 0, false, &cpm));
        EXPECT_TRUE(history_live_cpm(t + 500u, false, &cpm));
        EXPECT_INT(cpm, k[i].cpm);
    }
    return 1;
}

static int test_live_sample_gate_900ms(void) {
    // Calls every 500 ms append at most one sample per >= 900 ms (one per
    // 1000 ms here), so the 72 slots still reach 60 s back. Silent for
    // 100 s, then 1 count per call (120 CPM) for 20 s: the true 60 s
    // window holds 40 counts -> 40 CPM. Without the gate every call would
    // append, 72 slots would span only 36 s, and the rate would read ~67.
    uint32_t t = 0, cpm = 0;
    hist_fresh();
    history_live_cpm(t, false, &cpm);
    for (int i = 0; i < 200; i++) { t += 500u; history_live_cpm(t, false, &cpm); }
    bool ok = false;
    for (int i = 0; i < 40; i++) { t += 500u; g_fake_raw += 1; ok = history_live_cpm(t, false, &cpm); }
    EXPECT_TRUE(ok);
    EXPECT_INT(cpm, 40);
    return 1;
}

static int test_live_ms_clock_wrap(void) {
    uint32_t t = 0xFFFFFFFFu - 4500u, cpm = 0;
    hist_fresh();
    history_live_cpm(t, false, &cpm);
    EXPECT_TRUE(live_run(&t, 20, 1, false, &cpm));            // spans the wrap
    EXPECT_INT(cpm, 60);
    return 1;
}

static int test_live_source_switch_and_reset_restart(void) {
    uint32_t t = 0, cpm = 0;
    hist_fresh();
    history_live_cpm(t, false, &cpm);
    EXPECT_TRUE(live_run(&t, 20, 1, false, &cpm));
    EXPECT_TRUE(!live_run(&t, 1, 1, true, &cpm));             // switch: window emptied,
    EXPECT_TRUE(!live_run(&t, 9, 1, true, &cpm));             // restarted at that call
    EXPECT_TRUE(live_run(&t, 1, 1, true, &cpm));              // 10 s on the new source
    history_live_reset();                                     // display off/on: the next
    EXPECT_TRUE(!live_run(&t, 10, 1, true, &cpm));            // call is the first sample
    EXPECT_TRUE(live_run(&t, 1, 1, true, &cpm));
    EXPECT_INT(cpm, 60);
    return 1;
}

static int test_live_subtrahend_step_restarts(void) {
    // PCNT subtract mode: the per-cycle wide-phantom lump changes bw in one
    // step; a window spanning it would read low, so it restarts instead.
    uint32_t t = 0, cpm = 0;
    hist_fresh();
    history_live_cpm(t, true, &cpm);
    EXPECT_TRUE(live_run(&t, 30, 2, true, &cpm));
    EXPECT_INT(cpm, 120);
    g_fake_bw += 18;
    EXPECT_TRUE(!live_run(&t, 1, 2, true, &cpm));             // restarted at this call
    EXPECT_TRUE(!live_run(&t, 9, 2, true, &cpm));
    EXPECT_TRUE(live_run(&t, 1, 2, true, &cpm));
    EXPECT_INT(cpm, 120);                                     // no low reading
    return 1;
}

static int test_live_falling_total_restarts(void) {
    // Backstop: a total below the window base (top-bit delta) restarts the
    // window rather than painting 0 CPM for a live tube.
    uint32_t t = 0, cpm = 0;
    hist_fresh();
    g_fake_pcnt = 500;
    history_live_cpm(t, true, &cpm);
    EXPECT_TRUE(live_run(&t, 15, 1, true, &cpm));
    g_fake_pcnt = 100;                                        // fell, bw unchanged
    EXPECT_TRUE(!live_run(&t, 1, 0, true, &cpm));
    EXPECT_TRUE(live_run(&t, 10, 1, true, &cpm));
    EXPECT_INT(cpm, 60);
    return 1;
}

// --- V2.8.20: OTA rollback probation rule (ota_guard_logic) ---

// Only an image on an OTA slot that is still unconfirmed (NEW written by a
// V2.8.20+ updater on an old bootloader, PENDING_VERIFY on a rollback
// bootloader) needs confirming. UNDEFINED (installed by a firmware without
// rollback tracking), VALID and factory never do.
static int test_ota_guard_needs_confirm_states(void) {
    EXPECT_TRUE(ota_guard_needs_confirm(true, OTA_GUARD_ST_NEW));
    EXPECT_TRUE(ota_guard_needs_confirm(true, OTA_GUARD_ST_PENDING));
    EXPECT_TRUE(!ota_guard_needs_confirm(true, OTA_GUARD_ST_VALID));
    EXPECT_TRUE(!ota_guard_needs_confirm(true, OTA_GUARD_ST_UNDEFINED));
    EXPECT_TRUE(!ota_guard_needs_confirm(true, OTA_GUARD_ST_OTHER));
    // factory (not an OTA slot): never, whatever the state reads
    EXPECT_TRUE(!ota_guard_needs_confirm(false, OTA_GUARD_ST_NEW));
    EXPECT_TRUE(!ota_guard_needs_confirm(false, OTA_GUARD_ST_PENDING));
    EXPECT_TRUE(!ota_guard_needs_confirm(false, OTA_GUARD_ST_VALID));
    return 1;
}

// Probation ends 120 s after the boot AP window closed (or would have).
static int test_ota_guard_probation_window_plus_120s(void) {
    const int64_t over = 200LL * 1000000LL;
    EXPECT_TRUE(!ota_guard_probation_over(over + 119999999LL, over));
    EXPECT_TRUE(ota_guard_probation_over(over + 120000000LL, over));
    EXPECT_TRUE(ota_guard_probation_over(over + 999000000LL, over));
    EXPECT_TRUE(!ota_guard_probation_over(over - 1000000LL, over));  // clock before the latch
    // window not over yet (0 = not latched): never, however late
    EXPECT_TRUE(!ota_guard_probation_over(999000000LL, 0));
    return 1;
}

// A failed probation confirm is retried once a minute, not on every main-loop tick.
static int test_ota_guard_retry_spacing_60s(void) {
    EXPECT_TRUE(ota_guard_retry_due(0, 0));   // nothing failed yet: due at once
    EXPECT_TRUE(ota_guard_retry_due(320LL * 1000000LL, 0));
    const int64_t failed = 320LL * 1000000LL;
    const int64_t next = ota_guard_next_retry_us(failed);
    EXPECT_TRUE(next == failed + 60LL * 1000000LL);
    EXPECT_TRUE(!ota_guard_retry_due(failed, next));
    EXPECT_TRUE(!ota_guard_retry_due(next - 1, next));
    EXPECT_TRUE(ota_guard_retry_due(next, next));
    return 1;
}

// --- auth_lockout.h (V2.8.26: admin login lockout) ---------------------------

/** @brief Seconds → microseconds for the lockout tests. */
#define S(sec) ((uint64_t)(sec) * 1000000u)

/** @brief A clean lock state, as after a boot over garbage RTC memory. */
static auth_lockout_t lock_fresh(void) {
    auth_lockout_t s;
    memset(&s, 0xA5, sizeof s);
    auth_lock_on_boot(&s, 0, false);
    return s;
}

/** @brief 5 wrong passwords at `t`, `t`+1 µs …; returns the 5th call's lock seconds. */
static uint32_t lock_five_fails(auth_lockout_t *s, uint64_t t) {
    uint32_t r = 0;
    for (int i = 0; i < AUTH_LOCK_FAILS; i++) r = auth_lock_on_fail(s, t + (uint64_t)i);
    return r;
}

// Four wrong passwords never lock.
static int test_auth_lock_four_fails_no_lock(void) {
    auth_lockout_t s = lock_fresh();
    for (int i = 1; i <= 4; i++) EXPECT_INT(auth_lock_on_fail(&s, S(i)), 0);
    EXPECT_INT(auth_lock_check(&s, S(5)).remaining_s, 0);
    return 1;
}

// The 5th wrong password locks for 60 s; the remaining time rounds up.
static int test_auth_lock_five_fails_lock_60s(void) {
    auth_lockout_t s = lock_fresh();
    for (int i = 1; i <= 4; i++) EXPECT_INT(auth_lock_on_fail(&s, S(i)), 0);
    EXPECT_INT(auth_lock_on_fail(&s, S(5)), 60);
    EXPECT_INT(auth_lock_check(&s, S(5) + S(59) + 1).remaining_s, 1);
    auth_lock_verdict_t v = auth_lock_check(&s, S(65));
    EXPECT_INT(v.remaining_s, 0);
    EXPECT_TRUE(v.just_unlocked);
    EXPECT_INT(v.lock_s, 60);
    return 1;
}

// Locks double up to the 8 h 32 min cap; the cap is exact (64-bit µs math).
static int test_auth_lock_backoff_steps_to_cap(void) {
    static const uint32_t want[12] = {60, 120, 240, 480, 960, 1920, 3840, 7680,
                                      15360, 30720, 30720, 30720};
    auth_lockout_t s = lock_fresh();
    uint64_t t = S(10);
    for (int i = 0; i < 12; i++) {
        uint32_t got = lock_five_fails(&s, t);
        EXPECT_INT(got, want[i]);
        uint64_t start = t + (AUTH_LOCK_FAILS - 1);
        if (i == 9) {
            EXPECT_INT(auth_lock_check(&s, start + S(30719)).remaining_s, 1);
        }
        auth_lock_verdict_t v = auth_lock_check(&s, start + S(got));
        EXPECT_INT(v.remaining_s, 0);
        EXPECT_TRUE(v.just_unlocked);
        t = start + S(got) + S(1);
    }
    return 1;
}

// A correct login resets the level: the next lock is 60 s again.
static int test_auth_lock_success_resets_level(void) {
    auth_lockout_t s = lock_fresh();
    EXPECT_INT(lock_five_fails(&s, S(1)), 60);
    EXPECT_TRUE(auth_lock_check(&s, S(100)).just_unlocked);
    auth_lock_on_success(&s);
    EXPECT_INT(lock_five_fails(&s, S(200)), 60);
    return 1;
}

// After a lock the count starts again at 0, the level stays.
static int test_auth_lock_fails_reset_after_unlock(void) {
    auth_lockout_t s = lock_fresh();
    EXPECT_INT(lock_five_fails(&s, S(1)), 60);
    EXPECT_TRUE(auth_lock_check(&s, S(100)).just_unlocked);
    for (int i = 0; i < 4; i++) EXPECT_INT(auth_lock_on_fail(&s, S(200) + (uint64_t)i), 0);
    EXPECT_INT(auth_lock_on_fail(&s, S(210)), 120);
    return 1;
}

// Requests refused during a lock are counted and reported once it ends.
static int test_auth_lock_refused_counted(void) {
    auth_lockout_t s = lock_fresh();
    EXPECT_INT(lock_five_fails(&s, S(1)), 60);
    EXPECT_INT(auth_lock_check(&s, S(10)).refused, 1);
    EXPECT_INT(auth_lock_check(&s, S(11)).refused, 2);
    EXPECT_INT(auth_lock_check(&s, S(12)).refused, 3);
    auth_lock_verdict_t v = auth_lock_check(&s, S(100));
    EXPECT_TRUE(v.just_unlocked);
    EXPECT_INT(v.refused, 3);
    v = auth_lock_check(&s, S(101));
    EXPECT_TRUE(!v.just_unlocked);
    EXPECT_INT(v.refused, 0);
    EXPECT_INT(v.remaining_s, 0);
    return 1;
}

// A reboot during a lock keeps the real remaining time (RTC timer kept running).
static int test_auth_lock_boot_continues_real_time(void) {
    auth_lockout_t s = lock_fresh();
    EXPECT_INT(lock_five_fails(&s, S(100) - 4), 60);   // 5th fail at S(100)
    auth_lock_on_boot(&s, S(130), false);
    EXPECT_INT(auth_lock_check(&s, S(131)).remaining_s, 29);
    return 1;
}

// A lock that ended while nobody checked stays ended after a reboot.
static int test_auth_lock_boot_after_expiry_stays_unlocked(void) {
    auth_lockout_t s = lock_fresh();
    EXPECT_INT(lock_five_fails(&s, S(100) - 4), 60);
    auth_lock_on_boot(&s, S(100000), false);
    auth_lock_verdict_t v = auth_lock_check(&s, S(100001));
    EXPECT_INT(v.remaining_s, 0);
    EXPECT_TRUE(v.just_unlocked);
    EXPECT_TRUE(!auth_lock_check(&s, S(100002)).just_unlocked);
    return 1;
}

// RTC time earlier than the lock start: cannot tell how long → full restart.
static int test_auth_lock_boot_time_backwards_restarts(void) {
    auth_lockout_t s = lock_fresh();
    EXPECT_INT(lock_five_fails(&s, S(1000) - 4), 60);
    auth_lock_on_boot(&s, S(5), false);
    EXPECT_INT(auth_lock_check(&s, S(6)).remaining_s, 59);
    return 1;
}

// A power-on (incl. the reset button) clears everything.
static int test_auth_lock_boot_power_on_clears(void) {
    auth_lockout_t s = lock_fresh();
    EXPECT_INT(lock_five_fails(&s, S(1)), 60);
    auth_lock_on_boot(&s, S(5), true);
    EXPECT_INT(auth_lock_check(&s, S(6)).remaining_s, 0);
    EXPECT_INT(s.level, 0);
    return 1;
}

// Garbage or impossible states in RTC memory are wiped at boot.
static int test_auth_lock_boot_garbage_cleared(void) {
    auth_lockout_t s;
    memset(&s, 0xA5, sizeof s);
    auth_lock_on_boot(&s, S(5), false);
    EXPECT_INT(s.magic, AUTH_LOCK_MAGIC);
    EXPECT_INT(s.fails, 0);
    EXPECT_INT(s.level, 0);
    EXPECT_INT(s.locked, 0);

    s = lock_fresh(); s.level = 200;             auth_lock_on_boot(&s, S(5), false);
    EXPECT_INT(s.level, 0);
    s = lock_fresh(); s.locked = 1; s.level = 0; auth_lock_on_boot(&s, S(5), false);
    EXPECT_INT(s.locked, 0);
    s = lock_fresh(); s.fails = 5;               auth_lock_on_boot(&s, S(5), false);
    EXPECT_INT(s.fails, 0);
    s = lock_fresh(); s.locked = 2; s.level = 1; auth_lock_on_boot(&s, S(5), false);
    EXPECT_INT(s.locked, 0);
    EXPECT_INT(s.level, 0);
    return 1;
}

// The legitimate state at the cap (level 10, 4 fails) survives a boot.
static int test_auth_lock_boot_keeps_cap_state(void) {
    auth_lockout_t s = lock_fresh();
    s.level = AUTH_LOCK_LEVEL_MAX + 1;
    s.fails = 4;
    auth_lock_on_boot(&s, S(5), false);
    EXPECT_INT(s.level, AUTH_LOCK_LEVEL_MAX + 1);
    EXPECT_INT(s.fails, 4);
    EXPECT_INT(auth_lock_on_fail(&s, S(6)), 30720);
    return 1;
}

// The remaining-time peek has no side effects.
static int test_auth_lock_remaining_peek(void) {
    auth_lockout_t s = lock_fresh();
    EXPECT_INT(auth_lock_remaining_s(&s, S(1)), 0);
    EXPECT_INT(lock_five_fails(&s, S(100) - 4), 60);
    EXPECT_INT(auth_lock_remaining_s(&s, S(130)), 30);
    EXPECT_INT(s.refused, 0);
    EXPECT_INT(auth_lock_remaining_s(&s, S(200)), 0);
    EXPECT_INT(s.locked, 1);   // a peek never clears the lock
    return 1;
}

// V2.8.28: lock times read as hours/minutes in the log. Exact durations drop
// the seconds; remaining times round up to the next minute (like the 429 page).
static int test_auth_lock_fmt_duration(void) {
    char d[24];
    auth_lock_fmt_duration(30720, d, sizeof d); EXPECT_STREQ(d, "8 h 32 min");
    auth_lock_fmt_duration(3600, d, sizeof d);  EXPECT_STREQ(d, "1 h");
    auth_lock_fmt_duration(3660, d, sizeof d);  EXPECT_STREQ(d, "1 h 1 min");
    auth_lock_fmt_duration(300, d, sizeof d);   EXPECT_STREQ(d, "5 min");
    auth_lock_fmt_duration(3599, d, sizeof d);  EXPECT_STREQ(d, "59 min");
    auth_lock_fmt_duration(45, d, sizeof d);    EXPECT_STREQ(d, "45 s");
    auth_lock_fmt_duration(0, d, sizeof d);     EXPECT_STREQ(d, "0 s");
    auth_lock_fmt_remaining(119, d, sizeof d);  EXPECT_STREQ(d, "2 min");
    auth_lock_fmt_remaining(60, d, sizeof d);   EXPECT_STREQ(d, "1 min");
    auth_lock_fmt_remaining(45, d, sizeof d);   EXPECT_STREQ(d, "45 s");
    auth_lock_fmt_remaining(30719, d, sizeof d); EXPECT_STREQ(d, "8 h 32 min");
    auth_lock_fmt_duration(59, d, sizeof d);    EXPECT_STREQ(d, "59 s");
    auth_lock_fmt_duration(61, d, sizeof d);    EXPECT_STREQ(d, "1 min");
    auth_lock_fmt_remaining(61, d, sizeof d);   EXPECT_STREQ(d, "2 min");
    auth_lock_fmt_remaining(3599, d, sizeof d); EXPECT_STREQ(d, "1 h");
    auth_lock_fmt_remaining(3601, d, sizeof d); EXPECT_STREQ(d, "1 h 1 min");
    return 1;
}
#undef S

// V2.8.8 (review 2.1 A): optional name filter. `run [substring]` runs only the
// tests whose function name contains the substring (e.g. `run history_`),
// for iterating on one area. A filter that matches nothing exits 2, so a typo
// can never look like a green run. g_ran counts what actually executed.
static const char *g_filter = NULL;
static int g_ran = 0;

// --- V2.8.42: syslog_frame_format (UDP + RELP share one frame builder) ---
// Expected strings are written from the frame layout <PRI>1 TS HOST geiger - - - PREFIX LINE,
// PRI = 16*8 + severity (local0): E 131, W 132, I/other 134, D/V 135.

static int frame_of(const char *line, const char *prefix, const char *ts, char *buf, size_t size) {
    return syslog_frame_format(buf, size, ts, "MultiGeiger1", prefix, line, strlen(line));
}

static int test_syslog_frame_golden_info(void) {
    char b[256];
    const int n = frame_of("I (26-12-15 10:00:00.000) tx: ok\n", "", "2026-12-15T10:00:00+01:00", b, sizeof(b));
    EXPECT_STREQ(b, "<134>1 2026-12-15T10:00:00+01:00 MultiGeiger1 geiger - - - I (26-12-15 10:00:00.000) tx: ok");
    EXPECT_INT(n, (int)strlen(b));
    return 1;
}

static int test_syslog_frame_golden_error(void) {
    char b[256];
    frame_of("E (1234) x: bad", "", "-", b, sizeof(b));
    EXPECT_STREQ(b, "<131>1 - MultiGeiger1 geiger - - - E (1234) x: bad");
    return 1;
}

static int test_syslog_frame_golden_warn(void) {
    char b[256];
    frame_of("W (1234) x: hm", "", "-", b, sizeof(b));
    EXPECT_STREQ(b, "<132>1 - MultiGeiger1 geiger - - - W (1234) x: hm");
    return 1;
}

static int test_syslog_frame_golden_debug_verbose(void) {
    char b[256];
    frame_of("D (1) x: d", "", "-", b, sizeof(b));
    EXPECT_STREQ(b, "<135>1 - MultiGeiger1 geiger - - - D (1) x: d");
    frame_of("V (1) x: v", "", "-", b, sizeof(b));
    EXPECT_STREQ(b, "<135>1 - MultiGeiger1 geiger - - - V (1) x: v");
    frame_of("plain text", "", "-", b, sizeof(b));
    EXPECT_STREQ(b, "<134>1 - MultiGeiger1 geiger - - - plain text");
    return 1;
}

static int test_syslog_frame_golden_prefix_boot(void) {
    char b[256];
    frame_of("I (5) lorawan: join attempt", "boot ", "-", b, sizeof(b));
    EXPECT_STREQ(b, "<134>1 - MultiGeiger1 geiger - - - boot I (5) lorawan: join attempt");
    return 1;
}

static int test_syslog_frame_golden_nilvalue_ts(void) {
    char b[256];
    frame_of("I (5) a: b", "", "-", b, sizeof(b));
    EXPECT_TRUE(strncmp(b, "<134>1 - MultiGeiger1 ", 22) == 0);
    return 1;
}

static int test_syslog_frame_golden_strips_crlf(void) {
    char b[256];
    frame_of("I (5) a: b\r\n\n", "", "-", b, sizeof(b));
    EXPECT_STREQ(b, "<134>1 - MultiGeiger1 geiger - - - I (5) a: b");
    return 1;
}

static int test_syslog_frame_golden_empty_line_no_frame(void) {
    char b[256] = "untouched";
    EXPECT_INT(frame_of("\r\n", "", "-", b, sizeof(b)), 0);
    EXPECT_INT(frame_of("", "", "-", b, sizeof(b)), 0);
    return 1;
}

static int test_syslog_frame_golden_clamped(void) {
    // 1180-char line into the UDP path's 1200 B buffer: the full frame is longer, so it is cut
    // to 1199 bytes, which are the first 1199 bytes of the uncut frame.
    static char line[1181], b[1200], full[2000];
    line[0] = 'I';
    memset(line + 1, 'x', 1179);
    line[1180] = 0;
    const int n = frame_of(line, "", "-", b, sizeof(b));
    const int nf = snprintf(full, sizeof(full), "<134>1 - MultiGeiger1 geiger - - - %s", line);
    EXPECT_INT(n, 1199);
    EXPECT_TRUE(nf > 1199);
    EXPECT_INT((int)strlen(b), 1199);
    EXPECT_TRUE(memcmp(b, full, 1199) == 0);
    return 1;
}

// --- V2.8.42: applog_ring_read (ring copy from a stream position) ---
// A tiny test ring with its own append (applog.c's ring_append() is static): byte number p of the
// stream is the character 'a' + p % 26, so every copied byte can be checked against its position.

#define TRING 16
typedef struct { char buf[TRING]; uint64_t total; } tring_t;

static void tring_append(tring_t *r, size_t n) {
    for (size_t i = 0; i < n; i++, r->total++) r->buf[r->total % TRING] = (char)('a' + r->total % 26);
}

static int tring_bytes_ok(const char *dst, size_t got, uint64_t from) {
    for (size_t i = 0; i < got; i++) {
        if (dst[i] != (char)('a' + (from + i) % 26)) return 0;
    }
    return 1;
}

static int test_ring_read_not_wrapped(void) {
    tring_t r = {{0}, 0};
    tring_append(&r, 10);
    char d[32];
    uint64_t from = 3;
    applog_read_t rd = applog_ring_read(r.buf, TRING, r.total, &from, d, sizeof(d));
    EXPECT_INT(rd.got, 7);
    EXPECT_INT(rd.lost, 0);
    EXPECT_INT(rd.total, 10);
    EXPECT_INT(from, 3);                       // the copy does not move the position
    EXPECT_TRUE(tring_bytes_ok(d, rd.got, 3));
    return 1;
}

static int test_ring_read_wrapped_copy_across_end(void) {
    tring_t r = {{0}, 0};
    tring_append(&r, 30);                      // oldest = 14, ring end between stream 15 and 16
    char d[32];
    uint64_t from = 14;
    applog_read_t rd = applog_ring_read(r.buf, TRING, r.total, &from, d, sizeof(d));
    EXPECT_INT(rd.got, 16);
    EXPECT_INT(rd.lost, 0);
    EXPECT_TRUE(tring_bytes_ok(d, rd.got, 14));
    char small[5];                             // max smaller than what is there
    from = 14;
    rd = applog_ring_read(r.buf, TRING, r.total, &from, small, sizeof(small));
    EXPECT_INT(rd.got, 5);
    EXPECT_TRUE(tring_bytes_ok(small, rd.got, 14));
    return 1;
}

static int test_ring_read_from_equals_total(void) {
    tring_t r = {{0}, 0};
    tring_append(&r, 20);
    char d[8];
    uint64_t from = 20;
    applog_read_t rd = applog_ring_read(r.buf, TRING, r.total, &from, d, sizeof(d));
    EXPECT_INT(rd.got, 0);
    EXPECT_INT(rd.lost, 0);
    from = 25;                                 // beyond total: nothing to copy
    rd = applog_ring_read(r.buf, TRING, r.total, &from, d, sizeof(d));
    EXPECT_INT(rd.got, 0);
    EXPECT_INT(rd.lost, 0);
    return 1;
}

static int test_ring_read_overrun_skips_and_copies(void) {
    tring_t r = {{0}, 0};
    tring_append(&r, 3 * TRING);
    char d[64];
    uint64_t from = 0;
    applog_read_t rd = applog_ring_read(r.buf, TRING, r.total, &from, d, sizeof(d));
    EXPECT_INT(rd.lost, 2 * TRING);
    EXPECT_INT(from, 2 * TRING);               // moved to the oldest byte by the skip
    EXPECT_INT(rd.got, TRING);
    EXPECT_TRUE(tring_bytes_ok(d, rd.got, 2 * TRING));
    return 1;
}

static int test_ring_read_overrun_with_writer(void) {
    // A writer keeps appending between reads; the reader starts one ring behind and must never
    // get a byte older than the oldest one in the ring at the time of its read.
    tring_t r = {{0}, 0};
    tring_append(&r, TRING);
    uint64_t from = 0;
    char d[8];
    for (int k = 0; k < 10; k++) {
        tring_append(&r, 3);                   // writer between two reads
        applog_read_t rd = applog_ring_read(r.buf, TRING, r.total, &from, d, sizeof(d));
        const uint64_t oldest = r.total - TRING;
        EXPECT_TRUE(from >= oldest);
        EXPECT_TRUE(tring_bytes_ok(d, rd.got, from));
        from += rd.got;                        // as if confirmed
    }
    return 1;
}

static int test_ring_read_exact_ring_size(void) {
    tring_t r = {{0}, 0};
    tring_append(&r, TRING);                   // total == ring size: oldest is 0, nothing lost
    char d[32];
    uint64_t from = 0;
    applog_read_t rd = applog_ring_read(r.buf, TRING, r.total, &from, d, sizeof(d));
    EXPECT_INT(rd.lost, 0);
    EXPECT_INT(rd.got, TRING);
    EXPECT_TRUE(tring_bytes_ok(d, rd.got, 0));
    return 1;
}

// --- V2.8.42: RELP frame builder and reply reader ---

static int test_relp_frame_syslog(void) {
    char b[64];
    const int n = relp_build_frame(b, sizeof(b), 2, "syslog", "<134>1 x", 8);
    EXPECT_INT(n, (int)strlen("2 syslog 8 <134>1 x\n"));
    EXPECT_TRUE(memcmp(b, "2 syslog 8 <134>1 x\n", (size_t)n) == 0);
    return 1;
}

static int test_relp_frame_close_no_data(void) {
    char b[32];
    const int n = relp_build_frame(b, sizeof(b), 5, "close", "", 0);
    EXPECT_INT(n, 10);
    EXPECT_TRUE(memcmp(b, "5 close 0\n", 10) == 0);
    return 1;
}

static int test_relp_frame_too_small_buf(void) {
    char b[10];
    EXPECT_INT(relp_build_frame(b, sizeof(b), 2, "syslog", "abcdefgh", 8), -1);
    return 1;
}

// Feed a whole string once; returns the kind and the outputs.
static relp_rsp_kind_t rd_once(relp_reader_t *r, const char *in, size_t *used, uint32_t *txnr,
                               const char **d, size_t *dl, size_t maxr) {
    return relp_reader_feed(r, in, strlen(in), used, txnr, d, dl, maxr);
}

static int test_relp_reader_one_rsp(void) {
    relp_reader_t r; relp_reader_reset(&r);
    size_t used = 0, dl = 0; uint32_t tx = 0; const char *d = NULL;
    EXPECT_INT(rd_once(&r, "3 rsp 6 200 OK\n", &used, &tx, &d, &dl, RELP_REPLY_MAX), RELP_RSP_OK);
    EXPECT_INT(used, 15);
    EXPECT_INT(tx, 3);
    EXPECT_INT(dl, 6);
    EXPECT_TRUE(memcmp(d, "200 OK", 6) == 0);
    return 1;
}

static int test_relp_reader_two_in_one_read(void) {
    relp_reader_t r; relp_reader_reset(&r);
    const char *in = "3 rsp 6 200 OK\n4 rsp 6 200 OK\n";
    size_t used = 0, dl = 0; uint32_t tx = 0; const char *d = NULL;
    EXPECT_INT(relp_reader_feed(&r, in, strlen(in), &used, &tx, &d, &dl, RELP_REPLY_MAX), RELP_RSP_OK);
    EXPECT_INT(tx, 3);
    EXPECT_INT(used, 15);
    size_t used2 = 0;
    EXPECT_INT(relp_reader_feed(&r, in + used, strlen(in) - used, &used2, &tx, &d, &dl, RELP_REPLY_MAX), RELP_RSP_OK);
    EXPECT_INT(tx, 4);
    EXPECT_INT(used + used2, strlen(in));
    return 1;
}

static int test_relp_reader_split_across_reads(void) {
    relp_reader_t r; relp_reader_reset(&r);
    const char *in = "12 rsp 6 200 OK\n";
    size_t dl = 0; uint32_t tx = 0; const char *d = NULL;
    for (size_t i = 0; i < strlen(in); i++) {
        size_t used = 0;
        const relp_rsp_kind_t k = relp_reader_feed(&r, in + i, 1, &used, &tx, &d, &dl, RELP_REPLY_MAX);
        EXPECT_INT(used, 1);
        EXPECT_INT(k, i + 1 < strlen(in) ? RELP_RSP_NONE : RELP_RSP_OK);
    }
    EXPECT_INT(tx, 12);
    return 1;
}

static int test_relp_reader_serverclose(void) {
    relp_reader_t r; relp_reader_reset(&r);
    size_t used = 0, dl = 0; uint32_t tx = 9; const char *d = NULL;
    EXPECT_INT(rd_once(&r, "0 serverclose 0\n", &used, &tx, &d, &dl, RELP_REPLY_MAX), RELP_RSP_SERVERCLOSE);
    EXPECT_INT(tx, 0);
    return 1;
}

static int test_relp_reader_non200(void) {
    relp_reader_t r; relp_reader_reset(&r);
    size_t used = 0, dl = 0; uint32_t tx = 0; const char *d = NULL;
    EXPECT_INT(rd_once(&r, "2 rsp 20 500 command disabled\n", &used, &tx, &d, &dl, RELP_REPLY_MAX), RELP_RSP_ERR);
    EXPECT_INT(tx, 2);
    return 1;
}

static int test_relp_reader_varying_text_after_200(void) {
    relp_reader_t r; relp_reader_reset(&r);
    size_t used = 0, dl = 0; uint32_t tx = 0; const char *d = NULL;
    EXPECT_INT(rd_once(&r, "2 rsp 3 200\n", &used, &tx, &d, &dl, RELP_REPLY_MAX), RELP_RSP_OK);
    relp_reader_reset(&r);
    EXPECT_INT(rd_once(&r, "2 rsp 12 200 accepted\n", &used, &tx, &d, &dl, RELP_REPLY_MAX), RELP_RSP_OK);
    return 1;
}

static int test_relp_reader_rsp_no_data(void) {
    relp_reader_t r; relp_reader_reset(&r);
    size_t used = 0, dl = 9; uint32_t tx = 0; const char *d = NULL;
    // The reply to `close` has no data, so no "200": the reader reports ERR (the close path ignores replies).
    const relp_rsp_kind_t k = rd_once(&r, "7 rsp 0\n", &used, &tx, &d, &dl, RELP_REPLY_MAX);
    EXPECT_INT(k, RELP_RSP_ERR);             // no "200" in the data
    EXPECT_INT(tx, 7);
    EXPECT_INT(dl, 0);
    EXPECT_INT(used, 8);
    return 1;
}

static int test_relp_reader_over_max_reply(void) {
    relp_reader_t r; relp_reader_reset(&r);
    size_t used = 0, dl = 0; uint32_t tx = 0; const char *d = NULL;
    EXPECT_INT(rd_once(&r, "2 rsp 300 200 OK", &used, &tx, &d, &dl, RELP_REPLY_MAX), RELP_RSP_PROTO_ERR);
    return 1;
}

static int test_relp_reader_garbage(void) {
    relp_reader_t r; relp_reader_reset(&r);
    size_t used = 0, dl = 0; uint32_t tx = 0; const char *d = NULL;
    EXPECT_INT(rd_once(&r, "HTTP/1.1 400 Bad\r\n", &used, &tx, &d, &dl, RELP_REPLY_MAX), RELP_RSP_PROTO_ERR);
    relp_reader_reset(&r);
    EXPECT_INT(rd_once(&r, "2 syslog 3 abc\n", &used, &tx, &d, &dl, RELP_REPLY_MAX), RELP_RSP_PROTO_ERR);
    relp_reader_reset(&r);
    EXPECT_INT(rd_once(&r, "1234567890 rsp 6 200 OK\n", &used, &tx, &d, &dl, RELP_REPLY_MAX), RELP_RSP_PROTO_ERR);
    return 1;
}

static int test_relp_reader_returns_open_data(void) {
    relp_reader_t r; relp_reader_reset(&r);
    char frame[160];
    const char *data = "200 OK\nrelp_version=0\nrelp_software=x\ncommands=syslog";
    snprintf(frame, sizeof(frame), "1 rsp %u %s\n", (unsigned)strlen(data), data);
    size_t used = 0, dl = 0; uint32_t tx = 0; const char *d = NULL;
    EXPECT_INT(rd_once(&r, frame, &used, &tx, &d, &dl, RELP_OPEN_REPLY_MAX), RELP_RSP_OK);
    EXPECT_INT(dl, strlen(data));
    EXPECT_TRUE(memcmp(d, data, dl) == 0);
    EXPECT_TRUE(relp_open_reply_ok(d, dl));
    return 1;
}

static int test_relp_open_reply_ok(void) {
    const char *a = "200 OK\nrelp_version=0\nrelp_software=librelp,1.11.0,https://x\ncommands=syslog";
    EXPECT_TRUE(relp_open_reply_ok(a, strlen(a)));
    const char *b = "200 OK\ncommands=foo,syslog\nrelp_version=1";
    EXPECT_TRUE(relp_open_reply_ok(b, strlen(b)));
    return 1;
}

static int test_relp_open_reply_ok_missing_version(void) {
    const char *a = "200 OK\nrelp_software=x\ncommands=syslog";
    EXPECT_TRUE(!relp_open_reply_ok(a, strlen(a)));
    return 1;
}

static int test_relp_open_reply_ok_missing_syslog(void) {
    const char *a = "200 OK\nrelp_version=0\ncommands=foo";
    EXPECT_TRUE(!relp_open_reply_ok(a, strlen(a)));
    const char *b = "200 OK\nrelp_version=0\ncommands=syslogx";
    EXPECT_TRUE(!relp_open_reply_ok(b, strlen(b)));
    return 1;
}

// --- V2.8.42: relp_batch_build ---
// bt_frame() walks the wire buffer: returns the TXNR and the syslog message of frame number k.

static int bt_frame(const char *out, size_t out_len, int k, unsigned *txnr, char *msg, size_t msg_sz) {
    size_t i = 0;
    for (int f = 0; i < out_len; f++) {
        unsigned tx = 0, len = 0;
        int hdr = 0;
        char cmd[16];
        if (sscanf(out + i, "%u %15s %u%n", &tx, cmd, &len, &hdr) != 3 || strcmp(cmd, "syslog") != 0) return 0;
        const size_t data = i + (size_t)hdr + 1;
        if (f == k) {
            *txnr = tx;
            const size_t n = len < msg_sz - 1 ? len : msg_sz - 1;
            memcpy(msg, out + data, n);
            msg[n] = 0;
            return 1;
        }
        i = data + len + 1;
    }
    return 0;
}

static char g_bt_frame[RELP_FRAME_MAX];   // frame scratch (the session's, on the node)

static relp_batch_t bt_build(char *out, size_t out_sz, const char *in, bool full, uint64_t lost) {
    return relp_batch_build(out, out_sz, g_bt_frame, sizeof(g_bt_frame), in, strlen(in), full, lost, 2, "-", "H");
}

static int test_batch_three_lines(void) {
    static char out[RELP_BATCH_OUT_MAX];
    const char *in = "I (1) a: one\nW (2) b: two\nI (3) c: three\n";
    relp_batch_t b = bt_build(out, sizeof(out), in, false, 0);
    EXPECT_INT(b.n_frames, 3);
    EXPECT_INT(b.ring_bytes, strlen(in));
    EXPECT_TRUE(!b.has_marker && !b.cut);
    unsigned tx; char m[128];
    EXPECT_TRUE(bt_frame(out, b.out_len, 1, &tx, m, sizeof(m)));
    EXPECT_INT(tx, 3);
    EXPECT_STREQ(m, "<132>1 - H geiger - - - W (2) b: two");
    return 1;
}

static int test_batch_partial_tail_left(void) {
    static char out[RELP_BATCH_OUT_MAX];
    relp_batch_t b = bt_build(out, sizeof(out), "I (1) a: one\nI (2) b: half", false, 0);
    EXPECT_INT(b.n_frames, 1);
    EXPECT_INT(b.ring_bytes, 13);            // stops after the last '\n'
    return 1;
}

static int test_batch_cap_64_lines(void) {
    static char out[RELP_BATCH_OUT_MAX];
    static char in[2048];
    in[0] = 0;
    for (int i = 0; i < 100; i++) strcat(in, "x\n");   // 100 one-char lines
    relp_batch_t b = bt_build(out, sizeof(out), in, false, 0);
    EXPECT_INT(b.n_frames, RELP_BATCH_LINES_MAX);
    EXPECT_INT(b.ring_bytes, 2 * RELP_BATCH_LINES_MAX);
    return 1;
}

static int test_batch_cap_2048_bytes(void) {
    static char out[RELP_BATCH_OUT_MAX];
    static char in[3000];
    in[0] = 0;
    const char *L = "I (1) tag: ................................................................................\n";
    const size_t ll = strlen(L);                 // 92 B
    for (int i = 0; i < 30; i++) strcat(in, L);
    relp_batch_t b = bt_build(out, sizeof(out), in, false, 0);
    EXPECT_TRUE(b.ring_bytes <= RELP_BATCH_RING_MAX);
    EXPECT_INT(b.ring_bytes, (RELP_BATCH_RING_MAX / ll) * ll);   // whole lines that fit in 2048 ring bytes
    EXPECT_INT(b.n_frames, RELP_BATCH_RING_MAX / ll);
    return 1;
}

static int test_batch_ends_before_line_that_does_not_fit(void) {
    char out[120];                           // room for one frame of these lines, not two
    const char *in = "I (1) a: first line here\nI (2) b: second line here\n";
    relp_batch_t b = relp_batch_build(out, sizeof(out), g_bt_frame, sizeof(g_bt_frame), in, strlen(in), false, 0, 2, "-", "H");
    EXPECT_INT(b.n_frames, 1);
    EXPECT_INT(b.ring_bytes, strlen("I (1) a: first line here\n"));
    EXPECT_TRUE(b.out_len <= sizeof(out));
    return 1;
}

static int test_batch_64_short_lines_fit_out_max(void) {
    static char out[RELP_BATCH_OUT_MAX];
    static char in[2048];
    in[0] = 0;
    for (int i = 0; i < 64; i++) strcat(in, "I (12345678) syslog: ab\n");   // 24 B each, 1536 B total
    relp_batch_t b = relp_batch_build(out, sizeof(out), g_bt_frame, sizeof(g_bt_frame), in, strlen(in), false, 0, 999999, "2026-12-15T10:00:00+01:00", "esp32-1234567-long-hostnam");   // 26 chars, a long real-world host name
    EXPECT_INT(b.n_frames, 64);
    EXPECT_INT(b.ring_bytes, strlen(in));
    return 1;
}

static int test_batch_cut_when_full_without_newline(void) {
    static char out[RELP_BATCH_OUT_MAX];
    static char in[RELP_BATCH_RING_MAX + 1];
    memset(in, 'y', RELP_BATCH_RING_MAX);
    in[0] = 'I';
    in[RELP_BATCH_RING_MAX] = 0;
    relp_batch_t b = bt_build(out, sizeof(out), in, true, 0);
    EXPECT_INT(b.n_frames, 1);
    EXPECT_INT(b.ring_bytes, RELP_BATCH_CUT);
    EXPECT_TRUE(b.cut);
    return 1;
}

static int test_batch_incomplete_line_no_frames(void) {
    static char out[RELP_BATCH_OUT_MAX];
    relp_batch_t b = bt_build(out, sizeof(out), "I (1) still being wri", false, 0);
    EXPECT_INT(b.n_frames, 0);
    EXPECT_INT(b.ring_bytes, 0);
    EXPECT_INT(b.out_len, 0);
    return 1;
}

static int test_batch_empty_line_counts_bytes(void) {
    static char out[RELP_BATCH_OUT_MAX];
    relp_batch_t b = bt_build(out, sizeof(out), "I (1) a: x\n\nI (2) b: y\n", false, 0);
    EXPECT_INT(b.n_frames, 2);
    EXPECT_INT(b.ring_bytes, 11 + 1 + 11);
    unsigned tx; char m[64];
    EXPECT_TRUE(bt_frame(out, b.out_len, 1, &tx, m, sizeof(m)));
    EXPECT_INT(tx, 3);                       // TXNR has no gap for the empty line
    return 1;
}

static int test_batch_only_empty_lines(void) {
    static char out[RELP_BATCH_OUT_MAX];
    relp_batch_t b = bt_build(out, sizeof(out), "\n\r\n\n", false, 0);
    EXPECT_INT(b.n_frames, 0);
    EXPECT_INT(b.ring_bytes, 4);
    return 1;
}

static int test_batch_marker_first(void) {
    static char out[RELP_BATCH_OUT_MAX];
    relp_batch_t b = bt_build(out, sizeof(out), "I (1) a: x\n", false, 300);
    EXPECT_TRUE(b.has_marker);
    EXPECT_INT(b.n_frames, 2);
    EXPECT_INT(b.ring_bytes, 11);
    unsigned tx; char m[160];
    EXPECT_TRUE(bt_frame(out, b.out_len, 0, &tx, m, sizeof(m)));
    EXPECT_INT(tx, 2);
    EXPECT_TRUE(strstr(m, " - - - relp: 300 bytes of log were overwritten before they could be sent") != NULL);
    // Marker alone when nothing else is complete yet.
    b = bt_build(out, sizeof(out), "I (1) half", false, 300);
    EXPECT_INT(b.n_frames, 1);
    EXPECT_TRUE(b.has_marker);
    EXPECT_INT(b.ring_bytes, 0);
    return 1;
}

static int test_batch_txnr_sequence(void) {
    static char out[RELP_BATCH_OUT_MAX];
    relp_batch_t b = relp_batch_build(out, sizeof(out), g_bt_frame, sizeof(g_bt_frame), "a\nb\nc\n", 6, false, 0, 40, "-", "H");
    EXPECT_INT(b.n_frames, 3);
    unsigned tx; char m[64];
    for (int k = 0; k < 3; k++) {
        EXPECT_TRUE(bt_frame(out, b.out_len, k, &tx, m, sizeof(m)));
        EXPECT_INT(tx, 40 + k);
    }
    return 1;
}

// --- V2.8.42: relp_session with a scripted server and a fake clock ---
// fk_t is the whole world of a session: a log ring the test writes lines into, a clock that only
// moves when the session waits (recv/connect timeouts, or the test advancing it), and a server that
// parses every frame the session sends and answers according to its settings.

typedef struct {
    uint64_t now;
    char     ring[8192];
    size_t   ring_size;
    uint64_t total;
    // server behaviour
    int      connect_fail_left;   // next N connects fail
    bool     open_mute;           // never answer `open`
    bool     mute;                // never answer `syslog`
    int      drop_after;          // close the connection at this syslog frame of a session (0 = never)
    bool     drop_always;         // keep doing that in every session
    int      drop_at_send;        // close the connection at this syslog send (batch) of every session (0 = never)
    bool     wrong_txnr, non200, short_write;
    int      serverclose_after;   // after answering this many syslog frames, send serverclose + close
    uint64_t reply_delay_ms;      // receipts become readable this long after the send
    bool     drain_req;
    uint64_t drain_at;            // drain_poll() turns true once the clock reaches this (0 = never)
    bool     late;                // receipts readable only by a recv that starts at/after rx_visible_at
    // connection state
    bool     up, eof;
    char     rx[4096];
    size_t   rx_len;
    uint64_t rx_visible_at;
    int      sess_frames, sess_sends;
    // what the server saw
    int      connects, closes, opens, close_cmds, frames;
    unsigned last_open_txnr, last_syslog_txnr, close_txnr;
    char     msgs[400][200];
    int      nmsgs;
} fk_t;

static fk_t *g_fk;

static void fk_init(fk_t *f) {
    memset(f, 0, sizeof(*f));
    f->ring_size = sizeof(f->ring);
    f->now = 1000000;
    g_fk = f;
}

static void fk_log(fk_t *f, const char *line) {
    for (const char *p = line; *p; p++, f->total++) f->ring[f->total % f->ring_size] = *p;
}

static void fk_queue(fk_t *f, const char *txt) {
    const size_t n = strlen(txt);
    if (f->rx_len + n < sizeof(f->rx)) {
        memcpy(f->rx + f->rx_len, txt, n);
        f->rx_len += n;
    }
}

static int fk_connect(void *ctx, uint32_t t) {
    fk_t *f = ctx;
    (void)t;
    f->connects++;
    if (f->connect_fail_left > 0) { f->connect_fail_left--; return -1; }
    f->up = true; f->eof = false; f->rx_len = 0; f->sess_frames = 0; f->sess_sends = 0;
    return 0;
}

static int fk_send(void *ctx, const char *raw, size_t n) {
    fk_t *f = ctx;
    // Like lwIP send(): n bytes, no NUL. The parsing below uses string functions,
    // so work on a terminated copy (valgrind: reading past the frame otherwise).
    static char b[RELP_BATCH_OUT_MAX + 1];
    if (n >= sizeof(b)) return -1;
    memcpy(b, raw, n);
    b[n] = 0;
    if (!f->up || f->eof) return -1;
    if (f->drop_at_send && strstr(b, " syslog ") && ++f->sess_sends == f->drop_at_send) {
        f->eof = true;                         // the server drops this batch unanswered
        return (int)n;
    }
    size_t i = 0;
    while (i < n) {
        unsigned tx = 0, len = 0; int hdr = 0; char cmd[32];
        if (sscanf(b + i, "%u %31s %u%n", &tx, cmd, &len, &hdr) != 3) return -1;
        const char *data = b + i + hdr + (len ? 1 : 0);
        char reply[160];
        if (strcmp(cmd, "syslog") == 0) f->last_syslog_txnr = tx;
        if (strcmp(cmd, "close") == 0) f->close_txnr = tx;
        if (strcmp(cmd, "open") == 0) {
            f->opens++; f->last_open_txnr = tx;
            if (!f->open_mute) {
                const char *d = "200 OK\nrelp_version=0\nrelp_software=fake\ncommands=syslog";
                snprintf(reply, sizeof(reply), "%u rsp %u %s\n", tx, (unsigned)strlen(d), d);
                fk_queue(f, reply);
            }
        } else if (strcmp(cmd, "syslog") == 0) {
            f->frames++; f->sess_frames++;
            if (f->nmsgs < 400) {
                const size_t m = len < 199 ? len : 199;
                memcpy(f->msgs[f->nmsgs], data, m); f->msgs[f->nmsgs][m] = 0; f->nmsgs++;
            }
            if (f->drop_after && f->sess_frames == f->drop_after) {
                f->eof = true;
                if (!f->drop_always) f->drop_after = 0;
                break;
            }
            if (!f->mute && !f->eof) {
                if (f->non200) snprintf(reply, sizeof(reply), "%u rsp 20 500 command disabled\n", tx);
                else snprintf(reply, sizeof(reply), "%u rsp 6 200 OK\n", f->wrong_txnr ? tx + 1 : tx);
                fk_queue(f, reply);
                if (f->serverclose_after && f->sess_frames == f->serverclose_after) {
                    fk_queue(f, "0 serverclose 0\n");
                    f->eof = true;
                    f->serverclose_after = 0;
                }
            }
        } else if (strcmp(cmd, "close") == 0) {
            f->close_cmds++;
            snprintf(reply, sizeof(reply), "%u rsp 0\n", tx);
            fk_queue(f, reply);
            fk_queue(f, "0 serverclose 0\n");
            f->eof = true;
        }
        i += (size_t)hdr + (len ? 1 + len : 0) + 1;
    }
    f->rx_visible_at = f->now + f->reply_delay_ms;
    return f->short_write ? (int)n - 1 : (int)n;
}

static int fk_recv(void *ctx, char *b, size_t n, uint32_t t) {
    fk_t *f = ctx;
    // Data that becomes readable during this wait is delivered then — unless `late`, where only a
    // recv starting at or after that moment sees it (exercises the session's last look at the limit).
    if (f->rx_len > 0 && f->rx_visible_at > f->now && f->now + t >= f->rx_visible_at && !f->late) f->now = f->rx_visible_at;
    if (f->rx_len > 0 && f->rx_visible_at <= f->now) {
        const size_t m = f->rx_len < n ? f->rx_len : n;
        memcpy(b, f->rx, m);
        memmove(f->rx, f->rx + m, f->rx_len - m);
        f->rx_len -= m;
        return (int)m;
    }
    if (f->eof || !f->up) return -1;
    f->now += t;
    return 0;
}

static void fk_close(void *ctx) { fk_t *f = ctx; f->up = false; f->eof = false; f->rx_len = 0; f->closes++; }
static applog_read_t fk_read(void *ctx, uint64_t *from, char *dst, size_t max) {
    fk_t *f = ctx;
    return applog_ring_read(f->ring, f->ring_size, f->total, from, dst, max);
}
static uint64_t fk_now(void *ctx) { return ((fk_t *)ctx)->now; }
static const char *fk_ts(void *ctx) { (void)ctx; return "-"; }
static bool fk_drain(void *ctx) {
    const fk_t *f = ctx;
    return f->drain_req || (f->drain_at && f->now >= f->drain_at);
}

static relp_io_t fk_io(fk_t *f) {
    relp_io_t io = { fk_connect, fk_send, fk_recv, fk_close, fk_read, fk_now, fk_ts, fk_drain, f };
    return io;
}

// One step; the waits it asks for are applied to the fake clock. Returns the wait.
static uint32_t fk_step(relp_sess_t *s, relp_log_req_t *lr) {
    uint32_t kb = 0;
    relp_log_req_t dummy;
    const uint32_t w = relp_sess_step(s, lr ? lr : &dummy, &kb);
    g_fk->now += w;
    return w;
}

static relp_sess_t g_rs;   // big (buffers inside): static, not on the stack

static int test_relp_open_then_batch_confirmed(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\nI (2) b: two\nI (3) c: three\n");
    relp_sess_init(&g_rs, &io, "H", "V2.8.42");
    fk_step(&g_rs, NULL);                      // connect + open
    EXPECT_INT(g_rs.state, RELP_ST_IDLE);
    EXPECT_INT(f.last_open_txnr, 1);
    fk_step(&g_rs, NULL);                      // batch + receipts
    EXPECT_INT(g_rs.acked_off, f.total);
    EXPECT_INT(f.frames, 3);
    EXPECT_TRUE(strstr(f.msgs[2], "c: three") != NULL);
    EXPECT_INT(relp_sess_stats(&g_rs).batches, 1);
    return 1;
}

static int test_relp_resend_from_acked_after_error(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\nI (2) b: two\nI (3) c: three\n");
    f.drop_after = 2;                          // server dies at the 2nd frame of the first session
    relp_sess_init(&g_rs, &io, "H", "V2.8.42");
    fk_step(&g_rs, NULL);
    fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.state, RELP_ST_DOWN);
    EXPECT_INT(g_rs.acked_off, 0);
    EXPECT_INT(relp_sess_stats(&g_rs).resent, 1);
    for (int i = 0; i < 4 && g_rs.acked_off < f.total; i++) fk_step(&g_rs, NULL);   // wait, reconnect, resend
    EXPECT_INT(g_rs.acked_off, f.total);
    EXPECT_INT(f.last_open_txnr, 1);           // new session starts at TXNR 1
    EXPECT_INT(f.frames, 2 + 3);
    EXPECT_TRUE(strstr(f.msgs[2], "a: one") != NULL);   // the same lines again
    EXPECT_TRUE(strstr(f.msgs[4], "c: three") != NULL);
    return 1;
}

static int test_relp_receipt_timeout_30s(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL);
    f.mute = true;
    const uint64_t t0 = f.now;
    fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.state, RELP_ST_DOWN);
    EXPECT_TRUE(f.now - t0 >= RELP_RECEIPT_TIMEOUT_MS);
    EXPECT_TRUE(f.now - t0 < RELP_RECEIPT_TIMEOUT_MS + 2000);
    EXPECT_INT(g_rs.acked_off, 0);
    return 1;
}

static int test_relp_receipt_in_socket_beats_timeout(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL);
    f.reply_delay_ms = RELP_RECEIPT_TIMEOUT_MS;  // receipt readable exactly at the limit...
    f.late = true;                             // ...and only to a recv that starts there: the last look
    fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.acked_off, f.total);
    EXPECT_INT(g_rs.state, RELP_ST_IDLE);
    return 1;
}

static int test_relp_open_reply_timeout_10s(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    f.open_mute = true;
    relp_sess_init(&g_rs, &io, "H", "V");
    const uint64_t t0 = f.now;
    fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.state, RELP_ST_DOWN);
    EXPECT_TRUE(f.now - t0 >= RELP_OPEN_TIMEOUT_MS);
    EXPECT_TRUE(f.now - t0 < RELP_OPEN_TIMEOUT_MS + 2000);
    EXPECT_INT(f.closes, 1);
    return 1;
}

static int test_relp_serverclose_counts_and_reconnects(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\nI (2) b: two\n");
    f.serverclose_after = 1;
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL);
    fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.state, RELP_ST_DOWN);
    EXPECT_INT(relp_sess_stats(&g_rs).srvclose, 1);
    EXPECT_INT(g_rs.acked_off, 0);             // batch not fully confirmed
    for (int i = 0; i < 4 && g_rs.acked_off < f.total; i++) fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.acked_off, f.total);
    EXPECT_INT(relp_sess_stats(&g_rs).reconnects, 1);
    return 1;
}

static int test_relp_idle_poll_sees_serverclose(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.state, RELP_ST_IDLE);
    fk_queue(&f, "0 serverclose 0\n"); f.eof = true;
    fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.state, RELP_ST_DOWN);
    EXPECT_INT(relp_sess_stats(&g_rs).srvclose, 1);
    return 1;
}

static int test_relp_idle_poll_sees_eof(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    f.eof = true;
    fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.state, RELP_ST_DOWN);
    EXPECT_INT(relp_sess_stats(&g_rs).srvclose, 0);
    return 1;
}

static int test_relp_wrong_txnr_is_error(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL);
    f.wrong_txnr = true;
    fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.state, RELP_ST_DOWN);
    EXPECT_INT(g_rs.acked_off, 0);
    return 1;
}

static int test_relp_non200_is_error(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL);
    f.non200 = true;
    fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.state, RELP_ST_DOWN);
    EXPECT_INT(g_rs.acked_off, 0);
    return 1;
}

static int test_relp_short_write_is_error(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL);
    f.short_write = true;
    fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.state, RELP_ST_DOWN);
    EXPECT_INT(g_rs.acked_off, 0);
    return 1;
}

static int test_relp_backoff_doubles_to_30s(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    f.connect_fail_left = 1000;
    relp_sess_init(&g_rs, &io, "H", "V");
    const uint32_t want[] = { 2000, 4000, 8000, 16000, 30000, 30000 };
    int k = 0;
    for (int i = 0; i < 40 && k < 6; i++) {
        const uint32_t w = fk_step(&g_rs, NULL);
        if (w > RELP_IDLE_WAIT_MS) { EXPECT_INT(w, want[k]); k++; }
    }
    EXPECT_INT(k, 6);
    EXPECT_INT(relp_backoff_next(2000), 4000);
    EXPECT_INT(relp_backoff_next(16000), 30000);
    EXPECT_INT(relp_backoff_next(30000), 30000);
    return 1;
}

static int test_relp_backoff_not_reset_without_confirmed_batch(void) {
    // A server that accepts every session and drops it at the first line: the waits keep growing,
    // and the node never logs "connected".
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    f.drop_after = 1; f.drop_always = true;
    relp_sess_init(&g_rs, &io, "H", "V");
    const uint32_t want[] = { 2000, 4000, 8000, 16000, 30000, 30000 };
    int k = 0;
    for (int i = 0; i < 60 && k < 6; i++) {
        relp_log_req_t lr = RELP_LOG_NONE;
        const uint32_t w = fk_step(&g_rs, &lr);
        EXPECT_TRUE(lr != RELP_LOG_CONNECTED);
        if (w > RELP_IDLE_WAIT_MS) { EXPECT_INT(w, want[k]); k++; }
    }
    EXPECT_INT(k, 6);
    return 1;
}

static int test_relp_connected_logged_once_after_first_confirmed_batch(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    relp_log_req_t lr = RELP_LOG_NONE;
    fk_step(&g_rs, &lr);
    EXPECT_INT(lr, RELP_LOG_NONE);             // connect + open: not yet
    fk_step(&g_rs, &lr);
    EXPECT_INT(lr, RELP_LOG_NONE);             // confirmed, but the session is not stable yet
    int conn = 0;
    for (int i = 0; i < 80; i++) {             // idle steps (1 s each) past RELP_STABLE_MS
        fk_step(&g_rs, &lr);
        conn += lr == RELP_LOG_CONNECTED;
    }
    EXPECT_INT(conn, 1);                       // once, after the session proved stable
    fk_log(&f, "I (2) b: two\n");
    fk_step(&g_rs, &lr);
    EXPECT_INT(lr, RELP_LOG_NONE);
    return 1;
}

static int test_relp_lost_logged_once_per_outage(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    for (int i = 0; i < 70; i++) fk_step(&g_rs, NULL);   // connect, confirm, stay up > RELP_STABLE_MS
    f.eof = true;
    f.connect_fail_left = 3;
    int lost = 0, conn = 0;
    for (int i = 0; i < 120; i++) {
        relp_log_req_t lr = RELP_LOG_NONE;
        if (i == 10) fk_log(&f, "I (2) b: two\n");
        fk_step(&g_rs, &lr);
        lost += lr == RELP_LOG_LOST;
        conn += lr == RELP_LOG_CONNECTED;
    }
    EXPECT_INT(lost, 1);
    EXPECT_INT(conn, 1);
    EXPECT_INT(g_rs.acked_off, f.total);
    return 1;
}

static int test_relp_after_overwrite_restarts_at_a_line_start(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    f.ring_size = 64;                          // tiny ring: the start gets overwritten
    for (int i = 0; i < 10; i++) fk_log(&f, "I (1) line: xxxx\n");   // 17 B each; lines start at 0, 17, ..., 153
    // oldest kept byte = 170 - 64 = 106, inside the line at 102..118: its tail must NOT go out as a line
    relp_sess_init(&g_rs, &io, "H", "V");
    for (int i = 0; i < 8 && g_rs.acked_off < f.total; i++) fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.acked_off, f.total);
    int markers = 0, lines = 0;
    for (int i = 0; i < f.nmsgs; i++) {
        if (strstr(f.msgs[i], "relp: 119 bytes of log were overwritten")) { markers++; continue; }
        EXPECT_TRUE(strstr(f.msgs[i], " - - - I (1) line: xxxx") != NULL);   // only whole lines
        lines++;
    }
    EXPECT_INT(markers, 1);                    // 106 overwritten + the 13-byte tail up to the next line
    EXPECT_INT(lines, 3);                      // 119, 136, 153
    return 1;
}

static int test_relp_after_overwrite_waits_for_the_line_end(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    f.ring_size = 64;
    fk_log(&f, "I (1) a\n");                  // 8 B
    fk_log(&f, "I (2) ");
    for (int i = 0; i < 64; i++) fk_log(&f, "z");   // 78 B: oldest kept byte (14) is inside this unfinished line
    relp_sess_init(&g_rs, &io, "H", "V");
    for (int i = 0; i < 6; i++) fk_step(&g_rs, NULL);
    for (int i = 0; i < f.nmsgs; i++) EXPECT_TRUE(strstr(f.msgs[i], "zzzz") == NULL);   // nothing of it yet
    fk_log(&f, "\nI (3) next: ok\n");
    for (int i = 0; i < 8 && g_rs.acked_off < f.total; i++) fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.acked_off, f.total);
    int lines = 0;
    for (int i = 0; i < f.nmsgs; i++) {
        EXPECT_TRUE(strstr(f.msgs[i], "zzzz") == NULL);   // the tail never goes out as a line
        lines += strstr(f.msgs[i], " - - - I (3) next: ok") != NULL;
    }
    EXPECT_INT(lines, 1);
    EXPECT_INT(relp_sess_stats(&g_rs).lost_bytes, 79);   // 14 overwritten + 65 B tail incl. its line end
    return 1;
}

static int test_relp_after_overwrite_skips_a_long_line_without_end(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    for (int i = 0; i < 10000; i++) fk_log(&f, "y");   // 10000 B > 8192 ring: overwritten, no line end
    fk_log(&f, "\nI (1) after: ok\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    for (int i = 0; i < 20 && g_rs.acked_off < f.total; i++) fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.acked_off, f.total);
    int lines = 0;
    for (int i = 0; i < f.nmsgs; i++) {
        EXPECT_TRUE(strstr(f.msgs[i], "yyyy") == NULL);   // no piece of the overwritten line
        lines += strstr(f.msgs[i], " - - - I (1) after: ok") != NULL;
    }
    EXPECT_INT(lines, 1);
    EXPECT_INT(relp_sess_stats(&g_rs).lost_bytes, 10001);   // the whole long line incl. its end
    return 1;
}

static int test_relp_marker_cleared_only_when_confirmed(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    f.ring_size = 64;                          // tiny ring: the start gets overwritten
    for (int i = 0; i < 10; i++) fk_log(&f, "I (1) line: xxxx\n");   // 17 B each, 170 B
    f.drop_after = 1;                          // first session dies at its first frame (the marker)
    relp_sess_init(&g_rs, &io, "H", "V");
    for (int i = 0; i < 8 && g_rs.acked_off < f.total; i++) fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.acked_off, f.total);
    EXPECT_INT(g_rs.pending_lost, 0);
    int markers = 0;
    for (int i = 0; i < f.nmsgs; i++) markers += strstr(f.msgs[i], "were overwritten before they could be sent") != NULL;
    EXPECT_INT(markers, 2);                    // sent again after the failed first batch
    EXPECT_TRUE(strstr(f.msgs[0], "relp: 119 bytes of log were overwritten") != NULL);   // 170 - 64 + tail to the next line
    EXPECT_TRUE(relp_sess_stats(&g_rs).lost_bytes > 0);
    return 1;
}

static int test_relp_incomplete_line_goes_idle(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) still being wri");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL);
    EXPECT_INT(fk_step(&g_rs, NULL), RELP_IDLE_WAIT_MS);
    EXPECT_INT(f.frames, 0);
    EXPECT_INT(g_rs.acked_off, 0);
    return 1;
}

static int test_relp_only_empty_lines_confirmed_without_send(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "\n\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.acked_off, 2);
    EXPECT_INT(f.frames, 0);
    return 1;
}

static int test_relp_txnr_limit_reconnects(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL);
    g_rs.txnr = RELP_TXNR_LIMIT - 1;
    fk_log(&f, "I (1) a: one\nI (2) b: two\n");
    const uint32_t w = fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.state, RELP_ST_DOWN);
    EXPECT_INT(w, 0);                          // no backoff for this reconnect
    for (int i = 0; i < 3 && g_rs.acked_off < f.total; i++) fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.acked_off, f.total);
    EXPECT_INT(f.last_open_txnr, 1);
    return 1;
}

static int test_relp_drain_request_seen_while_waiting_for_receipts(void) {
    // The request arrives while the session waits on a silent server: it must be seen within about
    // a second, so the 10 s no-receipt rule ends the drain long before the 30 s receipt timeout.
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL);
    f.mute = true;
    const uint64_t t0 = f.now;
    f.drain_at = t0 + 5000;
    for (int i = 0; i < 50 && !relp_sess_drain_done(&g_rs); i++) fk_step(&g_rs, NULL);
    EXPECT_TRUE(relp_sess_drain_done(&g_rs));
    EXPECT_TRUE(f.now - t0 < 5000 + RELP_DRAIN_NO_RECEIPT_MS + 2000 + RELP_CLOSE_WAIT_MS);
    return 1;
}

static int test_relp_server_dropping_after_first_batch_logs_nothing(void) {
    // A server that confirms the first batch of each session and then drops it: no
    // "connected"/"connection lost" pair per cycle (it would fill the ring), and the
    // backoff keeps growing as for any session that never proved stable.
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    f.drop_at_send = 2;                        // 1st batch of each session confirmed, 2nd dropped
    relp_sess_init(&g_rs, &io, "H", "V");
    int logs = 0, k = 0;
    uint32_t last_wait = 0;
    for (int i = 0; i < 200; i++) {
        fk_log(&f, "I (1) a: one line per step\n");
        relp_log_req_t lr = RELP_LOG_NONE;
        const uint32_t w = fk_step(&g_rs, &lr);
        logs += lr != RELP_LOG_NONE;
        if (w > RELP_IDLE_WAIT_MS) { last_wait = w; k++; }
    }
    EXPECT_INT(logs, 0);                       // no session ever proves stable: no log lines at all
    EXPECT_TRUE(k >= 5);
    EXPECT_INT(last_wait, RELP_BACKOFF_MAX_MS);
    return 1;
}

static int test_relp_backlog_while_down_capped_at_ring(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    f.ring_size = 64;
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    f.eof = true; f.connect_fail_left = 100;
    fk_step(&g_rs, NULL);
    for (int i = 0; i < 20; i++) fk_log(&f, "I (2) b: away\n");   // 300 B into a 64 B ring
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    EXPECT_INT(relp_sess_stats(&g_rs).backlog, 64);
    return 1;
}

static int test_relp_backlog_stat_moves_while_down(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    f.eof = true;
    f.connect_fail_left = 100;
    fk_step(&g_rs, NULL);                      // goes down
    fk_log(&f, "I (2) b: logged while the server is away\n");
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    EXPECT_INT(relp_sess_stats(&g_rs).backlog, f.total - g_rs.acked_off);
    return 1;
}

static int test_relp_serverclose_after_last_receipt_keeps_batch(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\nI (2) b: two\n");
    f.serverclose_after = 2;                   // the server answers both, then says goodbye
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.acked_off, f.total);       // confirmed: not sent again
    EXPECT_INT(relp_sess_stats(&g_rs).resent, 0);
    EXPECT_INT(relp_sess_stats(&g_rs).srvclose, 1);   // and the goodbye is counted
    EXPECT_INT(g_rs.state, RELP_ST_DOWN);
    return 1;
}

static int test_relp_64_frames_receipts_over_several_reads(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    for (int i = 0; i < 64; i++) fk_log(&f, "I (1) x: y\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    EXPECT_INT(f.frames, 64);
    EXPECT_INT(g_rs.acked_off, f.total);       // ~1 KB of receipts, more than one 512 B recv
    return 1;
}

static int test_relp_cut_piece_without_frame_still_advances(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    static char cr[RELP_BATCH_RING_MAX + 1];
    memset(cr, '\r', RELP_BATCH_RING_MAX);
    cr[RELP_BATCH_RING_MAX] = 0;
    fk_log(&f, cr);                            // no '\n', nothing printable
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.acked_off, RELP_BATCH_CUT);   // moves on instead of re-reading for ever
    return 1;
}

static int test_relp_connected_reports_backlog_at_connect(void) {
    // "connected, N KB to send" names the backlog the session found when it came up, not the
    // (nearly always empty) backlog a minute later.
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    for (int i = 0; i < 40; i++) fk_log(&f, "I (1) x: about eighty bytes of log text to build a backlog of some kilobytes..\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    uint32_t kb = 999;
    int conn = 0;
    for (int i = 0; i < 90 && !conn; i++) {
        relp_log_req_t lr = RELP_LOG_NONE;
        uint32_t k = 0;
        const uint32_t w = relp_sess_step(&g_rs, &lr, &k);
        f.now += w;
        if (lr == RELP_LOG_CONNECTED) { conn = 1; kb = k; }
    }
    EXPECT_INT(conn, 1);
    EXPECT_INT(kb, f.total / 1024);            // ~3 KB were waiting when the session came up
    return 1;
}

static int test_relp_idle_serverclose_split_across_reads_counted(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    fk_queue(&f, "0 servercl");                // first half of the goodbye
    fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.state, RELP_ST_IDLE);      // half a frame is not an error yet
    fk_queue(&f, "ose 0\n"); f.eof = true;
    fk_step(&g_rs, NULL);
    EXPECT_INT(g_rs.state, RELP_ST_DOWN);
    EXPECT_INT(relp_sess_stats(&g_rs).srvclose, 1);
    return 1;
}

// Drain harness: run steps until the drain is done (or a cap); returns ms from entry.
static uint64_t fk_drain_run(relp_sess_t *s, fk_t *f, int log_every_ms_until, int cap) {
    f->drain_req = true;
    const uint64_t entry = f->now;
    uint64_t next_log = entry;
    for (int i = 0; i < cap && !relp_sess_drain_done(s); i++) {
        if (log_every_ms_until > 0 && f->now >= next_log && f->now - entry < (uint64_t)log_every_ms_until) {
            fk_log(f, "I (9) busy: line\n");
            next_log = f->now + 100;
        }
        fk_step(s, NULL);
        if (f->now == entry) f->now += 1;     // never spin at one instant
    }
    return f->now - entry;
}

static int test_relp_drain_quiet_300ms(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    f.now += 600000;                           // last line long ago
    const uint64_t d = fk_drain_run(&g_rs, &f, 0, 200);
    EXPECT_TRUE(relp_sess_drain_done(&g_rs));
    EXPECT_TRUE(d >= RELP_DRAIN_QUIET_MS);     // timers start at drain entry
    EXPECT_TRUE(d < RELP_DRAIN_QUIET_MS + 1000 + RELP_CLOSE_WAIT_MS);
    EXPECT_INT(f.close_cmds, 1);
    return 1;
}

static int test_relp_drain_waits_for_late_line(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL);
    f.drain_req = true;
    const uint64_t entry = f.now;
    bool logged = false;
    uint64_t line_at = 0;
    for (int i = 0; i < 200 && !relp_sess_drain_done(&g_rs); i++) {
        if (!logged && f.now - entry >= 200) { fk_log(&f, "I (9) ota: OTA SUCCESS\n"); logged = true; line_at = f.now; }
        fk_step(&g_rs, NULL);
        if (f.now == entry) f.now += 1;
    }
    EXPECT_TRUE(logged);
    EXPECT_TRUE(relp_sess_drain_done(&g_rs));
    EXPECT_INT(g_rs.acked_off, f.total);       // the late line was delivered
    EXPECT_TRUE(f.now - line_at >= RELP_DRAIN_QUIET_MS);
    EXPECT_TRUE(f.now - line_at < RELP_DRAIN_QUIET_MS + 1000 + RELP_CLOSE_WAIT_MS);
    return 1;
}

static int test_relp_drain_no_receipt_10s(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL);
    f.mute = true;
    const uint64_t d = fk_drain_run(&g_rs, &f, 0, 400);
    EXPECT_TRUE(relp_sess_drain_done(&g_rs));
    EXPECT_INT(f.close_txnr, f.last_syslog_txnr + 1);   // next free TXNR, not the batch's first
    EXPECT_TRUE(d >= RELP_DRAIN_NO_RECEIPT_MS);
    EXPECT_TRUE(d < RELP_DRAIN_NO_RECEIPT_MS + 2000 + RELP_CLOSE_WAIT_MS);
    return 1;
}

static int test_relp_drain_max_60s(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL);
    const uint64_t d = fk_drain_run(&g_rs, &f, 120000, 5000);  // a new line every 100 ms: never quiet
    EXPECT_TRUE(relp_sess_drain_done(&g_rs));
    EXPECT_TRUE(d >= RELP_DRAIN_MAX_MS);
    EXPECT_TRUE(d < RELP_DRAIN_MAX_MS + 2000 + RELP_CLOSE_WAIT_MS);
    return 1;
}

static int test_relp_drain_interrupts_backoff_and_connects(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    f.connect_fail_left = 5;
    relp_sess_init(&g_rs, &io, "H", "V");
    for (int i = 0; i < 7; i++) fk_step(&g_rs, NULL);   // several failures: backoff now long
    EXPECT_INT(g_rs.state, RELP_ST_DOWN);
    f.connect_fail_left = 0;
    fk_log(&f, "I (9) ota: OTA SUCCESS\n");
    const uint64_t d = fk_drain_run(&g_rs, &f, 0, 200);
    EXPECT_TRUE(relp_sess_drain_done(&g_rs));
    EXPECT_INT(g_rs.acked_off, f.total);       // delivered, without waiting out the backoff
    EXPECT_TRUE(d < 5000);
    return 1;
}

static int test_relp_drain_no_session_connect_fails_done(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    f.connect_fail_left = 1000;
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL);
    const int c0 = f.connects;
    const uint64_t d = fk_drain_run(&g_rs, &f, 0, 50);
    EXPECT_TRUE(relp_sess_drain_done(&g_rs));
    EXPECT_INT(f.connects - c0, 1);            // exactly one immediate attempt
    EXPECT_TRUE(d < 1000);
    return 1;
}

static int test_relp_connection_drop_during_drain_delivers(void) {
    // The server drops the session in the middle of a drain: the drain reconnects once and still
    // delivers what is waiting (e.g. "OTA SUCCESS") before it ends.
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    fk_log(&f, "I (9) ota: OTA SUCCESS\n");
    f.drop_after = 1;                          // the next frame kills the session (once)
    fk_drain_run(&g_rs, &f, 0, 300);
    EXPECT_TRUE(relp_sess_drain_done(&g_rs));
    EXPECT_INT(g_rs.acked_off, f.total);
    return 1;
}

static int test_relp_close_discards_until_eof(void) {
    fk_t f; fk_init(&f); relp_io_t io = fk_io(&f);
    fk_log(&f, "I (1) a: one\n");
    relp_sess_init(&g_rs, &io, "H", "V");
    fk_step(&g_rs, NULL); fk_step(&g_rs, NULL);
    const int closes0 = f.closes;
    fk_drain_run(&g_rs, &f, 0, 100);
    EXPECT_INT(f.close_cmds, 1);
    EXPECT_INT(f.closes - closes0, 1);         // socket closed once, after the server's EOF
    return 1;
}

#define RUN(test_fn)                                                         \
    do {                                                                     \
        if (g_filter && !strstr(#test_fn, g_filter)) break;                  \
        g_ran++;                                                             \
        if (test_fn()) {                                                     \
            printf("  PASS  %s\n", #test_fn);                                \
        } else {                                                             \
            printf("  FAIL  %s\n", #test_fn);                                \
            g_failures++;                                                    \
        }                                                                    \
    } while (0)

// --- tx_payload ---------------------------------------------------------------
// V2.8.51: what each upload target receives. Most servers answer 200/201 even
// for a misnamed field, so only these texts show that a payload changed. The
// buffers have the sizes transmission.c uses.

#define PAYLOAD_EQ(build, size, golden)                                       \
    do {                                                                     \
        char out_[size];                                                     \
        build;                                                               \
        EXPECT_STREQ(out_, golden);                                          \
    } while (0)

static int test_payload_full_matches_golden(void) {
    tx_context_t c = payload_ctx(PAYLOAD_FULL);
    PAYLOAD_EQ(tx_build_madavi_body(&c, out_, sizeof out_), 1280, GOLDEN_FULL_MADAVI);
    PAYLOAD_EQ(tx_build_sensorc_geiger_body(&c, out_, sizeof out_), 600, GOLDEN_FULL_SC_GEIGER);
    PAYLOAD_EQ(tx_build_sensorc_bme_body(&c, out_, sizeof out_), 600, GOLDEN_FULL_SC_BME);
    PAYLOAD_EQ(tx_build_sensorc_pm_body(&c, out_, sizeof out_), 600, GOLDEN_FULL_SC_PM);
    PAYLOAD_EQ(tx_build_sensorc_noise_body(&c, out_, sizeof out_), 600, GOLDEN_FULL_SC_NOISE);
    PAYLOAD_EQ(tx_build_luftdaten_body(&c, out_, sizeof out_, false), 1600, GOLDEN_FULL_OSM);
    PAYLOAD_EQ(tx_build_luftdaten_body(&c, out_, sizeof out_, true), 1700, GOLDEN_FULL_AQI);
    PAYLOAD_EQ(tx_build_radmon_url(&c, out_, sizeof out_), 512, GOLDEN_FULL_RADMON);
    PAYLOAD_EQ(tx_build_gmc_url(&c, out_, sizeof out_), 320, GOLDEN_FULL_GMC);
    PAYLOAD_EQ(tx_build_thingspeak_url(&c, out_, sizeof out_), 384, GOLDEN_FULL_THINGSPEAK);
    PAYLOAD_EQ(tx_build_thingspeak_pm_url(&c, out_, sizeof out_), 384, GOLDEN_FULL_THINGSPEAK_PM);
    return 1;
}

static int test_payload_env_only_matches_golden(void) {
    tx_context_t c = payload_ctx(PAYLOAD_ENV_ONLY);
    PAYLOAD_EQ(tx_build_madavi_body(&c, out_, sizeof out_), 1280, GOLDEN_ENV_ONLY_MADAVI);
    PAYLOAD_EQ(tx_build_sensorc_bme_body(&c, out_, sizeof out_), 600, GOLDEN_ENV_ONLY_SC_BME);
    PAYLOAD_EQ(tx_build_luftdaten_body(&c, out_, sizeof out_, false), 1600, GOLDEN_ENV_ONLY_OSM);
    PAYLOAD_EQ(tx_build_luftdaten_body(&c, out_, sizeof out_, true), 1700, GOLDEN_ENV_ONLY_AQI);
    PAYLOAD_EQ(tx_build_thingspeak_url(&c, out_, sizeof out_), 384, GOLDEN_ENV_ONLY_THINGSPEAK);
    return 1;
}

static int test_payload_counts_only_matches_golden(void) {
    tx_context_t c = payload_ctx(PAYLOAD_COUNTS_ONLY);
    PAYLOAD_EQ(tx_build_madavi_body(&c, out_, sizeof out_), 1280, GOLDEN_COUNTS_ONLY_MADAVI);
    PAYLOAD_EQ(tx_build_sensorc_geiger_body(&c, out_, sizeof out_), 600, GOLDEN_COUNTS_ONLY_SC_GEIGER);
    PAYLOAD_EQ(tx_build_luftdaten_body(&c, out_, sizeof out_, false), 1600, GOLDEN_COUNTS_ONLY_OSM);
    PAYLOAD_EQ(tx_build_luftdaten_body(&c, out_, sizeof out_, true), 1700, GOLDEN_COUNTS_ONLY_AQI);
    PAYLOAD_EQ(tx_build_radmon_url(&c, out_, sizeof out_), 512, GOLDEN_COUNTS_ONLY_RADMON);
    PAYLOAD_EQ(tx_build_gmc_url(&c, out_, sizeof out_), 320, GOLDEN_COUNTS_ONLY_GMC);
    PAYLOAD_EQ(tx_build_thingspeak_url(&c, out_, sizeof out_), 384, GOLDEN_COUNTS_ONLY_THINGSPEAK);
    return 1;
}

// A value the node did not measure is left out, never sent as 0. Each context is
// the full fixture with one or two values taken away.
static tx_context_t payload_ctx_with(bool t, bool h, bool p) {
    tx_context_t c = payload_ctx(PAYLOAD_FULL);
    c.have_t = t;  if (!t) c.bme_temperature_c = 0;
    c.have_h = h;  if (!h) c.bme_humidity_pct  = 0;
    c.have_p = p;  if (!p) c.bme_pressure_pa   = 0;
    return c;
}

#define HAS(s, part)    EXPECT_TRUE(strstr((s), (part)) != NULL)
#define HAS_NO(s, part) EXPECT_TRUE(strstr((s), (part)) == NULL)

static int test_payload_slow_rate_has_dose(void) {
    // V2.8.52: 1 count in 150 s is 0.4 CPM, sent as 0. The dose comes from counts
    // and time, so it is not 0. With the normal fixture the old formula (dose from
    // the CPM) gives the same radiation_msi text; only this case tells them apart.
    tx_context_t c = payload_ctx(PAYLOAD_COUNTS_ONLY);
    c.gm_counts = 1;
    c.cpm = c.cpm5 = c.cpm15 = 0;
    char b[1600];
    tx_build_sensorc_geiger_body(&c, b, sizeof b);
    HAS(b, "\"counts_per_minute\", \"value\": \"0\"");
    HAS(b, "\"radiation_msi\", \"value\": \"0.000001\"");
    tx_build_luftdaten_body(&c, b, sizeof b, false);
    HAS(b, "\"Si22G_counts_per_minute\", \"value\": \"0\"");
    HAS(b, "\"Si22G_radiation_msi\", \"value\": \"0.000001\"");
    tx_build_gmc_url(&c, b, sizeof b);
    HAS(b, "&CPM=0&ACPM=0&uSV=0.0005");
    tx_build_thingspeak_url(&c, b, sizeof b);
    HAS(b, "&field1=0&field2=0.0005");
    return 1;
}

static int test_payload_sensorc_no_pressure(void) {
    tx_context_t c = payload_ctx_with(true, true, false);
    char b[600];
    tx_build_sensorc_bme_body(&c, b, sizeof b);
    HAS(b, "\"temperature\", \"value\": \"21.37\"");
    HAS(b, "\"humidity\", \"value\": \"48.62\"");
    HAS_NO(b, "pressure");   // neither the value nor pressure_sealevel
    HAS_NO(b, "altitude");   // only useful together with the sea-level pressure
    return 1;
}

static int test_payload_sensorc_no_humidity(void) {
    tx_context_t c = payload_ctx_with(true, false, true);
    char b[600];
    tx_build_sensorc_bme_body(&c, b, sizeof b);
    HAS(b, "\"temperature\"");
    HAS(b, "\"pressure\", \"value\": \"100873.25\"");
    HAS(b, "\"pressure_sealevel\", \"value\": \"101474.59\"");
    HAS_NO(b, "humidity");
    return 1;
}

static int test_payload_luftdaten_no_pressure(void) {
    tx_context_t c = payload_ctx_with(true, true, false);
    char b[1700];
    for (int aqi = 0; aqi <= 1; aqi++) {
        tx_build_luftdaten_body(&c, b, sizeof b, aqi);
        HAS(b, "\"BME280_temperature\"");
        HAS(b, "\"BME280_humidity\"");
        HAS_NO(b, "pressure");   // BME280_pressure and aqi.eco's BMP_pressure
    }
    HAS(b, "\"SHT3X_humidity\"");
    return 1;
}

static int test_payload_luftdaten_no_humidity(void) {
    tx_context_t c = payload_ctx_with(true, false, true);
    char b[1700];
    for (int aqi = 0; aqi <= 1; aqi++) {
        tx_build_luftdaten_body(&c, b, sizeof b, aqi);
        HAS(b, "\"BME280_temperature\"");
        HAS(b, "\"BME280_pressure\"");
        HAS_NO(b, "humidity");   // BME280_humidity and aqi.eco's SHT3X_humidity
    }
    HAS(b, "\"SHT3X_temperature\"");
    HAS(b, "\"BMP_pressure\"");
    return 1;
}

static int test_payload_madavi_no_humidity(void) {
    tx_context_t c = payload_ctx_with(true, false, true);
    char b[1280];
    tx_build_madavi_body(&c, b, sizeof b);
    HAS(b, "\"BME280_temperature\"");
    HAS(b, "\"BME280_pressure\"");
    HAS_NO(b, "humidity");
    return 1;
}

static int test_payload_madavi_no_pressure(void) {
    tx_context_t c = payload_ctx_with(true, true, false);
    char b[1280];
    tx_build_madavi_body(&c, b, sizeof b);
    HAS(b, "\"temperature\", \"value\": \"21.37\"");   // no prefix: Madavi's DHT graph
    HAS(b, "\"humidity\", \"value\": \"48.62\"");
    HAS_NO(b, "BME280_");
    HAS_NO(b, "pressure");
    return 1;
}

static int test_payload_thingspeak_missing(void) {
    char u[384];
    for (int pm = 0; pm <= 1; pm++) {
        void (*build)(const tx_context_t *, char *, size_t) =
            pm ? tx_build_thingspeak_pm_url : tx_build_thingspeak_url;
        tx_context_t c = payload_ctx_with(true, true, false);
        build(&c, u, sizeof u);
        HAS(u, "&field1=");  HAS(u, "&field5=21.37");  HAS(u, "&field6=48.62");  HAS_NO(u, "field7");
        c = payload_ctx_with(true, false, true);
        build(&c, u, sizeof u);
        HAS(u, "&field5=21.37");  HAS_NO(u, "field6");  HAS(u, "&field7=1008.7");
    }
    return 1;
}

// No sensor the firmware knows gives only T or only P, but a future one may.
static int test_payload_single_value(void) {
    char b[1700];
    tx_context_t c = payload_ctx_with(true, false, false);
    tx_build_sensorc_bme_body(&c, b, sizeof b);
    HAS(b, "\"temperature\"");  HAS_NO(b, "humidity");  HAS_NO(b, "pressure");
    tx_build_madavi_body(&c, b, sizeof b);
    HAS(b, "\"temperature\"");  HAS_NO(b, "humidity");  HAS_NO(b, "pressure");
    c = payload_ctx_with(false, false, true);
    tx_build_sensorc_bme_body(&c, b, sizeof b);
    HAS(b, "\"pressure\"");  HAS_NO(b, "temperature");  HAS_NO(b, "humidity");
    tx_build_madavi_body(&c, b, sizeof b);
    HAS(b, "\"BME280_pressure\"");  HAS_NO(b, "temperature");  HAS_NO(b, "humidity");
    tx_build_thingspeak_url(&c, b, 384);
    HAS_NO(b, "field5");  HAS_NO(b, "field6");  HAS(b, "&field7=1008.7");
    return 1;
}

// Commas exactly between the entries, whatever is missing.
static int payload_list_ok(const char *b) {
    EXPECT_TRUE(strstr(b, "[\n  {") != NULL);
    EXPECT_TRUE(strstr(b, ",\n,") == NULL);
    EXPECT_TRUE(strstr(b, ",\n ]") == NULL);
    EXPECT_TRUE(strstr(b, "}\n  {") == NULL);
    EXPECT_TRUE(strstr(b, "}\n ]\n}") != NULL);
    return 1;
}

static int test_payload_missing_is_valid_json(void) {
    char b[1700];
    for (int m = 1; m < 8; m++) {   // every combination with at least one value
        for (int full = 0; full <= 1; full++) {
            tx_context_t c = payload_ctx_with(m & 1, m & 2, m & 4);
            if (!full) c.tube_enabled = c.pm_valid = c.noise_valid = false;
            tx_build_sensorc_bme_body(&c, b, 600);          if (!payload_list_ok(b)) return 0;
            tx_build_madavi_body(&c, b, 1280);              if (!payload_list_ok(b)) return 0;
            tx_build_luftdaten_body(&c, b, 1600, false);    if (!payload_list_ok(b)) return 0;
            tx_build_luftdaten_body(&c, b, 1700, true);     if (!payload_list_ok(b)) return 0;
        }
    }
    return 1;
}

static int test_lw_port2_allowed_rule(void) {
    //                           have: t      h      p      fitted: h  p
    EXPECT_TRUE( lw_port2_allowed(true,  true,  true,  true,  true));
    EXPECT_TRUE( lw_port2_allowed(true,  true,  false, true,  false));   // T/H sensor only
    EXPECT_TRUE( lw_port2_allowed(true,  false, true,  false, true));    // T/P sensor only
    EXPECT_TRUE( lw_port2_allowed(true,  false, false, false, false));   // T only
    EXPECT_TRUE(!lw_port2_allowed(true,  true,  false, true,  true));    // pressure failed
    EXPECT_TRUE(!lw_port2_allowed(true,  false, true,  true,  true));    // humidity failed
    EXPECT_TRUE(!lw_port2_allowed(false, true,  true,  true,  true));    // 0 would read as 0 degrees
    EXPECT_TRUE(!lw_port2_allowed(false, false, true,  false, true));    // P only
    EXPECT_TRUE(!lw_port2_allowed(false, false, false, true,  true));
    return 1;
}

// A text that does not fit is cut off, and nothing is written behind the buffer.
static int test_payload_small_buffer_is_safe(void) {
    enum { CAP = 64, GUARD = 64 };
    const tx_context_t c = payload_ctx(PAYLOAD_FULL);
    for (int which = 0; which < 4; which++) {
        char buf[CAP + GUARD];
        memset(buf, '#', sizeof(buf));
        switch (which) {
            case 0:  tx_build_madavi_body(&c, buf, CAP); break;
            case 1:  tx_build_luftdaten_body(&c, buf, CAP, false); break;
            case 2:  tx_build_sensorc_bme_body(&c, buf, CAP); break;
            default: tx_build_thingspeak_url(&c, buf, CAP); break;
        }
        EXPECT_TRUE(memchr(buf, '\0', CAP) != NULL);
        for (int i = CAP; i < CAP + GUARD; i++) EXPECT_INT(buf[i], '#');
    }
    return 1;
}

int main(int argc, char **argv) {
    if (argc > 2) {
        printf("usage: %s [test-name-substring]\n", argv[0]);
        return 2;
    }
    if (argc == 2) g_filter = argv[1];

    printf("== safe_strcpy ==\n");
    RUN(test_safe_strcpy_basic);
    RUN(test_safe_strcpy_truncates);
    RUN(test_safe_strcpy_empty_src);
    RUN(test_safe_strcpy_zero_dstsz);
    RUN(test_safe_strcpy_dstsz_1);
    RUN(test_safe_strcpy_zero_fills_tail);
    RUN(test_buf_append_basic_and_clamp);

    printf("== ct_memcmp ==\n");
    RUN(test_ct_memcmp_equal);
    RUN(test_ct_memcmp_diff_first_byte);
    RUN(test_ct_memcmp_diff_last_byte);
    RUN(test_ct_memcmp_zero_length);
    RUN(test_ct_memcmp_realistic_base64);

    printf("== hex_nibble ==\n");
    RUN(test_hex_nibble_digits);
    RUN(test_hex_nibble_lower);
    RUN(test_hex_nibble_upper);
    RUN(test_hex_nibble_invalid);

    printf("== url_decode ==\n");
    RUN(test_url_decode_plain);
    RUN(test_url_decode_plus_to_space);
    RUN(test_url_decode_percent_hex);
    RUN(test_url_decode_lowercase_hex);
    RUN(test_url_decode_mixed);
    RUN(test_url_decode_malformed_drops_percent);
    RUN(test_url_decode_truncated_percent_2);
    RUN(test_url_decode_lone_percent_at_end);
    RUN(test_url_decode_empty);
    RUN(test_url_decode_only_plus);
    RUN(test_url_decode_zero_byte);
    RUN(test_url_decode_fuzz_invariants);

    printf("== html_esc ==\n");
    RUN(test_html_esc_plain);
    RUN(test_html_esc_ampersand);
    RUN(test_html_esc_quote);
    RUN(test_html_esc_angles);
    RUN(test_html_esc_all_metas);
    RUN(test_html_esc_empty);
    RUN(test_html_esc_truncates_safely);
    RUN(test_html_esc_tiny_buffer);

    printf("== url_encode_query_value ==\n");
    RUN(test_urlenc_unreserved_passthrough);
    RUN(test_urlenc_reserved_chars);
    RUN(test_urlenc_empty);
    RUN(test_urlenc_high_byte);
    RUN(test_urlenc_truncates_on_full_buffer);
    RUN(test_urlenc_partial_then_truncate);
    RUN(test_urlenc_zero_dstsz);

    printf("== clamp_u32 ==\n");
    RUN(test_clamp_u32_below_max);
    RUN(test_clamp_u32_at_max);
    RUN(test_clamp_u32_above_max_saturates);

    printf("== counts_to_cpm / counts_to_usvph ==\n");
    RUN(test_counts_to_cpm);
    RUN(test_counts_to_usvph);

    printf("== gmc_classify ==\n");
    RUN(test_gmc_guard_off_counts_when_past_gate);
    RUN(test_gmc_first_edge_never_guarded);
    RUN(test_gmc_guard_blocks_inside_window);
    RUN(test_gmc_guard_block_subgate_is_reject_not_removed);
    RUN(test_gmc_outside_window_counts);

    printf("== guard_effective_us ==\n");
    RUN(test_guard_eff_disabled_is_zero);
    RUN(test_guard_eff_pcnt_wins);
    RUN(test_guard_eff_enabled_returns_window);

    printf("== hv_blank_hit ==\n");
    RUN(test_blank_off_never_hits);
    RUN(test_blank_hits_inside_window);
    RUN(test_blank_misses_outside_window);
    RUN(test_blank_no_hv_pulse_yet_never_hits);

    printf("== tube_count_pin_for ==\n");
    RUN(test_count_pin_for_carrier);

    printf("== blank_effective_us ==\n");
    RUN(test_blank_eff_disabled_is_zero);
    RUN(test_blank_eff_pcnt_composes);

    printf("== pcnt_blank_wide ==\n");
    RUN(test_bwide_cool_phantoms_wide);
    RUN(test_bwide_warm_phantoms_narrow);
    RUN(test_bwide_mixed_proportional);
    RUN(test_bwide_removed_exceeds_blanked_clamps);
    RUN(test_bwide_pcnt_exceeds_isr_pileup);
    RUN(test_bwide_blanking_off_is_noop);
    RUN(test_bwide_zero_cycle);

    printf("== lorawan_codec ==\n");
    RUN(test_lw_hex_decode);
    RUN(test_lw_eui_from_hex);
    RUN(test_lw_pack_version);
    RUN(test_lw_build_port1);
    RUN(test_lw_build_port2);
    RUN(test_lw_build_port2_nonfinite_and_range);   // V2.8.27
    RUN(test_lw_sched_interval);
    RUN(test_lw_sched_port2_due);
    RUN(test_lw_sched_fixed_dr);
    RUN(test_lw_sched_frame_is_ours);
    RUN(test_rxobs_all_timeouts);
    RUN(test_rxobs_own_dl_rx1_first_repeat);
    RUN(test_rxobs_foreign_frame_repeats_go_on);
    RUN(test_rxobs_foreign_then_own_dl);
    RUN(test_rxobs_own_malformed_ends_exchange);
    RUN(test_rxobs_own_dl_rx2_last_repeat);
    RUN(test_rxobs_single_tx);
    RUN(test_rxobs_single_tx_foreign);
    RUN(test_rxobs_single_tx_own_dl);
    RUN(test_rxobs_single_tx_own_dl_unusable);
    RUN(test_rxobs_single_tx_own_bit_error);
    RUN(test_rxobs_single_tx_five_bits_off);
    RUN(test_rxobs_truncation_keeps_utf8_whole);
    RUN(test_rxobs_rx_window_missed);
    RUN(test_rxobs_nested_mac_only);
    RUN(test_rxobs_nested_mac_only_nbtrans1);
    RUN(test_rxobs_foreign_on_last_repeat);
    RUN(test_rxobs_unread_frame_repeats_go_on);
    RUN(test_rxobs_unread_frames_two_repeats);
    RUN(test_rxobs_tx_timeout);
    RUN(test_rxobs_unread_both_windows);
    RUN(test_rxobs_nbtrans_above_max_rep);
    RUN(test_rxobs_truncation_keeps_verdict);
    RUN(test_rxobs_join_accept_not_ignored);
    RUN(test_rxobs_join_accept_in_rx2);
    RUN(test_applog_asm_whole_line);
    RUN(test_applog_asm_cut_after_text);
    RUN(test_applog_asm_cut_after_prefix);
    RUN(test_applog_asm_overflow);
    RUN(test_applog_asm_empty_fragment);
    RUN(test_applog_asm_drop_is_one_shot);
    RUN(test_applog_asm_double_interruption);
    RUN(test_applog_asm_overflow_boundaries);
    RUN(test_rxobs_data_frame_while_joining);
    RUN(test_lw_err_text);
    RUN(test_lw_next_uplink_line);
    RUN(test_lw_downlink_unusable);
    RUN(test_lw_restore_verdict);
    RUN(test_lw_boot_line_states);
    RUN(test_lw_boot_line_variants);
    RUN(test_radio_turn_rule);
    RUN(test_ftp_due_rule);
    RUN(test_mqtt_wait_rule);
    RUN(test_wifi_outage_real_replay);
    RUN(test_wifi_outage_start_and_end);
    RUN(test_wifi_outage_table_full_and_line_max);
    RUN(test_wifi_reconnect_stalled);
    RUN(test_osm_may_retry);
    RUN(test_tx_rc_classification);

    printf("== env_api_format ==\n");
    RUN(test_env_api_format_typical);
    RUN(test_env_api_format_invalid_field_is_null);
    RUN(test_env_api_format_nan_is_null_and_clears_flag);
    RUN(test_env_api_format_inf_is_null);
    RUN(test_env_api_format_over_width_cap_is_null);
    RUN(test_env_api_format_pressure_is_pascals);
    RUN(test_env_api_format_never_sampled_sentinel);
    RUN(test_env_api_format_rejects_small_buffer);
    RUN(test_env_api_format_worst_case_fits);
    RUN(test_env_api_format_rejects_bad_id);

    printf("== env_api_parse ==\n");
    RUN(test_env_api_parse_typical);
    RUN(test_env_api_parse_null_clears_flag);
    RUN(test_env_api_parse_false_flag_zeroes_value);
    RUN(test_env_api_parse_missing_key_fails);
    RUN(test_env_api_parse_truncated_fails);
    RUN(test_env_api_parse_garbage_fails);
    RUN(test_env_api_parse_reordered_keys);
    RUN(test_env_api_parse_tolerates_extra_and_missing_ts);
    RUN(test_env_api_parse_never_sampled_sentinel);
    RUN(test_env_api_parse_rejects_oversize_id);
    RUN(test_env_api_parse_rejects_over_width_cap_number);
    RUN(test_env_api_parse_rejects_negative_age);

    printf("== env_api round-trip ==\n");
    RUN(test_env_api_roundtrip_typical);
    RUN(test_env_api_roundtrip_mixed_validity);
    RUN(test_env_api_roundtrip_never_sampled);
    RUN(test_env_api_roundtrip_nan_becomes_invalid);

    printf("== speaker_logic (tick defer) ==\n");
    RUN(test_tick_defer_zero_periods_fires_next_poll);
    RUN(test_tick_defer_one_period_holds_then_fires);
    RUN(test_tick_defer_does_not_refire_without_request);
    RUN(test_tick_defer_idle_state_never_fires);
    RUN(test_tick_defer_n_periods_fires_on_n_plus_one);
    RUN(test_tick_defer_request_restarts_countdown);
    RUN(test_tick_defer_sustained_requests_starve_the_tick);
    RUN(test_tick_defer_clear_cancels_pending);
    RUN(test_tick_defer_reusable_after_clear);

    printf("== tls_logic: fingerprint_hex ==\n");
    RUN(test_fingerprint_hex_32_bytes);
    RUN(test_fingerprint_hex_uppercase_and_colons);
    RUN(test_fingerprint_hex_exact_fit);
    RUN(test_fingerprint_hex_too_small_fails_and_empties);
    RUN(test_fingerprint_hex_zero_len_fails);

    printf("== tls_logic: https_redirect_location ==\n");
    RUN(test_redirect_basic);
    RUN(test_redirect_strips_port);
    RUN(test_redirect_keeps_query);
    RUN(test_redirect_rejects_empty_host);
    RUN(test_redirect_rejects_port_only_host);
    RUN(test_redirect_rejects_ipv6_literal);
    RUN(test_redirect_rejects_uri_without_slash);
    RUN(test_redirect_truncation_fails_and_empties);
    RUN(test_redirect_exact_fit);
    RUN(test_redirect_host_trailing_dot_passes_through);
    RUN(test_redirect_host_with_space_passes_through);
    RUN(test_redirect_host_with_at_passes_through);
    RUN(test_redirect_null_args_fail);

    printf("== tls_logic: civil_to_epoch / generalized time ==\n");
    RUN(test_civil_epoch_origin);
    RUN(test_civil_epoch_2026_01_01);
    RUN(test_civil_epoch_leap_day);
    RUN(test_civil_epoch_time_of_day);
    RUN(test_generalized_time_format);
    RUN(test_generalized_time_800_days_later);
    RUN(test_generalized_time_roundtrip);
    RUN(test_generalized_time_buffer_too_small);
    RUN(test_generalized_time_negative_fails);

    // V2.8.5 helpers
    RUN(test_copy_fixed_field);   // V2.8.27
    RUN(test_url_log_len);   // V2.8.26
    RUN(test_parse_long_strict_accepts_numbers);
    RUN(test_parse_long_strict_rejects_garbage);
    RUN(test_parse_float_strict);
    RUN(test_tick_interval_plain);
    RUN(test_tick_interval_across_wrap);
    RUN(test_fmt_kilo4_bands);
    RUN(test_fmt_kilo4_9950_boundary_stays_4_chars);
    RUN(test_tz_offset_add_colon);
    RUN(test_tz_offset_add_colon_refuses_unsafe);
    RUN(test_html_esc_zero_bufsz_writes_nothing);

    printf("== html_esc contract (V2.8.8) ==\n");
    RUN(test_html_esc_worst_case_fits);
    RUN(test_html_esc_one_byte_short_drops_last_char);
    RUN(test_html_esc_fuzz_contract);

    printf("== history.c (V2.8.8) ==\n");
    RUN(test_history_first_tick_only_primes);
    RUN(test_history_samples_every_60s_not_sooner);
    RUN(test_history_cpm5_cpm15_ramp);
    RUN(test_history_minute_uses_real_time);
    RUN(test_history_hour_mean_rounds);
    RUN(test_history_clamps_huge_minute);
    RUN(test_history_top_bit_delta_reads_zero);
    RUN(test_history_source_switch_reprimes);
    RUN(test_history_hourly_rollup);
    RUN(test_history_minute_ring_wraps_oldest_first);
    RUN(test_history_ms_clock_wrap);
    RUN(test_history_inert_when_disabled);
    RUN(test_live_needs_10s_span);
    RUN(test_live_window_is_60s);
    RUN(test_live_stall_keeps_prestall_base);
    RUN(test_live_high_rate_no_overflow);
    RUN(test_live_ring_holds_60s_at_900ms_cadence);
    RUN(test_live_cpm_rounds);
    RUN(test_live_sample_gate_900ms);
    RUN(test_live_ms_clock_wrap);
    RUN(test_live_source_switch_and_reset_restart);
    RUN(test_live_subtrahend_step_restarts);
    RUN(test_live_falling_total_restarts);

    printf("== config schema (review 2.1 C3a) ==\n");
    RUN(test_schema_expands);
    RUN(test_schema_keys_fit_nvs_and_form);
    RUN(test_schema_keys_unique);
    RUN(test_schema_numeric_defaults_within_bounds);
    RUN(test_schema_integer_bounds_fit_target_types);
    RUN(test_schema_string_defaults_fit);
    RUN(test_schema_every_key_on_config_form);
    RUN(test_config_form_no_secret_values);                   // V2.8.26
    RUN(test_config_form_secret_members_only_as_placeholder); // V2.8.26
    RUN(test_config_form_every_password_input_is_secret);     // V2.8.26
    RUN(test_config_form_fields_are_schema_keys);

    printf("== config_form (review 2.1 C3b) ==\n");
    RUN(test_form_roundtrip_unchanged);
    RUN(test_form_roam_defaults);                      // V2.8.47
    RUN(test_form_roam_values_kept);
    RUN(test_form_roam_out_of_range_rejected);
    RUN(test_form_roam_kept_without_roaming);
    RUN(test_form_preclears_bools);
    RUN(test_form_url_decodes);
    RUN(test_form_oled_step);
    RUN(test_form_strict_numeric);
    RUN(test_form_save_restart);
    RUN(test_form_11bg_forces_ht20);
    RUN(test_form_caps_force_off);
    RUN(test_form_ftp_ps_preserved);
    RUN(test_form_tube_off_clears);
    RUN(test_form_pcnt_beats_guard);
    RUN(test_form_mqtt_mode_b_needs_ca);
    RUN(test_form_rejected_list_truncates);
    RUN(test_form_lora_hex);
    RUN(test_form_revc_forced_v2_without_switch);
    RUN(test_form_revc_v3_with_switch);
    RUN(test_form_revc_out_of_range_rejected);
    RUN(test_form_revc_fixed_board_stores_3);
    RUN(test_form_lora_hp_forced_off_without_fem);
    RUN(test_form_lora_hp_kept_with_fem);
    RUN(test_form_lora_lna_kept_without_fem);
    RUN(test_form_lora_lna_follows_box_with_fem);
    RUN(test_form_syslog_proto_default_udp);           // V2.8.42
    RUN(test_form_syslog_proto_forced_udp_without_relp);
    RUN(test_form_syslog_proto_kept_with_relp);
    RUN(test_form_ap_auth_default_mixed);              // V2.8.44
    RUN(test_form_ap_auth_values_kept);
    RUN(test_form_ap_auth_bad_rejected);
    RUN(test_form_ap_auth_kept_without_psram);
    RUN(test_ap_auth_no_psram_stays_wpa2);
    RUN(test_ap_auth_modes);
    RUN(test_ap_auth_short_password_open);
    RUN(test_ap_auth_bad_value_runs_default);
    RUN(test_page_out_equals_concat_any_cap);
    RUN(test_page_esc_matches_html_esc);
    RUN(test_page_printf_larger_than_buffer);
    RUN(test_page_puts_larger_than_buffer);
    RUN(test_page_out_sink_failure_stops);
    RUN(test_page_out_finish_empty);
    RUN(test_config_page_escapes_values_and_hides_secrets);
    // V2.8.26: secret fields
    RUN(test_form_secret_empty_keeps);
    RUN(test_form_secret_dash_clears);
    RUN(test_form_secret_new_value_sets);
    RUN(test_form_secret_long_values_complete);
    RUN(test_form_ap_pw_clear_rejected);
    RUN(test_admin_pw_warning);
    RUN(test_form_ap_pw_short_rejected_others_saved);
    RUN(test_form_ap_pw_eight_accepted);
    RUN(test_form_ap_pw_empty_keeps_short_stored);
    RUN(test_form_lw_plan_changed);
    RUN(test_form_lw_plan_unchanged_other_lora_fields);
    RUN(test_form_secret_too_long_rejected);
    RUN(test_form_appkey_keep_clear);
    RUN(test_form_changes_lists_in_schema_order);
    RUN(test_form_changes_none_when_same_form);
    RUN(test_form_changes_rejected_not_listed);
    RUN(test_form_changes_skips_secrets);
    RUN(test_form_changes_secret_before_normal);
    RUN(test_form_changes_cross_field);
    RUN(test_form_changes_float);
    RUN(test_form_changes_capped);
    RUN(test_form_changes_small_buffer);
    RUN(test_form_changes_count_consistent);
    RUN(test_form_changes_tiny_buffer_no_leading_space);
    RUN(test_form_unknown_listed);
    RUN(test_form_unknown_odd_counted);
    RUN(test_form_unknown_more);
    RUN(test_form_unknown_saturates);
    RUN(test_form_unknown_none);
    RUN(test_form_appkey_clear_without_lorawan);
    RUN(test_form_secret_first_then_fields);
    RUN(test_form_secret_roundtrip_empty);
    RUN(test_form_non_secret_dash_and_empty);
    RUN(test_form_secret_keys_exist);
    RUN(test_form_secret_changes_summary);
    // V2.8.27: character rules
    RUN(test_form_mqtt_prefix_charset);
    RUN(test_form_osm_box_charset);
    RUN(test_form_aqi_token_charset);
    RUN(test_form_charset_unchanged_value_resaved);
    RUN(test_lw_pa_offset);
    RUN(test_lw_mac_dev_status_pair);
    RUN(test_lw_mac_link_adr_fixed_plan);
    RUN(test_lw_mac_dynamic_plan_settings);
    RUN(test_lw_mac_time_duty_tx_param);
    RUN(test_lw_mac_unknown_incomplete_truncated);
    RUN(test_lw_mac_dynamic_cntl_answerless_mhz);
    RUN(test_rxobs_note_mac_frames);
    RUN(test_rxobs_dl_kind);
    RUN(test_rxobs_accepted_hit);

    printf("== ota_guard_logic (V2.8.20) ==\n");
    RUN(test_ota_guard_needs_confirm_states);
    RUN(test_ota_guard_probation_window_plus_120s);
    RUN(test_ota_guard_retry_spacing_60s);
    // V2.8.26: admin login lockout
    RUN(test_auth_lock_four_fails_no_lock);
    RUN(test_auth_lock_five_fails_lock_60s);
    RUN(test_auth_lock_backoff_steps_to_cap);
    RUN(test_auth_lock_success_resets_level);
    RUN(test_auth_lock_fails_reset_after_unlock);
    RUN(test_auth_lock_refused_counted);
    RUN(test_auth_lock_boot_continues_real_time);
    RUN(test_auth_lock_boot_after_expiry_stays_unlocked);
    RUN(test_auth_lock_boot_time_backwards_restarts);
    RUN(test_auth_lock_boot_power_on_clears);
    RUN(test_auth_lock_boot_garbage_cleared);
    RUN(test_auth_lock_boot_keeps_cap_state);
    RUN(test_auth_lock_remaining_peek);
    RUN(test_auth_lock_fmt_duration);
    printf("== syslog_frame (V2.8.42) ==\n");
    RUN(test_syslog_frame_golden_info);
    RUN(test_syslog_frame_golden_error);
    RUN(test_syslog_frame_golden_warn);
    RUN(test_syslog_frame_golden_debug_verbose);
    RUN(test_syslog_frame_golden_prefix_boot);
    RUN(test_syslog_frame_golden_nilvalue_ts);
    RUN(test_syslog_frame_golden_strips_crlf);
    RUN(test_syslog_frame_golden_empty_line_no_frame);
    RUN(test_syslog_frame_golden_clamped);
    printf("== applog_ring (V2.8.42) ==\n");
    RUN(test_ring_read_not_wrapped);
    RUN(test_ring_read_wrapped_copy_across_end);
    RUN(test_ring_read_from_equals_total);
    RUN(test_ring_read_overrun_skips_and_copies);
    RUN(test_ring_read_overrun_with_writer);
    RUN(test_ring_read_exact_ring_size);
    printf("== relp_proto (V2.8.42) ==\n");
    RUN(test_relp_frame_syslog);
    RUN(test_relp_frame_close_no_data);
    RUN(test_relp_frame_too_small_buf);
    RUN(test_relp_reader_one_rsp);
    RUN(test_relp_reader_two_in_one_read);
    RUN(test_relp_reader_split_across_reads);
    RUN(test_relp_reader_serverclose);
    RUN(test_relp_reader_non200);
    RUN(test_relp_reader_varying_text_after_200);
    RUN(test_relp_reader_rsp_no_data);
    RUN(test_relp_reader_over_max_reply);
    RUN(test_relp_reader_garbage);
    RUN(test_relp_reader_returns_open_data);
    RUN(test_relp_open_reply_ok);
    RUN(test_relp_open_reply_ok_missing_version);
    RUN(test_relp_open_reply_ok_missing_syslog);
    printf("== relp_batch (V2.8.42) ==\n");
    RUN(test_batch_three_lines);
    RUN(test_batch_partial_tail_left);
    RUN(test_batch_cap_64_lines);
    RUN(test_batch_cap_2048_bytes);
    RUN(test_batch_ends_before_line_that_does_not_fit);
    RUN(test_batch_64_short_lines_fit_out_max);
    RUN(test_batch_cut_when_full_without_newline);
    RUN(test_batch_incomplete_line_no_frames);
    RUN(test_batch_empty_line_counts_bytes);
    RUN(test_batch_only_empty_lines);
    RUN(test_batch_marker_first);
    RUN(test_batch_txnr_sequence);
    printf("== relp_session (V2.8.42) ==\n");
    RUN(test_relp_open_then_batch_confirmed);
    RUN(test_relp_resend_from_acked_after_error);
    RUN(test_relp_receipt_timeout_30s);
    RUN(test_relp_receipt_in_socket_beats_timeout);
    RUN(test_relp_open_reply_timeout_10s);
    RUN(test_relp_serverclose_counts_and_reconnects);
    RUN(test_relp_idle_poll_sees_serverclose);
    RUN(test_relp_idle_poll_sees_eof);
    RUN(test_relp_wrong_txnr_is_error);
    RUN(test_relp_non200_is_error);
    RUN(test_relp_short_write_is_error);
    RUN(test_relp_backoff_doubles_to_30s);
    RUN(test_relp_backoff_not_reset_without_confirmed_batch);
    RUN(test_relp_connected_logged_once_after_first_confirmed_batch);
    RUN(test_relp_lost_logged_once_per_outage);
    RUN(test_relp_after_overwrite_restarts_at_a_line_start);
    RUN(test_relp_after_overwrite_waits_for_the_line_end);
    RUN(test_relp_after_overwrite_skips_a_long_line_without_end);
    RUN(test_relp_marker_cleared_only_when_confirmed);
    RUN(test_relp_incomplete_line_goes_idle);
    RUN(test_relp_only_empty_lines_confirmed_without_send);
    RUN(test_relp_txnr_limit_reconnects);
    RUN(test_relp_drain_quiet_300ms);
    RUN(test_relp_drain_waits_for_late_line);
    RUN(test_relp_drain_no_receipt_10s);
    RUN(test_relp_drain_max_60s);
    RUN(test_relp_drain_interrupts_backoff_and_connects);
    RUN(test_relp_drain_no_session_connect_fails_done);
    RUN(test_relp_close_discards_until_eof);
    RUN(test_relp_drain_request_seen_while_waiting_for_receipts);
    RUN(test_relp_backlog_stat_moves_while_down);
    RUN(test_relp_serverclose_after_last_receipt_keeps_batch);
    RUN(test_relp_64_frames_receipts_over_several_reads);
    RUN(test_relp_cut_piece_without_frame_still_advances);
    RUN(test_relp_server_dropping_after_first_batch_logs_nothing);
    RUN(test_relp_backlog_while_down_capped_at_ring);
    RUN(test_relp_connected_reports_backlog_at_connect);
    RUN(test_relp_connection_drop_during_drain_delivers);
    RUN(test_relp_idle_serverclose_split_across_reads_counted);
    RUN(test_payload_full_matches_golden);
    RUN(test_payload_env_only_matches_golden);
    RUN(test_payload_counts_only_matches_golden);
    RUN(test_payload_slow_rate_has_dose);
    RUN(test_payload_sensorc_no_pressure);
    RUN(test_payload_sensorc_no_humidity);
    RUN(test_payload_luftdaten_no_pressure);
    RUN(test_payload_luftdaten_no_humidity);
    RUN(test_payload_madavi_no_humidity);
    RUN(test_payload_madavi_no_pressure);
    RUN(test_payload_thingspeak_missing);
    RUN(test_payload_single_value);
    RUN(test_payload_missing_is_valid_json);
    RUN(test_payload_small_buffer_is_safe);
    RUN(test_lw_port2_allowed_rule);

    printf("\n");
    if (g_ran == 0) {
        printf("NO TESTS MATCHED FILTER '%s'\n", g_filter ? g_filter : "");
        return 2;
    }
    if (g_failures == 0) {
        printf("ALL %d TESTS PASS\n", g_ran);
        return 0;
    }
    printf("%d OF %d TEST(S) FAILED\n", g_failures, g_ran);
    return 1;
}
