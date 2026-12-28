#include "config_form.h"

#include <stddef.h>          // offsetof (V2.8.26 secret table)
#include <stdio.h>
#include <string.h>

#include "util.h"            // safe_strcpy, url_decode, parse_long_strict, parse_float_strict
#include "lorawan_codec.h"   // lw_hex_decode — header-only, no radio dependency

// V2.8.10 (review 2.1 C3b): everything in this file used to live in
// config.c (defaults + the two schema helpers) and http_server.c::config_post()
// (parse loop + cross-field rules). It moved here unchanged apart from three
// mechanical substitutions, so the host tests can run it:
//   * `#if !HAL_HAS_X` force-offs  ->  `if (!caps->has_x)`
//   * the `#if HAL_HAS_LORAWAN` hex intercepts  ->  `caps->has_lorawan &&`
//   * reads of the saved config `s_cfg->`  ->  `prev->`
// There must be no `#if HAL_HAS_*` in this file: a board-dependent rule that
// is compiled out cannot be tested on the host.
//
// One consequence: the three LoRaWAN EUI/key checks below (lw_hex_decode from
// the header-only lorawan_codec.h, no radio code) are now compiled on every
// board and skipped at run time where caps->has_lorawan is false. Until
// V2.8.9 they were compiled only on the LoRaWAN board. The behaviour on other
// boards is unchanged: those keys still take the plain string copy.

// --- Compile-time defaults ---------------------------------------------------
//
// V2.4.1: all field defaults are declared INLINE in `config_fields.def`
// as the third (or fourth) argument of each X_* macro. Adding a new
// field's default = same line as the field declaration. The previous
// DEF_* macro tier (~50 #define lines) is gone — one source of truth.
//
// V2.8.10: moved here from config.c (it touches no NVS) so the host tests can
// build a "saved" config. config_load() in config.c still calls it first.

void config_defaults(config_t *cfg) {
    memset(cfg, 0, sizeof(*cfg));

    // Generated default assignments — see config_fields.def. String fields
    // use the bounded-copy safe_strcpy helper. Numeric / bool fields use
    // direct assign.
    #define X_STR(name, size, key, def)         \
        safe_strcpy(cfg->name, (def), (size));
    #define X_BOOL(name, key, def)              cfg->name = (def);
    #define X_U32(name, key, def, lo, hi)       cfg->name = (def);
    #define X_F32(name, key, def, lo, hi)       cfg->name = (def);
    #define X_U8(name, key, def, lo, hi)        cfg->name = (def);
    #include "config_fields.def"
    #undef X_STR
    #undef X_BOOL
    #undef X_U32
    #undef X_F32
    #undef X_U8
}

// --- Schema-generated POST helpers -------------------------------------------
//
// V2.4.1: the per-field POST dispatch is derived from the schema too. Moved
// here from config.c in V2.8.10 and made file-local: config_apply_form() is now
// their only caller.

/** @brief Pre-clear all bool fields in `next`.
 *
 *  Form submissions only include ticked checkboxes, so every bool must be set
 *  false before parsing and re-enabled on key match. Generated from the schema
 *  so adding a new bool needs no parallel edit here.
 */
static void config_post_preclear_bools(config_t *next) {
    // Form submissions only include ticked checkboxes — every bool must
    // be reset to false before parsing so unticked boxes apply.
    #define X_STR(name, size, key, def)         /* string — not pre-cleared */
    #define X_BOOL(name, key, def)              next->name = false;
    #define X_U32(name, key, def, lo, hi)       /* numeric — kept */
    #define X_F32(name, key, def, lo, hi)       /* numeric — kept */
    #define X_U8(name, key, def, lo, hi)        /* numeric — kept */
    #include "config_fields.def"
    #undef X_STR
    #undef X_BOOL
    #undef X_U32
    #undef X_F32
    #undef X_U8
}

/** @brief Try to apply one form field to `next`.
 *
 *  Returns true if `key` matched a known schema field (regardless of whether
 *  the value passed validation — out-of-range numerics keep their prior
 *  value). Returns false if `key` is unknown — the caller then checks for
 *  non-schema keys (e.g. `save`, `save_restart`) or ignores it.
 *
 *  V2.5.34: when the key matched but the numeric value was out of range (so
 *  the prior value was kept), `*out_rejected` is set true — lets the caller
 *  surface "field not saved" feedback instead of a silent no-op. Untouched on
 *  a clean apply or an unknown key. Pass NULL to ignore.
 *
 *  Specialised validators (e.g. OLED brightness step constraint) are applied
 *  by the caller BEFORE calling this — if the special handler consumed the
 *  key, don't call here.
 */
static bool config_post_apply_field(config_t *next, const char *key, const char *val,
                                    bool *out_rejected) {
    // Generated per-field dispatch. Each branch returns true when the
    // key matches, regardless of whether the value passed validation —
    // out-of-range numerics keep the prior field value. V2.5.34: a
    // matched-but-out-of-range numeric sets *out_rejected (if non-NULL)
    // so the caller can report the silent no-save instead of hiding it.
    // V2.8.5: numerics parse with parse_long_strict / parse_float_strict
    // (util.h). strtol(val, NULL, 10) turned "abc" into 0 and "12abc" into
    // 12 and stored them; a value that is not entirely a number is now
    // reported as rejected like an out-of-range one, prior value kept.
    #define X_STR(name, size, k, def)                            \
        if (strcmp(key, k) == 0) {                               \
            safe_strcpy(next->name, val, (size));                \
            return true;                                         \
        }
    #define X_BOOL(name, k, def)                                 \
        if (strcmp(key, k) == 0) {                               \
            next->name = true;                                   \
            return true;                                         \
        }
    #define X_U32(name, k, def, lo, hi)                          \
        if (strcmp(key, k) == 0) {                               \
            long _v = 0;                                         \
            if (parse_long_strict(val, &_v) &&                   \
                _v >= (long)(lo) && _v <= (long)(hi))            \
                next->name = (uint32_t)_v;                       \
            else if (out_rejected) *out_rejected = true;         \
            return true;                                         \
        }
    #define X_F32(name, k, def, lo, hi)                          \
        if (strcmp(key, k) == 0) {                               \
            float _v = 0.0f;                                     \
            if (parse_float_strict(val, &_v) &&                  \
                _v >= (lo) && _v <= (hi))                        \
                next->name = _v;                                 \
            else if (out_rejected) *out_rejected = true;         \
            return true;                                         \
        }
    #define X_U8(name, k, def, lo, hi)                           \
        if (strcmp(key, k) == 0) {                               \
            long _v = 0;                                         \
            if (parse_long_strict(val, &_v) &&                   \
                _v >= (long)(lo) && _v <= (long)(hi))            \
                next->name = (uint8_t)_v;                        \
            else if (out_rejected) *out_rejected = true;         \
            return true;                                         \
        }
    #include "config_fields.def"
    #undef X_STR
    #undef X_BOOL
    #undef X_U32
    #undef X_F32
    #undef X_U8

    return false;   // no schema field matched
}

// --- V2.8.26: secret fields ---------------------------------------------------
// One list drives the key table, the predicate and the change summary, so a
// key and its config_t member can never drift apart.
#define CONFIG_SECRET_FIELDS(X)               \
    X("wifi_pw",     wifi_password)           \
    X("ap_pw",       ap_password)             \
    X("lora_appkey", lorawan_appkey)          \
    X("rad_pw",      radmon_password)         \
    X("osm_tok",     osm_access_token)        \
    X("osm_st_tok",  osm_staging_token)       \
    X("ts_key",      thingspeak_api_key)      \
    X("ts_pm_key",   thingspeak_pm_api_key)   \
    X("ftp_pw",      ftp_password)            \
    X("mqtt_pw",     mqtt_password)           \
    X("aqi_tok",     aqi_token)

#define SECRET_KEY(key, member) key,
const char *const k_config_secret_keys[] = { CONFIG_SECRET_FIELDS(SECRET_KEY) };
#undef SECRET_KEY
const size_t k_config_secret_keys_n = sizeof(k_config_secret_keys) / sizeof(k_config_secret_keys[0]);

/** @brief Where a secret lives in config_t. */
typedef struct {
    const char *key;   ///< form key
    size_t      off;   ///< offsetof the member in config_t
    size_t      size;  ///< sizeof the member
} secret_field_t;

#define SECRET_ROW(key, member) { key, offsetof(config_t, member), sizeof(((config_t *)0)->member) },
static const secret_field_t k_secret_fields[] = { CONFIG_SECRET_FIELDS(SECRET_ROW) };
#undef SECRET_ROW

/** @brief Size of the config_t member behind a secret form key, 0 if none. */
static size_t secret_field_size(const char *key) {
    for (size_t i = 0; i < sizeof(k_secret_fields) / sizeof(k_secret_fields[0]); i++)
        if (strcmp(key, k_secret_fields[i].key) == 0) return k_secret_fields[i].size;
    return 0;
}

// --- V2.8.27: character rules ---------------------------------------------
// Explicit range compares, not <ctype.h>: isalnum() on a plain char is
// undefined for bytes >= 0x80, and UTF-8 text (e.g. an umlaut) does arrive.

/** @brief ASCII letter or digit. */
static bool ch_alnum(char c) {
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9');
}

/** @brief Allowed in an MQTT topic prefix: letters, digits, _ - . / */
static bool ch_topic(char c) {
    return ch_alnum(c) || c == '_' || c == '-' || c == '.' || c == '/';
}

/** @brief True if every character of `s` passes `ok`. */
static bool chars_all(const char *s, bool (*ok)(char)) {
    for (; *s; s++)
        if (!ok(*s)) return false;
    return true;
}

/** @brief True if `val` is acceptable for `key`; keys without a rule always pass. */
static bool charset_ok_for_key(const char *key, const char *val) {
    if (strcmp(key, "mqtt_pfx") == 0) return chars_all(val, ch_topic);
    if (strcmp(key, "osm_box") == 0 || strcmp(key, "osm_st_box") == 0 ||
        strcmp(key, "aqi_tok") == 0)
        return chars_all(val, ch_alnum);
    return true;
}

admin_pw_warning_t config_form_admin_pw_warning(const char *pw) {
    if (strcmp(pw, CFG_AP_PW_DEFAULT) == 0) return ADMIN_PW_DEFAULT;
    if (strlen(pw) < CFG_AP_PW_MIN) return ADMIN_PW_SHORT;
    return ADMIN_PW_OK;
}

bool config_form_lorawan_plan_changed(const config_t *prev, const config_t *next) {
    return prev->lorawan_region != next->lorawan_region ||
           prev->lorawan_subband != next->lorawan_subband;
}

bool config_form_is_secret_key(const char *key) {
    for (size_t i = 0; i < k_config_secret_keys_n; i++)
        if (strcmp(key, k_config_secret_keys[i]) == 0) return true;
    return false;
}

void config_form_secret_changes(const config_t *prev, const config_t *next,
                                char *out, size_t out_sz) {
    if (!out || out_sz == 0) return;
    out[0] = 0;
    int n = 0;
    // Two passes, same order as the list: first the changed, then the cleared ones.
    for (int pass = 0; pass < 2; pass++) {
        bool first = true;
        for (size_t i = 0; i < sizeof(k_secret_fields) / sizeof(k_secret_fields[0]); i++) {
            const secret_field_t *f = &k_secret_fields[i];
            const char *a = (const char *)prev + f->off;
            const char *b = (const char *)next + f->off;
            if (strncmp(a, b, f->size) == 0) continue;
            const bool cleared = (a[0] != 0 && b[0] == 0);
            if (cleared != (pass == 1)) continue;
            n = buf_append(out, out_sz, n, "%s%s%s",
                            first ? (n ? "; " : "") : ", ",
                            first ? (pass ? "cleared: " : "changed: ") : "",
                            f->key);
            first = false;
        }
    }
}

// --- V2.8.28: change summary + unknown field names ----------------------------

/** @brief Accumulates the change list: whole keys up to `limit`, then a count. */
typedef struct {
    char    *out;
    size_t   out_sz;
    int      n;       ///< chars written
    size_t   limit;   ///< max chars of the key list
    unsigned more;    ///< differing keys not written
} changes_acc_t;

/** @brief Add one differing key; secret keys are skipped here. */
static void changes_add(changes_acc_t *a, const char *key) {
    if (config_form_is_secret_key(key)) return;
    const size_t need = (a->n ? 2u : 0u) + strlen(key);
    // Checked BEFORE appending: buf_append clamps on overflow, so checking
    // afterwards would leave half a key in the text.
    if (a->more || (size_t)a->n + need > a->limit) {
        a->more++;
        return;
    }
    a->n = buf_append(a->out, a->out_sz, a->n, "%s%s", a->n ? ", " : "", key);
}

void config_form_changes(const config_t *prev, const config_t *next, char *out, size_t out_sz) {
    if (!out || out_sz == 0) return;
    out[0] = 0;
    // 24 chars stay free for " … (+N more)" (the ellipsis is 3 bytes in UTF-8).
    changes_acc_t a = { out, out_sz, 0,
                        out_sz > 24 ? out_sz - 24 : 0, 0 };
    if (a.limit > CONFIG_CHANGES_MAX) a.limit = CONFIG_CHANGES_MAX;

    // Generated compare — one line per schema field, so a new field is covered
    // without an edit here. safe_strcpy zero-fills string tails, so a bounded
    // strncmp compares exactly the stored text.
    #define X_STR(name, size, key, def)                                   \
        if (strncmp(prev->name, next->name, sizeof(prev->name)) != 0)     \
            changes_add(&a, key);
    #define X_BOOL(name, key, def)          if (prev->name != next->name) changes_add(&a, key);
    #define X_U32(name, key, def, lo, hi)   if (prev->name != next->name) changes_add(&a, key);
    #define X_F32(name, key, def, lo, hi)   if (prev->name != next->name) changes_add(&a, key);
    #define X_U8(name, key, def, lo, hi)    if (prev->name != next->name) changes_add(&a, key);
    #include "config_fields.def"
    #undef X_STR
    #undef X_BOOL
    #undef X_U32
    #undef X_F32
    #undef X_U8

    if (a.more)
        buf_append(out, out_sz, a.n, "%s\xE2\x80\xA6 (+%u more)", a.n ? " " : "", a.more);
}

/** @brief Count `*c` up by one, stopping at 255. */
static void sat_inc(uint8_t *c) {
    if (*c < 255u) (*c)++;
}

/** @brief Record a key nothing matched: list it if it passes the name rule. */
static void unknown_add(config_form_result_t *res, int *un, const char *key) {
    const size_t len = strlen(key);
    bool ok = (len >= 1 && len <= 24);
    for (size_t i = 0; ok && i < len; i++)
        ok = ch_alnum(key[i]) || key[i] == '_';
    if (!ok) {
        sat_inc(&res->unknown_odd);   // never echoed: it is text from outside
        return;
    }
    const size_t need = (*un ? 2u : 0u) + len;
    if ((size_t)*un + need >= sizeof(res->unknown)) {
        sat_inc(&res->unknown_more);
        return;
    }
    *un = buf_append(res->unknown, sizeof(res->unknown), *un, "%s%s", *un ? ", " : "", key);
}

uint8_t syslog_effective_proto(const config_t *cfg, const config_form_caps_t *caps) {
    return caps->has_syslog_relp ? cfg->syslog_proto : 0;
}

ap_auth_t ap_auth_effective(const config_t *cfg, const config_form_caps_t *caps) {
    if (strlen(cfg->ap_password) < CFG_AP_PW_MIN) return AP_AUTH_OPEN;
    if (!caps->has_ap_wpa3) return AP_AUTH_WPA2;
    return cfg->ap_auth <= AP_AUTH_WPA3 ? (ap_auth_t)cfg->ap_auth : AP_AUTH_WPA2_WPA3;
}

const char *ap_auth_name(ap_auth_t mode) {
    switch (mode) {
        case AP_AUTH_WPA2:      return "WPA2";
        case AP_AUTH_WPA2_WPA3: return "WPA2/WPA3";
        case AP_AUTH_WPA3:      return "WPA3 only";
        default:                return "open";
    }
}

void config_form_unknown_text(const config_form_result_t *res, char *out, size_t out_sz) {
    if (!out || out_sz == 0) return;
    out[0] = 0;
    int n = buf_append(out, out_sz, 0, "%s", res->unknown);
    if (res->unknown_odd)
        n = buf_append(out, out_sz, n, "%s(+%u with other characters)", n ? " " : "",
                        (unsigned)res->unknown_odd);
    if (res->unknown_more)
        buf_append(out, out_sz, n, "%s(+%u more)", n ? " " : "", (unsigned)res->unknown_more);
}

// --- Form parser + cross-field rules -----------------------------------------

void config_apply_form(config_t *next, const config_t *prev, char *body,
                       const config_form_caps_t *caps, config_form_result_t *res) {
    // V2.3.24: which submit button was clicked? "save_restart" key only
    // appears when the user clicked "Save and restart"; plain "save" appears
    // when they clicked "Save" (NVS persists, no reboot triggered). Default
    // is no-restart so a hand-crafted POST that omits both keys also stays
    // running.
    res->restart_requested = false;

    // V2.5.34: collect the form keys of fields that matched but whose value was
    // out of range (so the prior value was kept). Reported on the result page +
    // logged, instead of the prior silent no-save that made an out-of-range entry
    // (e.g. ftp_int > its max) look like nothing happened. Only known field keys
    // ever land here (set inside the schema dispatch), so the contents are a fixed
    // allowlist — safe to echo into the result HTML without escaping.
    char *rejected = res->rejected;
    const size_t rejected_sz = sizeof(res->rejected);
    rejected[0] = 0;
    int rej_n = 0;

    // V2.8.28: keys nothing matched — reported instead of ignored without a word.
    res->unknown[0]   = 0;
    res->unknown_odd  = 0;
    res->unknown_more = 0;
    int unk_n = 0;

    // Start from the current config (the caller's copy in `next`); pre-clear
    // every bool (forms only POST ticked checkboxes, so an absent key means
    // "unticked"). Schema-derived — see config_post_preclear_bools above.
    config_post_preclear_bools(next);

    char *p = body;
    while (*p) {
        char *eq = strchr(p, '=');
        if (!eq) break;
        *eq = 0;
        char *val = eq + 1;
        char *amp = strchr(val, '&');
        if (amp) *amp = 0;
        url_decode(val);

        // V2.3.30: oled_bright needs a STEP validator (0 or 10..100 step 10)
        // that's tighter than the schema's generic [0,100] envelope. Handle
        // it FIRST so the generic dispatch never sees this key.
        // V2.3.32: 0 (OFF) accepted — display_set_contrast interprets as
        // panel-dark (OLED 0xAE) / backlight-off (SerLCD).
        bool oor = false;   // matched a known field but value out of range/step
        const char *oor_why = "";   // V2.8.29: optional reason after the key in `rejected`

        // V2.8.26: secret fields. /config sends them back empty, so empty means
        // "keep the stored value"; exactly "-" clears one (the admin password
        // cannot be cleared). A clear is turned into an empty value and handed to
        // the normal branches below, which store "" (the AppKey branch treats ""
        // as "not configured"). Never a `continue`: the loop advances only at its
        // tail, and the rejected-key bookkeeping below must still run.
        bool skip = false;
        if (config_form_is_secret_key(p)) {
            if (val[0] == '\0') {
                skip = true;                                        // keep
            } else if (strcmp(val, CONFIG_SECRET_CLEAR) == 0) {
                if (strcmp(p, "ap_pw") == 0) {
                    oor  = true;                                    // cannot be cleared
                    skip = true;
                } else {
                    val[0] = '\0';                                  // clear
                }
            } else if (strcmp(p, "ap_pw") == 0 && strlen(val) < CFG_AP_PW_MIN) {
                // V2.8.29: the admin password is also the setup AP's WiFi key,
                // which needs at least 8 characters; a shorter one would run
                // the setup AP open. Old value kept, reason shown.
                oor     = true;
                oor_why = " (needs at least 8 characters)";
                skip    = true;
            } else if (strlen(val) >= secret_field_size(p)) {
                // Too long for its field: reject instead of storing a cut
                // value nobody knows (a cut admin password would lock the
                // owner out). Old value kept, key reported as not saved.
                oor  = true;
                skip = true;
            }
        }

        // V2.8.27: values that end up raw in MQTT topics / HA discovery JSON
        // (mqtt_pfx) or in URL paths (openSenseMap box IDs, aqi.eco token)
        // must not carry characters that break them. Runs after the secret
        // block on the possibly cleared value; empty is always allowed (so an
        // aqi_tok "-" still clears and "" still keeps).
        if (!skip && val[0] != '\0' && !charset_ok_for_key(p, val)) {
            oor  = true;
            skip = true;
        }

        if (skip) {
            // nothing to store
        }
        else if (strcmp(p, "oled_bright") == 0) {
            // V2.8.5: strict parse — "abc" used to read as 0, i.e. panel OFF.
            long v = -1;
            if (parse_long_strict(val, &v) &&
                (v == 0 || (v >= 10 && v <= 100 && (v % 10) == 0))) {
                next->oled_brightness_pct = (uint8_t)v;
            } else {
                oor = true;   // V2.5.34: out-of-step value kept prior — report it
            }
        }
        // V2.6.23 (T8): DevEUI/JoinEUI/AppKey need strict hex-length
        // validation the schema's plain X_STR copy doesn't do — same
        // "intercept before the generic dispatch" pattern as oled_bright
        // above. Empty is always accepted (clears the field back to
        // "not configured"); a non-empty value must decode as exactly
        // the required hex length via lw_hex_decode() or the whole POST
        // value is rejected (prior stored value kept, reported below).
        // V2.8.10: gated by caps->has_lorawan (was #if HAL_HAS_LORAWAN); on
        // other boards these keys fall through to the generic string copy.
        else if (caps->has_lorawan && strcmp(p, "lora_deveui") == 0) {
            uint8_t scratch[8];
            if (val[0] == '\0') {
                next->lorawan_deveui[0] = 0;
            } else if (lw_hex_decode(val, scratch, sizeof(scratch))) {
                safe_strcpy(next->lorawan_deveui, val, sizeof(next->lorawan_deveui));
            } else {
                oor = true;
            }
        }
        else if (caps->has_lorawan && strcmp(p, "lora_joineui") == 0) {
            uint8_t scratch[8];
            if (val[0] == '\0') {
                next->lorawan_joineui[0] = 0;
            } else if (lw_hex_decode(val, scratch, sizeof(scratch))) {
                safe_strcpy(next->lorawan_joineui, val, sizeof(next->lorawan_joineui));
            } else {
                oor = true;
            }
        }
        else if (caps->has_lorawan && strcmp(p, "lora_appkey") == 0) {
            uint8_t scratch[16];
            if (val[0] == '\0') {
                // V2.8.26: zero-fill, so no byte of the old key stays in RAM.
                safe_strcpy(next->lorawan_appkey, "", sizeof(next->lorawan_appkey));
            } else if (lw_hex_decode(val, scratch, sizeof(scratch))) {
                safe_strcpy(next->lorawan_appkey, val, sizeof(next->lorawan_appkey));
            } else {
                oor = true;
            }
        }
        // Generic schema dispatch. Returns true if `p` matched a known
        // field; out-of-range numerics keep prior value and set `oor`.
        else if (!config_post_apply_field(next, p, val, &oor)) {
            // Non-schema control keys.
            if (strcmp(p, "save_restart") == 0) res->restart_requested = true;
            // Plain "save" does nothing; any other key is unknown (V2.8.28:
            // reported, still not stored).
            else if (strcmp(p, "save") != 0) unknown_add(res, &unk_n, p);
        }

        // V2.5.34: accumulate any rejected field's key (comma-separated).
        if (oor) {
            rej_n = buf_append(rejected, rejected_sz, rej_n,
                                "%s%s%s", rej_n ? ", " : "", p, oor_why);
        }

        if (!amp) break;
        p = amp + 1;
    }

    // --- Cross-field invariants — applied after dispatch ----------------
    //
    // The ORDER below is the order config_post() always applied them in; the
    // tube-off and pcnt rules in particular must stay after the dispatch and
    // in this sequence.

    // 802.11b/g channels are always 20 MHz — HT40 only exists under 11n.
    // A disabled checkbox doesn't POST, so the form may send wifi_ht20=0
    // even while the UI showed it ticked; enforce the invariant here so
    // the stored state matches what the user saw.
    if (next->wifi_11bg_only) next->wifi_ht20_only = true;

    // External-antenna switch: silently force-disable on boards without the
    // hardware. Defence-in-depth — the UI already greys the checkbox, but a
    // hand-crafted POST could still set it.
    if (!caps->has_antenna_switch) next->use_external_antenna = false;

    // V2.5.19: same defence-in-depth for the I²C pin-out route — force-disable
    // on boards without the alternate pads (UI already greys it).
    if (!caps->has_i2c_pinout_switch) next->i2c_pinout = false;

    // V2.6.6: same defence-in-depth for the battery-attached checkbox —
    // force-disable on boards without the MAX17048 (UI already greys it).
    if (!caps->has_fuel_gauge) next->batt_present = false;

    // V2.8.10: same defence-in-depth for the Rev C carrier select — only the
    // Rev C socket boards have a second pulse-input pad, so everywhere else the
    // stored value stays at its V2 default whatever a hand-crafted POST says.
    // V2.8.11: a board built for one carrier (XIAO + Wio: V3 only) stores that
    // one instead, so the saved value never contradicts the hardware.
    if (!caps->has_carrier_rev_switch)
        next->revc_carrier = caps->carrier_rev_fixed ? caps->carrier_rev_fixed : 2;

    // V2.8.11: high-power mode drives the Heltec V4's GC1109 amplifier; on a LoRa
    // board without one (XIAO + Wio) it is greyed and forced off.
    if (!caps->has_lora_fem) next->lorawan_high_power = false;

    // V2.8.37: the LNA box is rendered only on a board with the front end, so
    // elsewhere it is never POSTed and the bool pre-clear above turned its
    // default (on) off at the first save, reported as "Changed: lora_lna".
    // Keep the stored value instead of forcing one: off here would claim "LNA
    // bypass", a choice nobody made on a board without that hardware. Nothing
    // reads it on such a board (lorawan.cpp's KCT8103L path, the boot config
    // dump and the page are all under HAL_HAS_LORA_FEM), so the kept value has
    // no effect.
    if (!caps->has_lora_fem) next->lorawan_lna = prev->lorawan_lna;

    // V2.8.42: RELP exists only where the board has it; elsewhere a hand-crafted
    // POST cannot store it (the select is not even rendered there).
    if (!caps->has_syslog_relp) next->syslog_proto = 0;

    // V2.8.44: the AP security select is not rendered on a board without WPA3
    // for the AP. Keep the stored value there: ap_auth_effective() ignores it,
    // and forcing WPA2 would report "Changed: ap_auth" at the first save, for a
    // setting that page does not show.
    if (!caps->has_ap_wpa3) next->ap_auth = prev->ap_auth;

    // V2.8.47: same for WiFi roaming, not rendered on a board without the
    // roaming app. The bool pre-clear above would otherwise turn a stored "on"
    // off at the first save.
    if (!caps->has_wifi_roaming) {
        next->wifi_roam_enable     = prev->wifi_roam_enable;
        next->wifi_roam_weak_dbm   = prev->wifi_roam_weak_dbm;
        next->wifi_roam_interval_s = prev->wifi_roam_interval_s;
        next->wifi_roam_min_gain_db = prev->wifi_roam_min_gain_db;
    }

    // ftp_ps_dis is greyed out (and force-unchecked) in the UI when the
    // global wifi_ps_dis is ticked, so the form won't POST it. Preserve the
    // previously saved value rather than clobbering it to false — that way
    // the user's preference survives a round-trip through "global PS off".
    if (next->wifi_ps_disabled) next->ftp_ps_disabled = prev->ftp_ps_disabled;

    // V2.5.4: the radiation-only upload targets (Radmon, GMCMap, ThingSpeak)
    // are meaningless without the Geiger tube. The UI greys + force-unchecks
    // them when "Enable Geiger tube" is off (syncTube()); enforce the same
    // invariant here so a hand-crafted POST can't enable them, and so the
    // stored config stays honest. Unlike ftp_ps_dis we do NOT preserve the
    // prior choice — "tube off" genuinely turns these off, not just hides them.
    if (!next->tube_enabled) {
        next->send_radmon = false;
        next->send_gmc = false;
        next->send_thingspeak = false;
        next->pcnt_filter = false;   // V2.5.16: width filter needs count pulses
        next->deadtime_guard = false; // V2.5.30: dead-time guard needs count pulses
        next->hv_blank        = false;   // V2.6.29: HV blanking needs count pulses
    }

    // V2.5.30: dead-time guard is mutually exclusive with pcnt_filter — the guard
    // runs in the GMC ISR but pcnt_filter makes the PCNT hardware path (which the
    // guard can't reach) authoritative for the uploaded count. pcnt_filter WINS;
    // mirror the UI's syncGuard() greying so a hand-crafted POST can't set both.
    // (V2.6.29: hv_blank deliberately NOT cleared here — it COMPOSES with
    // pcnt_filter via the subtract mode; see config_fields.def hv_blank.)
    if (next->pcnt_filter) {
        next->deadtime_guard = false;
    }

    // V2.8.5: MQTT TLS Mode B (custom CA) with an empty CA certificate is
    // refused. mqtt_init() will not connect with it (it used to fall back to
    // an UNVERIFIED connection), so storing it would only produce a node that
    // silently stops publishing. Keep the previous mode + CA and report the
    // field like an out-of-range value; Mode D remains the explicit way to
    // connect without verification.
    if (next->mqtt_tls_enable && next->mqtt_tls_mode == 1 &&
        next->mqtt_tls_ca[0] == '\0') {
        next->mqtt_tls_mode = prev->mqtt_tls_mode;
        safe_strcpy(next->mqtt_tls_ca, prev->mqtt_tls_ca,
                    sizeof(next->mqtt_tls_ca));
        // Last writer of `rejected`, so the returned length is not kept.
        (void)buf_append(rejected, rejected_sz, rej_n, "%s%s",
                          rej_n ? ", " : "",
                          "mqtt_tls_m (Mode B needs a CA certificate)");
    }
}
