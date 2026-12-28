/** @file
 *  @brief The sections of the /config page. See config_page.h.
 */
#include "config_page.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include "esp_log.h"
#include "config_form.h"   // secret placeholder texts, admin password warning
#include "hal.h"
#include "lorawan.h"       // lorawan_fem_kct8103l_detected()
#include "page_out.h"
#include "tube_types.h"
#include "version.h"

static const char *TAG = "config_page";

// Send buffer. Each full buffer is one HTTP chunk; no formatted piece of the
// page is longer than this (page_printf() would allocate for it).
#define CFG_PAGE_BUF_SIZE 2048

typedef void (*page_section_fn)(page_out_t *po, const config_page_ctx_t *c);

/** @brief Attribute of a ticked checkbox. */
static const char *checked(bool on) {
    return on ? "checked" : "";
}

/** @brief Attribute of the chosen <option>. */
static const char *selected(bool on) {
    return on ? " selected" : "";
}

/** @brief Placeholder text of a secret field (V2.8.26): says only whether a
 *         value is stored, never the value. */
static const char *secret_placeholder(const char *stored) {
    return (stored && stored[0]) ? CONFIG_SECRET_PLACEHOLDER_SET : CONFIG_SECRET_PLACEHOLDER_UNSET;
}

// ---- <option> lists built from tables ----

static void put_tube_options(page_out_t *po, const config_t *cfg) {
    for (uint32_t t = 0; t < TUBE_TYPE_COUNT; t++) {
        page_printf(po, "<option value=\"%lu\"%s>%s%s</option>", (unsigned long)t,
                    selected(cfg->tube_type == t), tube_type_name(t), tube_type_menu_suffix(t));
    }
}

/** OFF, then 10 % to 100 %. OFF (V2.3.32) turns the SerLCD backlight fully dark
 *  and powers the OLED panel down, see display_set_contrast(). */
static void put_brightness_options(page_out_t *po, const config_t *cfg) {
    page_printf(po, "<option value=\"0\"%s>OFF</option>", selected(cfg->oled_brightness_pct == 0));
    for (int v = 10; v <= 100; v += 10) {
        page_printf(po, "<option value=\"%d\"%s>%d%%</option>", v,
                    selected(cfg->oled_brightness_pct == v), v);
    }
}

#if HAL_HAS_LORAWAN
/** Names match lorawan.cpp's REGION_NAMES (lorawan_region_name()) 1:1. */
static void put_lora_region_options(page_out_t *po, const config_t *cfg) {
    static const char *const k_names[] = {"EU868", "US915", "AU915", "AS923",
                                          "IN865", "KR920", "EU433", "CN470"};
    for (unsigned r = 0; r < sizeof(k_names) / sizeof(k_names[0]); r++) {
        page_printf(po, "<option value=\"%u\"%s>%s</option>", r,
                    selected(cfg->lorawan_region == r), k_names[r]);
    }
}

/** V2.8.14: 0 = ADR (default), 1..6 = fixed DR0..DR5 (config_fields.def
 *  lorawan_dr; lorawan_sched.h decodes it). */
static void put_lora_dr_options(page_out_t *po, const config_t *cfg) {
    page_printf(po, "<option value=\"0\"%s>ADR &mdash; set by the network (recommended)</option>",
                selected(cfg->lorawan_dr == 0));
    for (unsigned d = 1; d <= 6; d++) {
        page_printf(po, "<option value=\"%u\"%s>Fixed DR%u</option>", d,
                    selected(cfg->lorawan_dr == d), d - 1);
    }
}
#endif

// ---- sections, in page order ----

static void sec_head(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    // V2.8.29: red banner while the admin password is the published default
    // or too short for a protected setup AP. Only a warning — nothing is refused.
    const admin_pw_warning_t pw_warn = config_form_admin_pw_warning(cfg->ap_password);
    const char *const pw_banner =
        pw_warn == ADMIN_PW_DEFAULT
            ? "<p class=\"warn\">The admin password is still the default password.</p>"
        : pw_warn == ADMIN_PW_SHORT
            ? "<p class=\"warn\">The admin password is shorter than 8 characters, "
              "so the setup WiFi is open.</p>"
            : "";
    page_puts(po, "<!doctype html><html><head><meta charset=\"utf-8\">"
              "<title>Config — MultiGeiger V2</title>");
    page_puts(po, "<style>body{font-family:system-ui;max-width:40em;margin:2em auto;padding:0 1em}"
              "label{display:block;margin-top:.8em}"
              "input[type=text],input[type=password],input[type=number]{width:100%;padding:.4em;box-sizing:border-box}"
              "input[type=submit]{padding:.6em 1.2em;margin-top:1.2em;font-size:1em}"
              ".chk{display:inline-block;margin-right:1em;margin-top:.4em}"
              // V2.5.7: indent each TX target's config fields under its enable checkbox.
              ".cfg{margin:.1em 0 .9em 1.7em;padding-left:.8em;border-left:2px solid #ccc}"
              ".cfg label{margin-top:.5em}"
              // V2.3.24: browsers' user-agent stylesheet shrinks <code> to ~85 % of
              // body text. Override so the chip-id / MAC values stay visually equal
              // to the surrounding label text — monospace is the distinguishing cue,
              // not size.
              "code{font-size:1em}"
              // V2.3.24: red asterisk class for "requires reboot" field markers.
              // Paired with two submit buttons (Save / Save and restart) so the
              // user picks the right one based on whether they touched any of the
              // marked fields.
              ".r{color:#c00;font-weight:bold}"
              // Stack the two submit buttons with a small gap; suppress the
              // .8em label-style top margin browsers apply when an input lives
              // inside a non-label parent.
              ".btns{margin-top:1.2em}.btns input{margin-right:.6em}"
              ".warn{background:#c00;color:#fff;padding:.6em;font-weight:bold}</style>");
    page_printf(po, "</head><body>%s<h1>Configuration</h1>",
                pw_banner);
    // V2.8.29: running firmware, compile-time literal like /update.
    page_puts(po, "<p><small style=\"color:#777\">Firmware " VERSION_STR "</small></p>");
    page_puts(po, "<p><span class=\"r\">*</span> requires reboot to take effect &mdash; "
              "use <b>Save and restart</b> at the bottom when changing these.</p>");
    page_puts(po, "<form method=\"post\" action=\"/config\">");
    page_puts(po, "<p><small>Secret fields: leave empty to keep, enter - to clear.</small></p>");
}

static void sec_network(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_puts(po, "<h3>Network</h3>");
    page_puts(po, "<label>WiFi SSID <span class=\"r\">*</span>"
              "<input type=\"text\" name=\"wifi_ssid\" value=\"");
    page_esc(po, cfg->wifi_ssid);
    page_puts(po, "\" maxlength=\"32\"></label>");
    page_printf(po, "<label>WiFi password <span class=\"r\">*</span>"
                "<input type=\"password\" name=\"wifi_pw\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label>",
                secret_placeholder(cfg->wifi_password));
    page_puts(po, "<label>DHCP hostname (visible in router) <span class=\"r\">*</span>"
              "<input type=\"text\" name=\"wifi_host\" value=\"");
    page_esc(po, cfg->wifi_hostname);
    page_puts(po, "\" maxlength=\"32\"></label>");
    page_puts(po, "<label>AP SSID (used in AP / fallback mode) <span class=\"r\">*</span>"
              "<input type=\"text\" name=\"ap_name\" value=\"");
    page_esc(po, cfg->ap_name);
    page_puts(po, "\" maxlength=\"32\"></label>");
    // V2.5.30: moved here (below AP SSID) from the old "Other" section.
    page_printf(po, "<label>Web admin and access point password"
                "<input type=\"password\" name=\"ap_pw\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" minlength=\"8\" maxlength=\"32\"></label>",
                secret_placeholder(cfg->ap_password));
#if HAL_HAS_AP_WPA3
    // V2.8.44: security mode of the setup AP (ap_auth_t). A corrupt stored value
    // shows WPA2/WPA3, the mode it really runs: with no option selected the
    // browser would show and save the first one, WPA2.
    page_printf(po, "<label>Access point security <span class=\"r\">*</span>"
                "<select name=\"ap_auth\">"
                "<option value=\"0\"%s>WPA2 (if a device cannot join with WPA2/WPA3)</option>"
                "<option value=\"1\"%s>WPA2/WPA3 (recommended)</option>"
                "<option value=\"2\"%s>WPA3 only</option>"
                "</select></label>",
                selected(cfg->ap_auth == AP_AUTH_WPA2),
                selected(cfg->ap_auth != AP_AUTH_WPA2 && cfg->ap_auth != AP_AUTH_WPA3),
                selected(cfg->ap_auth == AP_AUTH_WPA3));
    page_puts(po, "<p style=\"font-size:0.85em;color:#666;line-height:1.4\">WPA3 only: a device without WPA3 "
              "cannot join the setup access point. If the node also loses your WiFi, you then need a "
              "device with WPA3, or you must erase and flash the node again over USB.</p>");
#endif
    // V2.6.17: on dual-band chips (ESP32-C5 today) this checkbox only
    // restricts the 2.4GHz protocol set: 5GHz has no 802.11b/g to limit it
    // to, so apply_radio_limits_sta() (main.c) leaves 5GHz at its fullest
    // protocol set. Say so instead of implying a limit on every band.
#if CONFIG_SOC_WIFI_SUPPORT_5G
    const char *const note_11bg =
        " <small>(2.4GHz only &mdash; this board's 5GHz radio stays "
        "unrestricted)</small>";
#else
    const char *const note_11bg = "";
#endif
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"wifi_11bg\" "
                "id=\"wifi_11bg\" onchange=\"syncHt20()\" %s> Limit to 802.11b/g <span class=\"r\">*</span>"
                "%s</label></div>",
                checked(cfg->wifi_11bg_only), note_11bg);
    // V2.6.17: on CONFIG_SOC_WIFI_HE_SUPPORT chips apply_radio_limits_sta()
    // caps 2.4GHz at 20MHz whatever this checkbox says (IDF allows WIFI_BW40
    // only without 11AC/11AX in the protocol mask), confirmed live. Say so
    // instead of implying a choice.
#if CONFIG_SOC_WIFI_HE_SUPPORT
    const char *const note_ht20 =
        " <small>(no effect on this board &mdash; its 802.11ax radio runs "
        "at 20MHz in every mode)</small>";
#else
    const char *const note_ht20 = "";
#endif
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"wifi_ht20\" "
                "id=\"wifi_ht20\" %s> Limit to 20MHz <span class=\"r\">*</span>"
                "%s</label></div>",
                checked(cfg->wifi_ht20_only), note_ht20);
    page_puts(po, "<script>function syncHt20(){"
              "var bg=document.getElementById('wifi_11bg');"
              "var ht=document.getElementById('wifi_ht20');"
              "if(bg.checked){ht.checked=true;ht.disabled=true;}"
              "else{ht.disabled=false;}"
              "}syncHt20();</script>");
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"wifi_ps_dis\" "
                "id=\"wifi_ps_dis\" onchange=\"syncFtpPs()\" %s> "
                "Disable WiFi power save (always-on radio; may reduce mesh re-keying drops) "
                "<span class=\"r\">*</span></label></div>",
                checked(cfg->wifi_ps_disabled));
#if HAL_HAS_WIFI_ROAMING
    // V2.8.47: both searches of the ESP-IDF roaming app. The three values stay
    // editable with the box unticked: a greyed field is not POSTed.
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"roam_en\" "
                "id=\"roam_en\" %s> "
                "WiFi roaming: change to a stronger access point when the signal is weak "
                "<span class=\"r\">*</span></label></div>",
                checked(cfg->wifi_roam_enable));
    page_printf(po, "<div class=\"cfg\">"
                "<label>Weak signal limit in dBm, without the minus sign (50&ndash;90) <span class=\"r\">*</span>"
                "<input type=\"number\" name=\"roam_rssi\" min=\"50\" max=\"90\" value=\"%u\"></label>"
                "<label>Look every &hellip; seconds (60&ndash;250) <span class=\"r\">*</span>"
                "<input type=\"number\" name=\"roam_int\" min=\"60\" max=\"250\" value=\"%u\"></label>"
                "<label>Change only if stronger by &hellip; dB (5&ndash;20) <span class=\"r\">*</span>"
                "<input type=\"number\" name=\"roam_diff\" min=\"5\" max=\"20\" value=\"%u\"></label>",
                (unsigned)cfg->wifi_roam_weak_dbm, (unsigned)cfg->wifi_roam_interval_s,
                (unsigned)cfg->wifi_roam_min_gain_db);
    page_puts(po, "<p style=\"font-size:0.85em;color:#666;line-height:1.4\">For networks with several access "
              "points of the same name (mesh). The node searches when its signal becomes weak, and again at "
              "the interval while it stays weak. The dB value is for the search at the interval; when the "
              "signal drops below the limit, any stronger access point is taken. Each search takes a few "
              "seconds. Turn this off if there is only one access point; the node still reconnects after a "
              "lost connection.</p></div>");
#endif
#if HAL_HAS_ANTENNA_SWITCH
    const char *const ant_dis = "";
    const char *const ant_chk = checked(cfg->use_external_antenna);
    const char *const ant_note = "";
#else
    const char *const ant_dis = "disabled";
    const char *const ant_chk = "";
    const char *const ant_note = " <small>(not available on this board)</small>";
#endif
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"wifi_ext_a\" "
                "id=\"wifi_ext_a\" %s %s> Use External Antenna Port <span class=\"r\">*</span>"
                "%s</label></div>",
                ant_dis, ant_chk, ant_note);
#if HAL_HAS_HTTPS
    // V2.8.0 (design D13): per-node opt-in, default off. Only
    // rendered on HAL_HAS_HTTPS boards — on the others there is
    // no TLS server to enable, so the field stays out of the form
    // (and out of the POST parser) entirely.
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"https_en\" "
                "id=\"https_en\" %s> "
                "Serve the web UI over HTTPS (port 443; applies after reboot) "
                "<span class=\"r\">*</span> "
                "<small>Generates a per-device certificate on first use; the browser "
                "warns once &mdash; see /cert.pem on the status page. Port 80 keeps "
                "/log and /api/env plain and redirects the rest.</small></label></div>",
                checked(cfg->https_enable));
#endif
    page_puts(po, "<p>Chip ID (auto-derived from MAC): <code>");
    page_esc(po, c->chip_id);
    page_printf(po, "</code><br>"
                "MAC: <code>%s</code></p>",
                c->mac_str);
}

static void sec_hardware(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_puts(po, "<h3>Hardware</h3>");
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"tube_en\" "
                "id=\"tube_en\" onchange=\"syncTube()\" %s> "
                "Enable Geiger tube (HV pump, pulse counter, radiation uploads). "
                "Uncheck for non-Geiger deployments &mdash; disables HV/ISR/gptimer at boot "
                "and skips Madavi geiger POST, sensor.community X-PIN 19, and Radmon. "
                "<span class=\"r\">*</span></label></div>",
                checked(cfg->tube_enabled));
    // V2.6.1: tube type — picks the cps→µSv/h dose conversion factor (the only
    // tube-dependent term; CPM is unchanged). Live-applied (no `*`): dose is
    // recomputed each cycle from the saved tube_type.
    page_puts(po, "<label>Geiger tube type "
              "<select name=\"tube_type\" id=\"tube_type\">");
    put_tube_options(po, cfg);
    page_puts(po, "</select> <small>(sets the CPM&rarr;&micro;Sv/h factor; CPM unaffected; "
              "live on Save)</small></label>");
    // V2.5.16: PCNT pulse-width filter — indented under the tube enable like
    // the TX sub-options, and tube-gated via syncTube() (greyed when the
    // tube is off; it can't run without count pulses).
    page_puts(po, "<div class=\"cfg\">");
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"pcnt_filt\" "
                "id=\"pcnt_filt\" onchange=\"syncGuard()\" %s> ",
                checked(cfg->pcnt_filter));
    page_puts(po, "PCNT pulse-width filter &mdash; drops count-line pulses narrower than the "
              "width below (removes the ESP32-S3 narrow-pulse over-count). When ON it "
              "<b>changes the counted CPM</b> (dose/uploads use the filtered count); the log "
              "still shows the full <code>DIAG</code>/<code>PCNT</code> data and a "
              "<code>FILTER:</code> line with the pre-filter CPM. "
              "<b>This REPLACES the always-on 190&micro;s dead-time gate</b> as the "
              "protection on the published count &mdash; it is not an extra layer. The "
              "gate rejects an edge for arriving too soon; this rejects it for being too "
              "narrow. Which one your board needs depends on its phantom population: on "
              "the ESP32-S3 the narrow pulses pass the gate, so this filter genuinely "
              "lowers CPM, while on a board whose phantoms are narrow <i>and</i> "
              "close-spaced the gate already caught them and this changes nothing. "
              "Check <code>removed</code> on the <code>FILTER:</code> line to tell which "
              "you have &mdash; a steady 0 means it removed nothing the gate had not "
              "already rejected. Applies on Save (no restart needed).</label></div>");
    page_printf(po, "<label>Filter width (ns, 250&ndash;12000; ~4000 = 4&micro;s) "
                "<input type=\"text\" inputmode=\"numeric\" name=\"pcnt_filt_w\" "
                "id=\"pcnt_filt_w\" value=\"%lu\"> <span class=\"r\">*</span></label>",
                (unsigned long)cfg->pcnt_filter_width_ns);
    // V2.5.30: dead-time guard — checkbox + window, indented under the tube
    // enable alongside the PCNT filter. MUTUALLY EXCLUSIVE with PCNT: syncGuard()
    // greys+unticks this when PCNT is on (pcnt_filter wins — it makes the PCNT
    // hardware path authoritative, bypassing the ISR guard). Live-applied (no
    // `*`). Time-domain twin of the width filter: collapses 1-5ms re-triggers.
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"dt_guard\" "
                "id=\"dt_guard\" %s> ",
                checked(cfg->deadtime_guard));
    page_puts(po, "Dead-time guard &mdash; collapses 1-5ms re-trigger trains to one count "
              "(time domain; reaches what the width filter can't). <b>Costly: at the "
              "default 3000&micro;s window and background rates (~90 CPM), chance "
              "coincidence alone discards roughly 4.5 genuine counts per 1000, and "
              "proportionally more as the count rate rises. Its target population was "
              "not found on either board tested 2026-08-29 &mdash; leave OFF unless "
              "characterising.</b> <b>Mutually "
              "exclusive with the PCNT width filter above</b> &mdash; if PCNT is on it "
              "takes the count and this is forced off. <b>Cannot reach anything under "
              "190&micro;s</b>: the window floor is 200&micro;s, and edges inside the "
              "dead-time gate are already rejected by it, so they never reach this guard. "
              "If you are chasing the 50-190&micro;s band on the <code>DIAG</code> line, "
              "this is not the control &mdash; that band is a count-node RC recovery "
              "artifact and the gate already excludes it.</label></div>");
    page_printf(po, "<label>Guard window (&micro;s, 200&ndash;20000; ~3000 typical) "
                "<input type=\"text\" inputmode=\"numeric\" name=\"dt_guard_us\" "
                "id=\"dt_guard_us\" value=\"%lu\"></label>",
                (unsigned long)cfg->deadtime_guard_us);
    // V2.6.29: HV blanking window — checkbox + window under the dead-time
    // guard (user request). Live-applied like the guard, but unlike the guard
    // it COMPOSES with the PCNT width filter: subtract mode (V2.6.31: do_tx_cycle
    // / history.c subtract only the wide-blanked share, pcnt_blank_wide), so
    // only syncTube() gates these controls. Phantom-pulse suppression for the
    // Rev B/C PCB coupling defect: one phantom count per HV charge pulse, ~10µs
    // after FET turn-off — see config_fields.def for the full story + the
    // archive-step warning. V2.7.4: the V2.6.31 "hv_blank pre-arms the comb"
    // side effect is GONE, and with it the cold-start/pre-armed asymmetry —
    // the comb is up on every tube-enabled node, so a pcnt_filter tick is
    // ALWAYS live on Save and that box no longer carries a `*` marker. This
    // box has never needed one (ISR volatile).
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"hv_blank\" "
                "id=\"hv_blank\" %s> ",
                checked(cfg->hv_blank));
    page_puts(po, "HV blanking window &mdash; ignores count edges for the window below after "
              "each HV charge pulse. Removes the Rev B/C PCB phantom count (one per HV "
              "pulse, ~10&micro;s after FET turn-off). <b>Only Rev B/C carrier layouts "
              "have this defect</b> &mdash; on a Rev A or Rev B V2 board it catches "
              "nothing and is a no-op. <b>Check before enabling:</b> with this box OFF, "
              "compare <code>hv_coincident</code> and <code>hv_pulses</code> on the "
              "<code>DIAG</code>/<code>CYCLE</code> lines. Tracking ~1:1 means your board "
              "is affected; ~0.3% of counts is the chance-coincidence floor and means it "
              "is not. <b>Do this first</b> &mdash; once blanking is on, blanked edges "
              "skip the coincidence tally and <code>hv_coincident</code> falls to that "
              "same ~0.3% floor whether or not you had the defect, so an affected node "
              "becomes indistinguishable from a clean one. On an affected node it "
              "<b>steps CPM down by the phantom share (~6-9%)</b> &mdash; "
              "deliberate archive decision. Suppressed counts are logged as "
              "<code>hv_blanked</code>. Safe to combine with the PCNT width filter on any "
              "board: only the phantoms still inside the filtered count are subtracted "
              "(width-aware since V2.6.31 &mdash; phantom width varies with tube "
              "temperature). Also composes with the dead-time guard. The PCNT "
              "width-comb diagnostic no longer depends on this box &mdash; since "
              "V2.7.4 the <code>PCNT</code> width line is logged on every "
              "tube-enabled node regardless of these settings.</label></div>");
    page_printf(po, "<label>Blanking window (&micro;s, 5&ndash;1000; ~30 typical &mdash; covers "
                "the 3-16&micro;s observed phantom delay with margin) "
                "<input type=\"text\" inputmode=\"numeric\" name=\"hv_blank_us\" "
                "id=\"hv_blank_us\" value=\"%lu\"></label></div>",
                (unsigned long)cfg->hv_blank_us);
    // V2.5.19: I²C pin-out route toggle. Board-gated like the antenna switch
    // (greyed + force-off on boards without HAL_HAS_I2C_PINOUT_SWITCH).
#if HAL_HAS_I2C_PINOUT_SWITCH
    const char *const i2c_dis = "";
    const char *const i2c_chk = checked(cfg->i2c_pinout);
    const char *const i2c_note = "";
#else
    const char *const i2c_dis = "disabled";
    const char *const i2c_chk = "";
    const char *const i2c_note = " <small>(not available on this board)</small>";
#endif
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"i2c_pinout\" "
                "id=\"i2c_pinout\" %s %s> Route I&sup2;C to the pin-out pads "
                "(QT Py: SDA/SCL pads IO4/IO33 instead of the STEMMA QT connector) "
                "<span class=\"r\">*</span>%s</label></div>",
                i2c_dis, i2c_chk, i2c_note);
    // V2.8.10: Rev C carrier revision — which socket pad carries the Geiger
    // pulse. Board-gated like i2c_pinout above (greyed on boards without
    // HAL_HAS_CARRIER_REV_SWITCH; config_apply_form forces 2 there, or the
    // HAL_REVC_CARRIER_FIXED value on a one-carrier board, V2.8.11).
#if HAL_HAS_CARRIER_REV_SWITCH
    const char *const revc_dis = "";
    const char *const revc_v2 = selected(cfg->revc_carrier == 2);
    const char *const revc_v3 = selected(cfg->revc_carrier == 3);
    const char *const revc_note =
        " <small>Must match the carrier the module sits in. After changing "
        "it, check the <code>tube setup: GMC pin</code> line in /log.</small>";
#elif defined(HAL_REVC_CARRIER_FIXED)
    const char *const revc_dis = "disabled";
    const char *const revc_v2 = selected(HAL_REVC_CARRIER_FIXED == 2);
    const char *const revc_v3 = selected(HAL_REVC_CARRIER_FIXED == 3);
    const char *const revc_note = " <small>(fixed: this board needs the matching Rev C carrier)</small>";
#else
    const char *const revc_dis = "disabled";
    const char *const revc_v2 = " selected";   // V2, the only value this board can store
    const char *const revc_v3 = "";
    const char *const revc_note = " <small>(not available on this board)</small>";
#endif
    page_printf(po, "<label>Rev C carrier <span class=\"r\">*</span>"
                "<select name=\"revc_carrier\" %s>"
                "<option value=\"2\"%s>V2 &mdash; Geiger pulse on the SCK pad</option>"
                "<option value=\"3\"%s>V3 &mdash; Geiger pulse on the RX pad (frees SCK/MISO/MOSI, "
                "e.g. for the Wio-SX1262 LoRa board)</option>"
                "</select>%s</label>",
                revc_dis, revc_v2, revc_v3, revc_note);
    // V2.6.6: battery-attached toggle. Board-gated like the antenna switch
    // and i2c_pinout above (greyed + force-off on boards without
    // HAL_HAS_FUEL_GAUGE). No asterisk — live-apply, no reboot needed.
#if HAL_HAS_FUEL_GAUGE
    const char *const batt_dis = "";
    const char *const batt_chk = checked(cfg->batt_present);
    const char *const batt_note = "";
#else
    const char *const batt_dis = "disabled";
    const char *const batt_chk = "";
    const char *const batt_note = " <small>(not available on this board)</small>";
#endif
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"batt_present\" "
                "id=\"batt_present\" %s %s> Battery attached (MAX17048 fuel gauge) "
                "&mdash; shows battery voltage/charge/rate on this page, MQTT, and HA "
                "Discovery. Can't be auto-detected: USB power alone makes the chip read "
                "a plausible battery-shaped voltage even with none attached.%s</label></div>",
                batt_dis, batt_chk, batt_note);
    // Heap-guard floor + confirm cycles. Positioned just above the
    // keep-AP-on toggle (user request, 2026-07-18). No asterisk — read
    // live each TX cycle by tx_heap_guard() (V2.5.18), so it applies on
    // plain Save (no reboot). V2.5.33: confirm window configurable.
    page_printf(po, "<label>Heap-guard auto-reboot floor (KB, 0 = off)"
                "<input type=\"text\" inputmode=\"numeric\" name=\"heap_guard\" value=\"%lu\"></label>",
                (unsigned long)cfg->heap_guard_floor_kb);
    page_printf(po, "<label>Heap-guard confirm cycles"
                "<input type=\"text\" inputmode=\"numeric\" name=\"hg_confirm\" value=\"%lu\"></label>",
                (unsigned long)cfg->heap_guard_confirm_cycles);
    // V2.6.23: keep-AP-on checkbox generalized off standalone-SD (was a
    // sub-toggle of sd_stand, HAL_HAS_SD_CARD-gated, greyed/cleared by
    // the syncSdAp() script). main.c now honors s_standalone_ap_on_latched
    // in ALL modes (see the latch's declaration comment in main.c), so
    // this renders unconditionally on every board and no longer has any
    // JS coupling to sd_stand.
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"sd_ap_on\" "
                "id=\"sd_ap_on\" %s> Keep config AP on permanently (no STA WiFi "
                "&mdash; node stays reachable at 192.168.4.1) "
                "<span class=\"r\">*</span></label></div>",
                checked(cfg->standalone_ap_on));
}

#if HAL_HAS_SD_CARD
static void sec_standalone(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    // V2.6.19: standalone SD-logging block (2026-07-15 design spec §2).
    page_puts(po, "<h3>Standalone mode</h3>");
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"sd_stand\" "
                "id=\"sd_stand\" %s> Standalone mode (SD logging, "
                "radio off). After the boot AP window the radio turns off and every TX "
                "cycle appends one CSV row of all attached sensor readings to the microSD "
                "card. Requires a FAT32 card and a GPS receiver (clock source &mdash; "
                "logging starts at first fix). <span class=\"r\">*</span></label></div>",
                checked(cfg->standalone_sd));
}
#endif

#if HAL_HAS_LORAWAN
static void sec_lorawan(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    // V2.6.23 (T8): LoRaWAN /config section — HAL_HAS_LORAWAN boards
    // only. All fields are reboot-required: the worker task (lorawan_setup())
    // reads config_t once at boot, so a plain Save persists to NVS but the
    // already-running worker keeps its latched values until restart — same
    // "starred" convention as the other reboot-required fields above.
    page_puts(po, "<h3>LoRaWAN (TTN)</h3>");
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"lora_en\" "
                "id=\"lora_en\" %s> Enable LoRaWAN uplinks (SX1262, OTAA join) "
                "<span class=\"r\">*</span></label></div>",
                checked(cfg->lorawan_enabled));
    page_puts(po, "<label>Region <span class=\"r\">*</span>"
              "<select name=\"lora_region\">");
    put_lora_region_options(po, cfg);
    page_puts(po, "</select></label>");
    page_printf(po, "<label>Sub-band (US915/AU915/CN470 only; 0 = all channels; TTN typically "
                "uses a single sub-band) <span class=\"r\">*</span>"
                "<input type=\"text\" inputmode=\"numeric\" name=\"lora_subband\" "
                "value=\"%u\" min=\"0\" max=\"8\"></label>",
                (unsigned)cfg->lorawan_subband);
    // V2.8.14: ADR or a fixed uplink data rate.
    page_puts(po, "<label>Uplink data rate <span class=\"r\">*</span>"
              "<select name=\"lora_dr\">");
    put_lora_dr_options(po, cfg);
    page_puts(po, "</select>"
              "<small>Fixed DR only for a stationary node with a known link: the network "
              "then no longer adapts it, and a rate that is too fast is not heard. The "
              "upload interval follows the data rate's spreading factor either way. A DR "
              "the region can't use falls back to ADR.</small></label>");
    page_puts(po, "<label>DevEUI (16 hex chars) <span class=\"r\">*</span>"
              "<input type=\"text\" name=\"lora_deveui\" value=\"");
    page_esc(po, cfg->lorawan_deveui);
    page_puts(po, "\" maxlength=\"16\" "
              "pattern=\"[0-9a-fA-F]{16}\" style=\"font-family:monospace\" "
              "placeholder=\"as shown in TTN console\"></label>");
    page_puts(po, "<label>JoinEUI (16 hex chars) <span class=\"r\">*</span>"
              "<input type=\"text\" name=\"lora_joineui\" value=\"");
    page_esc(po, cfg->lorawan_joineui);
    page_puts(po, "\" maxlength=\"16\" "
              "pattern=\"[0-9a-fA-F]{16}\" style=\"font-family:monospace\" "
              "placeholder=\"as shown in TTN console\"></label>");
    page_printf(po, "<label>AppKey (32 hex chars) <span class=\"r\">*</span>"
                "<input type=\"password\" name=\"lora_appkey\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"32\" "
                "pattern=\"[0-9a-fA-F]{32}|-\"></label>",
                secret_placeholder(cfg->lorawan_appkey));
    // V2.6.34: the "Drive FEM enable (GPIO2)" checkbox is gone —
    // the GC1109 front end is required for LoRa RX, so lorawan.cpp
    // now always enables it. High power stays a choice: the PA
    // costs current and adds power only where the band allows more
    // than 22 dBm (V2.8.22: its gain is subtracted, so the band's
    // EIRP limit holds either way; GPIO46 is free on the V1.10
    // mainboard). V2.8.11: on a board without the front end
    // (HAL_HAS_LORA_FEM 0) it is greyed and forced off.
#if HAL_HAS_LORA_FEM
    // V2.8.19: on a Heltec V4.3 (KCT8103L detected at boot) GPIO46
    // drives nothing and the PA is always used in TX, so the box
    // is greyed there (and, being disabled, saved as off).
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"lora_hp\" %s%s> "
                "High-power mode: V4.2 amplifier (GPIO46) <span class=\"r\">*</span> %s</label></div>",
                checked(cfg->lorawan_high_power),
                lorawan_fem_kct8103l_detected() ? " disabled" : "",
                lorawan_fem_kct8103l_detected()
                    ? "<small>(no effect on a Heltec V4.3: it always transmits through its PA)</small>"
                    : "<small>Power stays within your region's limit (EU868 16 dBm, AU915 30 dBm "
                      "EIRP); gains only where that exceeds 22 dBm. Takes effect after a restart.</small>");
    // V2.8.19: KCT8103L receive LNA. Never greyed: a disabled box
    // is not POSTed, which would flip the default (on) to off on
    // every save of a V4.2 node.
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"lora_lna\" %s> "
                "Receive through the LNA (Heltec V4.3 only) <span class=\"r\">*</span> "
                "<small>Untick near strong transmitters (LNA bypass). Takes effect "
                "after a restart.</small></label></div>",
                checked(cfg->lorawan_lna));
#else
    // V2.8.11: bare SX1262 (XIAO + Wio) — greyed like the other
    // hardware-gated options; config_apply_form() forces it off.
    page_puts(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"lora_hp\"  "
              "disabled> High-power mode "
              "<small>(no power amplifier on this board)</small></label></div>");
#endif
    page_puts(po, "<p style=\"font-size:0.85em;color:#666;line-height:1.4\">With LoRaWAN "
              "enabled, the 'Sensor data upload interval' is not used: every upload "
              "(LoRaWAN, WiFi targets, MQTT) follows the LoRaWAN schedule, set by the "
              "data rate's spreading factor (SF7 4 min ... SF12 30 min; up to SF10 the "
              "counts frame stays within TTN's Fair Use Policy). Without a Geiger tube no counts frame is "
              "sent; with tube and environment sensor, the environment frame goes out "
              "at most once an hour.</p>");
}
#endif

static void tx_madavi(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_mad\" %s> Madavi</label></div>",
                checked(cfg->send_madavi));
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"mad_https\" %s> HTTPS</label></div><br>",
                checked(cfg->madavi_https));
}

static void tx_sensor_community(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_sc\" %s> sensor.community</label></div>",
                checked(cfg->send_sensorc));
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"sc_https\" %s> HTTPS</label></div>",
                checked(cfg->sensorc_https));
    page_puts(po, "<div class=\"cfg\">");
    page_printf(po, "<label>Station altitude (m above sea level)"
                "<input type=\"text\" inputmode=\"decimal\" name=\"alt_m\" value=\"%.1f\"></label>",
                (double)cfg->station_altitude_m);
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_sl\" %s> "
                "Send pressure-at-sealevel</label></div></div>",
                checked(cfg->send_sealevel_pressure));
}

static void tx_radmon(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_rad\" id=\"send_rad\" %s> "
                "Radmon &mdash; radiation-only</label></div>",
                checked(cfg->send_radmon));
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"rad_https\" %s> HTTPS</label></div>",
                checked(cfg->radmon_https));
    page_puts(po, "<div class=\"cfg\">");
    page_puts(po, "<label>Radmon user<input type=\"text\" name=\"rad_user\" value=\"");
    page_esc(po, cfg->radmon_user);
    page_puts(po, "\" maxlength=\"32\"></label>");
    page_printf(po, "<label>Radmon password<input type=\"password\" name=\"rad_pw\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label></div>",
                secret_placeholder(cfg->radmon_password));
}

static void tx_opensensemap(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_osm\" %s> "
                "openSenseMap (HTTPS only)</label></div>",
                checked(cfg->send_osm));
    page_puts(po, "<div class=\"cfg\">");
    page_puts(po, "<label>Box ID (24-char MongoDB ObjectId &mdash; per-device on opensensemap.org)"
              "<input type=\"text\" name=\"osm_box\" value=\"");
    page_esc(po, cfg->osm_box_id);
    page_puts(po, "\" maxlength=\"25\"></label>");
    page_printf(po, "<label>Access Token (optional &mdash; only if your box has authentication enabled)"
                "<input type=\"password\" name=\"osm_tok\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label></div>",
                secret_placeholder(cfg->osm_access_token));
}

static void tx_opensensemap_staging(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_osm_st\" %s> "
                "openSenseMap STAGING (HTTPS only)</label></div>",
                checked(cfg->send_osm_staging));
    page_puts(po, "<div class=\"cfg\">");
    page_puts(po, "<label>Staging Box ID (beta &mdash; per-device on staging.opensensemap.org)"
              "<input type=\"text\" name=\"osm_st_box\" value=\"");
    page_esc(po, cfg->osm_staging_box_id);
    page_puts(po, "\" maxlength=\"25\"></label>");
    page_printf(po, "<label>Staging Access Token (optional)"
                "<input type=\"password\" name=\"osm_st_tok\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label></div>",
                secret_placeholder(cfg->osm_staging_token));
}

static void tx_aqi_eco(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_aqi\" %s> "
                "aqi.eco (HTTPS only)</label></div>",
                checked(cfg->send_aqi));
    page_puts(po, "<div class=\"cfg\">");
    page_printf(po, "<label>aqi.eco token"
                "<input type=\"password\" name=\"aqi_tok\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label></div>",
                secret_placeholder(cfg->aqi_token));
}

static void tx_gmcmap(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_gmc\" id=\"send_gmc\" %s> "
                "GMCMap (gmcmap.com, HTTP only) &mdash; radiation-only</label></div>",
                checked(cfg->send_gmc));
    page_puts(po, "<div class=\"cfg\">");
    page_puts(po, "<label>Account ID"
              "<input type=\"text\" name=\"gmc_aid\" value=\"");
    page_esc(po, cfg->gmc_account_id);
    page_puts(po, "\" maxlength=\"32\"></label>");
    page_puts(po, "<label>Geiger Counter ID"
              "<input type=\"text\" name=\"gmc_gid\" value=\"");
    page_esc(po, cfg->gmc_geiger_id);
    page_puts(po, "\" maxlength=\"32\"></label></div>");
}

static void tx_thingspeak(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_ts\" id=\"send_ts\" %s> "
                "ThingSpeak &mdash; radiation-only</label></div>",
                checked(cfg->send_thingspeak));
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"ts_https\" %s> HTTPS</label></div>",
                checked(cfg->thingspeak_https));
    page_puts(po, "<div class=\"cfg\">");
    page_printf(po, "<label>Channel Write API Key"
                "<input type=\"password\" name=\"ts_key\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label></div>",
                secret_placeholder(cfg->thingspeak_api_key));
}

static void tx_thingspeak_pm(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    // V2.5.4: ThingSpeak (Particulate Matter) — independent channel for the
    // SPS30 dust node. field1-4=PM1.0/2.5/4.0/10, 5-7=T/H/P, 8=typ. size.
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"send_ts_pm\" %s> "
                "ThingSpeak (Particulate Matter) &mdash; SPS30 dust node (separate channel)</label></div>",
                checked(cfg->send_thingspeak_pm));
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"ts_pm_https\" %s> HTTPS</label></div>",
                checked(cfg->thingspeak_pm_https));
    page_puts(po, "<div class=\"cfg\">");
    page_printf(po, "<label>Channel Write API Key"
                "<input type=\"password\" name=\"ts_pm_key\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label></div>",
                secret_placeholder(cfg->thingspeak_pm_api_key));
}

static const page_section_fn k_tx_targets[] = {
    tx_madavi,
    tx_sensor_community,
    tx_radmon,
    tx_opensensemap,
    tx_opensensemap_staging,
    tx_aqi_eco,
    tx_gmcmap,
    tx_thingspeak,
    tx_thingspeak_pm,
};

static void sec_tx_targets(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    // V2.8.14: with LoRaWAN on, the upload interval field is read-only — every
    // TX round follows the LoRaWAN schedule (lorawan_cycle_interval_ms()).
    // Keyed on the SAVED setting; empty strings on boards without the radio.
#if HAL_HAS_LORAWAN
    const bool tx_int_locked = cfg->lorawan_enabled;
#else
    const bool tx_int_locked = false;
#endif
    const char *const tx_int_attr = tx_int_locked ? " readonly style=\"background:#eee\"" : "";
    const char *const tx_int_note = tx_int_locked
        ? "<p class=\"r\" style=\"font-size:0.85em;margin:.3em 0 0\">LoRaWAN is enabled: this "
          "interval is not used while LoRaWAN runs (if the radio or credentials fail, it applies "
          "again). All uploads follow the LoRaWAN schedule, set by the spreading "
          "factor: SF7 4 min, SF8 7 min, SF9 12 min, SF10 22 min, SF11 and SF12 30 min.</p>"
        : "";
    // V2.5.10: GNSS receiver is auto-detected at boot (no toggle) — a
    // MAX-M10S (0x42) or PA1010D (0x10) is found automatically; nothing to
    // configure here. See the "GNSS / Position" card on /status.
    // V2.5.7: each target = main enable (+ inline HTTPS) at the left margin,
    // with its config fields indented in a .cfg block. Station altitude +
    // sea-level toggle live under sensor.community (its only consumer — the
    // old standalone "BME280 (environmental)" section was retired).
    page_puts(po, "<h3>Transmission targets</h3>");
    // V2.5.30: TX interval moved here to the TOP of Transmission targets
    // (was in "Other").
    page_printf(po, "<label>Sensor data upload interval (ms) <span class=\"r\">*</span>"
                "<input type=\"text\" inputmode=\"numeric\" name=\"tx_int_ms\" value=\"%lu\"%s></label>%s",
                (unsigned long)cfg->tx_interval_ms, tx_int_attr, tx_int_note);
    for (size_t i = 0; i < sizeof(k_tx_targets) / sizeof(k_tx_targets[0]); i++) k_tx_targets[i](po, c);
}

static void sec_ftp(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_puts(po, "<h3>FTP log upload</h3>");
    page_puts(po, "<p>Periodically uploads the in-memory log ring (same content as "
              "<a href=\"/log\">/log</a>) to a LAN FTP server. Passive mode. "
              "For anonymous login leave the user empty and clear the password (enter -).</p>");
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"ftp_en\" %s> "
                "Enable FTP log upload</label></div>",
                checked(cfg->ftp_enabled));
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"ftp_tls\" %s> "
                "Use explicit TLS (AUTH TLS on port 21) &mdash; certificate NOT verified</label></div>",
                checked(cfg->ftp_tls));
    page_puts(po, "<label>FTP host (or host:port if non-default)<input type=\"text\" name=\"ftp_host\" value=\"");
    page_esc(po, cfg->ftp_host);
    page_puts(po, "\" maxlength=\"63\"></label>");
    page_puts(po, "<label>FTP user (blank = anonymous)<input type=\"text\" name=\"ftp_user\" value=\"");
    page_esc(po, cfg->ftp_user);
    page_puts(po, "\" maxlength=\"32\"></label>");
    page_printf(po, "<label>FTP password<input type=\"password\" name=\"ftp_pw\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label>",
                secret_placeholder(cfg->ftp_password));
    page_puts(po, "<label>Remote directory (e.g. /geiger)<input type=\"text\" name=\"ftp_path\" value=\"");
    page_esc(po, cfg->ftp_path);
    page_puts(po, "\" maxlength=\"63\"></label>");
    page_printf(po, "<label>Upload interval (minutes) (Max 10090)<input type=\"text\" inputmode=\"numeric\" name=\"ftp_int\" value=\"%lu\"></label>",
                (unsigned long)cfg->ftp_interval_min);
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"ftp_ps_dis\" "
                "id=\"ftp_ps_dis\" %s> Disable WiFi power save during FTP transfer "
                "(prevents DTIM-delayed TCP ACKs; auto-cleared if WiFi PS is already disabled above)</label></div>",
                checked(cfg->ftp_ps_disabled));
    page_puts(po, "<script>function syncFtpPs(){"
              "var w=document.getElementById('wifi_ps_dis');"
              "var f=document.getElementById('ftp_ps_dis');"
              "if(w.checked){f.checked=false;f.disabled=true;}"
              "else{f.disabled=false;}"
              "}syncFtpPs();"
              // V2.5.4: radiation upload targets are meaningless without the tube.
              // Grey + force-uncheck Radmon/GMCMap/ThingSpeak when "Enable Geiger
              // tube" is off (server-side enforcement in config_post mirrors this).
              "function syncTube(){"
              "var t=document.getElementById('tube_en');"
              // V2.6.29: hv_blank/hv_blank_us are tube-gated ONLY (they compose with
              // the PCNT filter via the subtract mode, unlike the guard) — so they
              // ride the syncTube() array, not syncGuard()'s pcnt-driven greying.
              "var a=['send_rad','send_gmc','send_ts','pcnt_filt','pcnt_filt_w',"
              "'hv_blank','hv_blank_us'];"
              "for(var i=0;i<a.length;i++){var e=document.getElementById(a[i]);"
              "if(!e)continue;"
              "if(t.checked){e.disabled=false;}"
              "else{e.checked=false;e.disabled=true;}}"
              "syncGuard();"
              "}"
              // V2.5.30: dead-time guard is mutually exclusive with the PCNT width filter
              // (pcnt_filter wins — it makes the PCNT path authoritative, bypassing the
              // ISR guard). Greyed + unticked when the tube is off OR PCNT is on. Mirrors
              // the server-side force-clear in config_post. (V2.6.29: the HV blanking
              // controls do NOT ride this rule — they compose with PCNT via the subtract
              // mode, so they're gated by syncTube() alone.)
              "function syncGuard(){"
              "var t=document.getElementById('tube_en');"
              "var p=document.getElementById('pcnt_filt');"
              "var g=document.getElementById('dt_guard');"
              "var gw=document.getElementById('dt_guard_us');"
              "if(!t.checked||p.checked){g.checked=false;g.disabled=true;gw.disabled=true;}"
              "else{g.disabled=false;gw.disabled=false;}"
              "}"
              "syncTube();</script>");
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"ftp_t12only\" %s> "
                "Limit FTPS to TLS 1.2 (only tick if your FTPS server can't handle TLS 1.3)</label></div>",
                checked(cfg->ftp_tls12_only));
}

static void sec_mqtt(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_puts(po, "<h3>MQTT (Home Assistant / Mosquitto)</h3>");
    page_puts(po, "<p>Publish-only MQTT 3.1.1 client. Per TX cycle, sends one JSON state "
              "message to <code>&lt;prefix&gt;/&lt;chip-id&gt;/state</code> with all "
              "present-sensor readings. If the device drops abruptly (power loss, "
              "WiFi failure, crash), the broker publishes <code>offline</code> to "
              "<code>&lt;prefix&gt;/&lt;chip-id&gt;/availability</code> on the "
              "device's behalf (MQTT Last-Will-and-Testament), so Home Assistant "
              "flips the entity to <i>unavailable</i> within ~90 seconds instead "
              "of showing the stale last reading as fresh. If <i>HA Discovery</i> "
              "is on, retained config payloads land at "
              "<code>homeassistant/sensor/geiger_&lt;chip-id&gt;/&hellip;/config</code> "
              "on every reconnect so Home Assistant auto-creates the entities.</p>");
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"mqtt_en\" %s> "
                "Enable MQTT publishing <span class=\"r\">*</span></label></div>",
                checked(cfg->mqtt_enable));
    page_puts(po, "<label>Broker host (or IP) <span class=\"r\">*</span>"
              "<input type=\"text\" name=\"mqtt_brk\" value=\"");
    page_esc(po, cfg->mqtt_broker);
    page_puts(po, "\" maxlength=\"63\"></label>");
    page_printf(po, "<label>Broker port <span class=\"r\">*</span>"
                "<input type=\"text\" inputmode=\"numeric\" name=\"mqtt_port\" value=\"%lu\"></label>",
                (unsigned long)cfg->mqtt_port);
    page_puts(po, "<label>Username (optional)"
              "<input type=\"text\" name=\"mqtt_user\" value=\"");
    page_esc(po, cfg->mqtt_user);
    page_puts(po, "\" maxlength=\"32\"></label>");
    page_printf(po, "<label>Password (optional)"
                "<input type=\"password\" name=\"mqtt_pw\" value=\"\" placeholder=\"%s\" autocomplete=\"new-password\" maxlength=\"64\"></label>",
                secret_placeholder(cfg->mqtt_password));
    page_puts(po, "<label>Topic prefix <span class=\"r\">*</span>"
              "<input type=\"text\" name=\"mqtt_pfx\" value=\"");
    page_esc(po, cfg->mqtt_topic_prefix);
    page_puts(po, "\" maxlength=\"31\"></label>");
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"mqtt_ha\" %s> "
                "Publish Home Assistant Discovery payloads "
                "<span class=\"r\">*</span></label></div>",
                checked(cfg->mqtt_ha_discovery));
    // V2.4.6: MQTT TLS rows. Master enable + mode dropdown + CA textarea.
    // PEM textarea is conditionally relevant (only Mode B uses it) but
    // always rendered to keep the form layout stable across mode changes;
    // an unused PEM is just dead bytes in NVS.
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"mqtt_tls\" %s> "
                "Use TLS to broker (mqtts:// — change port to 8883 if applicable) "
                "<span class=\"r\">*</span></label></div>",
                checked(cfg->mqtt_tls_enable));
    page_printf(po, "<label>TLS trust mode <span class=\"r\">*</span>"
                "<select name=\"mqtt_tls_m\">"
                "<option value=\"0\"%s>A &mdash; Mozilla CA bundle (Let&#39;s Encrypt etc.)</option>"
                "<option value=\"1\"%s>B &mdash; Custom CA cert (paste PEM below)</option>"
                "<option value=\"2\"%s>D &mdash; Skip server verification (LAN only!)</option>"
                "</select></label>",
                selected(cfg->mqtt_tls_mode == 0), selected(cfg->mqtt_tls_mode == 1),
                selected(cfg->mqtt_tls_mode == 2));
    page_puts(po, "<label>CA cert PEM (Mode B only) <span class=\"r\">*</span>"
              "<textarea name=\"mqtt_tls_ca\" rows=\"8\" maxlength=\"2400\" "
              "style=\"width:100%;font-family:monospace;font-size:0.85em;box-sizing:border-box\" "
              "placeholder=\"-----BEGIN CERTIFICATE-----&#10;...&#10;-----END CERTIFICATE-----\""
              ">");
    page_esc(po, cfg->mqtt_tls_ca);
    page_puts(po, "</textarea></label>");
}

static void sec_syslog(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    // V2.4.15: UDP syslog client. Plaintext UDP — LAN-only. rsyslog on
    // the broker host (or any syslog receiver) catches every ESP_LOG
    // line emitted after STA connect. Boot logs stay in the on-device
    // ring buffer (visible via /log).
#if HAL_HAS_SYSLOG_RELP
    // V2.8.42: both transports on this board.
    page_puts(po, "<h3>Syslog</h3>");
    page_puts(po, "<p style=\"font-size:0.85em;color:#666;line-height:1.4\">"
              "Sends every device log entry (RFC 5424) to a LAN syslog server (e.g. "
              "<code>rsyslog</code>), over UDP (fire-and-forget, no buffering) or RELP "
              "(below). Plaintext — for trusted-LAN use only.</p>");
#else
    page_puts(po, "<h3>Syslog (UDP)</h3>");
    page_puts(po, "<p style=\"font-size:0.85em;color:#666;line-height:1.4\">"
              "Per-line UDP shipping (RFC 5424) of every device log entry to a LAN "
              "syslog server (e.g. <code>rsyslog</code> on the same Pi running the "
              "MQTT broker). Plaintext — for trusted-LAN use only. Tiny heap "
              "footprint (~0 KB persistent) and zero retry/buffer state, making it "
              "the cheapest log-shipping path on Heltec V2.</p>");
#endif
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"syslog_en\" %s> "
                "Enable syslog forwarding <span class=\"r\">*</span></label></div>",
                checked(cfg->syslog_enable));
    page_puts(po, "<label>Syslog server host (or IP) <span class=\"r\">*</span>"
              "<input type=\"text\" name=\"syslog_h\" value=\"");
    page_esc(po, cfg->syslog_host);
    page_puts(po, "\" maxlength=\"63\"></label>");
#if HAL_HAS_SYSLOG_RELP
    // V2.8.42: transport select, port and note; boards without RELP keep the old
    // markup exactly.
    page_printf(po, "<label>Syslog transport <span class=\"r\">*</span>"
                "<select name=\"syslog_pr\">"
                "<option value=\"0\"%s>UDP</option>"
                "<option value=\"1\"%s>RELP (TCP, every line confirmed, resends after an outage)</option>"
                "</select></label>",
                selected(cfg->syslog_proto == 0), selected(cfg->syslog_proto == 1));
    page_printf(po, "<label>Syslog port <span class=\"r\">*</span> <small>Port: 514 for UDP, 2514 for RELP</small>"
                "<input type=\"text\" inputmode=\"numeric\" name=\"syslog_p\" value=\"%lu\"></label>",
                (unsigned long)cfg->syslog_port);
    page_puts(po, "<p style=\"font-size:0.85em;color:#666;line-height:1.4\">RELP (rsyslog&#39;s "
              "<code>imrelp</code> input on the server) confirms every line; after a WiFi or "
              "server outage the node sends what the server missed, from its log memory. "
              "A few lines can arrive twice after a reconnect.</p>");
#else
    page_printf(po, "<label>Syslog UDP port <span class=\"r\">*</span>"
                "<input type=\"text\" inputmode=\"numeric\" name=\"syslog_p\" value=\"%lu\"></label>",
                (unsigned long)cfg->syslog_port);
#endif
}

static void sec_tick_display(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_puts(po, "<h3>Tick, LED and display</h3>");
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"sp_tick\" %s> "
                "Speaker tick on each GM pulse <span class=\"r\">*</span></label></div><br>",
                checked(cfg->speaker_tick));
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"led_tick\" %s> "
                "Indicator flash on each GM pulse (LED or NeoPixel, board-dependent) <span class=\"r\">*</span></label></div><br>",
                checked(cfg->led_tick));
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"play_sound\" %s> "
                "Play boot chirp <span class=\"r\">*</span></label></div><br>",
                checked(cfg->play_sound));
    page_printf(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"show_disp\" %s> "
                "Enable Display <span class=\"r\">*</span></label></div>",
                checked(cfg->show_display));
    // V2.4.9: display layout mode dropdown. AUTO uses panel-based rule
    // (SerLCD or SSD1309 → rotation; SSD1306 → radiation). Explicit
    // overrides bypass the auto rule entirely.
    page_printf(po, "<label>Display layout <span class=\"r\">*</span>"
                "<select name=\"disp_mode\">"
                "<option value=\"0\"%s>Auto (panel-based: small OLED &rarr; radiation, big OLED / SerLCD / TFT &rarr; rotation)</option>"
                "<option value=\"1\"%s>Radiation only (Heltec-style single page)</option>"
                "<option value=\"2\"%s>Rotation (Env / PM / Number / Uploads / System)</option>"
                "</select></label>",
                selected(cfg->display_mode == 0), selected(cfg->display_mode == 1),
                selected(cfg->display_mode == 2));
    page_puts(po, "<label>Display brightness "
              "<select name=\"oled_bright\">");
    put_brightness_options(po, cfg);
    page_puts(po, "</select>"
              " <small>(live — applies on Save without reboot)</small></label>");
}

static void sec_time(page_out_t *po, const config_page_ctx_t *c) {
    const config_t *const cfg = c->cfg;
    page_puts(po, "<h3>Time</h3>");
    page_puts(po, "<label>NTP server 1 <span class=\"r\">*</span>"
              "<input type=\"text\" name=\"ntp\" value=\"");
    page_esc(po, cfg->ntp_server);
    page_puts(po, "\" maxlength=\"63\"></label>");
    page_puts(po, "<label>NTP server 2 (optional) <span class=\"r\">*</span>"
              "<input type=\"text\" name=\"ntp2\" value=\"");
    page_esc(po, cfg->ntp_server2);
    page_puts(po, "\" maxlength=\"63\"></label>");
    page_puts(po, "<label>NTP server 3 (optional) <span class=\"r\">*</span>"
              "<input type=\"text\" name=\"ntp3\" value=\"");
    page_esc(po, cfg->ntp_server3);
    page_puts(po, "\" maxlength=\"63\"></label>");
    page_puts(po, "<label>Timezone (POSIX TZ) <span class=\"r\">*</span>"
              "<input type=\"text\" name=\"tz_posix\" value=\"");
    page_esc(po, cfg->tz_posix);
    page_puts(po, "\" maxlength=\"47\">"
              "<small>e.g. <code>AEST-10AEDT,M10.1.0,M4.1.0/3</code> (Sydney), "
              "<code>CET-1CEST,M3.5.0,M10.5.0/3</code> (Germany), "
              "<code>UTC0</code> (UTC). See <code>man tzset</code>.</small></label>");
    // V2.5.30: ap_pw moved to Network (below AP SSID), tx_int_ms to the top of
    // Transmission targets, heap_guard to the bottom of Hardware — leaving this
    // section Time-only (header renamed from "Other" to "Time" above).
    // V2.3.24: two submit buttons. The clicked button's name=value is the
    // only one included in the POST body (standard HTML form behaviour),
    // so the handler distinguishes via the "save_restart" key. Plain
    // "Save" leaves the device running with the new NVS values applied
    // live to the fields that read s_cfg per cycle / per request — see
    // asterisk legend at the top of the form for which fields don't.
    page_puts(po, "<div class=\"btns\">");
    page_puts(po, "<input type=\"submit\" name=\"save\" value=\"Save\">");
    page_puts(po, "<input type=\"submit\" name=\"save_restart\" value=\"Save and restart\">"
              "</div>");
    page_puts(po, "</form>");
}

#if HAL_HAS_LORAWAN
static void sec_lorawan_session(page_out_t *po, const config_page_ctx_t *c) {
    (void)c;
    // V2.6.26-pending: own <form> (can't nest inside the main config
    // form) posting to the authed+CSRF-checked /lorawan_reset endpoint.
    // Session-only wipe by default; the DevNonce checkbox is the
    // explicitly-scary re-registered-device path (see lorawan_reset_post).
    page_puts(po, "<h3>LoRaWAN session</h3>");
    page_puts(po, "<form method=\"post\" action=\"/lorawan_reset\" "
              "onsubmit=\"return confirm('Forget the LoRaWAN session and reboot? "
              "The device will perform a fresh OTAA join.');\">");
    page_puts(po, "<div class=\"chk\"><label><input type=\"checkbox\" name=\"wipe_nonces\" value=\"1\"> "
              "Also wipe DevNonce history "
              "<small style=\"color:#c00\">ONLY after &quot;Reset used DevNonces&quot; in the "
              "TTN console &mdash; otherwise the network silently rejects the next "
              "joins as replays.</small></label></div>");
    page_puts(po, "<input type=\"submit\" value=\"Forget session and reboot (fresh OTAA join)\">");
    page_puts(po, "</form>");
}
#endif

static void sec_reboot(page_out_t *po, const config_page_ctx_t *c) {
    (void)c;
    page_puts(po, "<h3>Reboot</h3>");
    page_puts(po, "<form method=\"post\" action=\"/reboot\" "
              "onsubmit=\"return confirm('Reboot the device now?');\">");
    page_puts(po, "<input type=\"submit\" value=\"Reboot now\">");
    page_puts(po, "</form>");
    page_puts(po, "<p><a href=\"/\">Back to status</a> &middot; "
              "<a href=\"/update\">Firmware update</a></p>"
              "</body></html>");
}

// The page is these functions in this order. A section that a board does not
// have is left out here and at its definition.
static const page_section_fn k_sections[] = {
    sec_head,
    sec_network,
    sec_hardware,
#if HAL_HAS_SD_CARD
    sec_standalone,
#endif
#if HAL_HAS_LORAWAN
    sec_lorawan,
#endif
    sec_tx_targets,
    sec_ftp,
    sec_mqtt,
    sec_syslog,
    sec_tick_display,
    sec_time,
#if HAL_HAS_LORAWAN
    sec_lorawan_session,
#endif
    sec_reboot,
};

/** @brief page_out sink: one HTTP chunk. */
static bool send_chunk(void *ctx, const char *data, size_t len) {
    return httpd_resp_send_chunk((httpd_req_t *)ctx, data, (ssize_t)len) == ESP_OK;
}

esp_err_t config_page_send(httpd_req_t *req, const config_page_ctx_t *ctx) {
    char *buf = malloc(CFG_PAGE_BUF_SIZE);
    if (!buf) return ESP_ERR_NO_MEM;

    page_out_t po;
    page_out_init(&po, buf, CFG_PAGE_BUF_SIZE, send_chunk, req);
    for (size_t i = 0; i < sizeof(k_sections) / sizeof(k_sections[0]) && !po.failed; i++) {
        k_sections[i](&po, ctx);
    }
    const bool ok = page_out_finish(&po);
    free(buf);
    if (!ok) {
        // No closing chunk: it would mark a cut-off page as complete, and after
        // a failed send it could land inside a broken chunk. ESP_FAIL makes
        // httpd close the connection.
        ESP_LOGW(TAG, "config page ended early after %u bytes", (unsigned)po.sent);
        return ESP_FAIL;
    }
    return httpd_resp_send_chunk(req, NULL, 0) == ESP_OK ? ESP_OK : ESP_FAIL;
}
