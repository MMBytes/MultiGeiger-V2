/** @file
 *  @brief The texts the upload targets receive, see tx_payload.h. Moved out of
 *         transmission.c in V2.8.51 so that the host tests cover them. Since then
 *         a T/H/P value that was not measured is left out instead of sent as 0.
 */
#include "tx_payload.h"

#include <math.h>        // powf (sea-level pressure)
#include <stdio.h>
#include <string.h>

#include "tube_types.h"  // tube_cps_to_usvph() (dose factor)
#include "util.h"        // buf_append(), url_encode_query_value()

// The JSON builders append with util.h's buf_append() and never with a bare
// `n += snprintf(buf + n, cap - n, ...)`: snprintf returns the length it WOULD
// have written, so one cut-off call would push `n` past `cap` and the next call
// would write out of bounds (V2.5.20). With buf_append() a body that does not
// fit is cut off, and the server rejects the invalid JSON.

/** @brief Append one `value_type` entry with two decimals, and the comma before
 *         it unless it is the first of the list.
 *  @param first  in/out: true until the first entry is written
 *  @return the new length, as buf_append() */
static int append_value(char *buf, size_t cap, int n, bool *first, const char *name, float value) {
    n = buf_append(buf, cap, n, "%s  {\"value_type\": \"%s\", \"value\": \"%.2f\"}",
                   *first ? "" : ",\n", name, (double)value);
    *first = false;
    return n;
}

// --- Madavi ------------------------------------------------------------------

// Build the Madavi "environmental" body (renamed from thp). Combines every
// non-radiation source into one POST, plus pulse-stats and signal at the end.
// Caller must ensure at least one of bme_valid / pm_valid / pulse-stats is
// present; an empty body is harmless but wastes a POST.
void tx_build_madavi_body(const tx_context_t *c, char *buf, size_t cap) {
    bool have_pulse_stats = c->tube_enabled && (c->gm_counts > 1);
    int n = buf_append(buf, cap, 0,
        "{\n"
        " \"software_version\": \"%s\",\n"
        " \"sensordatavalues\": [\n",
        c->sw_version);

    bool first = true;
    #define COMMA() do { if (!first) n = buf_append(buf, cap, n, ",\n"); first = false; } while (0)

    if (c->bme_valid) {
        // Madavi picks the graph by field name. With a pressure value we use the
        // BME280_* names for every chip, because its value_type list knows no
        // newer one (data-{ID}-bme280-highres.rrd). Without pressure the plain
        // names go to its DHT graph (data-{ID}-dht-highres.rrd): the label there
        // is wrong, the values are right, and there is no flat line at 0 Pa.
        // V2.8.51: have_t/h/p decide, no longer "the value is above 0".
        const char *name_t = c->have_p ? "BME280_temperature" : "temperature";
        const char *name_h = c->have_p ? "BME280_humidity"    : "humidity";
        if (c->have_t) n = append_value(buf, cap, n, &first, name_t, c->bme_temperature_c);
        if (c->have_h) n = append_value(buf, cap, n, &first, name_h, c->bme_humidity_pct);
        if (c->have_p) n = append_value(buf, cap, n, &first, "BME280_pressure", c->bme_pressure_pa);
    }
    if (c->pm_valid) {
        // SPS30_* prefix matches Madavi's field-prefix routing convention
        // — keeps the PM RRDs separate from BME280_* in the back-end.
        COMMA();
        n = buf_append(buf, cap, n,
            "  {\"value_type\": \"SPS30_P0\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_P2\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_P4\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_P1\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_N05\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_N1\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_N25\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_N4\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_N10\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_TS\", \"value\": \"%.3f\"}",
            c->pm.pm1_0, c->pm.pm2_5, c->pm.pm4_0, c->pm.pm10,
            c->pm.nc0_5, c->pm.nc1_0, c->pm.nc2_5, c->pm.nc4_0, c->pm.nc10,
            c->pm.typ_size_um);

        // HACK (Madavi-only): also emit SDS_P1 / SDS_P2 with the same PM10 /
        // PM2.5 values. Madavi's data.php is a 2017-vintage backend that
        // recognises SDS011 (and BME280) only — there is no $has_sps30 check,
        // so all the SPS30_* fields above are silently dropped from the RRDs
        // and graphs. Mapping our PM10 → SDS_P1 and PM2.5 → SDS_P2 makes
        // Madavi's $has_sds011 fire, which creates an SDS011-typed RRD per
        // device with the right values plotted. Field-name convention follows
        // dusty-code's SDS011 driver (sds011.cpp:524-526) and matches Madavi's
        // data.php:49 detection: `isset($values["SDS_P1"]) && isset($values["SDS_P2"])`.
        // This is a Madavi-specific workaround — sensor.community gets the
        // proper SPS30 fields on X-PIN 1; openSenseMap and aqi.eco continue
        // to receive SPS30_* only (their parsers handle the prefix natively).
        // Mirror of the existing BME280_* relabel hack for SHT45+BMP581 data.
        n = buf_append(buf, cap, n,
            ",\n"
            "  {\"value_type\": \"SDS_P1\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SDS_P2\", \"value\": \"%.2f\"}",
            c->pm.pm10, c->pm.pm2_5);
    }
    if (c->noise_valid) {
        // DNMS_noise_* prefix is the canonical airrohr / dusty naming —
        // Madavi's prefix-based routing requires it; sensor.community uses
        // the same naming on its dedicated X-PIN 15 POST.
        COMMA();
        n = buf_append(buf, cap, n,
            "  {\"value_type\": \"DNMS_noise_LAeq\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"DNMS_noise_LA_min\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"DNMS_noise_LA_max\", \"value\": \"%.2f\"}",
            c->noise.laeq, c->noise.la_min, c->noise.la_max);
    }
    if (have_pulse_stats) {
        COMMA();
        n = buf_append(buf, cap, n,
            "  {\"value_type\": \"samples\", \"value\": \"%lu\"},\n"
            "  {\"value_type\": \"min_micro\", \"value\": \"%lu\"},\n"
            "  {\"value_type\": \"max_micro\", \"value\": \"%lu\"}",
            (unsigned long)c->gm_counts,
            (unsigned long)c->min_micro,
            (unsigned long)c->max_micro);
    }
    COMMA();
    // Final write — return value not needed (nothing reads `n` after).
    (void)buf_append(buf, cap, n,
        "  {\"value_type\": \"signal\", \"value\": \"%d\"}\n"
        " ]\n}",
        (int)c->rssi);
    #undef COMMA
}

// --- sensor.community --------------------------------------------------------

void tx_build_sensorc_geiger_body(const tx_context_t *c, char *buf, size_t cap) {
    float msi = (c->cpm / 60.0f) * tube_cps_to_usvph(c->tube_type) / 1000.0f;  // mSv/h
    snprintf(buf, cap,
        "{\n"
        " \"software_version\": \"%s\",\n"
        " \"sensordatavalues\": [\n"
        "  {\"value_type\": \"counts_per_minute\", \"value\": \"%lu\"},\n"
        "  {\"value_type\": \"hv_pulses\", \"value\": \"%lu\"},\n"
        "  {\"value_type\": \"counts\", \"value\": \"%lu\"},\n"
        "  {\"value_type\": \"sample_time_ms\", \"value\": \"%lu\"},\n"
        "  {\"value_type\": \"radiation_msi\", \"value\": \"%.6f\"}\n"
        " ]\n}",
        c->sw_version,
        (unsigned long)c->cpm, (unsigned long)c->hv_pulses,
        (unsigned long)c->gm_counts, (unsigned long)c->dt_ms, msi);
}

// X-PIN 15 body for hbitter DNMS noise sensor. PIN 15 = DNMS_API_PIN.
//
// IMPORTANT: sensor.community expects the UNPREFIXED value names
// noise_LAeq / noise_LA_min / noise_LA_max on PIN 15 — NOT the DNMS_-prefixed
// ones. This is the same prefix-strip rule as SPS30 on PIN 1 (see below):
// upstream airrohr builds the JSON with "DNMS_"-prefixed names for internal /
// Madavi use, then sendSensorCommunity() STRIPS the prefix (its replace_str
// argument is "DNMS_") before POSTing to sensor.community. Madavi / openSenseMap
// / aqi.eco keep the DNMS_noise_* prefix (their builders are unchanged).
//
// Verified live 2026-06-07 against api.sensor.community: the prefixed body 400s
// with {"value_type":["\"DNMS_noise_LAeq\" is not a valid choice."]} while the
// unprefixed body below returns 201. (V2.5.14 and earlier shipped the prefixed
// names → every noise POST 400'd; first surfaced when the DNMS was wired up on
// the dust node 2026-06-07.)
void tx_build_sensorc_noise_body(const tx_context_t *c, char *buf, size_t cap) {
    snprintf(buf, cap,
        "{\n"
        " \"software_version\": \"%s\",\n"
        " \"sensordatavalues\": [\n"
        "  {\"value_type\": \"noise_LAeq\", \"value\": \"%.2f\"},\n"
        "  {\"value_type\": \"noise_LA_min\", \"value\": \"%.2f\"},\n"
        "  {\"value_type\": \"noise_LA_max\", \"value\": \"%.2f\"}\n"
        " ]\n}",
        c->sw_version,
        c->noise.laeq, c->noise.la_min, c->noise.la_max);
}

// X-PIN 1 body for Sensirion SPS30. PIN 1 is the SHARED "particulate matter"
// pin used by every PM sensor in sensor.community's registry (SDS011, PMS-series,
// HPM, NPM, IPS-7100, HM3301, SPS30 — verified against
// devices.sensor.community/webapp/default_settings.py SENSOR_TYPES and against
// airrohr-firmware/ext_def.h's SPS30_API_PIN).
//
// IMPORTANT: on PIN 1 the body uses CANONICAL UNPREFIXED Luftdaten field names
// (P0/P2/P4/P1 for mass, N05/N1/N25/N4/N10 for number concentration, TS for
// typical particle size) regardless of which physical PM sensor produced the
// data. The server tracks WHICH device sent the values via the X-Sensor header
// (the chip ID) — NOT via field-name prefix. Verified by reading airrohr-
// firmware: every PM sensor (SDS011, PMS, HPM, SPS30) stores values internally
// as <SENSOR>_<FIELD> (e.g. SPS30_P0) but strips that prefix before posting:
//   sendSensorCommunity(result, SPS30_API_PIN, SENSORS_SPS30, "SPS30_");
//                                                              ^^^^^^^
//                                                       prefix to strip
// V2.3.2 → V2.3.15-pre1 wrongly sent SPS30_-prefixed names on PIN 1 → server
// returned HTTP 400 on every PM POST because it didn't recognise the fields.
// Surfaced in the wild on the SPS30 dust node once SPS30 was actually
// wired and pm_valid started being true. V2.3.15-pre2 strips the prefix here.
//
// Note Madavi / OSM / aqi.eco use DIFFERENT routing (field-name prefix matters
// for THOSE targets) — see tx_build_madavi_body and tx_build_luftdaten_body —
// and so they correctly keep the SPS30_ prefix. Only sensor.community on PIN 1
// uses the unprefixed schema.
//
// typ_size_um carries 3 decimals because the value range (~0.3..1.0 µm typical)
// needs the precision; mass and number concentrations are fine at 2 decimals.
void tx_build_sensorc_pm_body(const tx_context_t *c, char *buf, size_t cap) {
    snprintf(buf, cap,
        "{\n"
        " \"software_version\": \"%s\",\n"
        " \"sensordatavalues\": [\n"
        "  {\"value_type\": \"P0\", \"value\": \"%.2f\"},\n"
        "  {\"value_type\": \"P2\", \"value\": \"%.2f\"},\n"
        "  {\"value_type\": \"P4\", \"value\": \"%.2f\"},\n"
        "  {\"value_type\": \"P1\", \"value\": \"%.2f\"},\n"
        "  {\"value_type\": \"N05\", \"value\": \"%.2f\"},\n"
        "  {\"value_type\": \"N1\", \"value\": \"%.2f\"},\n"
        "  {\"value_type\": \"N25\", \"value\": \"%.2f\"},\n"
        "  {\"value_type\": \"N4\", \"value\": \"%.2f\"},\n"
        "  {\"value_type\": \"N10\", \"value\": \"%.2f\"},\n"
        "  {\"value_type\": \"TS\", \"value\": \"%.3f\"}\n"
        " ]\n}",
        c->sw_version,
        c->pm.pm1_0, c->pm.pm2_5, c->pm.pm4_0, c->pm.pm10,
        c->pm.nc0_5, c->pm.nc1_0, c->pm.nc2_5, c->pm.nc4_0, c->pm.nc10,
        c->pm.typ_size_um);
}

void tx_build_sensorc_bme_body(const tx_context_t *c, char *buf, size_t cap) {
    // sensor.community expects pressure in PASCALS, not hPa. Confirmed against
    // three independent sources: airrohr sends BME280_pressure as the raw Bosch
    // Pa reading (its /100 is display-only, airrohr.ino:2214); the original
    // MultiGeiger sends Adafruit_BME280::readPressure() which returns Pa; and
    // SC's own example data uses Pa (e.g. "BMP_pressure":"100590"). Our Madavi
    // and openSenseMap bodies already send c->bme_pressure_pa raw (Pa).
    //
    // BUG FIX: this body previously divided by 100 and sent hPa, so every value
    // landed on the SC map ~100x too low (~1019 instead of ~101900). It never
    // 400'd because SC doesn't range-check magnitude, so it was silently wrong
    // for the whole BME-on-sensor.community history.
    float p_pa = c->bme_pressure_pa;
    int n = buf_append(buf, cap, 0,
        "{\n"
        " \"software_version\": \"%s\",\n"
        " \"sensordatavalues\": [\n",
        c->sw_version);
    bool first = true;
    if (c->have_t) n = append_value(buf, cap, n, &first, "temperature", c->bme_temperature_c);
    if (c->have_h) n = append_value(buf, cap, n, &first, "humidity", c->bme_humidity_pct);
    if (c->have_p) n = append_value(buf, cap, n, &first, "pressure", p_pa);
    if (c->have_p && c->send_sealevel_pressure) {
        // Barometric reduction to sea level: P0 = P * (1 - h * 0.0000226)^-5.257.
        // The factor is dimensionless, so Pa in -> Pa out (also fixed from hPa).
        float p_sl = p_pa * powf(1.0f - c->station_altitude_m * 0.0000226f, -5.257f);
        n = buf_append(buf, cap, n,
            ",\n"
            "  {\"value_type\": \"altitude\", \"value\": \"%.1f\"},\n"
            "  {\"value_type\": \"pressure_sealevel\", \"value\": \"%.2f\"}",
            c->station_altitude_m, p_sl);
    }
    (void)buf_append(buf, cap, n, "\n ]\n}");
}

// --- Combined Luftdaten body (used by openSenseMap + aqi.eco) ---------------
// Both targets accept a Luftdaten-style sensordatavalues array. openSenseMap
// gets the full sensor bundle (Si22G_* radiation, BME280_* T/H/P, SPS30_* PM,
// DNMS_noise_*, pulse stats, signal), but its luftdaten decoder only knows a
// fixed table of value_type names: it silently drops the whole radiation
// block (Si22G_*, samples, min_micro, max_micro), SPS30_TS and
// DNMS_noise_LA_min/_max, and no box channel setting can bring them back
// (DNMS_noise_LAeq does arrive). Radiation on openSenseMap needs the native
// upload format instead. aqi.eco has a fixed hardcoded
// VALUE_MAPPING in updater.php that only knows specific value_type aliases,
// so for aqi.eco we trim out everything it doesn't map (radiation, pulse
// stats, SPS30_TS, DNMS min/max) and add NAMF-style alias duplicates for
// T/H/P (SHT3X_*, BMP_*) so the server can pick whichever alias it prefers.
//
// V2.3.25: also strip "esp32-" prefix from chip_id when emitting esp8266id
// for aqi.eco — the server's devices.esp8266_id column is bigint, so a
// non-numeric value silently breaks the per-cycle UPDATE and surfaces as
// HTTP 500 with an empty body. Took a full evening of probing to identify
// (see reference_aqi_eco.md).
//
// openSenseMap needs the URL query `?luftdaten=1` to switch its parser into
// Luftdaten compatibility mode; aqi.eco expects the body wrapped with an
// `esp8266id` field at the top.
void tx_build_luftdaten_body(const tx_context_t *c, char *buf, size_t cap, bool for_aqi) {
    int n = 0;
    if (for_aqi) {
        // aqi.eco: strip "esp32-" so the value parses as bigint server-side.
        const char *aqi_id = c->chip_id;
        if (strncmp(aqi_id, "esp32-", 6) == 0) aqi_id += 6;
        n = buf_append(buf, cap, n,
            "{\n"
            " \"esp8266id\": \"%s\",\n"
            " \"software_version\": \"%s\",\n"
            " \"sensordatavalues\": [\n",
            aqi_id, c->sw_version);
    } else {
        n = buf_append(buf, cap, n,
            "{\n"
            " \"software_version\": \"%s\",\n"
            " \"sensordatavalues\": [\n",
            c->sw_version);
    }

    bool first = true;
    #define COMMA() do { if (!first) n = buf_append(buf, cap, n, ",\n"); first = false; } while (0)

    // Radiation block — Si22G_* are not in aqi.eco's VALUE_MAPPING (no
    // radiation column), so skip the entire block for aqi.eco. openSenseMap's
    // luftdaten decoder drops it as well (see the header comment above).
    if (c->tube_enabled && !for_aqi) {
        float msi = (c->cpm / 60.0f) * tube_cps_to_usvph(c->tube_type) / 1000.0f;
        COMMA();
        n = buf_append(buf, cap, n,
            "  {\"value_type\": \"Si22G_counts_per_minute\", \"value\": \"%lu\"},\n"
            "  {\"value_type\": \"Si22G_hv_pulses\", \"value\": \"%lu\"},\n"
            "  {\"value_type\": \"Si22G_counts\", \"value\": \"%lu\"},\n"
            "  {\"value_type\": \"Si22G_sample_time_ms\", \"value\": \"%lu\"},\n"
            "  {\"value_type\": \"Si22G_radiation_msi\", \"value\": \"%.6f\"}",
            (unsigned long)c->cpm, (unsigned long)c->hv_pulses,
            (unsigned long)c->gm_counts, (unsigned long)c->dt_ms, msi);
        if (c->gm_counts > 1) {
            n = buf_append(buf, cap, n,
                ",\n"
                "  {\"value_type\": \"samples\", \"value\": \"%lu\"},\n"
                "  {\"value_type\": \"min_micro\", \"value\": \"%lu\"},\n"
                "  {\"value_type\": \"max_micro\", \"value\": \"%lu\"}",
                (unsigned long)c->gm_counts,
                (unsigned long)c->min_micro,
                (unsigned long)c->max_micro);
        }
    }
    if (c->bme_valid) {
        if (c->have_t) n = append_value(buf, cap, n, &first, "BME280_temperature", c->bme_temperature_c);
        if (c->have_h) n = append_value(buf, cap, n, &first, "BME280_humidity", c->bme_humidity_pct);
        if (c->have_p) n = append_value(buf, cap, n, &first, "BME280_pressure", c->bme_pressure_pa);
        if (for_aqi) {
            // V2.3.25 NAMF-style alias duplicates — aqi.eco's VALUE_MAPPING
            // lists SHT3X_* first in temperature/humidity alias arrays and
            // BMP_pressure as an accepted alias for pressure. Sending the
            // same value under multiple aliases maximises compatibility
            // against any future server-side preference change. Same numeric
            // value, so picking SHT3X vs BME280 doesn't affect the data.
            if (c->have_t) n = append_value(buf, cap, n, &first, "SHT3X_temperature", c->bme_temperature_c);
            if (c->have_h) n = append_value(buf, cap, n, &first, "SHT3X_humidity", c->bme_humidity_pct);
            if (c->have_p) n = append_value(buf, cap, n, &first, "BMP_pressure", c->bme_pressure_pa);
        }
    }
    if (c->pm_valid) {
        COMMA();
        n = buf_append(buf, cap, n,
            "  {\"value_type\": \"SPS30_P0\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_P2\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_P4\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_P1\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_N05\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_N1\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_N25\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_N4\", \"value\": \"%.2f\"},\n"
            "  {\"value_type\": \"SPS30_N10\", \"value\": \"%.2f\"}",
            c->pm.pm1_0, c->pm.pm2_5, c->pm.pm4_0, c->pm.pm10,
            c->pm.nc0_5, c->pm.nc1_0, c->pm.nc2_5, c->pm.nc4_0, c->pm.nc10);
        // SPS30_TS (typical particle size) — not in aqi.eco's VALUE_MAPPING.
        // Still sent to openSenseMap, whose luftdaten decoder drops it too.
        if (!for_aqi) {
            n = buf_append(buf, cap, n,
                ",\n"
                "  {\"value_type\": \"SPS30_TS\", \"value\": \"%.3f\"}",
                c->pm.typ_size_um);
        }
    }
    if (c->noise_valid) {
        // DNMS_noise_LAeq is the only noise alias in aqi.eco's VALUE_MAPPING
        // (canonical column = noise_level). LA_min/LA_max have no
        // destination columns there. openSenseMap still gets them, but its
        // decoder drops them too (see the header above).
        COMMA();
        n = buf_append(buf, cap, n,
            "  {\"value_type\": \"DNMS_noise_LAeq\", \"value\": \"%.2f\"}",
            c->noise.laeq);
        if (!for_aqi) {
            n = buf_append(buf, cap, n,
                ",\n"
                "  {\"value_type\": \"DNMS_noise_LA_min\", \"value\": \"%.2f\"},\n"
                "  {\"value_type\": \"DNMS_noise_LA_max\", \"value\": \"%.2f\"}",
                c->noise.la_min, c->noise.la_max);
        }
    }
    COMMA();
    // Final write — return value not needed (nothing reads `n` after).
    (void)buf_append(buf, cap, n,
        "  {\"value_type\": \"signal\", \"value\": \"%d\"}\n"
        " ]\n}",
        (int)c->rssi);
    #undef COMMA
}

// --- GET URLs ----------------------------------------------------------------

/** @brief Append the measured T/H/P values as ThingSpeak field5/6/7, the same
 *         fields in both channels (ESPGeiger uses them too). */
static void append_thingspeak_env(const tx_context_t *c, char *url, size_t cap, int n) {
    if (c->have_t) n = buf_append(url, cap, n, "&field5=%.2f", (double)c->bme_temperature_c);
    if (c->have_h) n = buf_append(url, cap, n, "&field6=%.2f", (double)c->bme_humidity_pct);
    if (c->have_p) (void)buf_append(url, cap, n, "&field7=%.1f", (double)(c->bme_pressure_pa / 100.0f));  // Pa -> hPa
}

void tx_build_radmon_url(const tx_context_t *c, char *url, size_t cap) {
    const char *base = c->radmon.use_https ? c->radmon.url_https : c->radmon.url_http;
    // V2.5.20 (review R2): percent-encode the credentials — raw interpolation
    // broke/mangled the query string for passwords containing & = + % or space.
    // 3× worst-case expansion per RFC 3986 %XX encoding.
    char user_enc[CFG_USER_NAME_MAX * 3 + 1];
    char pw_enc[CFG_PASSWORD_MAX * 3 + 1];
    url_encode_query_value(user_enc, sizeof(user_enc), c->radmon_user);
    url_encode_query_value(pw_enc,   sizeof(pw_enc),   c->radmon_password);
    snprintf(url, cap,
             "%s?function=submit&user=%s&password=%s&value=%lu&unit=CPM",
             base, user_enc, pw_enc, (unsigned long)c->cpm);
}

void tx_build_gmc_url(const tx_context_t *c, char *url, size_t cap) {
    float usv = (c->cpm / 60.0f) * tube_cps_to_usvph(c->tube_type);   // µSv/h
    // V2.8.5: percent-encode the two IDs, as Radmon's credentials have been
    // since V2.5.20 — an `&`, `+`, `%` or space in either broke the query.
    char aid_enc[CFG_USER_NAME_MAX * 3 + 1];
    char gid_enc[CFG_USER_NAME_MAX * 3 + 1];
    url_encode_query_value(aid_enc, sizeof(aid_enc), c->gmc_account_id);
    url_encode_query_value(gid_enc, sizeof(gid_enc), c->gmc_geiger_id);
    snprintf(url, cap,
             "%s?AID=%s&GID=%s&CPM=%lu&ACPM=%lu&uSV=%.4f",
             c->gmc.url_http, aid_enc, gid_enc,
             (unsigned long)c->cpm, (unsigned long)c->cpm5, (double)usv);
}

void tx_build_thingspeak_url(const tx_context_t *c, char *url, size_t cap) {
    const char *base = c->thingspeak.use_https ? c->thingspeak.url_https
                                               : c->thingspeak.url_http;
    float usv = (c->cpm / 60.0f) * tube_cps_to_usvph(c->tube_type);   // µSv/h
    // V2.8.5: percent-encode the write key (same reason as GMC above).
    char key_enc[CFG_TOKEN_MAX * 3 + 1];
    url_encode_query_value(key_enc, sizeof(key_enc), c->thingspeak_api_key);
    int n = buf_append(url, cap, 0,
             "%s?api_key=%s&field1=%lu&field2=%.4f&field3=%lu&field4=%lu",
             base, key_enc,
             (unsigned long)c->cpm, (double)usv,
             (unsigned long)c->cpm5, (unsigned long)c->cpm15);
    append_thingspeak_env(c, url, cap, n);
}

void tx_build_thingspeak_pm_url(const tx_context_t *c, char *url, size_t cap) {
    const char *base = c->thingspeak_pm.use_https
                       ? c->thingspeak_pm.url_https : c->thingspeak_pm.url_http;
    // V2.8.5: percent-encode the write key (same reason as GMC above).
    char key_enc[CFG_TOKEN_MAX * 3 + 1];
    url_encode_query_value(key_enc, sizeof(key_enc), c->thingspeak_pm_api_key);
    int n = buf_append(url, cap, 0,
             "%s?api_key=%s&field1=%.2f&field2=%.2f&field3=%.2f&field4=%.2f"
             "&field8=%.2f",
             base, key_enc,
             (double)c->pm.pm1_0, (double)c->pm.pm2_5,
             (double)c->pm.pm4_0, (double)c->pm.pm10,
             (double)c->pm.typ_size_um);
    append_thingspeak_env(c, url, cap, n);
}
