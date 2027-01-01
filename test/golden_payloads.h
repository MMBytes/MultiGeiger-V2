/** @file
 *  @brief The expected upload payloads, plus the input they are built from
 *         (V2.8.51).
 *
 *  Most receiving servers answer 200/201 even when a field is misnamed or
 *  missing, so a wrong payload is not visible in the log. These texts were
 *  recorded by running the V2.8.50 builders, before they moved to
 *  main/tx_payload.c. Only change a text here when the payload is MEANT to
 *  change. V2.8.52 changed the CPM and dose values only: CPM is rounded and the
 *  dose comes from counts and time. The fixture avoids values that end in
 *  x.xx5: C libraries round those differently.
 */
#pragma once

#include <stdbool.h>
#include <string.h>

#include "transmission.h"

/** @brief Which sensors the fixture node has. */
typedef enum { PAYLOAD_FULL, PAYLOAD_ENV_ONLY, PAYLOAD_COUNTS_ONLY } payload_kind_t;

/** @brief Build the upload context the golden texts belong to. */
static inline tx_context_t payload_ctx(payload_kind_t kind) {
    tx_context_t c;
    memset(&c, 0, sizeof c);
    c.sw_version = "V2.8.50";
    c.chip_id    = "esp32-1234567";
    c.rssi       = -67;
    c.dt_ms      = 150000;
    c.tube_type  = 3;   // Si22G
    if (kind != PAYLOAD_ENV_ONLY) {
        c.tube_enabled = true;
        c.hv_pulses = 12;
        c.gm_counts = 237;
        // 237 counts in 150 s = 94.8. Three different values, so a swapped field shows.
        c.cpm = 95;  c.cpm5 = 97;  c.cpm15 = 93;  c.roll_valid = true;
        c.min_micro = 412;  c.max_micro = 2871034;
    }
    if (kind != PAYLOAD_COUNTS_ONLY) {
        c.bme_valid = true;
        c.have_t = c.have_h = c.have_p = true;
        c.bme_temperature_c = 21.37f;
        c.bme_humidity_pct  = 48.62f;
        c.bme_pressure_pa   = 100873.25f;
    }
    if (kind == PAYLOAD_FULL) {
        c.pm_valid = true;
        c.pm = (pm_sample_t){ .pm1_0 = 1.11f, .pm2_5 = 2.22f, .pm4_0 = 3.33f, .pm10 = 4.44f,
                              .nc0_5 = 5.56f, .nc1_0 = 6.67f, .nc2_5 = 7.78f, .nc4_0 = 8.89f,
                              .nc10 = 9.91f, .typ_size_um = 0.512f };
        c.noise_valid = true;
        c.noise = (noise_sample_t){ .laeq = 41.23f, .la_min = 35.61f, .la_max = 58.74f };
        c.send_sealevel_pressure = true;
        c.station_altitude_m = 50.0f;
    }
    // Full node over HTTPS, the others over HTTP, so both URL choices are covered.
    bool https = (kind == PAYLOAD_FULL);
    c.radmon        = (tx_target_t){ .use_https = https, .url_http = "http://radmon.example/r.php",
                                     .url_https = "https://radmon.example/r.php" };
    c.gmc           = (tx_target_t){ .url_http = "http://gmc.example/log2.asp" };
    c.thingspeak    = (tx_target_t){ .use_https = https, .url_http = "http://ts.example/update",
                                     .url_https = "https://ts.example/update" };
    c.thingspeak_pm = c.thingspeak;
    // Every character that would break a query string if it went out unencoded.
    strcpy(c.radmon_user, "user &+1");
    strcpy(c.radmon_password, "p%w&d+ x");
    strcpy(c.gmc_account_id, "12 &34");
    strcpy(c.gmc_geiger_id, "56+7%8");
    strcpy(c.thingspeak_api_key, "KEY&A+B%C D");
    strcpy(c.thingspeak_pm_api_key, "PM&A+B%C D");
    return c;
}

#define GOLDEN_FULL_MADAVI \
    "{\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"BME280_temperature\", \"value\": \"21.37\"},\n" \
    "  {\"value_type\": \"BME280_humidity\", \"value\": \"48.62\"},\n" \
    "  {\"value_type\": \"BME280_pressure\", \"value\": \"100873.25\"},\n" \
    "  {\"value_type\": \"SPS30_P0\", \"value\": \"1.11\"},\n" \
    "  {\"value_type\": \"SPS30_P2\", \"value\": \"2.22\"},\n" \
    "  {\"value_type\": \"SPS30_P4\", \"value\": \"3.33\"},\n" \
    "  {\"value_type\": \"SPS30_P1\", \"value\": \"4.44\"},\n" \
    "  {\"value_type\": \"SPS30_N05\", \"value\": \"5.56\"},\n" \
    "  {\"value_type\": \"SPS30_N1\", \"value\": \"6.67\"},\n" \
    "  {\"value_type\": \"SPS30_N25\", \"value\": \"7.78\"},\n" \
    "  {\"value_type\": \"SPS30_N4\", \"value\": \"8.89\"},\n" \
    "  {\"value_type\": \"SPS30_N10\", \"value\": \"9.91\"},\n" \
    "  {\"value_type\": \"SPS30_TS\", \"value\": \"0.512\"},\n" \
    "  {\"value_type\": \"SDS_P1\", \"value\": \"4.44\"},\n" \
    "  {\"value_type\": \"SDS_P2\", \"value\": \"2.22\"},\n" \
    "  {\"value_type\": \"DNMS_noise_LAeq\", \"value\": \"41.23\"},\n" \
    "  {\"value_type\": \"DNMS_noise_LA_min\", \"value\": \"35.61\"},\n" \
    "  {\"value_type\": \"DNMS_noise_LA_max\", \"value\": \"58.74\"},\n" \
    "  {\"value_type\": \"samples\", \"value\": \"237\"},\n" \
    "  {\"value_type\": \"min_micro\", \"value\": \"412\"},\n" \
    "  {\"value_type\": \"max_micro\", \"value\": \"2871034\"},\n" \
    "  {\"value_type\": \"signal\", \"value\": \"-67\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_FULL_SC_GEIGER \
    "{\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"counts_per_minute\", \"value\": \"95\"},\n" \
    "  {\"value_type\": \"hv_pulses\", \"value\": \"12\"},\n" \
    "  {\"value_type\": \"counts\", \"value\": \"237\"},\n" \
    "  {\"value_type\": \"sample_time_ms\", \"value\": \"150000\"},\n" \
    "  {\"value_type\": \"radiation_msi\", \"value\": \"0.000129\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_FULL_SC_BME \
    "{\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"temperature\", \"value\": \"21.37\"},\n" \
    "  {\"value_type\": \"humidity\", \"value\": \"48.62\"},\n" \
    "  {\"value_type\": \"pressure\", \"value\": \"100873.25\"},\n" \
    "  {\"value_type\": \"altitude\", \"value\": \"50.0\"},\n" \
    "  {\"value_type\": \"pressure_sealevel\", \"value\": \"101474.59\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_FULL_SC_PM \
    "{\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"P0\", \"value\": \"1.11\"},\n" \
    "  {\"value_type\": \"P2\", \"value\": \"2.22\"},\n" \
    "  {\"value_type\": \"P4\", \"value\": \"3.33\"},\n" \
    "  {\"value_type\": \"P1\", \"value\": \"4.44\"},\n" \
    "  {\"value_type\": \"N05\", \"value\": \"5.56\"},\n" \
    "  {\"value_type\": \"N1\", \"value\": \"6.67\"},\n" \
    "  {\"value_type\": \"N25\", \"value\": \"7.78\"},\n" \
    "  {\"value_type\": \"N4\", \"value\": \"8.89\"},\n" \
    "  {\"value_type\": \"N10\", \"value\": \"9.91\"},\n" \
    "  {\"value_type\": \"TS\", \"value\": \"0.512\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_FULL_SC_NOISE \
    "{\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"noise_LAeq\", \"value\": \"41.23\"},\n" \
    "  {\"value_type\": \"noise_LA_min\", \"value\": \"35.61\"},\n" \
    "  {\"value_type\": \"noise_LA_max\", \"value\": \"58.74\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_FULL_OSM \
    "{\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"Si22G_counts_per_minute\", \"value\": \"95\"},\n" \
    "  {\"value_type\": \"Si22G_hv_pulses\", \"value\": \"12\"},\n" \
    "  {\"value_type\": \"Si22G_counts\", \"value\": \"237\"},\n" \
    "  {\"value_type\": \"Si22G_sample_time_ms\", \"value\": \"150000\"},\n" \
    "  {\"value_type\": \"Si22G_radiation_msi\", \"value\": \"0.000129\"},\n" \
    "  {\"value_type\": \"samples\", \"value\": \"237\"},\n" \
    "  {\"value_type\": \"min_micro\", \"value\": \"412\"},\n" \
    "  {\"value_type\": \"max_micro\", \"value\": \"2871034\"},\n" \
    "  {\"value_type\": \"BME280_temperature\", \"value\": \"21.37\"},\n" \
    "  {\"value_type\": \"BME280_humidity\", \"value\": \"48.62\"},\n" \
    "  {\"value_type\": \"BME280_pressure\", \"value\": \"100873.25\"},\n" \
    "  {\"value_type\": \"SPS30_P0\", \"value\": \"1.11\"},\n" \
    "  {\"value_type\": \"SPS30_P2\", \"value\": \"2.22\"},\n" \
    "  {\"value_type\": \"SPS30_P4\", \"value\": \"3.33\"},\n" \
    "  {\"value_type\": \"SPS30_P1\", \"value\": \"4.44\"},\n" \
    "  {\"value_type\": \"SPS30_N05\", \"value\": \"5.56\"},\n" \
    "  {\"value_type\": \"SPS30_N1\", \"value\": \"6.67\"},\n" \
    "  {\"value_type\": \"SPS30_N25\", \"value\": \"7.78\"},\n" \
    "  {\"value_type\": \"SPS30_N4\", \"value\": \"8.89\"},\n" \
    "  {\"value_type\": \"SPS30_N10\", \"value\": \"9.91\"},\n" \
    "  {\"value_type\": \"SPS30_TS\", \"value\": \"0.512\"},\n" \
    "  {\"value_type\": \"DNMS_noise_LAeq\", \"value\": \"41.23\"},\n" \
    "  {\"value_type\": \"DNMS_noise_LA_min\", \"value\": \"35.61\"},\n" \
    "  {\"value_type\": \"DNMS_noise_LA_max\", \"value\": \"58.74\"},\n" \
    "  {\"value_type\": \"signal\", \"value\": \"-67\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_FULL_AQI \
    "{\n" \
    " \"esp8266id\": \"1234567\",\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"BME280_temperature\", \"value\": \"21.37\"},\n" \
    "  {\"value_type\": \"BME280_humidity\", \"value\": \"48.62\"},\n" \
    "  {\"value_type\": \"BME280_pressure\", \"value\": \"100873.25\"},\n" \
    "  {\"value_type\": \"SHT3X_temperature\", \"value\": \"21.37\"},\n" \
    "  {\"value_type\": \"SHT3X_humidity\", \"value\": \"48.62\"},\n" \
    "  {\"value_type\": \"BMP_pressure\", \"value\": \"100873.25\"},\n" \
    "  {\"value_type\": \"SPS30_P0\", \"value\": \"1.11\"},\n" \
    "  {\"value_type\": \"SPS30_P2\", \"value\": \"2.22\"},\n" \
    "  {\"value_type\": \"SPS30_P4\", \"value\": \"3.33\"},\n" \
    "  {\"value_type\": \"SPS30_P1\", \"value\": \"4.44\"},\n" \
    "  {\"value_type\": \"SPS30_N05\", \"value\": \"5.56\"},\n" \
    "  {\"value_type\": \"SPS30_N1\", \"value\": \"6.67\"},\n" \
    "  {\"value_type\": \"SPS30_N25\", \"value\": \"7.78\"},\n" \
    "  {\"value_type\": \"SPS30_N4\", \"value\": \"8.89\"},\n" \
    "  {\"value_type\": \"SPS30_N10\", \"value\": \"9.91\"},\n" \
    "  {\"value_type\": \"DNMS_noise_LAeq\", \"value\": \"41.23\"},\n" \
    "  {\"value_type\": \"signal\", \"value\": \"-67\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_FULL_RADMON \
    "https://radmon.example/r.php?function=submit&user=user%20%26%2B1&password=p%25w%26d%2B%20x&value=95&unit=CPM"

#define GOLDEN_FULL_GMC \
    "http://gmc.example/log2.asp?AID=12%20%2634&GID=56%2B7%258&CPM=95&ACPM=97&uSV=0.1287"

#define GOLDEN_FULL_THINGSPEAK \
    "https://ts.example/update?api_key=KEY%26A%2BB%25C%20D&field1=95&field2=0.1287&field3=97&field4=93&field5=21.37&field6=48.62&field7=1008.7"

#define GOLDEN_FULL_THINGSPEAK_PM \
    "https://ts.example/update?api_key=PM%26A%2BB%25C%20D&field1=1.11&field2=2.22&field3=3.33&field4=4.44&field8=0.51&field5=21.37&field6=48.62&field7=1008.7"

#define GOLDEN_ENV_ONLY_MADAVI \
    "{\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"BME280_temperature\", \"value\": \"21.37\"},\n" \
    "  {\"value_type\": \"BME280_humidity\", \"value\": \"48.62\"},\n" \
    "  {\"value_type\": \"BME280_pressure\", \"value\": \"100873.25\"},\n" \
    "  {\"value_type\": \"signal\", \"value\": \"-67\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_ENV_ONLY_SC_BME \
    "{\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"temperature\", \"value\": \"21.37\"},\n" \
    "  {\"value_type\": \"humidity\", \"value\": \"48.62\"},\n" \
    "  {\"value_type\": \"pressure\", \"value\": \"100873.25\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_ENV_ONLY_OSM \
    "{\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"BME280_temperature\", \"value\": \"21.37\"},\n" \
    "  {\"value_type\": \"BME280_humidity\", \"value\": \"48.62\"},\n" \
    "  {\"value_type\": \"BME280_pressure\", \"value\": \"100873.25\"},\n" \
    "  {\"value_type\": \"signal\", \"value\": \"-67\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_ENV_ONLY_AQI \
    "{\n" \
    " \"esp8266id\": \"1234567\",\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"BME280_temperature\", \"value\": \"21.37\"},\n" \
    "  {\"value_type\": \"BME280_humidity\", \"value\": \"48.62\"},\n" \
    "  {\"value_type\": \"BME280_pressure\", \"value\": \"100873.25\"},\n" \
    "  {\"value_type\": \"SHT3X_temperature\", \"value\": \"21.37\"},\n" \
    "  {\"value_type\": \"SHT3X_humidity\", \"value\": \"48.62\"},\n" \
    "  {\"value_type\": \"BMP_pressure\", \"value\": \"100873.25\"},\n" \
    "  {\"value_type\": \"signal\", \"value\": \"-67\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_ENV_ONLY_THINGSPEAK \
    "http://ts.example/update?api_key=KEY%26A%2BB%25C%20D&field1=0&field2=0.0000&field3=0&field4=0&field5=21.37&field6=48.62&field7=1008.7"

#define GOLDEN_COUNTS_ONLY_MADAVI \
    "{\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"samples\", \"value\": \"237\"},\n" \
    "  {\"value_type\": \"min_micro\", \"value\": \"412\"},\n" \
    "  {\"value_type\": \"max_micro\", \"value\": \"2871034\"},\n" \
    "  {\"value_type\": \"signal\", \"value\": \"-67\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_COUNTS_ONLY_SC_GEIGER \
    "{\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"counts_per_minute\", \"value\": \"95\"},\n" \
    "  {\"value_type\": \"hv_pulses\", \"value\": \"12\"},\n" \
    "  {\"value_type\": \"counts\", \"value\": \"237\"},\n" \
    "  {\"value_type\": \"sample_time_ms\", \"value\": \"150000\"},\n" \
    "  {\"value_type\": \"radiation_msi\", \"value\": \"0.000129\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_COUNTS_ONLY_OSM \
    "{\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"Si22G_counts_per_minute\", \"value\": \"95\"},\n" \
    "  {\"value_type\": \"Si22G_hv_pulses\", \"value\": \"12\"},\n" \
    "  {\"value_type\": \"Si22G_counts\", \"value\": \"237\"},\n" \
    "  {\"value_type\": \"Si22G_sample_time_ms\", \"value\": \"150000\"},\n" \
    "  {\"value_type\": \"Si22G_radiation_msi\", \"value\": \"0.000129\"},\n" \
    "  {\"value_type\": \"samples\", \"value\": \"237\"},\n" \
    "  {\"value_type\": \"min_micro\", \"value\": \"412\"},\n" \
    "  {\"value_type\": \"max_micro\", \"value\": \"2871034\"},\n" \
    "  {\"value_type\": \"signal\", \"value\": \"-67\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_COUNTS_ONLY_AQI \
    "{\n" \
    " \"esp8266id\": \"1234567\",\n" \
    " \"software_version\": \"V2.8.50\",\n" \
    " \"sensordatavalues\": [\n" \
    "  {\"value_type\": \"signal\", \"value\": \"-67\"}\n" \
    " ]\n" \
    "}"

#define GOLDEN_COUNTS_ONLY_RADMON \
    "http://radmon.example/r.php?function=submit&user=user%20%26%2B1&password=p%25w%26d%2B%20x&value=95&unit=CPM"

#define GOLDEN_COUNTS_ONLY_GMC \
    "http://gmc.example/log2.asp?AID=12%20%2634&GID=56%2B7%258&CPM=95&ACPM=97&uSV=0.1287"

#define GOLDEN_COUNTS_ONLY_THINGSPEAK \
    "http://ts.example/update?api_key=KEY%26A%2BB%25C%20D&field1=95&field2=0.1287&field3=97&field4=93"
