#pragma once

/** @file
 *  @brief The texts the upload targets receive: JSON bodies and GET URLs (V2.8.51).
 *
 *  Pure functions of the upload context: no network, no globals. Most servers
 *  answer 200/201 even for a misnamed field, so a wrong payload does not show in
 *  the log. They live outside transmission.c so that the host tests can compare
 *  them with the texts older versions sent (test/golden_payloads.h).
 *
 *  Every function writes a NUL-terminated text of at most `cap` bytes. A text
 *  that does not fit is cut off, never written past the end.
 */

#include <stdbool.h>
#include <stddef.h>

#include "transmission.h"   // tx_context_t

/** @brief Madavi: one combined body (T/H/P, PM, noise, pulse stats, signal). */
void tx_build_madavi_body(const tx_context_t *c, char *buf, size_t cap);

/** @brief sensor.community X-PIN 19: radiation. */
void tx_build_sensorc_geiger_body(const tx_context_t *c, char *buf, size_t cap);

/** @brief sensor.community X-PIN 11: temperature, humidity, pressure (in Pa). */
void tx_build_sensorc_bme_body(const tx_context_t *c, char *buf, size_t cap);

/** @brief sensor.community X-PIN 1: particulate matter. */
void tx_build_sensorc_pm_body(const tx_context_t *c, char *buf, size_t cap);

/** @brief sensor.community X-PIN 15: noise. */
void tx_build_sensorc_noise_body(const tx_context_t *c, char *buf, size_t cap);

/** @brief openSenseMap and aqi.eco: combined Luftdaten-style body.
 *  @param for_aqi  true = aqi.eco (numeric esp8266id, only the fields it maps,
 *                  plus alias names for T/H/P); false = openSenseMap. */
void tx_build_luftdaten_body(const tx_context_t *c, char *buf, size_t cap, bool for_aqi);

/** @brief Radmon GET URL, credentials percent-encoded. */
void tx_build_radmon_url(const tx_context_t *c, char *url, size_t cap);

/** @brief GMCMap GET URL, both IDs percent-encoded. */
void tx_build_gmc_url(const tx_context_t *c, char *url, size_t cap);

/** @brief ThingSpeak GET URL of the radiation channel. */
void tx_build_thingspeak_url(const tx_context_t *c, char *url, size_t cap);

/** @brief ThingSpeak GET URL of the particulate-matter channel. Needs pm_valid. */
void tx_build_thingspeak_pm_url(const tx_context_t *c, char *url, size_t cap);
