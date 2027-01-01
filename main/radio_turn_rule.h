#pragma once

/** @file
 *  @brief When may a radio transfer start (V2.8.15)? Pure functions, free of
 *  FreeRTOS, so the host tests can cover them.
 *
 *  Nodes that use WiFi uploads AND LoRaWAN keep the two from transmitting at
 *  the same time. The rule reuses the busy flags that already exist:
 *    - tx_is_idle()       (transmission.c) — no WiFi upload round running
 *                         or queued; already gates FTPS, the 24 h PSA
 *                         refresh, the gratuitous ARP and deferred restarts;
 *    - lorawan_on_air()   (lorawan.cpp, s_busy) — a LoRaWAN exchange (join
 *                         attempt, or uplink with its receive windows) is
 *                         running; the flag the OTA suspension waits on;
 *    - log_ftp_is_busy()  (log_ftp.c) — an FTPS log upload is running; since
 *                         V2.8.38 the OTA prep waits on it too (see
 *                         rt_ftps_may_start()).
 *  Each side publishes its own flag first and then checks the other's
 *  (seq-cst, the handshake lorawan.cpp already uses against the OTA
 *  suspension), so two transfers can never both decide to go.
 *
 *  Who yields: a LoRaWAN exchange and an FTPS upload back off when the other
 *  side is busy (clear their flag, retry later); a WiFi upload round, already
 *  marked busy, waits for a running exchange to end. A round therefore never
 *  waits more than one poll for an exchange that is itself waiting for the
 *  round (the exchange's brief publish-check-clear window) — no deadlock.
 *  A round with no upload target enabled doesn't wait at all (on a shared
 *  core it still runs only after the exchange: task_prio.h, V2.8.34).
 *
 *  Why at all: on the XIAO + Wio bench node (2026-10-21) four LoRaWAN
 *  exchanges failed with RADIOLIB_ERR_TX_TIMEOUT (-5), each in the same
 *  second as a Madavi HTTPS upload started; none in the days before. Both
 *  workers ran on CPU1 at the same priority then (since V2.8.34 the LoRaWAN
 *  worker is above it, task_prio.h); whether CPU contention or RF / power
 *  coupling was the cause is not proven, so the overlap itself goes.
 *
 *  FTPS and a WiFi upload round never overlap anyway: FTPS runs on the main
 *  task only when tx_is_idle(), and no new round starts while it runs (the
 *  rounds are started by the same main task).
 */

#include <stdbool.h>

/** @brief A LoRaWAN exchange may go: no WiFi upload round running or
 *         queued, and no FTPS upload running. */
static inline bool rt_lorawan_may_start(bool tx_idle, bool ftps_busy) {
    return tx_idle && !ftps_busy;
}

/** @brief An FTPS upload may go: the existing tx_is_idle() rule, no LoRaWAN
 *         exchange on air, and no firmware update in progress.
 *
 *  V2.8.38: @p ota_in_progress is main_ota_in_progress(). The caller publishes
 *  log_ftp_is_busy() first and then reads it; update_post() sets the OTA flag
 *  first and then waits while log_ftp_is_busy() (seq-cst on both sides, the
 *  same handshake as tx_task() against the OTA). So an upload either started
 *  before the OTA and the OTA waits for it, or it sees the flag and backs off.
 *  Before, an upload could still start after the OTA's wait for the upload
 *  round had ended (while a round runs tx_idle already holds it back) and
 *  before log_ftp_pause() — the poll gap and the LoRaWAN wait in between.
 *
 *  @param tx_idle          tx_is_idle(): no WiFi upload round running or queued
 *  @param on_air           lorawan_on_air(): a LoRaWAN exchange is running
 *  @param ota_in_progress  main_ota_in_progress(): POST /update is being handled,
 *                          or has succeeded and the reboot is due
 */
static inline bool rt_ftps_may_start(bool tx_idle, bool on_air, bool ota_in_progress) {
    return tx_idle && !on_air && !ota_in_progress;
}

/** @brief A WiFi upload round (already marked busy) may run: no LoRaWAN
 *         exchange on air. */
static inline bool rt_tx_round_may_start(bool on_air) {
    return !on_air;
}
