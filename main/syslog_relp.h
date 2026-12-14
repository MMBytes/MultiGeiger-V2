#pragma once

/** @file
 *  @brief Syslog over RELP: the sender task (V2.8.42).
 *
 *  In RELP mode syslog_emit() does no I/O; it only wakes this task, which sends
 *  the log ring oldest first through relp_session.c and resends from the last
 *  confirmed line after any outage. Built only where HAL_HAS_SYSLOG_RELP
 *  (PSRAM boards); callers include this header and call it under the same
 *  #if, so a board without RELP fails to compile instead of calling a stub.
 */

#include <stdbool.h>
#include <stdint.h>

#include "hal.h"
#include "relp_session.h"   // relp_stats_t

#ifdef __cplusplus
extern "C" {
#endif

#if HAL_HAS_SYSLOG_RELP

/** @brief Start the sender task (once). @return false if it could not be created. */
bool syslog_relp_start(const char *host, uint16_t port, const char *hostname);

/** @brief Wake the sender: a new line is in the ring. Non-blocking, safe under
 *         the applog mutex (called from syslog_emit()). */
void syslog_relp_notify(void);

/** @brief True once the sender task exists. */
bool syslog_relp_running(void);

/** @brief Before a planned restart: let the sender deliver what is left (also
 *         lines logged right now), then close the session. Waits at most
 *         RELP_DRAIN_CALLER_WAIT_MS;
 *         returns at once when the sender does not run. Called by the main task. */
void syslog_relp_drain(void);

/** @brief Counters for the stats line (plain 32-bit values, read without a lock). */
relp_stats_t syslog_relp_get_stats(void);

#endif  // HAL_HAS_SYSLOG_RELP

#ifdef __cplusplus
}
#endif
