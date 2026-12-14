// V2.8.42: the RFC 5424 frame of one log line, moved out of syslog.c's
// emit_frame() unchanged so the RELP sender builds the same bytes as the UDP
// path. Pure (no ESP-IDF): host-tested in test/test_main.c.

#include "syslog_frame.h"

#include <stdio.h>

int syslog_frame_format(char *buf, size_t size, const char *ts, const char *hostname,
                        const char *prefix, const char *line, size_t len) {
    // Strip trailing newlines — rsyslog adds its own.
    while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
        len--;
    }
    if (len == 0 || size == 0) return 0;

    // Severity from the ESP_LOG level prefix. ESP_LOG output looks like:
    //   "I (HH:MM:SS.mmm) tag: text\n"
    // so the first char encodes the level. Default to info on anything else.
    int severity;
    switch (line[0]) {
        case 'E': severity = 3; break;   // error
        case 'W': severity = 4; break;   // warning
        case 'D': severity = 7; break;   // debug
        case 'V': severity = 7; break;   // verbose -> debug
        default:  severity = 6; break;   // info
    }
    const int priority = 16 * 8 + severity;    // facility = local0

    // RFC 5424: <PRI>1 SP TIMESTAMP SP HOSTNAME SP APP-NAME SP PROCID SP
    //           MSGID SP STRUCTURED-DATA SP MSG. APP-NAME "geiger"; PROCID,
    //           MSGID and STRUCTURED-DATA are all NILVALUE ("-"). The prefix
    //           ("boot " for replayed lines, "" live) goes in front of MSG.
    int n = snprintf(buf, size, "<%d>1 %s %s geiger - - - %s%.*s",
                     priority, ts, hostname, prefix, (int)len, line);
    if (n <= 0) return 0;
    // V2.5.20: clamp on truncation instead of dropping the frame — a cut log
    // line on the server beats a missing one.
    if (n >= (int)size) n = (int)size - 1;
    return n;
}
