#pragma once

#include <inttypes.h>
#include <stdio.h>

inline int formatTimeStatusJson(
    int64_t unixUs, int64_t uptimeUs, int64_t lastSyncUptimeUs,
    char *buffer, size_t capacity
) {
    if (lastSyncUptimeUs < 0) {
        return snprintf(buffer, capacity,
            "{\"unix_time_us\":null,\"uptime_us\":%" PRId64
            ",\"ntp_synchronized\":false,\"last_sync_age_ms\":null}", uptimeUs);
    }
    return snprintf(buffer, capacity,
        "{\"unix_time_us\":%" PRId64 ",\"uptime_us\":%" PRId64
        ",\"ntp_synchronized\":true,\"last_sync_age_ms\":%" PRId64 "}",
        unixUs, uptimeUs, (uptimeUs - lastSyncUptimeUs) / 1000);
}
