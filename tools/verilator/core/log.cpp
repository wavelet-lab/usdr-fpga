// SPDX-License-Identifier: MIT

#include "log.h"

#include <cstdarg>
#include <cstdio>

namespace vsim {

int g_log_level = LOG_INFO;
uint64_t g_log_time_ps = 0;

void log_write(int level, const char* tag, const char* fmt, ...)
{
    static const char* const names[] = { "ERR ", "WARN", "INFO", "DBG ", "TRC " };
    char buf[1024];
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    fprintf(stderr, "[%12.3f us] %s %-6s %s\n", g_log_time_ps / 1e6,
            names[level < 0 ? 0 : level > 4 ? 4 : level], tag, buf);
}

}
