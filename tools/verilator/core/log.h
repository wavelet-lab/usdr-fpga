// SPDX-License-Identifier: MIT
//
// Minimal logging for the simulation daemon.

#ifndef VSIM_CORE_LOG_H
#define VSIM_CORE_LOG_H

#include <cstdint>

namespace vsim {

enum LogLevel { LOG_ERROR = 0, LOG_WARN = 1, LOG_INFO = 2, LOG_DEBUG = 3, LOG_TRACE = 4 };

extern int g_log_level;

// Simulation time for the log prefix; set by the kernel on every step.
extern uint64_t g_log_time_ps;

void log_write(int level, const char* tag, const char* fmt, ...) __attribute__((format(printf, 3, 4)));

}

#define VLOG(level, tag, ...) \
    do { if ((level) <= ::vsim::g_log_level) ::vsim::log_write((level), (tag), __VA_ARGS__); } while (0)

#define VERR(tag, ...)   VLOG(::vsim::LOG_ERROR, tag, __VA_ARGS__)
#define VWARN(tag, ...)  VLOG(::vsim::LOG_WARN,  tag, __VA_ARGS__)
#define VINFO(tag, ...)  VLOG(::vsim::LOG_INFO,  tag, __VA_ARGS__)
#define VDBG(tag, ...)   VLOG(::vsim::LOG_DEBUG, tag, __VA_ARGS__)
#define VTRACE(tag, ...) VLOG(::vsim::LOG_TRACE, tag, __VA_ARGS__)

#endif
