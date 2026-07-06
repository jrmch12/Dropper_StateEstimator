/**
 * Standalone stub for DropperEKF project.
 * Replaces PX4's logging subsystem with simple fprintf wrappers.
 *
 * Original copyright: Copyright (C) 2015-2016 PX4 Development Team (BSD-3-Clause).
 * Modified for DropperEKF (DropperOS project) — standalone build without PX4.
 */

#pragma once

#include <cstdio>

#define PX4_DEBUG(FMT, ...)   fprintf(stderr, "[DEBUG] " FMT "\n", ##__VA_ARGS__)
#define PX4_INFO(FMT, ...)    fprintf(stderr, "[INFO]  " FMT "\n", ##__VA_ARGS__)
#define PX4_INFO_RAW(FMT, ...) fprintf(stderr, FMT, ##__VA_ARGS__)
#define PX4_WARN(FMT, ...)    fprintf(stderr, "[WARN]  " FMT "\n", ##__VA_ARGS__)
#define PX4_ERR(FMT, ...)     fprintf(stderr, "[ERROR] " FMT "\n", ##__VA_ARGS__)
#define PX4_PANIC(FMT, ...)   fprintf(stderr, "[PANIC] " FMT "\n", ##__VA_ARGS__)

/* ECL_* macros — used directly by the EKF code */
#ifndef ECL_INFO
#define ECL_INFO(FMT, ...)    fprintf(stderr, "[ECL INFO]  " FMT "\n", ##__VA_ARGS__)
#endif
#ifndef ECL_WARN
#define ECL_WARN(FMT, ...)    fprintf(stderr, "[ECL WARN]  " FMT "\n", ##__VA_ARGS__)
#endif
#ifndef ECL_ERR
#define ECL_ERR(FMT, ...)     fprintf(stderr, "[ECL ERROR] " FMT "\n", ##__VA_ARGS__)
#endif
#ifndef ECL_DEBUG
#define ECL_DEBUG(FMT, ...)   fprintf(stderr, "[ECL DEBUG] " FMT "\n", ##__VA_ARGS__)
#endif
