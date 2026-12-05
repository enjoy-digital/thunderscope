/* SPDX-License-Identifier: BSD-2-Clause
 *
 * Helpers shared by the Thunderscope tools.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 */

#ifndef TS_CLI_H
#define TS_CLI_H

#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>

#include "thunderscope.h"

/* "1e6", "10M", "2.5k", "100m", "20u"... */
static inline double ts_parse_value(const char *s)
{
    char *end;
    double v = strtod(s, &end);
    switch (*end) {
    case 'G': v *= 1e9;  break;
    case 'M': v *= 1e6;  break;
    case 'k': case 'K': v *= 1e3; break;
    case 'm': v *= 1e-3; break;
    case 'u': v *= 1e-6; break;
    case 'n': v *= 1e-9; break;
    default: break;
    }
    return v;
}

static inline int ts_parse_mode(const char *s)
{
    if (!strcasecmp(s, "sample")) return TS_MODE_SAMPLE;
    if (!strcasecmp(s, "peak"))   return TS_MODE_PEAK;
    if (!strcasecmp(s, "hires"))  return TS_MODE_HIRES;
    return -1;
}

static inline int ts_parse_trigger_type(const char *s)
{
    if (!strcasecmp(s, "rising"))  return TS_TRIGGER_RISING;
    if (!strcasecmp(s, "falling")) return TS_TRIGGER_FALLING;
    if (!strcasecmp(s, "both"))    return TS_TRIGGER_BOTH;
    if (!strcasecmp(s, "enter"))   return TS_TRIGGER_ENTER;
    if (!strcasecmp(s, "exit"))    return TS_TRIGGER_EXIT;
    return -1;
}

/* "1", "1,3", "1-4", "1234": mask of channels (bit 0: CH1). */
static inline int ts_parse_channels(const char *s)
{
    int mask = 0, last = -1, range = 0;
    for (; *s; s++) {
        if (*s >= '1' && *s <= '0' + TS_CHANNELS) {
            int ch = *s - '1', i;
            if (range && last >= 0)
                for (i = last; i <= ch; i++)
                    mask |= 1 << i;
            mask |= 1 << ch;
            last  = ch;
            range = 0;
        } else if (*s == '-') {
            range = 1;
        } else if (*s != ',') {
            return -1;
        }
    }
    return mask ? mask : -1;
}

#endif /* TS_CLI_H */
