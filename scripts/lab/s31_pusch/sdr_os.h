/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Synchronous host worker. No emulation of interrupts or radio timing. */
#pragma once
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include "sdkconfig.h"
#include "sdr_util.h"
#define sdr_malloc malloc
typedef int sdr_atomic_t;
typedef int sdr_atomic_val_t;
#define sdr_atomic_set(p,x) (*(p) = (x))
#define sdr_atomic_get(p) (*(p))
#define sdr_atomic_and(p,x) (*(p) &= (x))
#define sdr_atomic_or(p,x) (*(p) |= (x))
#define sdr_atomic_dec(p) (--*(p))
#define sdr_atomic_cas(p,o,n) ((*(p) == (o)) ? (*(p) = (n), 1) : 0)
#define sdr_cycles32() 0
/* The test sets the clock (HARQ soft-combining windows). */
extern uint64_t host_cycles;
#define sdr_cycles64() host_cycles
#define sdr_us_to_cycles(us) ((us) * 320)

#define sdr_cycles_to_us(cycles) ((cycles) / 320U)
