#ifndef PLATFORM_H
#define PLATFORM_H

/* The only place components learn about their environment.
 * Target: FreeRTOS critical sections (BASEPRI) and configASSERT.
 * Host tests (-DTHERMAL_HOST_TEST): single-threaded, so no-ops and abort(). */
#ifdef THERMAL_HOST_TEST
#include <stdlib.h>
#define PLATFORM_CRITICAL_ENTER() ((void)0)
#define PLATFORM_CRITICAL_EXIT()  ((void)0)
#define PLATFORM_ASSERT(Condition) \
    do { if (!(Condition)) { abort(); } } while (0)
#else
#include "FreeRTOS.h"
#include "task.h"
/* Task context only: none of the component calls that use these run in an ISR. */
#define PLATFORM_CRITICAL_ENTER() taskENTER_CRITICAL()
#define PLATFORM_CRITICAL_EXIT()  taskEXIT_CRITICAL()
#define PLATFORM_ASSERT(Condition) configASSERT(Condition)
#endif

#endif
