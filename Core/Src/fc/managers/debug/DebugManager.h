#ifndef SRC_FC_MANAGERS_DEBUG_DEBUGMANAGER_H_
#define SRC_FC_MANAGERS_DEBUG_DEBUGMANAGER_H_
#include <stdint.h>

#define DEBUG_TASK_FREQUENCY 20.0f

/* Execution time measurement (debugTiming). Set to 0 to compile it out completely. */
#define DEBUG_TIMING_ENABLED 0
#define DEBUG_TIMING_REPORT_PERIOD 1.0f   // seconds covered by each report line

#if DEBUG_TIMING_ENABLED == 1
#include "stm32h7xx.h"

typedef struct {
	uint64_t totalCycles;
	uint32_t maxCycles;
	uint32_t count;
} DEBUG_TIMING_DATA;

extern DEBUG_TIMING_DATA debugTimingAttitude;      // doAttitudeManagement, only the passes that processed a gyro sample
extern DEBUG_TIMING_DATA debugTimingRateControl;   // attRateControlTimerCallback

/* Inline, so the measurement itself does not add a call into flash */
static inline void debugTimingRecord(DEBUG_TIMING_DATA *timing, uint32_t startCycles) {
	uint32_t cycles = DWT->CYCCNT - startCycles;
	timing->totalCycles += cycles;
	timing->count++;
	if (cycles > timing->maxCycles) {
		timing->maxCycles = cycles;
	}
}

#define DEBUG_TIMING_START(name) uint32_t name = DWT->CYCCNT
#define DEBUG_TIMING_END(name, timing) debugTimingRecord(&(timing), (name))
#else
#define DEBUG_TIMING_START(name) ((void) 0)
#define DEBUG_TIMING_END(name, timing) ((void) 0)
#endif

uint8_t isDebugEnabled(void);
uint8_t initDebugManager(void);
void doDebugManagement(float dt);

#endif
