#ifndef SRC_FC_MANAGERS_POSITION_HELPERS_ORBITRCHELPER_H_
#define SRC_FC_MANAGERS_POSITION_HELPERS_ORBITRCHELPER_H_

#include <stdint.h>

/* Radio orbit. The trim joystick (press and release) requests an orbit, the vario sets the radius, the face channel
 * sets face in or out. The orbit runs to completion or until the pilot touches a stick (the caller calls cancelOrbitRC()).
 * fcStatusData.isOrbitModeActive is set while the orbit runs and this helper is its only writer.
 * Radio defaults: centre one radius ahead of the nose, one iteration, no recentre. */
void updateOrbitRC(float dt);       // every position cycle: press detection. A press in LOCKED starts the orbit
void handleOrbitRC(float dt);       // LOCKED state while isOrbitModeActive(): steps the orbit and finishes it
uint8_t cancelOrbitRC(void);        // drops the request and cancels the orbit. 1 = an orbit was running

#define ORBIT_RC_RADIUS_MIN             3.0f    // m, vario at minimum
#define ORBIT_RC_RADIUS_MAX             10.0f   // m, vario at maximum
#define ORBIT_RC_RADIUS_RC_OFFSET       200     // vario raw units trimmed off the low end so the minimum radius is reachable
#define ORBIT_RC_SPEED                  3.0f    // m/s
#define ORBIT_RC_ITERATIONS             1
#define ORBIT_RC_RECENTER               0
#define ORBIT_RC_PRESS_DEBOUNCE_S       0.06f   // s, a press must hold this long (raise it if you see false triggers)
#define ORBIT_RC_RELEASE_DEBOUNCE_S     0.1f    // s, the trim must be centred this long before the next press counts

#endif
