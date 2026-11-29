#ifndef SRC_FC_MANAGERS_POSITION_HELPERS_ORBITMISSIONOPHELPER_H_
#define SRC_FC_MANAGERS_POSITION_HELPERS_ORBITMISSIONOPHELPER_H_

#include <stdint.h>

#include "OrbitHelper.h"

/* Mission operation: orbit through the current waypoint. The drone is on the waypoint when the operation starts, and the waypoint
 * is a point of the circle, as in the radio orbit: the centre is one radius ahead of the nose. There is no recentre, the orbit
 * ends where it started and the mission continues from there.
 *
 * Packed operation value (a float holding an integer, 23 bits used, exact in float32):
 *   bits 0-9    radius in 0.1 m
 *   bits 10-14  iterations (0 reads as 1)
 *   bit  15     direction: 1 = counter-clockwise
 *   bits 16-21  speed in 0.1 m/s (0 = not given: the waypoint's own speed)
 *   bit  22     face: 1 = face out (default 0 = face in)
 *   bit  23     reserved, must be 0
 * Encode: value = (faceOut << 22) | (speed10 << 16) | (ccw << 15) | (iterations << 10) | radius10 */
#define ORBIT_VALUE_RADIUS_MASK     0x000003FFu
#define ORBIT_VALUE_ITER_SHIFT      10
#define ORBIT_VALUE_ITER_MASK       0x1Fu
#define ORBIT_VALUE_DIR_BIT         0x00008000u
#define ORBIT_VALUE_SPEED_SHIFT     16
#define ORBIT_VALUE_SPEED_MASK      0x3Fu
#define ORBIT_VALUE_FACE_BIT        0x00400000u
#define ORBIT_VALUE_RESERVED_MASK   0xFF800000u

uint8_t decodeOrbitValue(float value, ORBIT_PARAMS *params);   // fills radius, speed (0 = not given), ccw, faceOut, iterations
uint8_t startOrbitOperation(float value, double wpLat, double wpLon, float wpSpeed);   // 1 = accepted. Rejected: the operation is skipped
uint8_t isOrbitOperationComplete(float dt);    // steps the orbit. 1 when the operation is over (finished, cancelled or nothing running)
void cancelOrbitOperation(void);               // mission reset: cancels the orbit and brings the drone to a controlled stop

#endif
