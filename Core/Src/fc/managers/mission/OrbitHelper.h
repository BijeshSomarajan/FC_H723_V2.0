#ifndef SRC_FC_MANAGERS_POSITION_HELPERS_ORBITHELPER_H_
#define SRC_FC_MANAGERS_POSITION_HELPERS_ORBITHELPER_H_

#include <stdint.h>

/* Orbit: flies a circle around a centre point with the nose on the centre (face in) or away from it (face out).
 * Sequence: entry to the circle, align the nose, orbit, settle, optionally fly to the centre, restore the original heading.
 * The helper knows nothing about RC, missions or the position manager's hold state. Callers start it, step it with
 * handleOrbit() every position cycle, and read isOrbitActive() / isOrbitComplete(). */

typedef struct {
	float radius;          // m, mandatory
	float speed;           // m/s, mandatory (orbit speed is further limited by lateral acceleration and the heading slew rate)
	uint8_t ccw;           // mandatory: 1 = counter-clockwise seen from above
	uint8_t faceOut;       // optional, default 0 = face in (nose on the centre). 1 = face out (nose away from the centre)
	uint8_t hasCenter;     // optional: 0 = the centre is one radius ahead of the current nose heading
	float centerX;         // local frame, metres from home (x north, y east). Used when hasCenter = 1
	float centerY;
	uint8_t recenter;      // mandatory: 1 = fly to the centre after the last iteration, 0 = stay at the orbit end point
	uint8_t iterations;    // mandatory
} ORBIT_PARAMS;

void initOrbitHelper(void);
uint8_t startOrbit(const ORBIT_PARAMS *params);   // validates and begins. 1 = accepted, 0 = rejected (code logged)
void handleOrbit(float dt);                       // one step. No-op while idle
uint8_t isOrbitActive(void);                      // started and not yet finished or cancelled
uint8_t isOrbitComplete(void);                    // finished normally. Latched until the next startOrbit() or cancelOrbit()
uint8_t cancelOrbit(void);                        // resets the states and cancels any heading command. 1 = it was running
uint8_t getOrbitPhase(void);                      // for logging

#define ORBIT_MIN_RADIUS            3.0f    // m
#define ORBIT_MAX_RADIUS            10.0f   // m
#define ORBIT_MAX_ITERATIONS        10
#define ORBIT_MAX_ARC               650.0f  // m, total orbit path: 10 iterations at the maximum radius is 628 m
#define ORBIT_MAX_ENTRY_DIST        60.0f   // m, max distance from the drone to the entry point
#define ORBIT_SPEED_MIN             0.5f    // m/s
#define ORBIT_SPEED_MAX             5.0f    // m/s

#define ORBIT_BRAKE_DECEL           0.75f   // m/s², the start/end of the orbit (same as the mission's POSITION_MISSION_BRAKE_DECEL)
#define ORBIT_FF_ACC_MAX            1.0f    // m/s², acceleration feedforward cap
#define ORBIT_LAT_ACC               0.8f    // m/s², orbit speed <= sqrt(a*R). Keep <= ORBIT_FF_ACC_MAX
#define ORBIT_YAW_FRACTION          0.8f    // orbit rate <= this fraction of the heading slew rate
#define ORBIT_RADIAL_KP             0.5f    // 1/s
#define ORBIT_RADIAL_VMAX           1.0f    // m/s
#define ORBIT_MIN_DIST              0.5f    // m, direction to the centre is undefined closer than this
#define ORBIT_ARC_STOP              0.15f   // m, start and end speed profiles reach zero this far from the ends
#define ORBIT_DONE_ARC              0.5f    // m
#define ORBIT_DONE_SPEED            0.5f    // m/s
#define ORBIT_CMD_TAU               0.1f    // s, smoothing of the orbit velocity setpoint

/* Speed cap for the recentre leg only (the entry leg keeps the requested speed). 0 = no cap. */
#define ORBIT_RECENTER_MAX_SPEED    1.0f    // m/s
/* Recentre cut-off: allowed time = MARGIN + FACTOR * (leg length / speed). Then the orbit switches to position hold and carries on with the restore */
#define ORBIT_RECENTER_TIME_MARGIN  5.0f    // s
#define ORBIT_RECENTER_TIME_FACTOR  2.0f
#define ORBIT_RECENTER_HOLD_MAX_DIST 1.0f   // m, after a cut-off the hold is on the centre if the drone is within this, else where it is
/* Entry cut-off: allowed time = MARGIN + FACTOR * (leg length / the speed the navigation flies). If the drone has not reached the entry point by then
 * the orbit is aborted: the circle is never started with an offset. The caller brings the drone to a controlled stop */
#define ORBIT_ENTRY_TIME_MARGIN     10.0f   // s
#define ORBIT_ENTRY_TIME_FACTOR     2.0f

/* Entry and centre legs are flown by the mission navigation (MissionNavigationHelper): same speed profile, cross-track and capture test as a waypoint.
 * The leg speed is limited to the mission cruise speed. */

/* Heading */
#define ORBIT_TURN_RATE             40.0f   // deg/s, the entry, align and restore turns. The orbit itself keeps the default rate, which limits its speed
#define ORBIT_HDG_FULL_DEG          10.0f   // orbit at full speed below this nose error
#define ORBIT_HDG_ZERO_DEG          30.0f   // orbit speed falls to zero at this nose error
#define ORBIT_HDG_TRACK_K           1.0f    // 1/s, how strongly the model-driven nose target follows the measured bearing

/* Settle after the last iteration */
#define ORBIT_SETTLE_SPEED          0.4f    // m/s, wind-tolerant: the next step is a leg or a hold, both of which close the position error
#define ORBIT_SETTLE_TIME           0.3f    // s

#endif
