/*

  odrive_can.c - drives ODrive brushless controllers over CAN (CAN Simple protocol)
                 in place of physical step/dir output.

  Part of grblHAL

  This file is a project-specific addition, not part of upstream grblHAL.

  --- How this fits into grblHAL --------------------------------------------

  grblHAL's planner and step-pulse generator in grbl/stepper.c are left
  completely untouched: they still do all the acceleration/junction/look-ahead
  math, and they still increment sys.position[axis] in real time, one step at
  a time, exactly as they would for physical stepper motors (see the Bresenham
  loop in stepper.c around st_prep_segment()/stepper_driver_interrupt_handler).

  sys.position[axis] is therefore already the exact "virtual step count" this
  file needs - there is no separate position accumulator to keep in sync by
  hand, and it is automatically correct across homing, G92, soft resets etc.
  because it is grblHAL's own single source of truth.

  All this file does is, at a fixed rate (ODRIVE_CAN_UPDATE_INTERVAL_MS),
  convert that step count into revolutions and send it to the matching ODrive
  as a Set_Input_Pos CAN Simple message, together with a velocity feedforward
  term. It also listens for each ODrive's heartbeat message to know whether it
  is safe to command motion at all.

  --- Why velocity feedforward ----------------------------------------------

  A position setpoint streamed over CAN is a staircase: the ODrive holds the
  last value until the next frame arrives. With no feedforward the drive sees
  a step in position error at every frame, spikes torque to chase it, then
  coasts until the next one - which is exactly what "choppy" motion feels
  like. The size of that staircase tread is (velocity * interval), so at
  5 turns/s and a 10 ms interval it is 0.05 turns, or ~820 counts on a 16384
  CPR encoder. That is enormous.

  The vel_ff field of Set_Input_Pos is added straight into the velocity
  controller's setpoint, downstream of the position loop. Telling the drive
  "you are also supposed to be moving at X turns/s" makes it keep moving
  smoothly between position frames instead of decelerating toward a stale
  target. What is left over is only the *acceleration* term, roughly
  (accel * interval^2 / 2) - at 50 turns/s^2 and 5 ms that is 6e-4 turns,
  about 10 encoder counts. Two orders of magnitude smaller.

  The velocity sent is the average over the interval that just elapsed,
  measured from the change in sys.position. Note that this is the velocity at
  the *midpoint* of that interval, so it lags true instantaneous velocity by
  interval/2 - during constant-speed segments the error is zero, and during
  acceleration it is (accel * interval / 2), small enough not to matter here.
  Extrapolating to remove that lag was deliberately not done: it amplifies
  quantisation noise more than it buys in accuracy.

  --- Required ODrive configuration ------------------------------------------

      axis.controller.config.control_mode = CONTROL_MODE_POSITION_CONTROL (3)
      axis.controller.config.input_mode   = INPUT_MODE_PASSTHROUGH        (1)

  INPUT_MODE_PASSTHROUGH is the correct choice and the other candidates are
  not close:

    - INPUT_MODE_TRAP_TRAJ makes the ODrive plan its own trapezoidal move to
      each incoming setpoint. grblHAL has *already* planned the trajectory,
      with look-ahead and junction deviation; at this update rate the drive
      would abandon and re-plan every few ms, never completing a trajectory,
      and it would do so independently per axis - which destroys X/Y
      coordination on anything that is not an axis-aligned straight line.

    - INPUT_MODE_POS_FILTER smooths the staircase but does it with a low-pass
      filter, so it adds phase lag that grows with velocity. On a CNC that lag
      is contour error, and any mismatch between the X and Y axes (different
      inertia, different tuning) turns into path deviation on every arc and
      diagonal. Feedforward buys the same smoothness without the lag.

  Also make sure axis.controller.config.vel_limit is comfortably above the
  fastest velocity this file will ever command, since it clamps the velocity
  controller and the axis will silently fall behind if it is set too low.

  --- What this file deliberately does NOT do --------------------------------

  It never sends Set_Axis_State to request closed-loop control. Per project
  requirements, the ODrives are expected to reach AXIS_STATE_CLOSED_LOOP_CONTROL
  on their own (calibration/enable is handled outside grblHAL); this file only
  *waits* for that to happen (via heartbeat) before allowing grblHAL to leave
  the alarm state, and it re-raises Alarm_MotorFault immediately if an axis
  ever drops out of closed-loop control (fault, e-stop, heartbeat timeout)
  while running.

  It does not yet feed ODrive encoder feedback back into grblHAL (no closed
  loop from the ODrive's actual position back into sys.position) - grblHAL
  trusts its own commanded position, same as it would with open-loop steppers.

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.

*/

#include "driver.h"

#ifndef ODRIVE_CAN_ENABLE
#define ODRIVE_CAN_ENABLE 0
#endif

#if ODRIVE_CAN_ENABLE

#include <string.h>

#include "odrive_can.h"

#include "grbl/hal.h"
#include "grbl/task.h"
#include "grbl/canbus.h"
#include "grbl/system.h"
#include "grbl/alarms.h"
#include "grbl/state_machine.h"
#include "grbl/nuts_bolts.h"

#ifndef ODRIVE_X_NODE_ID
#define ODRIVE_X_NODE_ID 0
#endif
#ifndef ODRIVE_Y_NODE_ID
#define ODRIVE_Y_NODE_ID 1
#endif

// Virtual steps per motor revolution. Worth matching to the encoder's counts
// per revolution: finer buys nothing the drive can actually resolve, coarser
// throws away resolution and puts a quantisation staircase into the commanded
// position on top of the update-rate staircase.
#ifndef ODRIVE_STEPS_PER_REV
#define ODRIVE_STEPS_PER_REV 16384
#endif

// Position command rate. The floor here is set by grblHAL's CAN layer, not by
// the bus: canbus_poll() in grbl/canbus.c dequeues exactly ONE message per 1 ms
// systick, so the whole system can sustain 1000 frames/s total. Two axes means
// two frames per cycle, so the average load is (2 / interval) frames per ms and
// the interval must stay meaningfully above 2 ms or the 8-entry TX ring (7
// usable) backs up and canbus_queue_tx() starts silently dropping frames.
//
//   10 ms -> 0.2 frames/ms   very safe, but visibly choppy without feedforward
//    5 ms -> 0.4 frames/ms   default: smooth, 60% headroom
//    4 ms -> 0.5 frames/ms   fine
//    3 ms -> 0.67 frames/ms  tight; one stalled foreground pass eats the margin
//    2 ms -> 1.0 frames/ms   saturated, do not use
//
// Bus bandwidth is not the constraint: an 8-byte standard-ID frame is ~111 bits
// worst case, so at 500 kbit/s two frames every 5 ms is under 9% bus load.
#ifndef ODRIVE_CAN_UPDATE_INTERVAL_MS
#define ODRIVE_CAN_UPDATE_INTERVAL_MS 5 // 200 Hz
#endif

#if ODRIVE_CAN_UPDATE_INTERVAL_MS < 3
#error "ODRIVE_CAN_UPDATE_INTERVAL_MS is too low: grbl/canbus.c drains only one CAN TX message per 1 ms systick, so two axes cannot be sustained below ~3 ms. See the comment above."
#endif

#ifndef ODRIVE_HEARTBEAT_TIMEOUT_MS
#define ODRIVE_HEARTBEAT_TIMEOUT_MS 500 // treat a silent ODrive as not-ready
#endif
#ifndef ODRIVE_REQUIRE_HEARTBEAT
#define ODRIVE_REQUIRE_HEARTBEAT 1 // 0 = skip the closed-loop confirmation gate entirely (bench-test bypass, see below)
#endif

// If an update interval ever runs longer than this, the average velocity over
// it is no longer representative of the velocity right now, so no feedforward
// is sent for that cycle rather than a misleading one. Systick tasks are
// dispatched from the foreground loop on a best-effort 1 ms cadence, so a long
// gap is unusual but not impossible.
#ifndef ODRIVE_VEL_FF_MAX_DT_MS
#define ODRIVE_VEL_FF_MAX_DT_MS 50
#endif

// Soft limits, in motor revolutions - checked against the commanded position
// every time it is about to be sent, independent of grblHAL's own mm-based
// $130/$131 soft limits (which need homing to mean anything). A violation
// parks the axes at the limit and raises Alarm_SoftLimit. Override in my_machine.h.
#ifndef ODRIVE_X_MIN_REV
#define ODRIVE_X_MIN_REV -1000.0f
#endif
#ifndef ODRIVE_X_MAX_REV
#define ODRIVE_X_MAX_REV  1000.0f
#endif
#ifndef ODRIVE_Y_MIN_REV
#define ODRIVE_Y_MIN_REV -1000.0f
#endif
#ifndef ODRIVE_Y_MAX_REV
#define ODRIVE_Y_MAX_REV  1000.0f
#endif

// ODrive CAN Simple protocol command IDs (constant across recent firmware).
// CAN arbitration id = (node_id << 5) | cmd_id.
#define ODRIVE_CMD_HEARTBEAT      0x001
#define ODRIVE_CMD_SET_AXIS_STATE 0x007 // defined for reference - not sent by this file, see header comment
#define ODRIVE_CMD_SET_INPUT_POS  0x00C

#define ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL 8

// Set_Input_Pos vel_ff is an int16 in units of 0.001 turns/s, so the field
// saturates at +/-32.767 turns/s (~1966 rpm). Commanding past that is not an
// error - the position setpoint still gets there - the feedforward just stops
// helping, so smoothness degrades toward the no-feedforward case.
#define ODRIVE_VEL_FF_SCALE  1000.0f
#define ODRIVE_VEL_FF_MAX    32767L
#define ODRIVE_VEL_FF_MIN  (-32768L)

// Constant-folded by the compiler into a multiply, so the per-cycle position
// conversion costs a VMUL rather than a 14-cycle VDIV.
#define ODRIVE_STEPS_TO_TURNS (1.0f / (float)ODRIVE_STEPS_PER_REV)

typedef struct {
    uint8_t node_id;    // CAN node id configured on the ODrive axis (odrv.axisN.config.can.node_id)
    uint8_t axis;       // grblHAL axis index (X_AXIS, Y_AXIS, ...)
    float min_rev;      // soft limit, motor revolutions
    float max_rev;      // soft limit, motor revolutions
    volatile uint32_t axis_error;
    volatile uint8_t current_state;
    volatile uint32_t last_heartbeat_ms;
} odrive_axis_t;

static odrive_axis_t odrive_axes[] = {
    { .node_id = ODRIVE_X_NODE_ID, .axis = X_AXIS, .min_rev = ODRIVE_X_MIN_REV, .max_rev = ODRIVE_X_MAX_REV },
    { .node_id = ODRIVE_Y_NODE_ID, .axis = Y_AXIS, .min_rev = ODRIVE_Y_MIN_REV, .max_rev = ODRIVE_Y_MAX_REV },
};

#define N_ODRIVE_AXES (sizeof(odrive_axes) / sizeof(odrive_axes[0]))

static volatile bool streaming = false;
static bool was_streaming = false;
static bool filters_registered = false;
static bool was_ready = false;
static bool resync = true; // no usable previous position, so no velocity estimate yet

// End-of-move park frame. The ODrive latches vel_ff and keeps applying it until
// told otherwise, so simply going quiet at the end of a move would leave the
// velocity controller with a standing command and the axis sitting at a
// steady-state offset of roughly (vel_ff / pos_gain). Every stop therefore ends
// with one frame at the resting position and zero feedforward, retried until the
// TX queue actually accepts it.
static bool park_pending = false;
static bool park_sent[N_ODRIVE_AXES] = {0};
static float park_turns[N_ODRIVE_AXES] = {0};

static void odrive_can_startup (void *data); // forward decl - defined below, called from odrive_can_poll()

// Received on every ODrive heartbeat (broadcast automatically by the ODrive,
// make sure axisN.config.can.heartbeat_rate_ms is non-zero, it is by default).
static bool odrive_heartbeat_rx (canbus_message_t msg)
{
    uint8_t node_id = (uint8_t)(msg.id >> 5);
    uint_fast8_t i;

    for(i = 0; i < N_ODRIVE_AXES; i++) {

        if(odrive_axes[i].node_id == node_id) {

            if(msg.len >= 5) {
                odrive_axes[i].axis_error = (uint32_t)msg.data[0] |
                                             ((uint32_t)msg.data[1] << 8) |
                                             ((uint32_t)msg.data[2] << 16) |
                                             ((uint32_t)msg.data[3] << 24);
                odrive_axes[i].current_state = msg.data[4];
                odrive_axes[i].last_heartbeat_ms = hal.get_elapsed_ticks();
            }
            break;
        }
    }

    return true;
}

static bool odrive_axis_ready (odrive_axis_t *ax)
{
    return ax->last_heartbeat_ms != 0 &&
           (hal.get_elapsed_ticks() - ax->last_heartbeat_ms) < ODRIVE_HEARTBEAT_TIMEOUT_MS &&
           ax->axis_error == 0 &&
           ax->current_state == ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL;
}

bool odrive_can_ready (void)
{
    uint_fast8_t i;

    if(!filters_registered)
        return false;

#if !ODRIVE_REQUIRE_HEARTBEAT
    // Bench-test bypass: skip the closed-loop confirmation entirely and
    // stream position commands blind. No automatic protection against an
    // ODrive that is faulted, idle, or e-stopped - verify manually via
    // odrivetool before running anything. Set ODRIVE_REQUIRE_HEARTBEAT back
    // to 1 in my_machine.h once CAN heartbeat reception is sorted out.
    return true;
#endif

    for(i = 0; i < N_ODRIVE_AXES; i++) {
        if(!odrive_axis_ready(&odrive_axes[i]))
            return false;
    }

    return true;
}

void odrive_can_set_streaming (bool on)
{
    if(on && !streaming)
        resync = true; // stale position history - re-seed before trusting a velocity

    streaming = on;
}

// Returns false if the CAN TX queue was full and the frame was dropped.
static bool odrive_send_position (odrive_axis_t *ax, float turns, float turns_per_sec)
{
    canbus_message_t msg = {0};
    int32_t vel_ff = (int32_t)(turns_per_sec * ODRIVE_VEL_FF_SCALE);

    if(vel_ff > ODRIVE_VEL_FF_MAX)
        vel_ff = ODRIVE_VEL_FF_MAX;
    else if(vel_ff < ODRIVE_VEL_FF_MIN)
        vel_ff = ODRIVE_VEL_FF_MIN;

    msg.id = ((uint32_t)ax->node_id << 5) | ODRIVE_CMD_SET_INPUT_POS;
    msg.len = 8;

    memcpy(&msg.data[0], &turns, sizeof(float)); // bytes 0-3: position, float32 turns
    msg.data[4] = (uint8_t)vel_ff;               // bytes 4-5: vel_ff, int16 LE, 0.001 turns/s
    msg.data[5] = (uint8_t)(vel_ff >> 8);
    // bytes 6-7: torque_ff (int16, 0.001 Nm) - left at zero.

    return canbus_queue_tx(msg, false);
}

// Arms the end-of-move park frames at the given positions and stops streaming.
static void odrive_park_at (const float *turns)
{
    uint_fast8_t i;

    for(i = 0; i < N_ODRIVE_AXES; i++) {
        park_turns[i] = turns[i];
        park_sent[i] = false;
    }

    park_pending = true;
    streaming = false;
    was_streaming = false; // park is already armed, do not re-arm it on the falling edge
}

// Called once per systick from task_execute() in grbl/grbllib.c. Note that this
// is the *foreground* loop, not an interrupt: task_execute() is gated to run its
// systick chain at most once per millisecond but is dispatched from the protocol
// loop, so nothing here can preempt the step-pulse ISR or add jitter to it. The
// flip side is that the 1 ms cadence is best-effort, which is why the velocity
// estimate below divides by measured elapsed time rather than the nominal interval.
static void odrive_can_poll (void *data)
{
    static uint32_t last_send = 0;
    static int32_t last_pos[N_ODRIVE_AXES] = {0};

    uint_fast8_t i;
    uint32_t now, dt;
    bool ready;

    if(!filters_registered) {
        // Wait for the CAN peripheral to actually be up (canbus_settings_load()
        // runs it through HAL_CAN_Init()/HAL_CAN_Start()) before touching filters -
        // registering them any earlier makes HAL_CAN_ConfigFilter() fail silently,
        // which leaves bxCAN with no active filter, so it discards every frame.
        // task_run_on_startup() turned out to fire before canbus is up, so this
        // polls the real precondition instead of assuming a fixed init order.
        if(!canbus_enabled())
            return;
        odrive_can_startup(NULL);
    }

    ready = odrive_can_ready();

    if(ready && !was_ready) {
        // Both ODrives just confirmed closed loop control - release the
        // startup gate if that is what is currently holding us in alarm.
        if(state_get() == STATE_ALARM && sys.alarm == Alarm_MotorFault)
            state_set(STATE_IDLE);
    } else if(!ready && was_ready) {
        // An ODrive dropped out of closed loop control (fault, e-stop,
        // went silent) while we were relying on it - stop immediately.
        system_raise_alarm(Alarm_MotorFault);
    }

    was_ready = ready;

    now = hal.get_elapsed_ticks();

    // Motion just ended - park at wherever it stopped, with zero feedforward.
    if(was_streaming && !streaming) {

        float turns[N_ODRIVE_AXES];

        for(i = 0; i < N_ODRIVE_AXES; i++)
            turns[i] = (float)sys.position[odrive_axes[i].axis] * ODRIVE_STEPS_TO_TURNS;

        odrive_park_at(turns);
    }

    was_streaming = streaming;

    // Retry the park frames until the TX queue takes them. Unlike a streamed
    // position - which is absolute, so a dropped frame is corrected by the next
    // one a few ms later - a dropped park frame would leave a stale velocity
    // command standing indefinitely.
    if(park_pending) {

        park_pending = false;

        for(i = 0; i < N_ODRIVE_AXES; i++) {
            if(!park_sent[i]) {
                if(!(park_sent[i] = odrive_send_position(&odrive_axes[i], park_turns[i], 0.0f)))
                    park_pending = true;
            }
        }
    }

    if(streaming && ready && (now - last_send) >= ODRIVE_CAN_UPDATE_INTERVAL_MS) {

        int32_t pos[N_ODRIVE_AXES];
        float turns[N_ODRIVE_AXES], vel[N_ODRIVE_AXES];
        float inv_dt;
        bool violation = false;

        dt = now - last_send;
        last_send = now;

        // Reciprocal of the elapsed time, in 1/s. One division shared by every
        // axis. Zero means "no trustworthy velocity estimate", which falls
        // through the multiply below and simply sends no feedforward.
        inv_dt = (resync || dt == 0 || dt > ODRIVE_VEL_FF_MAX_DT_MS)
                  ? 0.0f
                  : ODRIVE_VEL_FF_SCALE / (float)dt; // ms -> s

        // Sample every axis before converting any of them so the whole frame
        // set describes one instant.
        for(i = 0; i < N_ODRIVE_AXES; i++)
            pos[i] = sys.position[odrive_axes[i].axis];

        for(i = 0; i < N_ODRIVE_AXES; i++) {

            turns[i] = (float)pos[i] * ODRIVE_STEPS_TO_TURNS;
            vel[i] = (float)(pos[i] - last_pos[i]) * ODRIVE_STEPS_TO_TURNS * inv_dt;
            last_pos[i] = pos[i];

            // Clamp rather than just refusing to send: the planner has already
            // run sys.position past the limit, and holding at the limit is the
            // useful behaviour. Every axis is checked so a coordinated move
            // parks consistently instead of one axis stopping short.
            if(turns[i] < odrive_axes[i].min_rev) {
                turns[i] = odrive_axes[i].min_rev;
                violation = true;
            } else if(turns[i] > odrive_axes[i].max_rev) {
                turns[i] = odrive_axes[i].max_rev;
                violation = true;
            }
        }

        resync = false;

        if(violation) {
            odrive_park_at(turns);
            system_raise_alarm(Alarm_SoftLimit);
        } else for(i = 0; i < N_ODRIVE_AXES; i++) {
            // Return value deliberately ignored: position is absolute, so a
            // frame dropped by a full TX queue is superseded by the next one
            // one interval later. Retrying would only send a stale setpoint.
            odrive_send_position(&odrive_axes[i], turns[i], vel[i]);
        }
    }
}

// Called from odrive_can_poll() the first time canbus_enabled() is seen true.
static void odrive_can_startup (void *data)
{
    uint_fast8_t i;

    for(i = 0; i < N_ODRIVE_AXES; i++)
        canbus_add_filter(((uint32_t)odrive_axes[i].node_id << 5) | ODRIVE_CMD_HEARTBEAT, 0x7FF, false, odrive_heartbeat_rx);

    filters_registered = true;

#if ODRIVE_REQUIRE_HEARTBEAT
    // Force an alarm at boot and leave it to odrive_can_poll() to clear once
    // both ODrives report closed loop control on their own - grblHAL never
    // requests that state itself.
    system_raise_alarm(Alarm_MotorFault);
#endif
}

void odrive_can_init (void)
{
    task_add_systick(odrive_can_poll, NULL);
}

#endif // ODRIVE_CAN_ENABLE
