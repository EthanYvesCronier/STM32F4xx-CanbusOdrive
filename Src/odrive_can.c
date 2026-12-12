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
  "you are also supposed to be moving at N turns/s" makes it keep moving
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
      and it would do so independently per motor - which destroys the
      coordination between the two motors that every path depends on.

    - INPUT_MODE_POS_FILTER smooths the staircase but does it with a low-pass
      filter, so it adds phase lag that grows with velocity. On a CNC that lag
      is contour error, and any mismatch between the right and left motors (different
      inertia, different tuning) turns into path deviation on every arc and
      diagonal. Feedforward buys the same smoothness without the lag.

  Also make sure axis.controller.config.vel_limit is comfortably above the
  fastest velocity this file will ever command, since it clamps the velocity
  controller and the axis will silently fall behind if it is set too low.

  --- Power-up, reset and unlock --------------------------------------------

  Positions: grblHAL position = ODrive position - calibration offset ($455/$456),
  so grblHAL's zero is the calibrated zero and the inverse kinematics never
  needs the offsets. Every target sent to an ODrive is grblHAL position + offset.
  The offset in use is latched at power-up and at each Unlock, so changing
  $455/$456 never makes the motors jump.

  Power-up: each ODrive finds its encoder index and enters closed loop by
  itself. grblHAL holds alarm 17 until both report closed loop, then reads each
  encoder once, only to check it is at the index (within ODRIVE_INDEX_TOLERANCE_REV).
  If so, grblHAL takes the theoretical index position (0) as exact - no
  measured value is used - sets its position to -offset and sends that as the
  target, so the arm settles on the theoretical zero. If not (typically the
  STM32 was restarted or reflashed while the ODrives stayed powered), it stays
  in alarm 17 and asks for Reset then Unlock.

  Alarm during motion: motion stops and the motors hold position.

  Reset: the motors go limp (ODrive axis state IDLE) for repositioning by hand,
  and grblHAL holds alarm 100 until Unlock.

  Unlock: each encoder is read, grblHAL's position is set from it, that same
  position is sent as the target, and only then is closed loop requested, so
  the arm is held wherever it was left. If an ODrive does not reach closed loop
  within ODRIVE_ENABLE_TIMEOUT_MS, alarm 17 is raised with the reason.

  Encoder positions are read with a CAN remote (RTR) request for
  Get_Encoder_Estimates, since this ODrive firmware does not answer an
  ordinary empty frame. RTR frames go through the normal grblHAL TX queue,
  flagged with CANBUS_RTR_FLAG (Inc/driver.h).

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
#include <stdio.h>

#include "odrive_can.h"

#if CAN_TEST_ENABLE
#include "can_test.h"
#endif

#include "grbl/hal.h"
#include "grbl/task.h"
#include "grbl/canbus.h"
#include "grbl/system.h"
#include "grbl/alarms.h"
#include "grbl/state_machine.h"
#include "grbl/nuts_bolts.h"
#include "grbl/settings.h"
#include "grbl/nvs_buffer.h"
#include "grbl/report.h"
#include "grbl/planner.h"
#include "grbl/gcode.h"

// Motors are named by side: right and left as seen from the front of the arm.
// In the kinematics they are the two active joint angles (theta1/theta2).
// Until the inverse kinematics exists, grblHAL's X axis drives the right
// motor and its Y axis drives the left motor.
#ifndef ODRIVE_RIGHT_NODE_ID
#define ODRIVE_RIGHT_NODE_ID 0
#endif
#ifndef ODRIVE_LEFT_NODE_ID
#define ODRIVE_LEFT_NODE_ID 1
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
// systick, so the whole system can sustain 1000 frames/s total. Two motors means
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
#error "ODRIVE_CAN_UPDATE_INTERVAL_MS is too low: grbl/canbus.c drains only one CAN TX message per 1 ms systick, so two motors cannot be sustained below ~3 ms. See the comment above."
#endif

#ifndef ODRIVE_HEARTBEAT_TIMEOUT_MS
#define ODRIVE_HEARTBEAT_TIMEOUT_MS 500 // treat a silent ODrive as not-ready
#endif

// Power-up check: how far (motor revolutions) an ODrive may be from its index
// for grblHAL to accept that it has just found it. Larger means the ODrives were
// not restarted with the STM32.
#ifndef ODRIVE_INDEX_TOLERANCE_REV
#define ODRIVE_INDEX_TOLERANCE_REV 0.02f
#endif

#ifndef ODRIVE_ENCODER_TIMEOUT_MS
#define ODRIVE_ENCODER_TIMEOUT_MS 200  // wait for an encoder reply before asking again
#endif
#ifndef ODRIVE_ENCODER_RETRIES
#define ODRIVE_ENCODER_RETRIES 3
#endif
#ifndef ODRIVE_ENABLE_TIMEOUT_MS
#define ODRIVE_ENABLE_TIMEOUT_MS 2000  // after Unlock, time allowed to reach closed loop
#endif

// If an update interval ever runs longer than this, the average velocity over
// it is no longer representative of the velocity right now, so no feedforward
// is sent for that cycle rather than a misleading one. Systick tasks are
// dispatched from the foreground loop on a best-effort 1 ms cadence, so a long
// gap is unusual but not impossible.
#ifndef ODRIVE_VEL_FF_MAX_DT_MS
#define ODRIVE_VEL_FF_MAX_DT_MS 50
#endif

// Soft limits and encoder offsets are user settings, $450-$456, editable from
// ioSender's Settings tab (see odrive_settings below). The values here are only
// the defaults loaded on first boot or after a settings reset ($RST=$ or $RST=*).
//
// The soft limits are in grblHAL (calibrated) motor revolutions and are checked
// against the commanded position every time it is about to be sent, independent
// of grblHAL's own mm-based $130/$131 soft limits (which need homing to be
// enabled). A violation parks the axes at the limit and raises Alarm_SoftLimit.
#ifndef ODRIVE_SOFT_LIMITS_ENABLE
#define ODRIVE_SOFT_LIMITS_ENABLE 1
#endif
#ifndef ODRIVE_RIGHT_ENCODER_OFFSET_REV
#define ODRIVE_RIGHT_ENCODER_OFFSET_REV 0.0f
#endif
#ifndef ODRIVE_LEFT_ENCODER_OFFSET_REV
#define ODRIVE_LEFT_ENCODER_OFFSET_REV 0.0f
#endif
#ifndef ODRIVE_RIGHT_MIN_REV
#define ODRIVE_RIGHT_MIN_REV -1000.0f
#endif
#ifndef ODRIVE_RIGHT_MAX_REV
#define ODRIVE_RIGHT_MAX_REV  1000.0f
#endif
#ifndef ODRIVE_LEFT_MIN_REV
#define ODRIVE_LEFT_MIN_REV -1000.0f
#endif
#ifndef ODRIVE_LEFT_MAX_REV
#define ODRIVE_LEFT_MAX_REV  1000.0f
#endif

// ODrive CAN Simple protocol command IDs (constant across recent firmware).
// CAN arbitration id = (node_id << 5) | cmd_id.
#define ODRIVE_CMD_HEARTBEAT             0x001
#define ODRIVE_CMD_SET_AXIS_STATE        0x007
#define ODRIVE_CMD_GET_ENCODER_ESTIMATES 0x009
#define ODRIVE_CMD_SET_INPUT_POS         0x00C

#define ODRIVE_AXIS_STATE_IDLE                1
#define ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL 8

// Alarm raised while the motors are limp after a reset. Not a core alarm:
// registered below with its own description, and not critical, so Unlock
// ($X) clears it directly.
#define ODRIVE_ALARM_LIMP ((alarm_code_t)100)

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
    const char *name;               // "right" or "left", used in messages
    uint8_t node_id;                // CAN node id configured on the ODrive axis (odrv.axisN.config.can.node_id)
    uint8_t axis;                   // grblHAL axis whose position drives this motor
    float offset_rev;               // calibration offset in use, latched at power-up and Unlock
    volatile uint32_t axis_error;
    volatile uint8_t current_state;
    volatile uint32_t last_heartbeat_ms;
    volatile float pos_estimate;    // ODrive position, turns, from the last encoder reply
    volatile uint32_t encoder_ms;   // when that reply arrived, 0 = none since the last request
    bool rtr_pending;               // encoder request not yet queued
    bool cmd_pending;               // Set_Axis_State not yet queued
} odrive_axis_t;

static odrive_axis_t odrive_axes[] = {
    { .name = "right", .node_id = ODRIVE_RIGHT_NODE_ID, .axis = X_AXIS },
    { .name = "left",  .node_id = ODRIVE_LEFT_NODE_ID,  .axis = Y_AXIS },
};

#define N_ODRIVE_AXES (sizeof(odrive_axes) / sizeof(odrive_axes[0]))

// --- User settings ($450-$456) -----------------------------------------------
//
// Stored in the board's non-volatile memory alongside grblHAL's own settings,
// and listed by ioSender in an "ODrive" group. $450-$459 is the range grblHAL
// reserves for private (non-public) plugins, so it cannot clash with a grblHAL
// plugin enabled later. Index [0] is the right motor, [1] the left, matching odrive_axes[].

typedef struct {
    uint8_t soft_limits_enable;
    float min_rev[2];
    float max_rev[2];
    float encoder_offset_rev[2];
} odrive_settings_t;

static odrive_settings_t odrive_settings;

_Static_assert(N_ODRIVE_AXES == 2, "odrive_settings_t and the $450-$456 settings assume exactly two ODrive motors (right, left).");
static nvs_address_t nvs_address;

// --- Sequencing -----------------------------------------------------------------

typedef enum {
    Phase_Startup = 0,  // waiting for both ODrives to report closed loop (alarm 17)
    Phase_BootCheck,    // reading encoders to confirm both are at their index
    Phase_Run,          // synced and in closed loop, motion allowed
    Phase_Fault,        // alarm raised, waiting for Reset
    Phase_GoLimp,       // sending IDLE to both ODrives
    Phase_Limp,         // motors limp, waiting for Unlock (alarm 100)
    Phase_Sync,         // after Unlock: reading encoders
    Phase_Enable        // after Unlock: closed loop requested, waiting for it
} odrive_phase_t;

static odrive_phase_t phase = Phase_Startup;
static uint32_t phase_start = 0;
static uint_fast8_t retries = 0;
static volatile bool reset_requested = false; // set from interrupt context by on_reset
static bool unlock_requested = false;

static volatile bool streaming = false;
static bool was_streaming = false;
static bool filters_registered = false;
static bool resync = true; // no usable previous position, so no velocity estimate yet

// End-of-move park frame. The ODrive latches vel_ff and keeps applying it until
// told otherwise, so simply going quiet at the end of a move would leave the
// velocity controller with a standing command and the axis sitting at a
// steady-state offset of roughly (vel_ff / pos_gain). Every stop therefore ends
// with one frame at the resting position and zero feedforward, retried until the
// TX queue actually accepts it. The same mechanism sends the hold target at
// power-up and Unlock.
static bool park_pending = false;
static bool park_sent[N_ODRIVE_AXES] = {0};
static float park_turns[N_ODRIVE_AXES] = {0};

static on_reset_ptr on_reset;
static on_report_handlers_init_ptr on_report_handlers_init;
static feedback_message_ptr on_feedback_message;
static on_report_options_ptr on_report_options;

static void odrive_can_startup (void *data); // forward decl - defined below, called from odrive_can_poll()


// Heartbeats (state, error) and encoder estimates (position) from every ODrive.
// The filters pass commands 0x001 and 0x009 for each node, see odrive_can_startup().
static bool odrive_rx (canbus_message_t msg)
{
    uint8_t node_id = (uint8_t)(msg.id >> 5), cmd = (uint8_t)(msg.id & 0x1F);
    uint32_t now = hal.get_elapsed_ticks();
    uint_fast8_t i;

#if CAN_TEST_ENABLE
    can_test_on_rx(msg); // these frames match the ODrive filters first, so the tester's catch-all never sees them
#endif

    for(i = 0; i < N_ODRIVE_AXES; i++) {

        odrive_axis_t *ax = &odrive_axes[i];

        if(ax->node_id != node_id)
            continue;

        if(cmd == ODRIVE_CMD_HEARTBEAT && msg.len >= 5) {
            ax->axis_error = (uint32_t)msg.data[0] |
                              ((uint32_t)msg.data[1] << 8) |
                              ((uint32_t)msg.data[2] << 16) |
                              ((uint32_t)msg.data[3] << 24);
            ax->current_state = msg.data[4];
            ax->last_heartbeat_ms = now ? now : 1;
        } else if(cmd == ODRIVE_CMD_GET_ENCODER_ESTIMATES && msg.len == 8) {
            float pos;
            memcpy(&pos, &msg.data[0], sizeof(float)); // bytes 0-3: position, float32 turns. 4-7: velocity, unused.
            ax->pos_estimate = pos;
            ax->encoder_ms = now ? now : 1;
        }
        break;
    }

    return true;
}

static bool heartbeat_alive (odrive_axis_t *ax)
{
    return ax->last_heartbeat_ms != 0 && (hal.get_elapsed_ticks() - ax->last_heartbeat_ms) < ODRIVE_HEARTBEAT_TIMEOUT_MS;
}

static bool odrive_axis_ready (odrive_axis_t *ax)
{
    return heartbeat_alive(ax) && ax->axis_error == 0 && ax->current_state == ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL;
}

static bool all_axes (bool (*test)(odrive_axis_t *ax))
{
    uint_fast8_t i;

    for(i = 0; i < N_ODRIVE_AXES; i++) {
        if(!test(&odrive_axes[i]))
            return false;
    }

    return true;
}

// Reports, for every ODrive that is not ready, why not. Used when an alarm is raised.
static void odrive_report_not_ready (void)
{
    uint32_t now = hal.get_elapsed_ticks();
    uint_fast8_t i;
    char buf[80];

    for(i = 0; i < N_ODRIVE_AXES; i++) {

        odrive_axis_t *ax = &odrive_axes[i];

        if(ax->last_heartbeat_ms == 0)
            snprintf(buf, sizeof(buf), "ODrive %s (node %u): no heartbeat received", ax->name, (unsigned)ax->node_id);
        else if(now - ax->last_heartbeat_ms >= ODRIVE_HEARTBEAT_TIMEOUT_MS)
            snprintf(buf, sizeof(buf), "ODrive %s (node %u): heartbeat lost", ax->name, (unsigned)ax->node_id);
        else if(ax->axis_error != 0)
            snprintf(buf, sizeof(buf), "ODrive %s (node %u): axis error 0x%08lX", ax->name, (unsigned)ax->node_id, (unsigned long)ax->axis_error);
        else if(ax->current_state != ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL)
            snprintf(buf, sizeof(buf), "ODrive %s (node %u): not in closed loop control (state %u)", ax->name, (unsigned)ax->node_id, (unsigned)ax->current_state);
        else
            continue;

        report_message(buf, Message_Warning);
    }
}

bool odrive_can_ready (void)
{
    return filters_registered && phase == Phase_Run && all_axes(odrive_axis_ready);
}

void odrive_can_set_streaming (bool on)
{
    if(on && !streaming)
        resync = true; // stale position history - re-seed before trusting a velocity

    streaming = on;
}

// Sends a target to an ODrive. turns is in grblHAL (calibrated) revolutions;
// the latched calibration offset is added here, so this is the only place
// where grblHAL and ODrive coordinates meet.
// Returns false if the CAN TX queue was full and the frame was dropped.
static bool odrive_send_position (odrive_axis_t *ax, float turns, float turns_per_sec)
{
    canbus_message_t msg = {0};
    float target = turns + ax->offset_rev;
    int32_t vel_ff = (int32_t)(turns_per_sec * ODRIVE_VEL_FF_SCALE);

    if(vel_ff > ODRIVE_VEL_FF_MAX)
        vel_ff = ODRIVE_VEL_FF_MAX;
    else if(vel_ff < ODRIVE_VEL_FF_MIN)
        vel_ff = ODRIVE_VEL_FF_MIN;

    msg.id = ((uint32_t)ax->node_id << 5) | ODRIVE_CMD_SET_INPUT_POS;
    msg.len = 8;

    memcpy(&msg.data[0], &target, sizeof(float)); // bytes 0-3: position, float32 turns
    msg.data[4] = (uint8_t)vel_ff;                // bytes 4-5: vel_ff, int16 LE, 0.001 turns/s
    msg.data[5] = (uint8_t)(vel_ff >> 8);
    // bytes 6-7: torque_ff (int16, 0.001 Nm) - left at zero.

    return canbus_queue_tx(msg, false);
}

// Asks for Get_Encoder_Estimates with a remote (RTR) frame; the 8-byte reply
// arrives in odrive_rx(). Returns false if the CAN TX queue was full.
static bool odrive_request_encoder (odrive_axis_t *ax)
{
    canbus_message_t msg = {0};

    msg.id = ((uint32_t)ax->node_id << 5) | ODRIVE_CMD_GET_ENCODER_ESTIMATES | CANBUS_RTR_FLAG;
    msg.len = 8; // length of the reply being requested

    return canbus_queue_tx(msg, false);
}

static bool odrive_send_axis_state (odrive_axis_t *ax, uint32_t state)
{
    canbus_message_t msg = {0};

    msg.id = ((uint32_t)ax->node_id << 5) | ODRIVE_CMD_SET_AXIS_STATE;
    msg.len = 4;
    memcpy(&msg.data[0], &state, sizeof(uint32_t)); // uint32 LE requested state

    return canbus_queue_tx(msg, false);
}

// Arms the park frames (zero feedforward) at the given grblHAL positions and stops streaming.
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

static float grbl_turns (uint_fast8_t i)
{
    return (float)sys.position[odrive_axes[i].axis] * ODRIVE_STEPS_TO_TURNS;
}

// Sets grblHAL's machine position for every ODrive axis (grblHAL revolutions),
// brings the planner and g-code parser into line, and makes the same position
// the ODrives' target so they hold rather than move.
static void odrive_set_positions (const float *turns)
{
    float held[N_ODRIVE_AXES];
    uint_fast8_t i;

    for(i = 0; i < N_ODRIVE_AXES; i++) {
        float steps = turns[i] * (float)ODRIVE_STEPS_PER_REV;
        sys.position[odrive_axes[i].axis] = (int32_t)(steps >= 0.0f ? steps + 0.5f : steps - 0.5f);
        held[i] = grbl_turns(i); // after rounding to whole steps, so grblHAL and the ODrive agree exactly
    }

    sync_position();
    resync = true;
    odrive_park_at(held);
}

static void request_encoders (void)
{
    uint_fast8_t i;

    for(i = 0; i < N_ODRIVE_AXES; i++) {
        odrive_axes[i].encoder_ms = 0;
        odrive_axes[i].rtr_pending = true;
    }

    phase_start = hal.get_elapsed_ticks();
}

static void send_pending (void)
{
    uint_fast8_t i;

    for(i = 0; i < N_ODRIVE_AXES; i++) {

        odrive_axis_t *ax = &odrive_axes[i];

        if(ax->rtr_pending && odrive_request_encoder(ax))
            ax->rtr_pending = false;

        // Closed loop is only requested once the hold target is queued ahead of it.
        if(ax->cmd_pending && !park_pending && odrive_send_axis_state(ax, phase == Phase_GoLimp ? ODRIVE_AXIS_STATE_IDLE : ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL))
            ax->cmd_pending = false;
    }
}

static bool encoder_received (odrive_axis_t *ax)
{
    return ax->encoder_ms != 0;
}

static bool cmd_sent (odrive_axis_t *ax)
{
    return !ax->cmd_pending;
}

static void set_phase (odrive_phase_t new_phase)
{
    phase = new_phase;
    phase_start = hal.get_elapsed_ticks();
    retries = 0;
}

static void request_axis_state (void)
{
    uint_fast8_t i;

    for(i = 0; i < N_ODRIVE_AXES; i++)
        odrive_axes[i].cmd_pending = true;
}

static void enter_fault (void)
{
    system_raise_alarm(Alarm_MotorFault);
    set_phase(Phase_Fault);
}

// Encoder replies awaited in Phase_BootCheck and Phase_Sync. Returns true when
// all have arrived; enters Phase_Fault after ODRIVE_ENCODER_RETRIES timeouts.
static bool encoders_ready (void)
{
    uint_fast8_t i;

    if(all_axes(encoder_received))
        return true;

    if(hal.get_elapsed_ticks() - phase_start >= ODRIVE_ENCODER_TIMEOUT_MS) {

        if(++retries < ODRIVE_ENCODER_RETRIES)
            request_encoders(); // ask again, restarts the timeout
        else {
            char buf[64];
            for(i = 0; i < N_ODRIVE_AXES; i++) {
                if(!encoder_received(&odrive_axes[i])) {
                    snprintf(buf, sizeof(buf), "ODrive %s (node %u): no encoder position reply", odrive_axes[i].name, (unsigned)odrive_axes[i].node_id);
                    report_message(buf, Message_Warning);
                }
            }
            enter_fault();
        }
    }

    return false;
}

static void latch_offsets (void)
{
    uint_fast8_t i;

    for(i = 0; i < N_ODRIVE_AXES; i++)
        odrive_axes[i].offset_rev = odrive_settings.encoder_offset_rev[i];
}

// Power-up: both ODrives are in closed loop at their index. Check, then take the
// theoretical index position (0) as exact.
static void boot_check_done (void)
{
    float turns[N_ODRIVE_AXES];
    bool at_index = true;
    uint_fast8_t i;
    char buf[100];

    for(i = 0; i < N_ODRIVE_AXES; i++) {

        float pos = odrive_axes[i].pos_estimate;

        if(pos > ODRIVE_INDEX_TOLERANCE_REV || pos < -ODRIVE_INDEX_TOLERANCE_REV) {
            // ftoa() rather than %f: newlib-nano's printf may be built without float support.
            snprintf(buf, sizeof(buf), "ODrive %s is at %s rev, not at its index. Was it restarted? Reset, then Unlock",
                      odrive_axes[i].name, ftoa(pos, 4));
            report_message(buf, Message_Warning);
            at_index = false;
        }
    }

    if(!at_index) {
        set_phase(Phase_Fault); // alarm 17 from power-up stays in place
        return;
    }

    latch_offsets();

    for(i = 0; i < N_ODRIVE_AXES; i++)
        turns[i] = 0.0f - odrive_axes[i].offset_rev; // theoretical index position, not the measured one

    odrive_set_positions(turns);
    set_phase(Phase_Run);

    if(state_get() == STATE_ALARM && sys.alarm == Alarm_MotorFault)
        state_set(STATE_IDLE);

    report_message("ODrives at index, position set from calibration offsets. Ready", Message_Info);
}

// Unlock: take each measured encoder position, then ask for closed loop.
static void sync_done (void)
{
    float turns[N_ODRIVE_AXES];
    uint_fast8_t i;

    latch_offsets();

    for(i = 0; i < N_ODRIVE_AXES; i++)
        turns[i] = odrive_axes[i].pos_estimate - odrive_axes[i].offset_rev;

    odrive_set_positions(turns);
    request_axis_state();
    set_phase(Phase_Enable);
}

static void enter_limp (void)
{
    request_axis_state();
    set_phase(Phase_GoLimp);
    streaming = false;
    was_streaming = false;
    park_pending = false; // no point holding: the motors are about to be released
}

// Runs once per systick from task_execute() in grbl/grbllib.c. Note that this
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

    now = hal.get_elapsed_ticks();

    // --- Reset and Unlock -------------------------------------------------------

    if(reset_requested) {
        reset_requested = false;
        if(phase == Phase_Run || phase == Phase_Fault || phase == Phase_Sync || phase == Phase_Enable)
            enter_limp();
        // During power-up (Startup, BootCheck) a reset is ignored: the ODrives
        // are mid-way through their own start-up and must not be disturbed.
    }

    if(unlock_requested) {
        unlock_requested = false;
        if(phase == Phase_Limp) {
            if(all_axes(heartbeat_alive)) {
                set_phase(Phase_Sync);
                request_encoders();
            } else {
                odrive_report_not_ready();
                enter_fault();
            }
        }
    }

    send_pending();

    // --- Sequencing ---------------------------------------------------------

    switch(phase) {

        case Phase_Startup:
            if(all_axes(odrive_axis_ready)) {
                set_phase(Phase_BootCheck);
                request_encoders();
            }
            break;

        case Phase_BootCheck:
            if(!all_axes(odrive_axis_ready))
                set_phase(Phase_Startup);
            else if(encoders_ready())
                boot_check_done();
            break;

        case Phase_Run:
            if(!all_axes(odrive_axis_ready)) {
                // An ODrive dropped out of closed loop control (fault, e-stop,
                // went silent) while we were relying on it - stop immediately.
                odrive_report_not_ready();
                enter_fault();
            }
            break;

        case Phase_GoLimp:
            if(all_axes(cmd_sent)) {
                set_phase(Phase_Limp);
                report_message("Motors limp. Reposition by hand if needed, then Unlock", Message_Info);
            }
            break;

        case Phase_Limp:
            // Hold grblHAL in alarm until Unlock. Raised here rather than from
            // the reset handler so it lands after grblHAL has finished resetting.
            if(!sys.abort && state_get() != STATE_ALARM && state_get() != STATE_ESTOP)
                system_raise_alarm(ODRIVE_ALARM_LIMP);
            break;

        case Phase_Sync:
            if(encoders_ready())
                sync_done();
            break;

        case Phase_Enable:
            if(all_axes(cmd_sent) && all_axes(odrive_axis_ready)) {
                set_phase(Phase_Run);
                report_message("Motors holding position. Ready", Message_Info);
            } else if(now - phase_start >= ODRIVE_ENABLE_TIMEOUT_MS) {
                odrive_report_not_ready();
                enter_fault();
            }
            break;

        case Phase_Fault:
            break;
    }

    // --- Streaming ------------------------------------------------------------

    // Motion just ended - park at wherever it stopped, with zero feedforward.
    if(was_streaming && !streaming) {

        float turns[N_ODRIVE_AXES];

        for(i = 0; i < N_ODRIVE_AXES; i++)
            turns[i] = grbl_turns(i);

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

    if(streaming && phase == Phase_Run && (now - last_send) >= ODRIVE_CAN_UPDATE_INTERVAL_MS) {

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

        // Sample every motor before converting any of them so the whole frame
        // set describes one instant.
        for(i = 0; i < N_ODRIVE_AXES; i++)
            pos[i] = sys.position[odrive_axes[i].axis];

        for(i = 0; i < N_ODRIVE_AXES; i++) {

            turns[i] = (float)pos[i] * ODRIVE_STEPS_TO_TURNS;
            vel[i] = (float)(pos[i] - last_pos[i]) * ODRIVE_STEPS_TO_TURNS * inv_dt;
            last_pos[i] = pos[i];

            // Clamp rather than just refusing to send: the planner has already
            // run sys.position past the limit, and holding at the limit is the
            // useful behaviour. Every motor is checked so a coordinated move
            // parks consistently instead of one motor stopping short.
            if(odrive_settings.soft_limits_enable) {
                if(turns[i] < odrive_settings.min_rev[i]) {
                    turns[i] = odrive_settings.min_rev[i];
                    violation = true;
                } else if(turns[i] > odrive_settings.max_rev[i]) {
                    turns[i] = odrive_settings.max_rev[i];
                    violation = true;
                }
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

    // Mask 0x7F7 ignores bit 3 of the command, so one filter per node passes
    // both heartbeats (0x001) and encoder estimates (0x009).
    for(i = 0; i < N_ODRIVE_AXES; i++)
        canbus_add_filter(((uint32_t)odrive_axes[i].node_id << 5) | ODRIVE_CMD_HEARTBEAT, 0x7F7, false, odrive_rx);

    filters_registered = true;
    set_phase(Phase_Startup);

    // Hold an alarm at boot until both ODrives report closed loop control on
    // their own and pass the index check.
    system_raise_alarm(Alarm_MotorFault);
    report_message("Waiting for both ODrives to report closed loop control", Message_Info);
}

// --- grblHAL hooks ------------------------------------------------------------

// Called from interrupt context: only flag it, odrive_can_poll() does the work.
static void odrive_on_reset (void)
{
    reset_requested = true;

    if(on_reset)
        on_reset();
}

// Unlock ($X) is recognised by the "[MSG:Caution: Unlocked]" feedback it produces.
static message_code_t odrive_feedback_message (message_code_t message_code)
{
    if(message_code == Message_AlarmUnlock)
        unlock_requested = true;

    return on_feedback_message(message_code);
}

// grblHAL re-initialises its report handlers after every reset, so the
// feedback hook is re-installed each time.
static void odrive_report_handlers_init (void)
{
    if(on_report_handlers_init)
        on_report_handlers_init();

    on_feedback_message = grbl.report.feedback_message;
    grbl.report.feedback_message = odrive_feedback_message;
}

PROGMEM static const alarm_detail_t odrive_alarm_list[] = {
    { ODRIVE_ALARM_LIMP, "ODrive motors limp after reset. Reposition by hand if needed, then Unlock to re-sync and hold position." }
};

static alarm_details_t odrive_alarms = {
    .n_alarms = sizeof(odrive_alarm_list) / sizeof(alarm_detail_t),
    .alarms = odrive_alarm_list
};
// --- Settings registration ----------------------------------------------------

#define ODRIVE_REV_MIN "-1000"
#define ODRIVE_REV_MAX "1000"

PROGMEM static const setting_group_detail_t odrive_groups[] = {
    { Group_Root, Group_UserSettings, "ODrive" }
};

PROGMEM static const setting_detail_t odrive_setting_list[] = {
    { Setting_UserDefined_0, Group_UserSettings, "ODrive soft limits enable", NULL, Format_Bool, NULL, NULL, NULL, Setting_NonCore, &odrive_settings.soft_limits_enable, NULL, NULL },
    { Setting_UserDefined_1, Group_UserSettings, "ODrive right soft limit min", "rev", Format_Decimal, "-###0.000", ODRIVE_REV_MIN, ODRIVE_REV_MAX, Setting_NonCore, &odrive_settings.min_rev[0], NULL, NULL },
    { Setting_UserDefined_2, Group_UserSettings, "ODrive right soft limit max", "rev", Format_Decimal, "-###0.000", ODRIVE_REV_MIN, ODRIVE_REV_MAX, Setting_NonCore, &odrive_settings.max_rev[0], NULL, NULL },
    { Setting_UserDefined_3, Group_UserSettings, "ODrive left soft limit min", "rev", Format_Decimal, "-###0.000", ODRIVE_REV_MIN, ODRIVE_REV_MAX, Setting_NonCore, &odrive_settings.min_rev[1], NULL, NULL },
    { Setting_UserDefined_4, Group_UserSettings, "ODrive left soft limit max", "rev", Format_Decimal, "-###0.000", ODRIVE_REV_MIN, ODRIVE_REV_MAX, Setting_NonCore, &odrive_settings.max_rev[1], NULL, NULL },
    { Setting_UserDefined_5, Group_UserSettings, "ODrive right encoder offset", "rev", Format_Decimal, "-###0.00000", ODRIVE_REV_MIN, ODRIVE_REV_MAX, Setting_NonCore, &odrive_settings.encoder_offset_rev[0], NULL, NULL },
    { Setting_UserDefined_6, Group_UserSettings, "ODrive left encoder offset", "rev", Format_Decimal, "-###0.00000", ODRIVE_REV_MIN, ODRIVE_REV_MAX, Setting_NonCore, &odrive_settings.encoder_offset_rev[1], NULL, NULL },
};

PROGMEM static const setting_descr_t odrive_setting_descr[] = {
    { Setting_UserDefined_0, "Enables the ODrive soft limits below. When tripped, the axes stop at the limit and alarm 2 is raised." },
    { Setting_UserDefined_1, "Lowest right motor position allowed, in calibrated motor revolutions. Must be less than the max." },
    { Setting_UserDefined_2, "Highest right motor position allowed, in calibrated motor revolutions. Must be greater than the min." },
    { Setting_UserDefined_3, "Lowest left motor position allowed, in calibrated motor revolutions. Must be less than the max." },
    { Setting_UserDefined_4, "Highest left motor position allowed, in calibrated motor revolutions. Must be greater than the min." },
    { Setting_UserDefined_5, "Right ODrive position, in motor revolutions, with the arm at its calibrated zero. grblHAL position = ODrive position - offset. Update after refitting the arm; takes effect at the next power-up or Unlock." },
    { Setting_UserDefined_6, "Left ODrive position, in motor revolutions, with the arm at its calibrated zero. grblHAL position = ODrive position - offset. Update after refitting the arm; takes effect at the next power-up or Unlock." },
};

static void odrive_settings_save (void)
{
    hal.nvs.memcpy_to_nvs(nvs_address, (uint8_t *)&odrive_settings, sizeof(odrive_settings_t), true);
}

static void odrive_settings_restore (void)
{
    odrive_settings.soft_limits_enable = ODRIVE_SOFT_LIMITS_ENABLE ? 1 : 0;
    odrive_settings.min_rev[0] = ODRIVE_RIGHT_MIN_REV;
    odrive_settings.max_rev[0] = ODRIVE_RIGHT_MAX_REV;
    odrive_settings.min_rev[1] = ODRIVE_LEFT_MIN_REV;
    odrive_settings.max_rev[1] = ODRIVE_LEFT_MAX_REV;
    odrive_settings.encoder_offset_rev[0] = ODRIVE_RIGHT_ENCODER_OFFSET_REV;
    odrive_settings.encoder_offset_rev[1] = ODRIVE_LEFT_ENCODER_OFFSET_REV;

    odrive_settings_save();
}

static void odrive_settings_load (void)
{
    if(hal.nvs.memcpy_from_nvs((uint8_t *)&odrive_settings, nvs_address, sizeof(odrive_settings_t), true) != NVS_TransferResult_OK)
        odrive_settings_restore();
}

static void odrive_report_options (bool newopt)
{
    on_report_options(newopt);

    if(!newopt)
        report_plugin("ODrive CAN", "0.3");
}

void odrive_can_init (void)
{
    static setting_details_t setting_details = {
        .groups = odrive_groups,
        .n_groups = sizeof(odrive_groups) / sizeof(setting_group_detail_t),
        .settings = odrive_setting_list,
        .n_settings = sizeof(odrive_setting_list) / sizeof(setting_detail_t),
        .descriptions = odrive_setting_descr,
        .n_descriptions = sizeof(odrive_setting_descr) / sizeof(setting_descr_t),
        .save = odrive_settings_save,
        .load = odrive_settings_load,
        .restore = odrive_settings_restore
    };

    // Safe defaults in RAM until grblHAL calls odrive_settings_load() at startup.
    odrive_settings.soft_limits_enable = ODRIVE_SOFT_LIMITS_ENABLE ? 1 : 0;
    odrive_settings.min_rev[0] = ODRIVE_RIGHT_MIN_REV;
    odrive_settings.max_rev[0] = ODRIVE_RIGHT_MAX_REV;
    odrive_settings.min_rev[1] = ODRIVE_LEFT_MIN_REV;
    odrive_settings.max_rev[1] = ODRIVE_LEFT_MAX_REV;
    odrive_settings.encoder_offset_rev[0] = ODRIVE_RIGHT_ENCODER_OFFSET_REV;
    odrive_settings.encoder_offset_rev[1] = ODRIVE_LEFT_ENCODER_OFFSET_REV;

    if((nvs_address = nvs_alloc(sizeof(odrive_settings_t))) && settings_register(&setting_details)) {
        on_report_options = grbl.on_report_options;
        grbl.on_report_options = odrive_report_options;
    }

    alarms_register(&odrive_alarms);

    on_reset = grbl.on_reset;
    grbl.on_reset = odrive_on_reset;

    on_report_handlers_init = grbl.on_report_handlers_init;
    grbl.on_report_handlers_init = odrive_report_handlers_init;

    task_add_systick(odrive_can_poll, NULL);
}

#endif // ODRIVE_CAN_ENABLE
