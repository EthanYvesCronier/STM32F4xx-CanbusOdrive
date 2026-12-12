/*

  odrive_can.h - drives ODrive brushless controllers over CAN (CAN Simple protocol)
                 in place of physical step/dir output.

  Part of grblHAL

  This file is a project-specific addition, not part of upstream grblHAL.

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

#ifndef _ODRIVE_CAN_H_
#define _ODRIVE_CAN_H_

#include <stdbool.h>

// Called once from driver_init() in driver.c, right after plugins_init.h.
void odrive_can_init (void);

// Called from the stepper HAL wake_up/go_idle hooks in driver.c to start/stop
// streaming position commands to the ODrives.
void odrive_can_set_streaming (bool on);

// True only when the power-up or Unlock sequence has completed and every ODrive
// axis reports (via CAN heartbeat) closed loop control with no active axis error.
bool odrive_can_ready (void);

#endif // _ODRIVE_CAN_H_
