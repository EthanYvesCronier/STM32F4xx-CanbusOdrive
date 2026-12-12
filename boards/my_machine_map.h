/*
  my_machine_map.h - board map for the EYC parallel SCARA (Nucleo-F446RE, ODrive over CAN)

  Part of grblHAL

  Copyright (c) 2020-2025 Terje Io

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

#define BOARD_NAME "EYC CUSTOM"
#define IS_NUCLEO_BOB           // Wired directly to the Nucleo-64 headers.
#define SERIAL_PORT             2 // USART2 via the ST-Link USB port: TX = PA2, RX = PA3

// The right and left motors (grblHAL axes X and Y) are driven by ODrives over
// CAN (see Src/odrive_can.c), so the step, direction and limit pins below are
// placeholders that grblHAL requires to exist. The step and direction outputs
// still toggle during motion: leave these header pins unconnected.

// Step outputs (placeholders, unused).
#define X_STEP_PORT             GPIOA // D2
#define X_STEP_PIN              10
#define Y_STEP_PORT             GPIOB // D3
#define Y_STEP_PIN              3
#define Z_STEP_PORT             GPIOB // D4
#define Z_STEP_PIN              5
#define STEP_OUTMODE            GPIO_BITBAND
//#define STEP_PINMODE            PINMODE_OD // Uncomment for open drain outputs

// Direction outputs (placeholders, unused).
#define X_DIRECTION_PORT        GPIOB // D5
#define X_DIRECTION_PIN         4
#define Y_DIRECTION_PORT        GPIOB // D6
#define Y_DIRECTION_PIN         10
#define Z_DIRECTION_PORT        GPIOA // D7
#define Z_DIRECTION_PIN         8
#define DIRECTION_OUTMODE       GPIO_BITBAND
//#define DIRECTION_PINMODE       PINMODE_OD // Uncomment for open drain outputs

// Limit inputs (placeholders, no switches fitted yet).
#define X_LIMIT_PORT            GPIOC // D9
#define X_LIMIT_PIN             7
#define Y_LIMIT_PORT            GPIOB // D10
#define Y_LIMIT_PIN             6
#define Z_LIMIT_PORT            GPIOA // D11
#define Z_LIMIT_PIN             7
#define LIMIT_INMODE            GPIO_BITBAND
#define Z_LIMIT_POLL            // PA7 shares EXTI line 7 with X limit PC7, so Z is polled instead.

#define AUXINPUT0_PORT          GPIOC // PC13: the Nucleo's blue user button (B1).
#define AUXINPUT0_PIN           13

// Reset input, mapped to the user button.
#if CONTROL_ENABLE & CONTROL_HALT
#define RESET_PORT              AUXINPUT0_PORT
#define RESET_PIN               AUXINPUT0_PIN
#endif

// CAN1 to the ODrive bus via a transceiver.
#define CAN_PORT                GPIOA
#define CAN_RX_PIN              11
#define CAN_TX_PIN              12
