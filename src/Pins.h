/**
 * @file Pins.h
 * @brief Arduino Nano pin assignments and output polarity.
 *
 *   Pin 2   MCP2515 INT          Pin A0  Signal 1, lamp A
 *   Pin 10  MCP2515 CS           Pin A1  Signal 1, lamp B
 *   Pin 11  MOSI                 Pin A2  Signal 2, lamp A
 *   Pin 12  MISO                 Pin A3  Signal 2, lamp B
 *   Pin 13  SCK                  Pin A5  Bell
 *   Pin 3   Gate 1 servo
 *   Pin 5   Gate 2 servo
 *
 * A5 is also the I2C SCL pin, so I2C is not available with this layout.
 * The Servo library uses Timer1, which disables PWM (analogWrite) on pins 9
 * and 10; pin 10 is only used as a digital chip-select, so that is fine.
 */
#ifndef PINS_H
#define PINS_H

#include <Arduino.h>

// MCP2515 CAN controller (consumed by OpenLCB_Single_Thread's ACan driver)
#define ACAN_FREQ     8000000UL  ///< crystal on the MCP2515 module (8 MHz or 16 MHz)
#define ACAN_CS_PIN   10
#define ACAN_INT_PIN  2
#define ACAN_RX_NBUF  2          ///< software receive buffers
#define ACAN_TX_NBUF  2          ///< software transmit buffers

// Gate servos
#define PIN_SERVO_G1   3
#define PIN_SERVO_G2   5

// Crossing signals (two lamps per signal, flashed alternately)
#define PIN_S1_LAMP_A  A0
#define PIN_S1_LAMP_B  A1
#define PIN_S2_LAMP_A  A2
#define PIN_S2_LAMP_B  A3

// Bell (driver / sound-module trigger)
#define PIN_BELL       A5

// Output polarity. These outputs are active-low (sinking through a driver
// or LED to +5 V). Swap ON/OFF if your drivers are active-high.
#define LAMP_ON   LOW
#define LAMP_OFF  HIGH
#define BELL_ON   LOW
#define BELL_OFF  HIGH

#endif // PINS_H
