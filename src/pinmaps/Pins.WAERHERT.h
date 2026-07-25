// -------------------------------------------------------------------------------------------------
// Pin map for OnStep WAERHERT (ESP32-S3)
#pragma once

#if defined(ESP32)
// Warning this relies on a fix in Mount.cpp where positions are only saved every 30 seconds to "NVRAM"
#define NV_ENDURANCE                  NVE_VHIGH

// Board USB Power Delivery negotiation (AP33772) runs at this early board hook (see waerhert/WaerhertPD.cpp)
extern void waerhertBoardInit();
#define PIN_INIT() waerhertBoardInit()

// Serial0: RX Pin GPIO3, TX Pin GPIO1 (not connected on WAERHERT)
// Serial hardware UART for MODBUS (RS485): RX Pin GPIO16, TX Pin GPIO17
// CAN bus: TX Pin GPIO18, RX Pin GPIO8

#if SERIAL_A_BAUD_DEFAULT != OFF
  #define SERIAL_A              Serial
#endif
#if SERIAL_B_BAUD_DEFAULT != OFF
  #define SERIAL_B              Serial2          // MODBUS (RS485) on GPIO16/GPIO17 if needed for communications
#endif

// TMC UART is unused here (GENERIC drivers), but set it to a hardware serial like the
// other ESP32 pinmaps so <SoftwareSerial.h> (absent on ESP32) isn't pulled into the build
#define SERIAL_TMC              Serial1

// Uses ESP32-S3 I2C on GPIO5 (SCL) and GPIO6 (SDA) for PD controller

// The multi-purpose pins
#define AUX2_PIN                2                // GPIO2 (Exposed)
#define AUX3_PIN                7                // GPIO7 (Exposed)
#define AUX4_PIN                9                // GPIO9 (Exposed)
#define AUX5_PIN                10               // GPIO10 (Exposed)
#define AUX6_PIN                39               // GPIO39 (Exposed)
#define AUX7_PIN                40               // GPIO40 (Exposed)
#define AUX8_PIN                41               // GPIO41 (Exposed)

// Misc. pins
#ifndef ONE_WIRE_PIN
  #define ONE_WIRE_PIN          AUX2_PIN         // Default Pin for OneWire bus
#endif

// The status LED is a LED connected to GPIO15
#ifdef STATUS_LED_ON_STATE
  #undef STATUS_LED_ON_STATE
#endif
#define STATUS_LED_ON_STATE     HIGH
#ifndef STATUS_LED_PIN
  #define STATUS_LED_PIN        15               // Status LED
#endif
#ifdef MOUNT_LED_ON_STATE
  #undef MOUNT_LED_ON_STATE
#endif
#define MOUNT_LED_ON_STATE      HIGH
#define MOUNT_LED_PIN           STATUS_LED_PIN

// For a piezo buzzer
#ifndef STATUS_BUZZER_PIN
  #define STATUS_BUZZER_PIN     42               // GPIO42 (Exposed)
#endif

// The PPS pin is a 3.3V logic input, OnStep measures time between rising edges and adjusts the internal sidereal clock frequency
#ifndef PPS_SENSE_PIN
  #define PPS_SENSE_PIN         AUX8_PIN         // PPS time source, GPS for example
#endif

// The limit switch sense is a logic level input normally pull high (2k resistor,) shorted to ground it stops gotos/tracking
#ifndef LIMIT_SENSE_PIN
  #define LIMIT_SENSE_PIN       AUX7_PIN
#endif

// Button on GPIO38
#define BUTTON_PIN              38               // Button 3

// Motor control via ULN2003 buffer chip
// SHARED_ENABLE_PIN is not needed as each motor has its own enable pin

// Axis1 RA/Azm step/dir driver (Motor A)
#define AXIS1_ENABLE_PIN        14               // Motor A - EN (ULN O4)
#define AXIS1_M0_PIN            OFF              // Not used for simple Step/Dir
#define AXIS1_M1_PIN            OFF              // Not used for simple Step/Dir
#define AXIS1_M2_PIN            OFF              // Not used for simple Step/Dir
#define AXIS1_M3_PIN            OFF              // Not used for simple Step/Dir
#define AXIS1_STEP_PIN          12               // Motor A - PU (ULN O6)
#define AXIS1_DIR_PIN           13               // Motor A - DIR (ULN O5)
#ifndef AXIS1_SENSE_HOME_PIN
  #define AXIS1_SENSE_HOME_PIN  AUX3_PIN
#endif

// Axis2 Dec/Alt step/dir driver (Motor B)
#define AXIS2_ENABLE_PIN        48               // Motor B - EN (ULN O1)
#define AXIS2_M0_PIN            OFF              // Not used for simple Step/Dir
#define AXIS2_M1_PIN            OFF              // Not used for simple Step/Dir
#define AXIS2_M2_PIN            OFF              // Not used for simple Step/Dir
#define AXIS2_M3_PIN            OFF              // Not used for simple Step/Dir
#define AXIS2_STEP_PIN          21               // Motor B - PU (ULN O3)
#define AXIS2_DIR_PIN           47               // Motor B - DIR (ULN O2)
#ifndef AXIS2_SENSE_HOME_PIN
  #define AXIS2_SENSE_HOME_PIN  AUX4_PIN
#endif

// CAN bus interface pins
#define CAN_TX_PIN              18               // CAN TX
#define CAN_RX_PIN              8                // CAN RX

// For additional peripherals
#define I2C_SDA_PIN             6                // I2C SDA (PD Controller)
#define I2C_SCL_PIN             5                // I2C SCL (PD Controller)
#define PD_CONTROLLER_INT_PIN   4                // PD Controller INT

// ST4 interface on exposed GPIO pins
#define ST4_RA_W_PIN            AUX5_PIN         // ST4 RA- West
#define ST4_DEC_S_PIN           AUX6_PIN         // ST4 DE- South
#define ST4_DEC_N_PIN           AUX7_PIN         // ST4 DE+ North
#define ST4_RA_E_PIN            AUX8_PIN         // ST4 RA+ East

#else
#error "Wrong processor for this configuration!"

#endif