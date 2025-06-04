// -----------------------------------------------------------------------------------
// axis step/dir motor driver

#include "Generic.h"

#ifdef STEP_DIR_LEGACY_PRESENT

#include "../../../../gpioEx/GpioEx.h"

#define WAERHERT true
#define ESP32 true

#if defined(WAERHERT) && defined(ESP32)
#include <TwaiCan.h>
#include <MKSServoCAN.h>

// CAN bus interface for MKSServoCAN
static TwaiCan* canBus = nullptr;
static bool mksServoCanInitialized = false;
#endif

// constructor
StepDirGeneric::StepDirGeneric(uint8_t axisNumber, const StepDirDriverPins *Pins, const StepDirDriverSettings *Settings) {
  this->axisNumber = axisNumber;

  strcpy(axisPrefix, " Axis_StepDirGeneric, ");
  axisPrefix[5] = '0' + axisNumber;

  this->Pins = Pins;
  settings = *Settings;
}

// setup driver
bool StepDirGeneric::init() {

  #if defined(WAERHERT) && defined(ESP32)
  // Only initialize the MKSServoCAN library once
  if (!mksServoCanInitialized && (axisNumber == 1 || axisNumber == 2)) {
    // Initialize CAN bus for MKS Servo drivers
    // Use the GPIO pins defined in Pins.WAERHERT.h
    canBus = new TwaiCan(static_cast<gpio_num_t>(CAN_TX_PIN), static_cast<gpio_num_t>(CAN_RX_PIN));
    
    // Initialize MKSServoCAN with the CAN bus
    if (MKSServoCAN::begin(canBus)) {
      mksServoCanInitialized = true;
      VF("MSG: MKSServoCAN initialized on GPIO "); V(CAN_TX_PIN); VF(" (TX) and GPIO "); V(CAN_RX_PIN); VLF(" (RX)");
    } else {
      VLF("ERR: MKSServoCAN initialization failed!");
    }

    /*
    MKSServoCAN::setWorkMode(1, 2);
    delay(100);
    MKSServoCAN::pollResponses();
    delay(100);
    MKSServoCAN::setWorkMode(2, 2);
    delay(100);
    MKSServoCAN::pollResponses();
    delay(100);
    MKSServoCAN::enableMotor(1, true);
    delay(100);
    MKSServoCAN::enableMotor(2, true);
    delay(100);
    MKSServoCAN::setMicrostep(1, 1);
    delay(100);
    
    delay(100);
    */
    uint16_t microsteps = settings.microsteps;
    MKSServoCAN::setMicrostep(axisNumber, microsteps);
  }
  #endif

  m0Pin = Pins->m0;
  m1Pin = Pins->m1;
  if (isDecayOnM2()) { decayPin = Pins->m2; m2Pin = OFF; } else { decayPin = Pins->decay; m2Pin = Pins->m2; }
  pinModeEx(decayPin, OUTPUT);
  digitalWriteEx(decayPin, getDecayPinState(settings.decay));

  #if DEBUG == VERBOSE
    VF("MSG: StepDirDriver"); V(axisNumber);
    V(", pins m0="); if (Pins->m0 == OFF) V("OFF"); else V(Pins->m0);
    V(", m1="); if (Pins->m1 == OFF) VF("OFF"); else V(Pins->m1);
    V(", m2="); if (m2Pin == OFF) VF("OFF"); else V(m2Pin);
    V(", decay="); if (decayPin == OFF) VF("OFF"); else V(decayPin);
    if (settings.status == ON) {
      V(", fault="); if (Pins->fault == OFF) VF("OFF"); else V(Pins->fault);
    }
    VL("");
  #endif

  // toggle the M2 pin states if needed, this allows extra flexibility for stand alone stepper drivers
  if (Pins->m2State == LOW) {
    if (bitRead(microstepCode, 2)) bitClear(microstepCode, 2); else bitSet(microstepCode, 2);
    if (bitRead(microstepCodeSlewing, 2)) bitClear(microstepCodeSlewing, 2); else bitSet(microstepCodeSlewing, 2);
  }

  microstepBitCode = microstepCode;
  microstepBitCodeM0 = bitRead(microstepBitCode, 0);
  microstepBitCodeM1 = bitRead(microstepBitCode, 1);
  microstepBitCodeM2 = bitRead(microstepBitCode, 2);

  microstepBitCodeGoto = microstepCodeSlewing;
  microstepBitCodeGotoM0 = bitRead(microstepBitCodeGoto, 0);
  microstepBitCodeGotoM1 = bitRead(microstepBitCodeGoto, 1);
  microstepBitCodeGotoM2 = bitRead(microstepBitCodeGoto, 2);

  pinModeEx(m0Pin, OUTPUT);
  digitalWriteEx(m0Pin, microstepBitCodeM0);
  pinModeEx(m1Pin, OUTPUT);
  digitalWriteEx(m1Pin, microstepBitCodeM1);
  pinModeEx(m2Pin, OUTPUT);
  digitalWriteEx(m2Pin, microstepBitCodeM2);

  // get status detection ready
  status.active = settings.status != OFF;

  // automatically set fault status for known drivers
  if (settings.status == ON) {
    switch (settings.model) {
      case DRV8825: settings.status = LOW; break;
      case ST820:   settings.status = LOW; break;
      default: break;
    }
  }

  // set fault pin mode
  if (settings.status == LOW) pinModeEx(Pins->fault, INPUT_PULLUP);
  #ifdef PULLDOWN
    if (settings.status == HIGH) pinModeEx(Pins->fault, INPUT_PULLDOWN);
  #else
    if (settings.status == HIGH) pinModeEx(Pins->fault, INPUT);
  #endif

  // check to see if the driver is ok if possible
  if (settings.status == LOW || settings.status == HIGH) {
    status.fault = digitalReadEx(Pins->fault) == settings.status;
    if (status.fault) {
      DF("ERR:"); D(axisPrefix); DLF("motor driver device fault!");
      return false;
    } else { VF("MSG:"); V(axisPrefix); VLF("motor driver device ok"); }
  }

  // set mode switching support flags
  // use low speed mode switch for TMC drivers or high speed otherwise
  modeSwitchAllowed = false;
  modeSwitchFastAllowed = microstepRatio != 1;
  return true;
}

IRAM_ATTR void StepDirGeneric::modeMicrostepTracking() {
  #if defined(WAERHERT) && defined(ESP32)
  // Send microstep command via MKSServoCAN for primary mount axes
  if (mksServoCanInitialized && (axisNumber == 1 || axisNumber == 2)) {
    // Get the microstep setting from Config.h via settings
    uint16_t microsteps = settings.microsteps;
    
    // Make sure we have a valid microstep value
    if (microsteps < 1) microsteps = 1;
    
    // Send command to set microsteps
    MKSServoCAN::setMicrostep(axisNumber, microsteps );
    //MKSServoCAN::pollResponses();
    
    #if DEBUG == VERBOSE
      VF("MSG: StepDirGeneric"); V(axisNumber);
      VF(", sending MKSServoCAN command to set tracking microstep mode to 1/"); VL(microsteps);
    #endif
  }
  #endif

  // Always set the physical pins for compatibility with all driver types
  if (m0Pin != OFF) digitalWriteF(m0Pin, microstepBitCodeM0);
  if (m1Pin != OFF) digitalWriteF(m1Pin, microstepBitCodeM1);
  digitalWriteEx(m2Pin, microstepBitCodeM2);
}

IRAM_ATTR int StepDirGeneric::modeMicrostepSlewing() {
  if (microstepRatio > 1) {
    #if defined(WAERHERT) && defined(ESP32)
    // Send microstep command via MKSServoCAN for primary mount axes
    if (mksServoCanInitialized && (axisNumber == 1 || axisNumber == 2)) {
      // For slewing, use the microstepsSlewing setting from Config.h via settings
      uint16_t microsteps = settings.microstepsSlewing;
      
      // If slewing microsteps not defined, use regular microsteps
      if (microsteps < 1) microsteps = settings.microsteps;
      
      // Make sure we have a valid microstep value
      if (microsteps < 1) microsteps = 1;
      
      // Send command to set microsteps for slewing
      MKSServoCAN::setMicrostep(axisNumber, microsteps );
      //MKSServoCAN::pollResponses();
      
      #if DEBUG == VERBOSE
        VF("MSG: StepDirGeneric"); V(axisNumber);
        VF(", sending MKSServoCAN command to set slewing microstep mode to 1/"); VL(microsteps);
      #endif
    }
    #endif

    // Always set the physical pins for compatibility with all driver types
    if (m0Pin != OFF) digitalWriteF(m0Pin, microstepBitCodeGotoM0);
    if (m1Pin != OFF) digitalWriteF(m1Pin, microstepBitCodeGotoM1);
    digitalWriteEx(m2Pin, microstepBitCodeGotoM2);
  }
  return microstepRatio;
}

void StepDirGeneric::modeDecayTracking() {
  if (settings.decay == OFF) return;
  int8_t state = getDecayPinState(settings.decay);
  if (state != OFF) digitalWriteEx(decayPin, state);
}

void StepDirGeneric::modeDecaySlewing() {
  if (settings.decaySlewing == OFF) return;
  int8_t state = getDecayPinState(settings.decaySlewing);
  if (state != OFF) digitalWriteEx(decayPin, state);
}

void StepDirGeneric::readStatus() {
  #if defined(WAERHERT) && defined(ESP32)
  // Poll for CAN bus responses if using MKSServoCAN
  if (mksServoCanInitialized && (axisNumber == 1)) {
    // Only check once per cycle (from axis 1)
    // MKSServoCAN::pollResponses();
  }
  #endif

  // Initialize status fields
  status.outputA.shortToGround = false;
  status.outputA.openLoad = false;
  status.outputB.shortToGround = false;
  status.outputB.openLoad = false;
  status.overTemperatureWarning = false;
  status.overTemperature = false;
  //status.standstill = true;
  status.fault = false;
}

int8_t StepDirGeneric::getDecayPinState(int8_t decay) {
  uint8_t state = OFF;
  if (decay == SPREADCYCLE) state = HIGH; else
  if (decay == STEALTHCHOP) state = LOW;  else
  if (decay == MIXED)       state = LOW;  else
  if (decay == FAST)        state = HIGH;
  return state;
}

bool StepDirGeneric::isDecayOnM2() {
  if (settings.model == TMC2209S || settings.model == TMC2225S) return true; else return false;
}

#endif
