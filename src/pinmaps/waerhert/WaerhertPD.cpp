// -------------------------------------------------------------------------------------------------
// WAERHERT board USB Power Delivery negotiation (AP33772 sink controller)
#include "../../Common.h"

#if PINMAP == WAERHERT

#include <Wire.h>
#include "AP33772/AP33772.h"

AP33772 ap33772; // Automatically wire to Wire0

// Invoked via PIN_INIT() early in setup(), before WIRE_INIT(), so bring up I2C here.
void waerhertBoardInit() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  ap33772.begin();
  ap33772.setVoltage(12000); //Set voltage at 12V
  ap33772.printPDO();
}

#endif
