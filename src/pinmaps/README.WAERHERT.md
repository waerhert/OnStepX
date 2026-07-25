# WAERHERT Board

The WAERHERT is an ESP32-S3 based telescope controller board. It features:

- ESP32-S3-WROOM-1U as the main processor
- Dedicated STEP/DIR/EN pins for driving two stepper motors via ULN2003 buffer
- CANbus transceiver (TCAN332) 
- MODBUS transceiver (SP3485EN)
- I2C interface for PD controller
- Multiple exposed GPIO pins for additional functionality

## Hardware Details

### ESP32-S3-WROOM-1U Complete Pinout Table for WAERHERT

| PIN # | ESP32 Pin Name | Function on WAERHERT | Motor Control Function |
|-------|----------------|------------------------|------------------------|
| 1     | GND           | Ground                 | - |
| 2     | 3V3           | 3.3V Power Supply      | - |
| 3     | EN            | Reset (with button)    | - |
| 4     | IO4           | PD Controller INT      | - |
| 5     | IO5           | I2C SCL (PD Controller)| - |
| 6     | IO6           | I2C SDA (PD Controller)| - |
| 7     | IO7           | GPIO7 (Exposed)        | - |
| 8     | IO15          | LED (Status LED)       | - |
| 9     | IO16          | RS485 RO (MODBUS)      | - |
| 10    | IO17          | RS485 DI (MODBUS)      | - |
| 11    | IO18          | CAN TX                 | - |
| 12    | IO8           | CAN RX                 | - |
| 13    | USB_D-        | USB Data -             | - |
| 14    | USB_D+        | USB Data +             | - |
| 15    | IO3           | Not connected          | - |
| 16    | IO46          | GPIO46 (Exposed)       | - |
| 17    | IO9           | GPIO9 (Exposed)        | - |
| 18    | IO10          | GPIO10 (Exposed)       | - |
| 19    | IO11          | ULN2003 Input 7        | Not connected |
| 20    | IO12          | ULN2003 Input 6        | Motor A - PU (ULN O6) |
| 21    | IO13          | ULN2003 Input 5        | Motor A - DIR (ULN O5) |
| 22    | IO14          | ULN2003 Input 4        | Motor A - EN (ULN O4) |
| 23    | IO21          | ULN2003 Input 3        | Motor B - PU (ULN O3) |
| 24    | IO47          | ULN2003 Input 2        | Motor B - DIR (ULN O2) |
| 25    | IO48          | ULN2003 Input 1        | Motor B - EN (ULN O1) |
| 26    | IO45          | Not connected          | - |
| 27    | IO0           | BOOT (with button)     | - |
| 28    | IO35          | Not connected          | - |
| 29    | IO36          | Not connected          | - |
| 30    | IO37          | Not connected          | - |
| 31    | IO38          | Button 3               | - |
| 32    | IO39          | GPIO39 (Exposed)       | - |
| 33    | IO40          | GPIO40 (Exposed)       | - |
| 34    | IO41          | GPIO41 (Exposed)       | - |
| 35    | IO42          | GPIO42 (Exposed)       | - |
| 36    | RXD0          | Not connected          | - |
| 37    | TXD0          | Not connected          | - |
| 38    | IO2           | GPIO2 (Exposed)        | - |
| 39    | IO1           | GPIO1 (Exposed)        | - |
| 40-41 | GND           | Ground                 | - |

## ULN2003 Connections

| ULN2003 Pin | Type | ESP32 Connection | Function | Motor Control |
|------------|------|------------------|----------|---------------|
| 1 | Input I1 | GPIO48 | Motor B - EN Input | - |
| 2 | Input I2 | GPIO47 | Motor B - DIR Input | - |
| 3 | Input I3 | GPIO21 | Motor B - PU (STEP) Input | - |
| 4 | Input I4 | GPIO14 | Motor A - EN Input | - |
| 5 | Input I5 | GPIO13 | Motor A - DIR Input | - |
| 6 | Input I6 | GPIO12 | Motor A - PU (STEP) Input | - |
| 7 | Input I7 | GPIO11 | Not connected | - |
| 8 | GND | GND | Ground | - |
| 9 | COM | +5V | Common (connected to +5V) | - |
| 10 | Output O7 | ULN2003_MISC | Not connected | - |
| 11 | Output O6 | PU_A | Motor A - Pulse (STEP) | Motor A |
| 12 | Output O5 | DIR_A | Motor A - Direction | Motor A |
| 13 | Output O4 | EN_A | Motor A - Enable | Motor A |
| 14 | Output O3 | PU_B | Motor B - Pulse (STEP) | Motor B |
| 15 | Output O2 | DIR_B | Motor B - Direction | Motor B |
| 16 | Output O1 | EN_B | Motor B - Enable | Motor B |

## Motor Configuration Option Examples for WAERHERT

| Example | Motor 1 Type | Motor 1 Connections | Motor 2 Type | Motor 2 Connections |
|---------|-------------|---------------------|-------------|---------------------|
| 1 | Step/Dir (A) | STEP: IO12→ULN O6<br>DIR: IO13→ULN O5<br>EN: IO14→ULN O4 | Step/Dir (B) | STEP: IO21→ULN O3<br>DIR: IO47→ULN O2<br>EN: IO48→ULN O1 |
| 2 | CANbus | TX: IO18<br>RX: IO8 | Step/Dir (A) | STEP: IO12→ULN O6<br>DIR: IO13→ULN O5<br>EN: IO14→ULN O4 |
| 3 | Modbus (RS485) | RO: IO16<br>DI: IO17 | Step/Dir (B) | STEP: IO21→ULN O3<br>DIR: IO47→ULN O2<br>EN: IO48→ULN O1 |
| 4 | CANbus | TX: IO18<br>RX: IO8 | Modbus (RS485) | RO: IO16<br>DI: IO17 |