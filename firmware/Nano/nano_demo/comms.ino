// Automoton V2 - Nano: outbound link to the Uno (Serial1 on D0/D1).
//
// Wire format -- extended from the calibration GUI's 0xAA + 8-float
// frame to add a 9th value (the neck angle) so the Nano can drive
// the neck servo without rewiring it off Uno D3.
//
//   byte  0      : 0xAA              start-of-frame marker (unchanged)
//   bytes 1..32  : 8 LE floats       leg target angles in canonical
//                                     order (FL_u FL_l FR_u FR_l
//                                            BL_u BL_l BR_u BR_l)
//   byte  33     : uint8_t           neck angle 0..180 (NEW in V2)
//
// Total: 34 bytes on the wire @ 250000 8N1 = ~1.4 ms per frame.
// Baud MUST match Uno/main/comms.ino COMM_BAUD.
// Comfortably under the gait-step interval (>=20 ms).
//
// The desktop USB 0xBC protocol (used by the calibration GUI for
// tuning) is handled in main.ino, NOT here. This file is only the
// Nano -> Uno wire.

// Nano -> Uno link rate. 250000 divides the Uno's 16 MHz clock exactly
// (0% baud error); 115200 carries ~2% error on the Uno's AVR UART.
static const unsigned long NANO_UNO_BAUD = 250000;

bool setupSerial() {
  Serial1.begin(NANO_UNO_BAUD);
  return true;
}

void sendRobotValues(float legs[8], uint8_t neck_byte) {
  Serial1.write((uint8_t)0xAA);

  uint8_t* raw = (uint8_t*)legs;
  Serial1.write(raw, 8 * sizeof(float));

  Serial1.write(neck_byte);
}
