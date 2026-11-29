// lsm6dsox.h -- minimal I2C driver for the ST LSM6DSOX accelerometer/gyro,
// using only the accelerometer. Ported register-for-register from the
// MicroPython driver used on the Pico 2 W build of this project
// (livequakes-pico-sensor/lsm6dsox.py), so behavior matches exactly.
#pragma once

#include <Arduino.h>

class LSM6DSOX {
public:
  // addr defaults to 0x6A (SDO/SA0 tied low -- the common breakout default,
  // e.g. the Adafruit LSM6DSOX breakout). Pass 0x6C if your board has SDO
  // tied high instead.
  explicit LSM6DSOX(uint8_t addr = 0x6A);

  // Resets, configures (104 Hz ODR, +/-2g range, BDU+auto-increment), and
  // verifies WHO_AM_I. Returns true on success. Call after Wire.begin().
  bool begin();

  // Reads the current acceleration vector in g's.
  void acceleration(float &x, float &y, float &z);

private:
  uint8_t _addr;

  void writeReg(uint8_t reg, uint8_t value);
  uint8_t readReg(uint8_t reg);
  void readRegs(uint8_t reg, uint8_t *buf, uint8_t len);

  static constexpr uint8_t WHO_AM_I = 0x0F;
  static constexpr uint8_t CHIP_ID = 0x6C;
  static constexpr uint8_t CTRL1_XL = 0x10;
  static constexpr uint8_t CTRL3_C = 0x12;
  static constexpr uint8_t OUTX_L_A = 0x28;
  static constexpr uint8_t ODR_104HZ_FS_2G = 0x40;
  static constexpr uint8_t SW_RESET = 0x01;
  static constexpr uint8_t BDU_IF_INC = 0x44;
  static constexpr float SENSITIVITY_2G_MG = 0.061f;
};
