#ifndef HUIYA_CORE_INC_DRV8316_PROTOCOL_H_
#define HUIYA_CORE_INC_DRV8316_PROTOCOL_H_

#include <stdbool.h>
#include <stdint.h>

// DRV8316C SPI register map (TI SLVSH07, section 8.6). Every register returns
// to its reset value at power-up and whenever nSLEEP puts the device to sleep.
enum {
  kDrv8316IcStatus = 0x0,
  kDrv8316Status1 = 0x1,
  kDrv8316Status2 = 0x2,
  kDrv8316Ctrl1 = 0x3,
  kDrv8316Ctrl2 = 0x4,
  kDrv8316Ctrl3 = 0x5,
  kDrv8316Ctrl4 = 0x6,
  kDrv8316Ctrl5 = 0x7,
  kDrv8316Ctrl6 = 0x8,
  kDrv8316Ctrl10 = 0xc
};

enum {
  kDrv8316Ctrl1Reset = 0x00,
  kDrv8316Ctrl2Reset = 0x60,  // SDO push-pull, 25 V/us, 6x PWM
  kDrv8316Ctrl3Reset = 0x46,  // SPI faults not reported on nFAULT
  kDrv8316Ctrl4Reset = 0x10,
  kDrv8316Ctrl5Reset = 0x00,  // CSA 0.15 V/A
  kDrv8316Ctrl6Reset = 0x00,  // buck enabled
  kDrv8316Ctrl10Reset = 0x00,
  kDrv8316Unlock = 0x03,      // CTRL1 REG_LOCK = 011b
  kDrv8316ClearFault = 0x01,  // CTRL2 CLR_FLT, self-clearing
  kDrv8316Pwm3x = 0x04,       // CTRL2 PWM_MODE = 10b
  kDrv8316PwmMask = 0x06,
  kDrv8316SpiFaultReportOff = 0x02,  // CTRL3 SPI_FLT_REP
  kDrv8316DriverOff = 0x80,          // CTRL4 DRV_OFF: all FETs Hi-Z
  kDrv8316CsaGainMask = 0x03,        // CTRL5: 0.15, 0.3, 0.6, 1.2 V/A
  kDrv8316BuckDisable = 0x01,        // CTRL6 BUCK_DIS
  kDrv8316Fault = 0x01,              // IC status FAULT
  kDrv8316SpiFault = 0x20,           // IC status SPI_FLT
  kDrv8316NoPowerOnReset = 0x08,     // IC status NPOR: 1 after a fault clear
  // SLVSH07 Table 8-15: STATUS2 bits 6:0 are defined fault indications;
  // bit 7 is reserved. Retain the full received byte as evidence.
  kDrv8316Status2FaultMask = 0x7f
};

// SDI word: B15 = 1 for read, B14..B9 address, B8 even parity, B7..B0 data.
// The SDO word of the same frame is the IC status byte, then the register
// content (for a write, the content before the write).
uint16_t Drv8316MakeRead(uint8_t address);
uint16_t Drv8316MakeWrite(uint8_t address, uint8_t data);
bool Drv8316ParityValid(uint16_t word);

#endif  // HUIYA_CORE_INC_DRV8316_PROTOCOL_H_
