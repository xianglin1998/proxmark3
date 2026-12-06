//-----------------------------------------------------------------------------
// Copyright (C) Proxmark3 contributors. See AUTHORS.md for details.
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// See LICENSE.txt for the text of the license.
//-----------------------------------------------------------------------------
// PM5 card side: a small MCU on the adapter owns the card front end's
// voltage, activation, reset and clock divider, and exposes those registers
// over SPI1. The card's I/O line is wired straight to USART6 and its clock
// comes from TMR1_CH4. A single-wire handshake on PA9 authenticates the
// smartcard module before any of that SPI/IO is used.
//-----------------------------------------------------------------------------

#ifndef SMARTCARD_HW_PM5_H
#define SMARTCARD_HW_PM5_H

#include <stdbool.h>
#include <stdint.h>

// True when the adapter's presence pull-up is seen. Does not handshake.
bool SmartCard_HwLinkPresent(void);

// Export for test access;
bool SmartCard_HwTestCtrlWrite(uint8_t reg, uint8_t val);
bool SmartCard_HwTestCtrlRead(uint8_t reg, uint8_t* buf, uint16_t len);
void SmartCard_HwTestClkPWM(void);

// Frames are bounded by the buffers this stack reserves, not by the MCU.
// Keep in step with ISO7816_MAX_FRAME in the command layer.
#define SC_PM5_MAX_FRAME        270

// Register map implemented by the MCU. A transfer is [op][reg] followed by
// one data byte; the opcode leaves the full 8-bit register space available.
#define SC_PM5_REG_VCC          0x01    // 0 = 1.8 V, 1 = 3 V, 2 = 5 V
#define SC_PM5_REG_CARD_CTRL    0x02    // 1 = activate, 0 = deactivate
#define SC_PM5_REG_OFFN         0x03    // read only: bit0 = 1 no fault, card present
#define SC_PM5_REG_RST          0x04    // 1 = reset released (high), 0 = asserted (low)
#define SC_PM5_REG_CLK_DIV      0x05    // 0 = /8, 1 = /4, 2 = /2, 3 = /1

// Card clock as it reaches the card by default. The timer can drive the front
// end faster; SmartCard_HwSetClock() picks one of the card-side rates.
#define SC_PM5_DEFAULT_CARD_CLK_HZ  3600000

// Divider the front end applies to its clock input.
#define SC_PM5_CLK_DIV_1        1
#define SC_PM5_CLK_DIV_2        2

#endif // SMARTCARD_HW_PM5_H
