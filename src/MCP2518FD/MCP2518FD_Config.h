/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2026 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2518FD/graphs/contributors.
 */

#ifndef MCP2518FD_MCP2518FD_CONFIG_H_
#define MCP2518FD_MCP2518FD_CONFIG_H_

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include "MCP2518FD_Io.h"
#include "MCP2518FD_Types.h"

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

namespace MCP2518FD
{

/**************************************************************************************
 * TYPEDEF
 **************************************************************************************/

enum class Mode : uint8_t
{
  Normal     = 0x00, /* Supports both CAN FD and Classic CAN 2.0 frames. */
  Sleep      = 0x01,
  Loopback   = 0x02, /* Internal loopback. */
  ListenOnly = 0x03,
  Config     = 0x04
};

typedef struct
{
  uint32_t CiNBTCFG;
  uint32_t CiDBTCFG;
  uint32_t CiTDC;
  bool     is_fd;
} CanBitRateConfig;

/**************************************************************************************
 * CONVERSION FUNCTIONS
 **************************************************************************************/

/* All parameters are specified in time quanta, bit time = 1 (SYNC) + tseg1 + tseg2. */
constexpr uint32_t toBitTimeReg(uint32_t const brp, uint32_t const tseg1, uint32_t const tseg2, uint32_t const sjw)
{
  return ((brp - 1) << 24) | ((tseg1 - 1) << 16) | ((tseg2 - 1) << 8) | (sjw - 1);
}

/* Automatic transmitter delay compensation, the offset is specified in clock cycles. */
constexpr uint32_t toTdcReg(uint32_t const tdco)
{
  return (static_cast<uint32_t>(2) << 16) | (tdco << 8);
}

constexpr CanBitRateConfig toClassicConfig(uint32_t const nominal)
{
  return CanBitRateConfig{nominal, 0x000E0303 /* Reset value. */, 0, false};
}

constexpr CanBitRateConfig toFdConfig(uint32_t const nominal, uint32_t const data, uint32_t const tdc)
{
  return CanBitRateConfig{nominal, data, tdc, true};
}

/**************************************************************************************
 * CONSTANTS
 **************************************************************************************/

/* The bit timing is calculated according to the recommendations provided by the MCP25xxFD
 * family reference manual (DS20005678E), section 3.4.7:
 * - The sample point is located at 80 % (exception: 75 % for a data bit rate of 5 MBit/s).
 * - The synchronization jump width is as large as possible.
 * - The prescalers for nominal and data bit rate are identical.
 * - Transmitter delay compensation is enabled for data bit rates >= 1 MBit/s, TDCO = BRP * TSEG1.
 */
static CanBitRateConfig constexpr BitRate_10kBPS_40MHz     = toClassicConfig(toBitTimeReg(20, 159, 40, 40));
static CanBitRateConfig constexpr BitRate_20kBPS_40MHz     = toClassicConfig(toBitTimeReg(10, 159, 40, 40));
static CanBitRateConfig constexpr BitRate_50kBPS_40MHz     = toClassicConfig(toBitTimeReg( 4, 159, 40, 40));
static CanBitRateConfig constexpr BitRate_100kBPS_40MHz    = toClassicConfig(toBitTimeReg( 2, 159, 40, 40));
static CanBitRateConfig constexpr BitRate_125kBPS_40MHz    = toClassicConfig(toBitTimeReg( 1, 255, 64, 64));
static CanBitRateConfig constexpr BitRate_250kBPS_40MHz    = toClassicConfig(toBitTimeReg( 1, 127, 32, 32));
static CanBitRateConfig constexpr BitRate_500kBPS_40MHz    = toClassicConfig(toBitTimeReg( 1,  63, 16, 16));
static CanBitRateConfig constexpr BitRate_800kBPS_40MHz    = toClassicConfig(toBitTimeReg( 1,  39, 10, 10));
static CanBitRateConfig constexpr BitRate_1000kBPS_40MHz   = toClassicConfig(toBitTimeReg( 1,  31,  8,  8));

static CanBitRateConfig constexpr BitRate_125kBPS_500kBPS_40MHz     = toFdConfig(toBitTimeReg(2, 127, 32, 32), toBitTimeReg(2, 31, 8, 8), 0);
static CanBitRateConfig constexpr BitRate_250kBPS_1000kBPS_40MHz    = toFdConfig(toBitTimeReg(1, 127, 32, 32), toBitTimeReg(1, 31, 8, 8), toTdcReg(31));
static CanBitRateConfig constexpr BitRate_250kBPS_2000kBPS_40MHz    = toFdConfig(toBitTimeReg(1, 127, 32, 32), toBitTimeReg(1, 15, 4, 4), toTdcReg(15));
static CanBitRateConfig constexpr BitRate_500kBPS_1000kBPS_40MHz    = toFdConfig(toBitTimeReg(1,  63, 16, 16), toBitTimeReg(1, 31, 8, 8), toTdcReg(31));
static CanBitRateConfig constexpr BitRate_500kBPS_2000kBPS_40MHz    = toFdConfig(toBitTimeReg(1,  63, 16, 16), toBitTimeReg(1, 15, 4, 4), toTdcReg(15));
static CanBitRateConfig constexpr BitRate_500kBPS_4000kBPS_40MHz    = toFdConfig(toBitTimeReg(1,  63, 16, 16), toBitTimeReg(1,  7, 2, 2), toTdcReg( 7));
static CanBitRateConfig constexpr BitRate_500kBPS_5000kBPS_40MHz    = toFdConfig(toBitTimeReg(1,  63, 16, 16), toBitTimeReg(1,  5, 2, 2), toTdcReg( 5));
static CanBitRateConfig constexpr BitRate_1000kBPS_2000kBPS_40MHz   = toFdConfig(toBitTimeReg(1,  31,  8,  8), toBitTimeReg(1, 15, 4, 4), toTdcReg(15));
static CanBitRateConfig constexpr BitRate_1000kBPS_4000kBPS_40MHz   = toFdConfig(toBitTimeReg(1,  31,  8,  8), toBitTimeReg(1,  7, 2, 2), toTdcReg( 7));
static CanBitRateConfig constexpr BitRate_1000kBPS_5000kBPS_40MHz   = toFdConfig(toBitTimeReg(1,  31,  8,  8), toBitTimeReg(1,  5, 2, 2), toTdcReg( 5));
static CanBitRateConfig constexpr BitRate_1000kBPS_8000kBPS_40MHz   = toFdConfig(toBitTimeReg(1,  31,  8,  8), toBitTimeReg(1,  3, 1, 1), toTdcReg( 3));

static CanBitRateConfig constexpr BitRate_10kBPS_20MHz     = toClassicConfig(toBitTimeReg(10, 159, 40, 40));
static CanBitRateConfig constexpr BitRate_20kBPS_20MHz     = toClassicConfig(toBitTimeReg( 5, 159, 40, 40));
static CanBitRateConfig constexpr BitRate_50kBPS_20MHz     = toClassicConfig(toBitTimeReg( 2, 159, 40, 40));
static CanBitRateConfig constexpr BitRate_100kBPS_20MHz    = toClassicConfig(toBitTimeReg( 1, 159, 40, 40));
static CanBitRateConfig constexpr BitRate_125kBPS_20MHz    = toClassicConfig(toBitTimeReg( 1, 127, 32, 32));
static CanBitRateConfig constexpr BitRate_250kBPS_20MHz    = toClassicConfig(toBitTimeReg( 1,  63, 16, 16));
static CanBitRateConfig constexpr BitRate_500kBPS_20MHz    = toClassicConfig(toBitTimeReg( 1,  31,  8,  8));
static CanBitRateConfig constexpr BitRate_800kBPS_20MHz    = toClassicConfig(toBitTimeReg( 1,  19,  5,  5));
static CanBitRateConfig constexpr BitRate_1000kBPS_20MHz   = toClassicConfig(toBitTimeReg( 1,  15,  4,  4));

static CanBitRateConfig constexpr BitRate_125kBPS_500kBPS_20MHz     = toFdConfig(toBitTimeReg(1, 127, 32, 32), toBitTimeReg(1, 31, 8, 8), 0);
static CanBitRateConfig constexpr BitRate_250kBPS_1000kBPS_20MHz    = toFdConfig(toBitTimeReg(1,  63, 16, 16), toBitTimeReg(1, 15, 4, 4), toTdcReg(15));
static CanBitRateConfig constexpr BitRate_250kBPS_2000kBPS_20MHz    = toFdConfig(toBitTimeReg(1,  63, 16, 16), toBitTimeReg(1,  7, 2, 2), toTdcReg( 7));
static CanBitRateConfig constexpr BitRate_500kBPS_1000kBPS_20MHz    = toFdConfig(toBitTimeReg(1,  31,  8,  8), toBitTimeReg(1, 15, 4, 4), toTdcReg(15));
static CanBitRateConfig constexpr BitRate_500kBPS_2000kBPS_20MHz    = toFdConfig(toBitTimeReg(1,  31,  8,  8), toBitTimeReg(1,  7, 2, 2), toTdcReg( 7));
static CanBitRateConfig constexpr BitRate_500kBPS_4000kBPS_20MHz    = toFdConfig(toBitTimeReg(1,  31,  8,  8), toBitTimeReg(1,  3, 1, 1), toTdcReg( 3));
static CanBitRateConfig constexpr BitRate_1000kBPS_2000kBPS_20MHz   = toFdConfig(toBitTimeReg(1,  15,  4,  4), toBitTimeReg(1,  7, 2, 2), toTdcReg( 7));
static CanBitRateConfig constexpr BitRate_1000kBPS_4000kBPS_20MHz   = toFdConfig(toBitTimeReg(1,  15,  4,  4), toBitTimeReg(1,  3, 1, 1), toTdcReg( 3));

/**************************************************************************************
 * CLASS DECLARATION
 **************************************************************************************/

class MCP2518FD_Config
{
public:
  MCP2518FD_Config(MCP2518FD_Io & io, MilliSecondFunc millis);


  bool isReady         ();
  bool setMode         (Mode const mode);

  /* The functions below only have an effect in Mode::Config. */
  void setBitRateConfig(CanBitRateConfig const bit_rate_config);
  void configureFifos  (uint8_t const tx_fifo_depth);

  void enableIntFlags  (uint32_t const int_flags);

  void disableFilter   (uint8_t const filter_num);
  void setFilter       (uint8_t const filter_num, uint32_t const mask, uint32_t const id);
  void acceptAll       (uint8_t const filter_num);


private:
  MCP2518FD_Io & _io;
  MilliSecondFunc _millis;

  bool wakeUp      ();
  bool requestMode (Mode const mode);
  bool isMode      (Mode const mode);
  void enableFilter(uint8_t const filter_num, uint32_t const mask_reg, uint32_t const obj_reg);
};

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

} /* MCP2518FD */

#endif /* MCP2518FD_MCP2518FD_CONFIG_H_ */
