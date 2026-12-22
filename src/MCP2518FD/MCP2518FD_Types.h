/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2026 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2518FD/graphs/contributors.
 */

#ifndef MCP2518FD_MCP2518FD_TYPES_H_
#define MCP2518FD_MCP2518FD_TYPES_H_

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include <stdint.h>
#include <stdlib.h>

#undef max
#undef min
#include <functional>

#include "MCP2518FD_Const.h"

/**************************************************************************************
 * FORWARD DECLARATION
 **************************************************************************************/

class ArduinoMCP2518FD;

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

/* All types reside within the namespace so that this library can be
 * used alongside 107-Arduino-MCP2515 within the same sketch.
 */
namespace MCP2518FD
{

/**************************************************************************************
 * TYPEDEF
 **************************************************************************************/

typedef std::function<unsigned long()> MicroSecondFunc;
typedef std::function<unsigned long()> MilliSecondFunc;
typedef std::function<void(ArduinoMCP2518FD *)> OnTransmitBufferEmptyFunc;
typedef std::function<void(EFLG const)> OnCanErrorFunc;
typedef std::function<void(EFLG const)> OnCanWarningFunc;

/* Classic CAN: BR_<bit rate>_<oscillator frequency>
 * CAN FD:      BR_<nominal bit rate>_<data bit rate>_<oscillator frequency>
 */
enum class CanBitRate : size_t
{
  BR_10kBPS_40MHZ = 0,
  BR_20kBPS_40MHZ,
  BR_50kBPS_40MHZ,
  BR_100kBPS_40MHZ,
  BR_125kBPS_40MHZ,
  BR_250kBPS_40MHZ,
  BR_500kBPS_40MHZ,
  BR_800kBPS_40MHZ,
  BR_1000kBPS_40MHZ,

  BR_125kBPS_500kBPS_40MHZ,
  BR_250kBPS_1000kBPS_40MHZ,
  BR_250kBPS_2000kBPS_40MHZ,
  BR_500kBPS_1000kBPS_40MHZ,
  BR_500kBPS_2000kBPS_40MHZ,
  BR_500kBPS_4000kBPS_40MHZ,
  BR_500kBPS_5000kBPS_40MHZ,
  BR_1000kBPS_2000kBPS_40MHZ,
  BR_1000kBPS_4000kBPS_40MHZ,
  BR_1000kBPS_5000kBPS_40MHZ,
  BR_1000kBPS_8000kBPS_40MHZ,

  BR_10kBPS_20MHZ,
  BR_20kBPS_20MHZ,
  BR_50kBPS_20MHZ,
  BR_100kBPS_20MHZ,
  BR_125kBPS_20MHZ,
  BR_250kBPS_20MHZ,
  BR_500kBPS_20MHZ,
  BR_800kBPS_20MHZ,
  BR_1000kBPS_20MHZ,

  BR_125kBPS_500kBPS_20MHZ,
  BR_250kBPS_1000kBPS_20MHZ,
  BR_250kBPS_2000kBPS_20MHZ,
  BR_500kBPS_1000kBPS_20MHZ,
  BR_500kBPS_2000kBPS_20MHZ,
  BR_500kBPS_4000kBPS_20MHZ,
  BR_1000kBPS_2000kBPS_20MHZ,
  BR_1000kBPS_4000kBPS_20MHZ
};

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

} /* MCP2518FD */

#endif /* MCP2518FD_MCP2518FD_TYPES_H_ */
