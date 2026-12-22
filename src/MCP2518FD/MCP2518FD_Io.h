/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2026 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2518FD/graphs/contributors.
 */

#ifndef MCP2518FD_MCP2518FD_IO_H_
#define MCP2518FD_MCP2518FD_IO_H_

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include <stdint.h>

#undef max
#undef min
#include <functional>

#include "MCP2518FD_Const.h"
#include "MCP2518FD_Types.h"

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

namespace MCP2518FD
{

/**************************************************************************************
 * TYPEDEF
 **************************************************************************************/

typedef std::function<void()>                 SpiSelectFunc;
typedef std::function<void()>                 SpiDeselectFunc;
typedef std::function<uint8_t(uint8_t const)> SpiTransferFunc;

/**************************************************************************************
 * CLASS DECLARATION
 **************************************************************************************/

class MCP2518FD_Io
{

public:

  MCP2518FD_Io(SpiSelectFunc select, SpiDeselectFunc deselect, SpiTransferFunc transfer, MicroSecondFunc micros);


  void reset();

  /* All read functions verify the CRC transmitted by the MCP2518FD
   * and return false if no valid data could be obtained.
   */
  bool readRegister     (Register const reg, uint32_t & data);
  bool readRegister     (Register const reg, uint32_t * data, size_t const num_words);
  void writeRegister    (Register const reg, uint32_t const data);
  void writeRegisterByte(Register const reg, uint8_t const byte_pos, uint8_t const data); /* byte_pos = 0: bits 7-0, ..., byte_pos = 3: bits 31-24 */

  /* The RAM can only be accessed in multiples of 4 bytes, 'ram_addr' is relative to the start of the RAM. */
  bool readRam          (uint16_t const ram_addr, uint8_t * data, size_t const num_bytes);
  void writeRam         (uint16_t const ram_addr, uint8_t const * data, size_t const num_bytes);


private:

  SpiSelectFunc _select;
  SpiDeselectFunc _deselect;
  SpiTransferFunc _transfer;
  MicroSecondFunc _micros;

  bool read (uint16_t const addr, uint8_t const crc_len, uint8_t * data, size_t const num_bytes);
  void write(uint16_t const addr, uint8_t const * data, size_t const num_bytes);

};

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

} /* MCP2518FD */

#endif /* MCP2518FD_MCP2518FD_IO_H_ */
