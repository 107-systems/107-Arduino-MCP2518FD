/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2026 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2518FD/graphs/contributors.
 */

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include "MCP2518FD_Config.h"

#include <assert.h>

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

namespace MCP2518FD
{

/**************************************************************************************
 * CONSTANTS
 **************************************************************************************/

/* Mode changes are delayed until the current frame has been completely
 * transmitted/received, this takes up to 16 ms at a bit rate of 10 kBit/s.
 */
static unsigned long constexpr TIMEOUT_ms = 20;

/**************************************************************************************
 * INTERNAL FUNCTIONS
 **************************************************************************************/

static uint32_t toFilterReg(uint32_t const id, bool const is_ext)
{
  return is_ext ? toExtIdReg(id) : toStdIdReg(id);
}

/**************************************************************************************
 * CTOR/DTOR
 **************************************************************************************/

MCP2518FD_Config::MCP2518FD_Config(MCP2518FD_Io & io, MilliSecondFunc millis)
: _io{io}
, _millis{millis}
{

}

/**************************************************************************************
 * PUBLIC MEMBER FUNCTIONS
 **************************************************************************************/

bool MCP2518FD_Config::isReady()
{
  uint32_t osc = 0;
  return _io.readRegister(Register::OSC, osc) && ((osc & bm(OSC::OSCRDY)) == bm(OSC::OSCRDY));
}

bool MCP2518FD_Config::setMode(Mode const mode)
{
  if (!wakeUp())
    return false;

  /* Directly changing between modes is not allowed, one always
   * has to pass through configuration mode.
   */
  if (!requestMode(Mode::Config))
    return false;

  if (mode == Mode::Config)
    return true;

  return requestMode(mode);
}

void MCP2518FD_Config::setBitRateConfig(CanBitRateConfig const bit_rate_config)
{
  _io.writeRegister(Register::CiNBTCFG, bit_rate_config.CiNBTCFG);
  _io.writeRegister(Register::CiDBTCFG, bit_rate_config.CiDBTCFG);
  _io.writeRegister(Register::CiTDC,    bit_rate_config.CiTDC);
}

void MCP2518FD_Config::configureFifos(uint8_t const tx_fifo_depth)
{
  static_assert(((TX_FIFO_MAX_DEPTH + RX_FIFO_DEPTH) * MSG_OBJ_SIZE) <= RAM_SIZE, "FIFO configuration exceeds available RAM");
  assert((tx_fifo_depth > 0) && (tx_fifo_depth <= TX_FIFO_MAX_DEPTH));

  /* Disable both transmit queue (TXQEN) and transmit event FIFO (STEF)
   * so that they do not occupy any RAM.
   */
  _io.writeRegisterByte(Register::CiCON, 2, 0);

  /* FIFO #1: Transmit. */
  _io.writeRegister(Register::CiFIFOCON1, (PLSIZE_64_BYTES << bp(CiFIFOCON::PLSIZE0)) |
                                          (static_cast<uint32_t>(tx_fifo_depth - 1) << bp(CiFIFOCON::FSIZE0)) |
                                          bm(CiFIFOCON::TXEN));
  /* FIFO #2: Receive. */
  _io.writeRegister(Register::CiFIFOCON2, (PLSIZE_64_BYTES << bp(CiFIFOCON::PLSIZE0)) |
                                          (static_cast<uint32_t>(RX_FIFO_DEPTH - 1) << bp(CiFIFOCON::FSIZE0)) |
                                          bm(CiFIFOCON::RXOVIE) |
                                          bm(CiFIFOCON::TFNRFNIE));
}

void MCP2518FD_Config::enableIntFlags(uint32_t const int_flags)
{
  /* This also clears all currently pending interrupt flags. */
  _io.writeRegister(Register::CiINT, int_flags);
}

void MCP2518FD_Config::disableFilter(uint8_t const filter_num)
{
  _io.writeRegisterByte(Register::CiFLTCON0 + filter_num, 0, 0);
}

void MCP2518FD_Config::setFilter(uint8_t const filter_num, uint32_t const mask, uint32_t const id)
{
  bool const is_ext = (id & CAN_EFF_BITMASK) == CAN_EFF_BITMASK;

  /* Setting MIDE ensures that standard filters only match standard
   * frames and that extended filters only match extended frames.
   */
  enableFilter(filter_num,
               toFilterReg(mask, is_ext) | bm(CiMASK::MIDE),
               toFilterReg(id,   is_ext) | (is_ext ? bm(CiFLTOBJ::EXIDE) : 0));
}

void MCP2518FD_Config::acceptAll(uint8_t const filter_num)
{
  enableFilter(filter_num, 0, 0);
}

/**************************************************************************************
 * PRIVATE MEMBER FUNCTIONS
 **************************************************************************************/

bool MCP2518FD_Config::wakeUp()
{
  /* The MCP2518FD may go back to sleep directly after waking up (silicon errata
   * DS80000789F, #7). Consequently the MCP2518FD is only considered to be awake
   * if the oscillator is reported to be ready twice in a row.
   */
  uint8_t ready_cnt = 0;

  unsigned long const start = _millis();
  do
  {
    uint32_t osc = 0;
    if (!_io.readRegister(Register::OSC, osc))
      return false;

    if (osc & bm(OSC::OSCDIS))
    {
      ready_cnt = 0;
      _io.writeRegisterByte(Register::OSC, 0, static_cast<uint8_t>(osc & ~bm(OSC::OSCDIS)));
    }
    else if (osc & bm(OSC::OSCRDY))
      ready_cnt++;
    else
      ready_cnt = 0;

    if (ready_cnt == 2)
      return true;
  } while ((_millis() - start) < TIMEOUT_ms);

  return false;
}

bool MCP2518FD_Config::requestMode(Mode const mode)
{
  _io.writeRegisterByte(Register::CiCON, 3, static_cast<uint8_t>(mode));

  unsigned long const start = _millis();
  do
  {
    if (isMode(mode))
      return true;
  } while ((_millis() - start) < TIMEOUT_ms);

  return false;
}

bool MCP2518FD_Config::isMode(Mode const mode)
{
  /* Configuration mode is reported while sleeping,
   * check if the oscillator has been disabled instead.
   */
  if (mode == Mode::Sleep)
  {
    uint32_t osc = 0;
    return _io.readRegister(Register::OSC, osc) && ((osc & bm(OSC::OSCDIS)) == bm(OSC::OSCDIS));
  }

  uint32_t con = 0;
  return _io.readRegister(Register::CiCON, con) &&
         (((con >> bp(CiCON::OPMOD0)) & CiCON_OPMOD_MASK) == static_cast<uint32_t>(mode));
}

void MCP2518FD_Config::enableFilter(uint8_t const filter_num, uint32_t const mask_reg, uint32_t const obj_reg)
{
  /* Filter object and mask are located in alternating order and
   * can only be modified while the filter is disabled.
   */
  disableFilter(filter_num);
  _io.writeRegister(Register::CiFLTOBJ0 + (filter_num * 8), obj_reg);
  _io.writeRegister(Register::CiMASK0   + (filter_num * 8), mask_reg);
  /* Store matching messages in the receive FIFO. */
  _io.writeRegisterByte(Register::CiFLTCON0 + filter_num, 0, static_cast<uint8_t>(bm(CiFLTCON::FLTEN) | RX_FIFO_NUM));
}

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

} /* MCP2518FD */
