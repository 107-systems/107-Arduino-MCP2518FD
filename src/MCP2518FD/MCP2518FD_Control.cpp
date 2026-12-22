/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2026 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2518FD/graphs/contributors.
 */

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include "MCP2518FD_Control.h"

#undef min
#undef max
#include <algorithm>
#include <cstring>

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

namespace MCP2518FD
{

/**************************************************************************************
 * CONSTANTS
 **************************************************************************************/

static uint8_t const TABLE_DLC_TO_LEN[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

/**************************************************************************************
 * INTERNAL FUNCTIONS
 **************************************************************************************/

/* Obtain the smallest DLC which is able to hold len bytes. */
static uint8_t lenToDlc(uint8_t const len)
{
  uint8_t dlc = 0;
  while (TABLE_DLC_TO_LEN[dlc] < len)
    dlc++;
  return dlc;
}

/* The RAM can only be accessed in multiples of 4 bytes. */
static size_t roundUpToWord(size_t const len)
{
  return (len + 3) & ~static_cast<size_t>(3);
}

static void wordToBytes(uint32_t const word, uint8_t * buf)
{
  for (uint8_t b = 0; b < 4; b++)
    buf[b] = static_cast<uint8_t>(word >> (8 * b));
}

static uint32_t bytesToWord(uint8_t const * buf)
{
  uint32_t word = 0;
  for (uint8_t b = 0; b < 4; b++)
    word |= static_cast<uint32_t>(buf[b]) << (8 * b);
  return word;
}

/**************************************************************************************
 * CTOR/DTOR
 **************************************************************************************/

MCP2518FD_Control::MCP2518FD_Control(MCP2518FD_Io & io)
: _io{io}
{

}

/**************************************************************************************
 * PUBLIC MEMBER FUNCTIONS
 **************************************************************************************/

bool MCP2518FD_Control::transmit(uint32_t const id, uint8_t const * data, uint8_t const len, bool const is_fd)
{
  bool const is_ext = (id & CAN_EFF_BITMASK) == CAN_EFF_BITMASK;
  bool const is_rtr = (id & CAN_RTR_BITMASK) == CAN_RTR_BITMASK;

  /* There are no remote frames in CAN FD, they are always transmitted as classic CAN frames. */
  bool const is_fd_frame = is_fd && !is_rtr;

  if (len > (is_fd_frame ? CAN_MTU_FD : CAN_MTU_CLASSIC))
    return false;

  uint32_t con = 0, sta = 0, ua = 0;
  if (!readFifoState(Register::CiFIFOCON1, con, sta, ua))
    return false;

  /* The FIFO is held in reset while in configuration mode. */
  if ((con & bm(CiFIFOCON::FRESET)) == bm(CiFIFOCON::FRESET))
    return false;

  /* No space left within the FIFO. */
  if ((sta & bm(CiFIFOSTA::TFNRFNIF)) == 0)
    return false;

  /* Unused bytes, i.e. those between len and the next valid CAN FD frame length, are set to 0. */
  uint8_t tx_obj[MSG_OBJ_SIZE] = {0};
  uint8_t const dlc = lenToDlc(len);

  uint32_t ctrl = dlc;
  if (is_ext)      ctrl |= bm(MSGOBJ::IDE);
  if (is_rtr)      ctrl |= bm(MSGOBJ::RTR);
  if (is_fd_frame) ctrl |= bm(MSGOBJ::FDF) | bm(MSGOBJ::BRS);

  wordToBytes(is_ext ? toExtIdReg(id) : toStdIdReg(id), tx_obj);
  wordToBytes(ctrl, tx_obj + 4);

  size_t data_size = 0;
  if (!is_rtr && len > 0)
  {
    memcpy(tx_obj + MSG_OBJ_HEADER_SIZE, data, len);
    data_size = roundUpToWord(TABLE_DLC_TO_LEN[dlc]);
  }

  _io.writeRam(static_cast<uint16_t>(ua), tx_obj, MSG_OBJ_HEADER_SIZE + data_size);

  /* Append the message to the FIFO and request its transmission. Both bits have to be set at
   * once in order to ensure transmission when the FIFO is already transmitting other messages.
   */
  _io.writeRegisterByte(Register::CiFIFOCON1, 1, static_cast<uint8_t>((bm(CiFIFOCON::UINC) | bm(CiFIFOCON::TXREQ)) >> 8));

  return true;
}

bool MCP2518FD_Control::receive(uint32_t & id, uint8_t * data, uint8_t & len)
{
  uint32_t con = 0, sta = 0, ua = 0;
  if (!readFifoState(Register::CiFIFOCON2, con, sta, ua))
    return false;

  /* No message available. */
  if ((sta & bm(CiFIFOSTA::TFNRFNIF)) == 0)
    return false;

  /* Read the header first so that only those data
   * bytes which are really used need to be read.
   */
  uint8_t header[MSG_OBJ_HEADER_SIZE] = {0};
  bool is_valid = _io.readRam(static_cast<uint16_t>(ua), header, sizeof(header));

  if (is_valid)
  {
    uint32_t const id_reg = bytesToWord(header);
    uint32_t const ctrl   = bytesToWord(header + 4);

    bool const is_ext = (ctrl & bm(MSGOBJ::IDE)) == bm(MSGOBJ::IDE);
    bool const is_rtr = (ctrl & bm(MSGOBJ::RTR)) == bm(MSGOBJ::RTR);
    bool const is_fd  = (ctrl & bm(MSGOBJ::FDF)) == bm(MSGOBJ::FDF);

    id = is_ext ? (fromExtIdReg(id_reg) | CAN_EFF_BITMASK) : fromStdIdReg(id_reg);

    if (is_rtr)
      id |= CAN_RTR_BITMASK;

    /* A classic CAN frame may contain a DLC > 8 despite being limited to 8 data bytes. */
    len = TABLE_DLC_TO_LEN[ctrl & 0x0F];
    if (!is_fd)
      len = std::min<uint8_t>(len, 8);

    if (!is_rtr && len > 0)
      is_valid = _io.readRam(static_cast<uint16_t>(ua) + MSG_OBJ_HEADER_SIZE, data, roundUpToWord(len));
  }

  /* Release the message. This is also done if the message could not be read
   * without errors since it would otherwise block the FIFO indefinitely.
   */
  _io.writeRegisterByte(Register::CiFIFOCON2, 1, static_cast<uint8_t>(bm(CiFIFOCON::UINC) >> 8));

  return is_valid;
}

uint32_t MCP2518FD_Control::interruptFlags()
{
  uint32_t int_flags = 0;
  if (!_io.readRegister(Register::CiINT, int_flags))
    return 0;
  return int_flags;
}

uint8_t MCP2518FD_Control::error(uint32_t const int_flags)
{
  uint8_t error_flag = 0;

  /* Clear the flags before reading the error state in order to not miss any state change
   * occurring in between. Writing '1' to an interrupt flag does not have any effect.
   */
  uint32_t const to_clear = int_flags & (bm(CiINT::CERRIF) | bm(CiINT::SERRIF));
  if (to_clear)
    _io.writeRegisterByte(Register::CiINT, 1, static_cast<uint8_t>(~(to_clear >> 8)));

  if (int_flags & bm(CiINT::CERRIF))
  {
    uint32_t trec = 0;
    if (_io.readRegister(Register::CiTREC, trec))
      error_flag |= (trec >> bp(CiTREC::EWARN)) & CiTREC_FLAG_MASK;
  }

  if (int_flags & bm(CiINT::SERRIF))
    error_flag |= bm(EFLG::SERR);

  /* This flag can only be cleared within the FIFO status register. */
  if (int_flags & bm(CiINT::RXOVIF))
  {
    _io.writeRegisterByte(Register::CiFIFOSTA2, 0, 0);
    error_flag |= bm(EFLG::RXOVR);
  }

  return error_flag;
}

void MCP2518FD_Control::enableTxFifoEmptyInt()
{
  _io.writeRegisterByte(Register::CiFIFOCON1, 0, static_cast<uint8_t>(bm(CiFIFOCON::TXEN) | bm(CiFIFOCON::TFERFFIE)));
}

void MCP2518FD_Control::disableTxFifoEmptyInt()
{
  _io.writeRegisterByte(Register::CiFIFOCON1, 0, static_cast<uint8_t>(bm(CiFIFOCON::TXEN)));
}

/**************************************************************************************
 * PRIVATE MEMBER FUNCTIONS
 **************************************************************************************/

bool MCP2518FD_Control::readFifoState(Register const fifo_con, uint32_t & con, uint32_t & sta, uint32_t & ua)
{
  /* CiFIFOCONm, CiFIFOSTAm and CiFIFOUAm are located directly behind each other. */
  uint32_t reg[3] = {0};
  if (!_io.readRegister(fifo_con, reg, 3))
    return false;

  con = reg[0];
  sta = reg[1];
  ua  = reg[2];

  return true;
}

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

} /* MCP2518FD */
