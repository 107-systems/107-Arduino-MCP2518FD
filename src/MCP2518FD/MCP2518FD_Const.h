/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2026 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2518FD/graphs/contributors.
 */

#ifndef MCP2518FD_MCP2518FD_CONST_H_
#define MCP2518FD_MCP2518FD_CONST_H_

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include <stdint.h>
#include <stdlib.h>

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

namespace MCP2518FD
{

/**************************************************************************************
 * TYPEDEF
 **************************************************************************************/

enum class Instruction : uint8_t
{
  RESET    = 0x0,
  WRITE    = 0x2,
  READ     = 0x3,
  READ_CRC = 0xB
};

enum class Register : uint16_t
{
  /* CAN FD Controller Module */
  CiCON      = 0x000,
  CiNBTCFG   = 0x004,
  CiDBTCFG   = 0x008,
  CiTDC      = 0x00C,
  CiINT      = 0x01C,
  CiTREC     = 0x034,
  CiFIFOCON1 = 0x05C,
  CiFIFOSTA1 = 0x060,
  CiFIFOUA1  = 0x064,
  CiFIFOCON2 = 0x068,
  CiFIFOSTA2 = 0x06C,
  CiFIFOUA2  = 0x070,
  CiFLTCON0  = 0x1D0,
  CiFLTOBJ0  = 0x1F0,
  CiMASK0    = 0x1F4,
  /* MCP2518FD Specific */
  OSC        = 0xE00
};

enum class CiCON : uint8_t
{
  REQOP0 = 24,
  OPMOD0 = 21
};

enum class CiINT : uint8_t
{
  CERRIE = 29,
  SERRIE = 28,
  RXOVIE = 27,
  RXIE   = 17,
  TXIE   = 16,
  CERRIF = 13,
  SERRIF = 12,
  RXOVIF = 11,
  RXIF   = 1,
  TXIF   = 0
};

enum class CiTREC : uint8_t
{
  EWARN = 16
};

enum class CiFIFOCON : uint8_t
{
  PLSIZE0  = 29,
  FSIZE0   = 24,
  FRESET   = 10,
  TXREQ    = 9,
  UINC     = 8,
  TXEN     = 7,
  RXOVIE   = 3,
  TFERFFIE = 2,
  TFNRFNIE = 0
};

enum class CiFIFOSTA : uint8_t
{
  RXOVIF   = 3,
  TFNRFNIF = 0
};

enum class CiFLTCON : uint8_t
{
  FLTEN = 7
};

enum class CiFLTOBJ : uint8_t
{
  EXIDE = 30
};

enum class CiMASK : uint8_t
{
  MIDE = 30
};

enum class OSC : uint8_t
{
  OSCRDY = 10,
  OSCDIS = 2
};

/* 2nd word of both transmit and receive message objects. */
enum class MSGOBJ : uint8_t
{
  FDF = 7,
  BRS = 6,
  RTR = 5,
  IDE = 4
};

/* The MCP2518FD does not possess a single error flag register such as the MCP2515,
 * the flags below are gathered from CiTREC (EWARN - TXBO, in register order) and
 * CiINT (RXOVR, SERR).
 */
enum class EFLG : uint8_t
{
  SERR  = 7,
  RXOVR = 6,
  TXBO  = 5,
  TXEP  = 4,
  RXEP  = 3,
  TXWAR = 2,
  RXWAR = 1,
  EWARN = 0
};

/**************************************************************************************
 * CONVERSION FUNCTIONS
 **************************************************************************************/

template <typename Enumeration>
constexpr uint8_t bp(Enumeration const value)
{
  return static_cast<uint8_t>(value);
}

template <typename Enumeration>
constexpr uint32_t bm(Enumeration const value)
{
  return (static_cast<uint32_t>(1) << bp(value));
}

/* Obtain the address of the register located 'offset' bytes behind 'reg'. */
constexpr Register operator + (Register const reg, size_t const offset)
{
  return static_cast<Register>(static_cast<uint16_t>(reg) + offset);
}

/* Message objects, filters and masks store the ID as EID[17:0] | SID[10:0]. */
constexpr uint32_t toStdIdReg(uint32_t const id)
{
  return id & 0x7FF;
}

constexpr uint32_t toExtIdReg(uint32_t const id)
{
  return ((id & 0x3FFFF) << 11) | ((id >> 18) & 0x7FF);
}

constexpr uint32_t fromStdIdReg(uint32_t const reg)
{
  return reg & 0x7FF;
}

constexpr uint32_t fromExtIdReg(uint32_t const reg)
{
  return ((reg & 0x7FF) << 18) | ((reg >> 11) & 0x3FFFF);
}

/**************************************************************************************
 * FUNCTION DECLARATION
 **************************************************************************************/

const char * toStr(EFLG const err_flag);

/**************************************************************************************
 * CONSTANTS
 **************************************************************************************/

static uint8_t  constexpr CiCON_OPMOD_MASK = 0x07;
static uint8_t  constexpr CiTREC_FLAG_MASK = 0x3F;

static uint8_t  constexpr EFLG_ERR_MASK    = bm(EFLG::SERR) | bm(EFLG::RXOVR) | bm(EFLG::TXBO) | bm(EFLG::TXEP) | bm(EFLG::RXEP);
static uint8_t  constexpr EFLG_WAR_MASK    = bm(EFLG::TXWAR) | bm(EFLG::RXWAR) | bm(EFLG::EWARN);

static uint16_t constexpr RAM_START_ADDR   = 0x400;
static uint16_t constexpr RAM_SIZE         = 2048;

static uint8_t  constexpr NUM_FILTERS      = 32;

static uint8_t  constexpr CAN_MTU_CLASSIC  = 8;
static uint8_t  constexpr CAN_MTU_FD       = 64;

static uint8_t  constexpr MSG_OBJ_HEADER_SIZE = 8;
static uint8_t  constexpr MSG_OBJ_SIZE        = MSG_OBJ_HEADER_SIZE + CAN_MTU_FD;

/* A single transmit FIFO is used instead of the transmit queue because the latter does not
 * guarantee that frames with an identical ID are transmitted in the order of their insertion.
 */
static uint8_t  constexpr RX_FIFO_NUM         = 2;
static uint8_t  constexpr RX_FIFO_DEPTH       = 20;
static uint8_t  constexpr TX_FIFO_MAX_DEPTH   = 8;
static uint32_t constexpr PLSIZE_64_BYTES     = 7;

static uint32_t constexpr CAN_EFF_BITMASK  = 0x80000000;
static uint32_t constexpr CAN_RTR_BITMASK  = 0x40000000;
static uint32_t constexpr CAN_ERR_BITMASK  = 0x20000000;
static uint32_t constexpr CAN_ADR_BITMASK  = ~(CAN_EFF_BITMASK | CAN_RTR_BITMASK | CAN_ERR_BITMASK);

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

} /* MCP2518FD */

#endif /* MCP2518FD_MCP2518FD_CONST_H_ */
