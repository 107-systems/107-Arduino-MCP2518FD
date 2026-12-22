/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2026 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2518FD/graphs/contributors.
 */

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include "MCP2518FD_Io.h"

#include <assert.h>

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

namespace MCP2518FD
{

/**************************************************************************************
 * CONSTANTS
 **************************************************************************************/

static uint8_t constexpr READ_MAX_ATTEMPTS = 3;

/**************************************************************************************
 * INTERNAL FUNCTIONS
 **************************************************************************************/

/* CRC-16 as specified in the MCP2518FD data sheet, section 4.3.1. */
static uint16_t updateCrc16(uint16_t crc, uint8_t const data)
{
  crc ^= static_cast<uint16_t>(data) << 8;
  for (uint8_t b = 0; b < 8; b++)
    crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x8005) : static_cast<uint16_t>(crc << 1);
  return crc;
}

/* An instruction consists of a 4 bit command followed by a 12 bit address. */
static uint8_t instructionHigh(Instruction const instruction, uint16_t const addr)
{
  return static_cast<uint8_t>((static_cast<uint8_t>(instruction) << 4) | ((addr >> 8) & 0x0F));
}

static uint8_t instructionLow(uint16_t const addr)
{
  return static_cast<uint8_t>(addr & 0xFF);
}

/**************************************************************************************
 * CTOR/DTOR
 **************************************************************************************/

MCP2518FD_Io::MCP2518FD_Io(SpiSelectFunc select, SpiDeselectFunc deselect, SpiTransferFunc transfer, MicroSecondFunc micros)
: _select{select}
, _deselect{deselect}
, _transfer{transfer}
, _micros{micros}
{

}

/**************************************************************************************
 * PUBLIC MEMBER FUNCTIONS
 **************************************************************************************/

void MCP2518FD_Io::reset()
{
  _select();
  _transfer(instructionHigh(Instruction::RESET, 0));
  _transfer(instructionLow(0));
  _deselect();

  /* Delay 10 ms. */
  auto const start_time = _micros();
  while ((_micros() - start_time) < (10*1000UL))
  {
    asm volatile("nop");
  }
}

bool MCP2518FD_Io::readRegister(Register const reg, uint32_t & data)
{
  return readRegister(reg, &data, 1);
}

bool MCP2518FD_Io::readRegister(Register const reg, uint32_t * data, size_t const num_words)
{
  static size_t constexpr MAX_NUM_WORDS = 3;
  assert(num_words <= MAX_NUM_WORDS);

  uint8_t buf[MAX_NUM_WORDS * 4];
  size_t const num_bytes = num_words * 4;

  /* Length is specified in bytes when reading registers. */
  if (!read(static_cast<uint16_t>(reg), static_cast<uint8_t>(num_bytes), buf, num_bytes))
    return false;

  /* The lowest order byte resides at the lowest address. */
  for (size_t w = 0; w < num_words; w++)
    data[w] = (static_cast<uint32_t>(buf[4*w + 0]) <<  0) |
              (static_cast<uint32_t>(buf[4*w + 1]) <<  8) |
              (static_cast<uint32_t>(buf[4*w + 2]) << 16) |
              (static_cast<uint32_t>(buf[4*w + 3]) << 24);

  return true;
}

void MCP2518FD_Io::writeRegister(Register const reg, uint32_t const data)
{
  uint8_t const buf[4] =
  {
    static_cast<uint8_t>(data >>  0),
    static_cast<uint8_t>(data >>  8),
    static_cast<uint8_t>(data >> 16),
    static_cast<uint8_t>(data >> 24)
  };
  write(static_cast<uint16_t>(reg), buf, sizeof(buf));
}

void MCP2518FD_Io::writeRegisterByte(Register const reg, uint8_t const byte_pos, uint8_t const data)
{
  assert(byte_pos < 4);
  write(static_cast<uint16_t>(reg) + byte_pos, &data, 1);
}

bool MCP2518FD_Io::readRam(uint16_t const ram_addr, uint8_t * data, size_t const num_bytes)
{
  assert((num_bytes % 4) == 0);
  /* Length is specified in words when reading RAM. */
  return read(RAM_START_ADDR + ram_addr, static_cast<uint8_t>(num_bytes / 4), data, num_bytes);
}

void MCP2518FD_Io::writeRam(uint16_t const ram_addr, uint8_t const * data, size_t const num_bytes)
{
  assert((num_bytes % 4) == 0);
  write(RAM_START_ADDR + ram_addr, data, num_bytes);
}

/**************************************************************************************
 * PRIVATE MEMBER FUNCTIONS
 **************************************************************************************/

bool MCP2518FD_Io::read(uint16_t const addr, uint8_t const crc_len, uint8_t * data, size_t const num_bytes)
{
  uint8_t const header[3] = {instructionHigh(Instruction::READ_CRC, addr), instructionLow(addr), crc_len};

  /* Data read from the MCP2518FD may sporadically be wrong. The workaround recommended
   * by the silicon errata (DS80000789F, #1) is to exclusively use READ_CRC and to repeat
   * the read access upon a CRC mismatch.
   */
  for (uint8_t attempt = 0; attempt < READ_MAX_ATTEMPTS; attempt++)
  {
    uint16_t crc = 0xFFFF;

    _select();
    for (uint8_t const h : header)
    {
      _transfer(h);
      crc = updateCrc16(crc, h);
    }
    for (size_t b = 0; b < num_bytes; b++)
    {
      data[b] = _transfer(0);
      crc = updateCrc16(crc, data[b]);
    }
    uint8_t const crc_high = _transfer(0);
    uint8_t const crc_low  = _transfer(0);
    _deselect();

    if (crc == ((static_cast<uint16_t>(crc_high) << 8) | crc_low))
      return true;
  }

  return false;
}

void MCP2518FD_Io::write(uint16_t const addr, uint8_t const * data, size_t const num_bytes)
{
  _select();
  _transfer(instructionHigh(Instruction::WRITE, addr));
  _transfer(instructionLow(addr));
  for (size_t b = 0; b < num_bytes; b++)
    _transfer(data[b]);
  _deselect();
}

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

} /* MCP2518FD */
