/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2026 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2518FD/graphs/contributors.
 */

#ifndef ARDUINO_MCP2518FD_H_
#define ARDUINO_MCP2518FD_H_

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include <stdint.h>
#include <stdbool.h>

#include "MCP2518FD/MCP2518FD_Io.h"
#include "MCP2518FD/MCP2518FD_Config.h"
#include "MCP2518FD/MCP2518FD_Control.h"
#include "MCP2518FD/MCP2518FD_Types.h"

#undef min
#undef max
#include <functional>

#if defined __has_include
#  if __has_include (<libcanard/canard.h>)
#    include <libcanard/canard.h>
#    define LIBCANARD 1
#  elif __has_include (<canard.h>)
#    include <canard.h>
#    define LIBCANARD 1
#  endif
#else
#  define LIBCANARD 0
#endif

/**************************************************************************************
 * TYPEDEF
 **************************************************************************************/

namespace MCP2518FD
{

#if LIBCANARD
typedef std::function<void(CanardFrame const & frame)> OnReceiveBufferFullFunc;
#else
typedef std::function<void(uint32_t const, uint32_t const, uint8_t const *, uint8_t const)> OnReceiveBufferFullFunc;
#endif

} /* MCP2518FD */

/**************************************************************************************
 * CLASS DECLARATION
 **************************************************************************************/

class ArduinoMCP2518FD
{

public:

  ArduinoMCP2518FD(MCP2518FD::SpiSelectFunc select,
                   MCP2518FD::SpiDeselectFunc deselect,
                   MCP2518FD::SpiTransferFunc transfer,
                   MCP2518FD::MicroSecondFunc micros,
                   MCP2518FD::MilliSecondFunc millis,
                   MCP2518FD::OnReceiveBufferFullFunc on_rx_buf_full,
                   MCP2518FD::OnTransmitBufferEmptyFunc on_tx_buf_empty,
                   MCP2518FD::OnCanErrorFunc on_error,
                   MCP2518FD::OnCanWarningFunc on_warning);

  ArduinoMCP2518FD(MCP2518FD::SpiSelectFunc select,
                   MCP2518FD::SpiDeselectFunc deselect,
                   MCP2518FD::SpiTransferFunc transfer,
                   MCP2518FD::MicroSecondFunc micros,
                   MCP2518FD::MilliSecondFunc millis,
                   MCP2518FD::OnReceiveBufferFullFunc on_rx_buf_full,
                   MCP2518FD::OnTransmitBufferEmptyFunc on_tx_buf_empty)
  : ArduinoMCP2518FD{select, deselect, transfer, micros, millis, on_rx_buf_full, on_tx_buf_empty, nullptr, nullptr}
  { }


  /* Returns false if no operational MCP2518FD could be found. The
   * MCP2518FD is in configuration mode after calling this function.
   */
  bool begin();

  /* Can only be called in configuration mode. All data frames are transmitted as CAN FD frames
   * if a data bit rate is part of bit_rate and as classic CAN frames otherwise.
   */
  void setBitRate(MCP2518FD::CanBitRate const bit_rate);

  inline bool setNormalMode    () { return _cfg.setMode(MCP2518FD::Mode::Normal);     }
  inline bool setSleepMode     () { return _cfg.setMode(MCP2518FD::Mode::Sleep);      }
  inline bool setLoopbackMode  () { return _cfg.setMode(MCP2518FD::Mode::Loopback);   }
  inline bool setListenOnlyMode() { return _cfg.setMode(MCP2518FD::Mode::ListenOnly); }
  inline bool setConfigMode    () { return _cfg.setMode(MCP2518FD::Mode::Config);     }

  /* All frames are received until this function is called for the first time. Subsequent calls
   * add additional filters, up to a total of 32. Filters containing CAN_EFF_BITMASK only match
   * extended IDs, all others only match standard IDs. Returns false if there are not enough
   * filters left, in which case no filter is added.
   */
  bool enableFilter(uint32_t const mask, uint32_t const * filter, size_t const filter_size);

  /* Returns false if the frame can not be transmitted, i.e. because the transmit FIFO is full. */
#if LIBCANARD
  bool transmit(CanardFrame const & frame);
#else
  bool transmit(uint32_t const id, uint8_t const * data, uint8_t const len);
#endif

  void onExternalEventHandler();


private:

  MCP2518FD::MCP2518FD_Io _io;
  MCP2518FD::MCP2518FD_Config _cfg;
  MCP2518FD::MCP2518FD_Control _ctrl;
  MCP2518FD::MicroSecondFunc _micros;
  MCP2518FD::OnReceiveBufferFullFunc _on_rx_buf_full;
  MCP2518FD::OnTransmitBufferEmptyFunc _on_tx_buf_empty;
  MCP2518FD::OnCanErrorFunc _on_error;
  MCP2518FD::OnCanWarningFunc _on_warning;
  bool _is_fd;
  size_t _num_filters;

  bool transmitCANFrame     (uint32_t const id, uint8_t const * data, uint8_t const len);
  void onReceiveFifoNotEmpty();
  void onTransmitFifoEmpty  ();
  void onError              (uint32_t const int_flags);
  void onReceiveFrame       (unsigned long const timestamp_us, uint32_t const id, uint8_t const * data, uint8_t const len) const;
};

#endif /* ARDUINO_MCP2518FD_H_ */
