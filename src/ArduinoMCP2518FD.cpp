/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2026 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2518FD/graphs/contributors.
 */

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include <107-Arduino-MCP2518FD.h>

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

using namespace MCP2518FD;

/**************************************************************************************
 * CONSTANTS
 **************************************************************************************/

static CanBitRateConfig const BIT_RATE_CONFIG_ARRAY[] =
{
  BitRate_10kBPS_40MHz,
  BitRate_20kBPS_40MHz,
  BitRate_50kBPS_40MHz,
  BitRate_100kBPS_40MHz,
  BitRate_125kBPS_40MHz,
  BitRate_250kBPS_40MHz,
  BitRate_500kBPS_40MHz,
  BitRate_800kBPS_40MHz,
  BitRate_1000kBPS_40MHz,

  BitRate_125kBPS_500kBPS_40MHz,
  BitRate_250kBPS_1000kBPS_40MHz,
  BitRate_250kBPS_2000kBPS_40MHz,
  BitRate_500kBPS_1000kBPS_40MHz,
  BitRate_500kBPS_2000kBPS_40MHz,
  BitRate_500kBPS_4000kBPS_40MHz,
  BitRate_500kBPS_5000kBPS_40MHz,
  BitRate_1000kBPS_2000kBPS_40MHz,
  BitRate_1000kBPS_4000kBPS_40MHz,
  BitRate_1000kBPS_5000kBPS_40MHz,
  BitRate_1000kBPS_8000kBPS_40MHz,

  BitRate_10kBPS_20MHz,
  BitRate_20kBPS_20MHz,
  BitRate_50kBPS_20MHz,
  BitRate_100kBPS_20MHz,
  BitRate_125kBPS_20MHz,
  BitRate_250kBPS_20MHz,
  BitRate_500kBPS_20MHz,
  BitRate_800kBPS_20MHz,
  BitRate_1000kBPS_20MHz,

  BitRate_125kBPS_500kBPS_20MHz,
  BitRate_250kBPS_1000kBPS_20MHz,
  BitRate_250kBPS_2000kBPS_20MHz,
  BitRate_500kBPS_1000kBPS_20MHz,
  BitRate_500kBPS_2000kBPS_20MHz,
  BitRate_500kBPS_4000kBPS_20MHz,
  BitRate_1000kBPS_2000kBPS_20MHz,
  BitRate_1000kBPS_4000kBPS_20MHz
};

static_assert((sizeof(BIT_RATE_CONFIG_ARRAY) / sizeof(BIT_RATE_CONFIG_ARRAY[0])) == (static_cast<size_t>(CanBitRate::BR_1000kBPS_4000kBPS_20MHZ) + 1),
              "BIT_RATE_CONFIG_ARRAY does not match enum class CanBitRate");

#if LIBCANARD
/* Only use a single transmit buffer in order to prevent unintentional
 * priority inversion while transmitting OpenCyphal/CAN frames.
 */
static uint8_t constexpr TX_FIFO_DEPTH = 1;
#else
static uint8_t constexpr TX_FIFO_DEPTH = TX_FIFO_MAX_DEPTH;
#endif

/**************************************************************************************
 * CTOR/DTOR
 **************************************************************************************/

ArduinoMCP2518FD::ArduinoMCP2518FD(SpiSelectFunc select,
                                   SpiDeselectFunc deselect,
                                   SpiTransferFunc transfer,
                                   MicroSecondFunc micros,
                                   MilliSecondFunc millis,
                                   OnReceiveBufferFullFunc on_rx_buf_full,
                                   OnTransmitBufferEmptyFunc on_tx_buf_empty,
                                   OnCanErrorFunc on_error,
                                   OnCanWarningFunc on_warning)
: _io{select, deselect, transfer, micros}
, _cfg{_io, millis}
, _ctrl{_io}
, _micros{micros}
, _on_rx_buf_full{on_rx_buf_full}
, _on_tx_buf_empty{on_tx_buf_empty}
, _on_error{on_error}
, _on_warning{on_warning}
, _is_fd{false}
, _num_filters{0}
{

}

/**************************************************************************************
 * PUBLIC MEMBER FUNCTIONS
 **************************************************************************************/

bool ArduinoMCP2518FD::begin()
{
  /* A reset should only be issued in configuration mode. The return value is ignored on purpose
   * because the MCP2518FD might not yet be able to respond, i.e. directly after power-on.
   */
  _cfg.setMode(Mode::Config);
  _ctrl.reset();

  if (!_cfg.isReady())
    return false;

  _cfg.configureFifos(TX_FIFO_DEPTH);

  _num_filters = 0;
  _cfg.acceptAll(0);

  uint32_t int_flags = 0;

  if (_on_tx_buf_empty)
    int_flags |= bm(CiINT::TXIE);

  if (_on_rx_buf_full)
    int_flags |= bm(CiINT::RXIE);

  /* Conditionally enable error interrupts
   * only if we have error callbacks
   * registered.
   */
  if (_on_error || _on_warning)
    int_flags |= bm(CiINT::CERRIE) | bm(CiINT::SERRIE) | bm(CiINT::RXOVIE);

  _cfg.enableIntFlags(int_flags);

  return true;
}

void ArduinoMCP2518FD::setBitRate(CanBitRate const bit_rate)
{
  CanBitRateConfig const & bit_rate_config = BIT_RATE_CONFIG_ARRAY[static_cast<size_t>(bit_rate)];

  _cfg.setBitRateConfig(bit_rate_config);
  _is_fd = bit_rate_config.is_fd;
}

bool ArduinoMCP2518FD::enableFilter(uint32_t const mask, uint32_t const * filter, size_t const filter_size)
{
  if (filter_size > (NUM_FILTERS - _num_filters))
    return false;

  /* The 1st filter replaces the one accepting all frames. */
  for (size_t f = 0; f < filter_size; f++)
    _cfg.setFilter(static_cast<uint8_t>(_num_filters++), mask, filter[f]);

  return true;
}

#if LIBCANARD
bool ArduinoMCP2518FD::transmit(CanardFrame const & frame)
{
  return transmitCANFrame(CAN_EFF_BITMASK | frame.extended_can_id,
                          reinterpret_cast<uint8_t const *>(frame.payload),
                          static_cast<uint8_t>(frame.payload_size));
}
#else
bool ArduinoMCP2518FD::transmit(uint32_t const id, uint8_t const * data, uint8_t const len)
{
  return transmitCANFrame(id, data, len);
}
#endif

void ArduinoMCP2518FD::onExternalEventHandler()
{
  /* Obtain current status and call the appropriate callback
   * handlers to facilitate the necessary actions.
   */
  uint32_t const int_flags = _ctrl.interruptFlags();

  if (int_flags & bm(CiINT::RXIF)) onReceiveFifoNotEmpty();
  if (int_flags & bm(CiINT::TXIF)) onTransmitFifoEmpty();

  /* Only perform error checks if a callback has been
   * registered. Otherwise, it's an unnecessary SPI
   * transaction which consumes valuable processing
   * time.
   */
  if (!_on_error && !_on_warning)
    return;

  if (int_flags & (bm(CiINT::CERRIF) | bm(CiINT::SERRIF) | bm(CiINT::RXOVIF)))
    onError(int_flags);
}

/**************************************************************************************
 * PRIVATE MEMBER FUNCTIONS
 **************************************************************************************/

bool ArduinoMCP2518FD::transmitCANFrame(uint32_t const id, uint8_t const * data, uint8_t const len)
{
  if (!_ctrl.transmit(id, data, len, _is_fd))
    return false;

  /* The interrupt is active for as long as the transmit FIFO is empty.
   * Therefore it may only be enabled if there is something to transmit.
   */
  if (_on_tx_buf_empty)
    _ctrl.enableTxFifoEmptyInt();

  return true;
}

void ArduinoMCP2518FD::onReceiveFifoNotEmpty()
{
  /* Limit the number of frames read at once in order
   * to not get stuck here in case of high bus load.
   */
  for (uint8_t f = 0; f < RX_FIFO_DEPTH; f++)
  {
    uint32_t id = 0;
    uint8_t data[CAN_MTU_FD] = {0}, len = 0;
    unsigned long const rx_timestamp_us = _micros();

    if (!_ctrl.receive(id, data, len))
      return;

    onReceiveFrame(rx_timestamp_us, id, data, len);
  }
}

void ArduinoMCP2518FD::onTransmitFifoEmpty()
{
  /* Disable the interrupt prior to invoking the callback
   * since it is enabled again when calling transmit().
   */
  _ctrl.disableTxFifoEmptyInt();

  if (_on_tx_buf_empty)
    _on_tx_buf_empty(this);
}

void ArduinoMCP2518FD::onError(uint32_t const int_flags)
{
  uint8_t const error_flag = _ctrl.error(int_flags);

  /* Multiple flags can be set at the same time, report them one by one. */
  for (uint8_t b = 0; b < 8; b++)
  {
    uint8_t const flag_mask = static_cast<uint8_t>(1 << b);

    if ((error_flag & flag_mask) == 0)
      continue;

    if ((flag_mask & EFLG_ERR_MASK) && _on_error)
      _on_error(static_cast<EFLG>(b));

    if ((flag_mask & EFLG_WAR_MASK) && _on_warning)
      _on_warning(static_cast<EFLG>(b));
  }
}

void ArduinoMCP2518FD::onReceiveFrame(unsigned long const timestamp_us, uint32_t const id, uint8_t const * data, uint8_t const len) const
{
  if (_on_rx_buf_full)
  {
#if LIBCANARD
    CanardFrame const frame
    {
#if (CANARD_VERSION_MAJOR == 1)
      timestamp_us,                        /* timestamp_usec  */
#endif
      id & CAN_ADR_BITMASK,                /* extended_can_id limited to 29 bit */
      len,                                 /* payload_size    */
      reinterpret_cast<const void *>(data) /* payload         */
    };
#if (CANARD_VERSION_MAJOR != 1)
    (void)timestamp_us;
#endif
    _on_rx_buf_full(frame);
#else
    _on_rx_buf_full(timestamp_us, id, data, len);
#endif
  }
}
