/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2026 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2518FD/graphs/contributors.
 */

#ifndef MCP2518FD_MCP2518FD_CONTROL_H_
#define MCP2518FD_MCP2518FD_CONTROL_H_

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include "MCP2518FD_Io.h"

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

namespace MCP2518FD
{

/**************************************************************************************
 * CLASS DECLARATION
 **************************************************************************************/

class MCP2518FD_Control
{

public:

  MCP2518FD_Control(MCP2518FD_Io & io);


  /* Returns false if the frame could not be stored in the transmit FIFO. */
  bool transmit(uint32_t const   id, uint8_t const * data, uint8_t const   len, bool const is_fd);
  /* Returns false if no frame could be obtained from the receive FIFO, 'data' needs to provide CAN_MTU_FD bytes. */
  bool receive (uint32_t       & id, uint8_t       * data, uint8_t       & len);

  /* Returns 0 (= no interrupt pending) if the register could not be read. */
  uint32_t interruptFlags();
  /* Obtain (see EFLG) and subsequently clear all errors signaled by 'int_flags'. */
  uint8_t  error(uint32_t const int_flags);

  void enableTxFifoEmptyInt ();
  void disableTxFifoEmptyInt();

  inline void reset() { _io.reset(); }

private:

  MCP2518FD_Io & _io;

  bool readFifoState(Register const fifo_con, uint32_t & con, uint32_t & sta, uint32_t & ua);

};

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

} /* MCP2518FD */

#endif /* MCP2518FD_MCP2518FD_CONTROL_H_ */
