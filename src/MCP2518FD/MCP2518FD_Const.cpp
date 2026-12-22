/**
 * This software is distributed under the terms of the MIT License.
 * Copyright (c) 2026 LXRobotics.
 * Author: Alexander Entinger <alexander.entinger@lxrobotics.com>
 * Contributors: https://github.com/107-systems/107-Arduino-MCP2518FD/graphs/contributors.
 */

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include "MCP2518FD_Const.h"

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

namespace MCP2518FD
{

/**************************************************************************************
 * FUNCTION DEFINITION
 **************************************************************************************/

const char * toStr(EFLG const err_flag)
{
  switch(err_flag)
  {
    case EFLG::SERR : return "SERR";  break;
    case EFLG::RXOVR: return "RXOVR"; break;
    case EFLG::TXBO : return "TXBO";  break;
    case EFLG::TXEP : return "TXEP";  break;
    case EFLG::RXEP : return "RXEP";  break;
    case EFLG::TXWAR: return "TXWAR"; break;
    case EFLG::RXWAR: return "RXWAR"; break;
    case EFLG::EWARN: return "EWARN"; break;
  }
  return "";
}

/**************************************************************************************
 * NAMESPACE
 **************************************************************************************/

} /* MCP2518FD */
