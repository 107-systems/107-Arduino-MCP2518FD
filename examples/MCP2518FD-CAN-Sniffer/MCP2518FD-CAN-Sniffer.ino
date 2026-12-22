/**
 * @brief   This example enables the listen-only mode and prints all received CAN frames to the serial interface.
 * @author  Alexander Entinger, MSc / LXRobotics GmbH
 */

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include <SPI.h>

#include <107-Arduino-MCP2518FD.h>

#undef max
#undef min
#include <algorithm>

/**************************************************************************************
 * CONSTANTS
 **************************************************************************************/

static int         const MCP2518FD_CS_PIN  = 3;
static int         const MCP2518FD_INT_PIN = 7;
/* The SPI clock must not exceed 0.85 * (oscillator frequency / 2), i.e. 17 MHz @ 40 MHz and 8.5 MHz @ 20 MHz. */
static SPISettings const MCP2518FD_SPI_SETTING{8000000, MSBFIRST, SPI_MODE0};

/**************************************************************************************
 * FUNCTION DECLARATION
 **************************************************************************************/

void onReceiveBufferFull(uint32_t const, uint32_t const, uint8_t const *, uint8_t const);

/**************************************************************************************
 * GLOBAL VARIABLES
 **************************************************************************************/

/* The SPI transactions must not be interrupted by onExternalEventHandler() since
 * it accesses the MCP2518FD as well. Therefore interrupts are disabled meanwhile.
 */
ArduinoMCP2518FD mcp2518fd([]() { noInterrupts(); digitalWrite(MCP2518FD_CS_PIN, LOW); },
                           []() { digitalWrite(MCP2518FD_CS_PIN, HIGH); interrupts(); },
                           [](uint8_t const d) { return SPI.transfer(d); },
                           micros,
                           millis,
                           onReceiveBufferFull,
                           nullptr,
                           [](MCP2518FD::EFLG const err_flag) { Serial.print("MCP2518FD::OnError, error code = "); Serial.println(MCP2518FD::toStr(err_flag)); },
                           [](MCP2518FD::EFLG const err_flag) { Serial.print("MCP2518FD::OnWarning, warning code = "); Serial.println(MCP2518FD::toStr(err_flag)); });

/**************************************************************************************
 * SETUP/LOOP
 **************************************************************************************/

void setup()
{
  Serial.begin(9600);
  while(!Serial) { }

  /* Setup SPI access */
  SPI.begin();
  SPI.beginTransaction(MCP2518FD_SPI_SETTING);
  pinMode(MCP2518FD_CS_PIN, OUTPUT);
  digitalWrite(MCP2518FD_CS_PIN, HIGH);

  /* Attach interrupt handler to register MCP2518FD signaled by taking INT low */
  pinMode(MCP2518FD_INT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(MCP2518FD_INT_PIN), [](){ mcp2518fd.onExternalEventHandler(); }, LOW);

  if (!mcp2518fd.begin()) {
    Serial.println("MCP2518FD not found");
    for (;;) { }
  }
  mcp2518fd.setBitRate(MCP2518FD::CanBitRate::BR_500kBPS_2000kBPS_40MHZ); // Nominal bit rate, data bit rate and MCP2518FD clock speed
  mcp2518fd.setListenOnlyMode();
}

void loop()
{

}

/**************************************************************************************
 * FUNCTION DEFINITION
 **************************************************************************************/

void onReceiveBufferFull(uint32_t const timestamp_us, uint32_t const id, uint8_t const * data, uint8_t const len)
{
  Serial.print("[ ");
  Serial.print(timestamp_us);
  Serial.print("] ");

  Serial.print("ID");
  if(id & MCP2518FD::CAN_EFF_BITMASK) Serial.print("(EXT)");
  if(id & MCP2518FD::CAN_RTR_BITMASK) Serial.print("(RTR)");
  Serial.print(" ");
  Serial.print(id, HEX);

  Serial.print(" DATA[");
  Serial.print(len);
  Serial.print("] ");
  std::for_each(data,
                data+len,
                [](uint8_t const elem) {
                  Serial.print(elem, HEX);
                  Serial.print(" ");
                });
  Serial.println();
}
