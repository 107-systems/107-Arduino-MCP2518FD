/**
 * @brief   This example enables the loopback mode to test the transmission and reception of CAN frames via MCP2518FD without any physical bus connection.
 * @author  Alexander Entinger, MSc / LXRobotics GmbH
 */

/**************************************************************************************
 * INCLUDE
 **************************************************************************************/

#include <SPI.h>

#include <107-Arduino-MCP2518FD.h>

#undef max
#undef min
#include <array>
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
 * TYPEDEF
 **************************************************************************************/

typedef struct
{
  uint32_t id;
  uint8_t  data[64];
  uint8_t  len;
} sCanTestFrame;

/**************************************************************************************
 * GLOBAL CONSTANTS
 **************************************************************************************/

static sCanTestFrame const test_frame_1 = { 0x00000001, {0}, 0 };                                              /* Minimum (no) payload */
static sCanTestFrame const test_frame_2 = { 0x00000002, {0xCA, 0xFE, 0xCA, 0xFE}, 4 };                         /* Between minimum and maximum classic CAN payload */
static sCanTestFrame const test_frame_3 = { 0x00000003, {0xCA, 0xFE, 0xCA, 0xFE, 0xCA, 0xFE, 0xCA, 0xFE}, 8 }; /* Maximum classic CAN payload */
static sCanTestFrame const test_frame_4 = { 0x00000004, {0xCA, 0xFE, 0xCA, 0xFE, 0xCA, 0xFE, 0xCA, 0xFE}, 12}; /* Minimum payload exceeding classic CAN */
static sCanTestFrame const test_frame_5 = { 0x00000005, {0xCA, 0xFE, 0xCA, 0xFE, 0xCA, 0xFE, 0xCA, 0xFE}, 64}; /* Maximum CAN FD payload */
static sCanTestFrame const test_frame_6 = { 0x40000006, {0}, 0 };                                              /* RTR frame (always transmitted as classic CAN frame) */
static sCanTestFrame const test_frame_7 = { 0x000007FF, {0}, 0 };                                              /* Highest standard 11 bit CAN address */
static sCanTestFrame const test_frame_8 = { 0x80000000, {0}, 0 };                                              /* Lowest extended 29 bit CAN address */
static sCanTestFrame const test_frame_9 = { 0x9FFFFFFF, {0}, 0 };                                              /* Highest extended 29 bit CAN address */

static std::array<sCanTestFrame, 9> const CAN_TEST_FRAME_ARRAY =
{
  test_frame_1,
  test_frame_2,
  test_frame_3,
  test_frame_4,
  test_frame_5,
  test_frame_6,
  test_frame_7,
  test_frame_8,
  test_frame_9
};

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
                           nullptr);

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
  mcp2518fd.setLoopbackMode();

  std::for_each(CAN_TEST_FRAME_ARRAY.cbegin(),
                CAN_TEST_FRAME_ARRAY.cend(),
                [](sCanTestFrame const & frame)
                {
                  if(!mcp2518fd.transmit(frame.id, frame.data, frame.len)) {
                    Serial.println("ERROR TX");
                  }
                  delay(10);
                });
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
