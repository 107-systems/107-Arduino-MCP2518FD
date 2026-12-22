<a href="https://107-systems.org/"><img align="right" src="https://raw.githubusercontent.com/107-systems/.github/main/logo/107-systems.png" width="15%"></a>
:floppy_disk: `107-Arduino-MCP2518FD`
===================================
<a href="https://opencyphal.org/"><img align="right" src="https://raw.githubusercontent.com/107-systems/.github/main/logo/opencyphal.svg" width="25%"></a>
[![Arduino Library Badge](https://www.ardu-badge.com/badge/107-Arduino-MCP2518FD.svg?)](https://www.ardu-badge.com/107-Arduino-MCP2518FD)
[![Compile Examples](https://github.com/107-systems/107-Arduino-MCP2518FD/workflows/Compile%20Examples/badge.svg)](https://github.com/107-systems/107-Arduino-MCP2518FD/actions?workflow=Compile+Examples)
[![Check Arduino](https://github.com/107-systems/107-Arduino-MCP2518FD/actions/workflows/check-arduino.yml/badge.svg)](https://github.com/107-systems/107-Arduino-MCP2518FD/actions/workflows/check-arduino.yml)
[![Check keywords.txt](https://github.com/107-systems/107-Arduino-MCP2518FD/actions/workflows/check-keywords-txt.yml/badge.svg)](https://github.com/107-systems/107-Arduino-MCP2518FD/actions/workflows/check-keywords-txt.yml)
[![General Formatting Checks](https://github.com/107-systems/107-Arduino-MCP2518FD/workflows/General%20Formatting%20Checks/badge.svg)](https://github.com/107-systems/107-Arduino-MCP2518FD/actions?workflow=General+Formatting+Checks)
[![Spell Check](https://github.com/107-systems/107-Arduino-MCP2518FD/workflows/Spell%20Check/badge.svg)](https://github.com/107-systems/107-Arduino-MCP2518FD/actions?workflow=Spell+Check)
[![Build Status](https://github.com/107-systems/107-Arduino-MCP2518FD/workflows/Smoke%20Test/badge.svg)](https://github.com/107-systems/107-Arduino-MCP2518FD/actions?workflow=Smoke+Test)

<p align="center">
  <a href="https://github.com/107-systems/l3xz"><img src="https://raw.githubusercontent.com/107-systems/.github/main/logo/l3xz-logo-memento-mori-github.png" width="30%"></a>
  <a href="https://github.com/107-systems/viper"><img src="https://github.com/107-systems/.github/raw/main/logo/viper.jpg" width="30%"></a>
</p>

Arduino library for controlling the MCP2518FD in order to receive/transmit CAN and CAN FD frames. This library is prepared to interface easily with [libcanard](https://github.com/OpenCyphal/libcanard) for using [Cyphal](https://opencyphal.org/) on Arduino via [107-Arduino-Cyphal](https://github.com/107-systems/107-Arduino-Cyphal).

This library works for
* [ArduinoCore-samd](https://github.com/arduino/ArduinoCore-samd): [`Arduino Zero`](https://store.arduino.cc/arduino-zero), [`MKR 1000`](https://store.arduino.cc/arduino-mkr1000-wifi), [`MKR WiFi 1010`](https://store.arduino.cc/arduino-mkr-wifi-1010), [`Nano 33 IoT`](https://store.arduino.cc/arduino-nano-33-iot), [`MKR GSM 1400`](https://store.arduino.cc/arduino-mkr-gsm-1400-1415), [`MKR NB 1500`](https://store.arduino.cc/arduino-mkr-nb-1500-1413), [`MKR WAN 1300/1310`](https://store.arduino.cc/mkr-wan-1310) :heavy_check_mark:
* [arduino-pico](https://github.com/earlephilhower/arduino-pico): [`Raspberry Pi Pico`](https://www.raspberrypi.org/products/raspberry-pi-pico), `Adafruit Feather RP2040`, ... :heavy_check_mark:
* [ArduinoCore-renesas](https://github.com/arduino/ArduinoCore-renesas): [`Portenta C33`](https://store.arduino.cc/products/portenta-c33), [`Uno R4 WiFi`](https://store.arduino.cc/products/uno-r4-wifi), [`Uno R4 Minima`](https://store.arduino.cc/products/uno-r4-minima), ... :heavy_check_mark:

## Example
```C++
#include <SPI.h>
#include <107-Arduino-MCP2518FD.h>
/* ... */
static int const MCP2518FD_CS_PIN  = 3;
static int const MCP2518FD_INT_PIN = 7;
/* ... */
void onReceiveBufferFull(uint32_t const timestamp_us, uint32_t const id, uint8_t const * data, uint8_t const len)
{
  Serial.println(id, HEX);
}
void onTransmitBufferEmpty(ArduinoMCP2518FD * this_ptr)
{
  /* You can use this callback to refill the transmit buffer via this_ptr->transmit(...) */
}
/* ... */
ArduinoMCP2518FD mcp2518fd([](){ noInterrupts(); digitalWrite(MCP2518FD_CS_PIN, LOW); },
                           [](){ digitalWrite(MCP2518FD_CS_PIN, HIGH); interrupts(); },
                           [](uint8_t const d) -> uint8_t { return SPI.transfer(d); },
                           micros,
                           millis,
                           onReceiveBufferFull,
                           onTransmitBufferEmpty);
/* ... */
void setup()
{
  Serial.begin(9600);
  while(!Serial) { }

  SPI.begin();
  SPI.beginTransaction(SPISettings{8000000, MSBFIRST, SPI_MODE0});
  pinMode(MCP2518FD_CS_PIN, OUTPUT);
  digitalWrite(MCP2518FD_CS_PIN, HIGH);

  pinMode(MCP2518FD_INT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(MCP2518FD_INT_PIN), [](){ mcp2518fd.onExternalEventHandler(); }, LOW);

  mcp2518fd.begin();
  mcp2518fd.setBitRate(MCP2518FD::CanBitRate::BR_500kBPS_2000kBPS_40MHZ); // Nominal bit rate, data bit rate and clock speed of MCP2518FD
  mcp2518fd.setNormalMode();
}

void loop()
{
  uint8_t const data[12] = {0xDE, 0xAD, 0xBE, 0xEF, 0xDE, 0xAD, 0xBE, 0xEF, 0xDE, 0xAD, 0xBE, 0xEF};
  mcp2518fd.transmit(1 /* id */, data, 12 /* len */);
  delay(100);
}
```

## Usage Notes
* **CAN FD vs. classic CAN**: The bit rate determines the frame format used for transmission. With `BR_<nominal>_<data>_<clock>` all data frames are transmitted as CAN FD frames (up to 64 bytes, with bit rate switching), with `BR_<nominal>_<clock>` they are transmitted as classic CAN frames (up to 8 bytes). Payloads whose size is not a valid CAN FD frame length (0-8, 12, 16, 20, 24, 32, 48, 64) are padded with zeros.
* **Clock speed**: Oscillators with 40 MHz and 20 MHz are supported. Check which one is mounted on your board, a wrong setting leads to a wrong bit rate.
* **SPI clock**: Must not exceed `0.85 * (oscillator frequency / 2)`, i.e. 17 MHz for a 40 MHz and 8.5 MHz for a 20 MHz oscillator.
* **Interrupts**: The MCP2518FD keeps `INT` low for as long as there is an event to be handled, use `LOW` with `attachInterrupt`. SPI transactions must not be interrupted by `onExternalEventHandler()`, hence interrupts are disabled within the select/deselect callbacks.
* **Extended IDs**: Set `MCP2518FD::CAN_EFF_BITMASK` within the ID in order to transmit or filter frames with an extended (29 bit) ID.
* **Configuration**: `setBitRate` only has an effect in configuration mode, that is after `begin()` or `setConfigMode()`.
