# AEE2004 to Hikity SH3AM5Hi CAN adapter

Arduino Nano firmware that reads selected vehicle CAN frames through an MCP2515 module and controls a Hikity SH3AM5Hi Android head unit through its dedicated serial CAN-box port.

**Steering-wheel control uses the Hikity serial port only.** This project does not use KEY1/KEY2 analogue inputs or a resistor ladder.

Arduivo variant (sort-of) of https://github.com/morcibacsi/JunsunPSARemote

## Features

- Receives vehicle CAN at **125 kbit/s** using an MCP2515 module with an **8 MHz** crystal.
- Configures the MCP2515 in **listen-only mode**. The adapter does not transmit CAN frames onto the vehicle network.
- Sends steering-wheel commands to the radio using the **Junsun PSA (Rzc), CAN type 127** serial protocol:
  - UART: **19200 baud, 8 data bits, no parity, 1 stop bit (8N1)**.
  - Packet header: `0xFD`.
- Provides three logic outputs for external drivers:
  - ACC / ignition
  - Reverse / BACK
  - Illumination
- Turns the three outputs off when the relevant CAN status messages become stale.

## Hardware

- Arduino Nano, ATmega328P, 5 V
- MCP2515 CAN module with 8 MHz crystal (commonly fitted with a TJA1050 transceiver)
- Hikity SH3AM5Hi head unit with the dedicated CAN-box / steering-control serial port
- Automotive-rated, fused and transient-protected 5 V power supply for the Arduino
- Suitable automotive-rated driver circuits or relay modules for ACC, BACK and illumination outputs

The radio must be configured for **CAN type 127 – PSA (Rzc)**. The serial protocol and connector pinout should be confirmed for the exact radio revision before wiring.

## Wiring

### Arduino to MCP2515

| Arduino Nano | MCP2515 module |
|---|---|
| D10 | CS |
| D11 | SI / MOSI |
| D12 | SO / MISO |
| D13 | SCK |
| D2 | INT (reserved; firmware currently polls the controller) |
| 5V | VCC, only if the specific module is designed for 5 V |
| GND | GND |

Connect the vehicle CAN-H and CAN-L pair to the MCP2515 transceiver's CAN-H and CAN-L terminals. Confirm the module's transceiver and supply requirements before connecting it.

### Arduino to Hikity serial port

| Arduino Nano | Radio connection |
|---|---|
| D8 (SoftwareSerial RX) | Radio TX |
| D9 (SoftwareSerial TX) | Radio RX, through suitable level conversion if required |
| GND | Radio serial GND |

The Nano's D9 TX signal is 5 V logic. **Do not assume the radio RX is 5 V tolerant.** Check the radio's electrical specification; use a proper level shifter or a resistor divider if its RX is 3.3 V-only. The radio's TX output must also be high enough for the Nano to read reliably. Join grounds.

The serial connector's pin order is not specified here. Identify TX, RX and GND from the radio documentation or measurements; do not rely on wire colours.

### External vehicle outputs

| Arduino Nano | Function |
|---|---|
| A1 | ACC driver control |
| A2 | Reverse / BACK driver control |
| A3 | Illumination driver control |

These are **5 V logic signals only** (active HIGH in the supplied sketch). They are not 12 V outputs and cannot directly power the radio or vehicle circuits. Connect them to appropriately rated, protected driver inputs. Use automotive-rated relays or high-side drivers as required, with suitable fusing and protection.

**Never connect vehicle 12 V directly to an Arduino pin.**

## CAN messages used

The sketch expects standard 11-bit CAN identifiers:

| CAN ID | Expected DLC | Purpose |
|---|---:|---|
| `0x21F` | 3 | Steering-wheel buttons and rotary-wheel counter |
| `0x046` | 8 | Exterior lighting and reverse-lamp command |
| `0x412` | 8 | Ignition (+APC) and manual-gearbox reverse status |

The firmware uses the signal masks currently defined in the sketch. They were carried over from the project's AEE2004 signal mapping and **must be verified against the exact vehicle configuration and live CAN captures** before relying on them. Vehicle equipment, software versions and network variants can change signal meanings.

### Steering controls

For `0x21F`, `data[0]` is interpreted as follows:

| Bit mask | Function | Radio command |
|---|---|---|
| `0x80` | Seek up | Next track |
| `0x40` | Seek down | Previous track |
| `0x08` | Volume up | Volume up |
| `0x04` | Volume down | Volume down |
| `0x02` | Mode | Source |
| `0x01` | List | Source (current fallback mapping) |

The `0x20` and `0x10` scan-overflow bits are ignored. `data[1]` is treated as a signed rotary counter: clockwise increments send Next Track; counter-clockwise increments send Previous Track.

Button commands are sent on a newly detected press, not continuously repeated while held. Rotary movements are queued and sent with a short interval between commands.

### Vehicle outputs

- **ACC (A1):** follows the +APC bit in `0x412`. It is turned off if the cabin message becomes stale.
- **Reverse (A2):** asserted when either the cabin reverse bit in `0x412` or the reverse-lamp command bit in `0x046` is active.
- **Illumination (A3):** asserted for the configured exterior-light bits in `0x046`. Indicators, brake lights and reverse lights are not used to trigger illumination.

The exact bit masks are in the sketch's **AEE2004 signal masks** section.

## Software setup

1. Install the Arduino IDE.
2. Select **Arduino Nano** and the correct processor/bootloader option for your board.
3. Install the **autowp/arduino-mcp2515** library.
4. `SoftwareSerial` and `SPI` are included with the Arduino AVR core.
5. Open `AEE2004_Hikity_SH3AM5Hi_SERIAL_ONLY.ino`.
6. Confirm the MCP2515 crystal is 8 MHz and the vehicle CAN bitrate is 125 kbit/s.
7. Compile and upload the sketch.
8. Open Serial Monitor at **115200 baud** for diagnostic messages.

The sketch's `DEBUG_RADIO_COMMANDS` option is enabled by default and prints transmitted PSA serial packets to the USB serial monitor. `DEBUG_CAN_FRAMES` is disabled by default; enable it temporarily to inspect received CAN traffic.

## Bench testing and commissioning

1. Test the Nano, MCP2515 and radio on a current-limited bench supply before installing them in the vehicle.
2. Verify the radio is configured for PSA (Rzc), CAN type 127.
3. Confirm serial TX/RX wiring, common ground and logic voltage compatibility before connecting the UART.
4. With the vehicle CAN pair connected, verify that the expected standard CAN IDs and DLCs are received.
5. Compare the observed bytes with the actual vehicle signal documentation before enabling the external output drivers.
6. Test each steering-wheel button and both rotary directions.
7. Verify ACC, reverse and illumination outputs with a meter or test load before connecting them to the radio's vehicle inputs.
8. Confirm that outputs return to OFF when their corresponding CAN messages stop arriving.

## Safety and limitations

- This is prototype firmware, not a certified automotive product.
- The CAN controller is configured listen-only. Do not change this to normal mode unless there is a specific, justified requirement.
- The firmware does not provide automotive-grade power conditioning, galvanic isolation, load protection or a safety-rated shutdown circuit. Those must be handled by the hardware design.
- The output pins are logic controls, not sources of vehicle voltage.
- Do not connect or disconnect wiring with the vehicle powered.
- Validate all CAN IDs, frame lengths, signal masks, polarity and radio protocol compatibility on the actual vehicle and radio revision.
- The radio serial protocol is assumed to match the Junsun PSA (Rzc) interface because the Hikity unit offers the corresponding CAN-box selection. Bench verification is still required.

## Pin assignment summary

| Nano pin | Assignment |
|---|---|
| D2 | MCP2515 INT (reserved / polling used) |
| D8 | Radio serial RX |
| D9 | Radio serial TX |
| D10 | MCP2515 CS |
| D11 | MCP2515 MOSI |
| D12 | MCP2515 MISO |
| D13 | MCP2515 SCK |
| A1 | ACC driver logic |
| A2 | Reverse / BACK driver logic |
| A3 | Illumination driver logic |

There are no KEY1/KEY2 resistor-ladder connections or steering-button analogue output pins in this design.
