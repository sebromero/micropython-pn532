# 📦 MicroPython PN532 Driver

MicroPython I2C driver for the NXP PN532 NFC/RFID controller found on boards such as the Adafruit PN532 breakout/shield, the Elechouse PN532 V3 module and many unbranded PN532 boards. It reads card UIDs, reads and writes MIFARE Classic and NTAG2xx / Ultralight tags, and sends APDUs to ISO/IEC 14443-4 cards.

Written from the NXP PN532 user manual (UM0701) with error recovery as the main goal. Several MicroPython PN532 ports exist, but their I2C transports crash on MicroPython or don't recover from errors.

## ✨ Features

- 🛡️ **Robust transport**
  - Every frame's LCS and DCS checksums are verified.
  - Unacknowledged commands are sent again.
  - Corrupted or truncated responses are requested again with a NACK frame, and normal and extended frames (up to 265 bytes) are both handled.
  - When a command times out, it is aborted (ACK frame) so the PN532 never stays stuck searching for a card.
  - The PN532 NACKing its I2C address while busy, clock stretching or waking up is tolerated.
- 💳 **Card support** – ISO14443A (MIFARE Classic, NTAG2xx/Ultralight, DESFire, …), ISO14443B, FeliCa 212/424 and Jewel detection, with UID, ATQA, SAK and ATS decoded.
- 🔐 **MIFARE Classic** – Key A/B authentication, block read/write, and value block format, read, increment, decrement and restore.
- 🏷️ **NTAG2xx / Ultralight** – Page read/write and `GET_VERSION` to tell NTAG213/215/216 apart.
- 📡 **Raw access** – `InDataExchange` (APDUs), `InCommunicateThru`, and register read/write for anything else.
- ⏱️ **Non-blocking detection** – Start a card search and check for the result later, optionally using the IRQ pin so the bus stays quiet.
- 👀 **Card presence events** – `CardWatcher` reports when cards arrive and leave, through callbacks or return values.
- 🔀 **I2C multiplexers** – Run several readers on one bus through a TCA9548A. Multiplexer ports act as I2C buses, so other I2C drivers can use them too, and Modulino Hub ports work as well.
- 🔋 **Power management** – Power-down with automatic wake-up on the next command, hard reset through RSTPDN.
- 📂 **Examples** – See [`examples/`](examples).

## 🔌 Wiring

| PN532 | Board                     |
|-------|---------------------------|
| VCC   | 3V3 (or 5 V, see module)  |
| GND   | GND                       |
| SDA   | I2C SDA                   |
| SCL   | I2C SCL                   |
| IRQ   | any GPIO (optional)       |
| RSTO / RSTPDN | any GPIO (optional) |

The PN532 must be switched to **I2C mode**. On the common red/blue modules set the DIP switches to `SEL0 = 1 (ON)`, `SEL1 = 0 (OFF)`; on the Adafruit breakout set `SEL0 = ON`, `SEL1 = OFF` as well. Check the silkscreen of your module if unsure, and power-cycle it after changing the switches.

Most modules have on-board I2C pull-ups. Keep the bus at 100 kHz (400 kHz max): the PN532 stretches the clock, so on ports with a clock-stretch timeout use a generous one (e.g. `SoftI2C(..., timeout=100_000)`).

## 📖 Usage

```python
from machine import I2C
from pn532 import PN532

nfc = PN532(I2C(0, freq=100_000))
print("Firmware:", nfc.firmware_version())

target = nfc.read_passive_target(timeout_ms=1000)
if target:
    print("UID:", target.uid_hex, "SAK: 0x%02X" % target.sak)
```

Reading and writing a MIFARE Classic block:

```python
from pn532 import KeyType

nfc.mifare_classic_authenticate(4, b"\xFF" * 6, KeyType.KEY_A)
nfc.mifare_classic_write_block(4, b"0123456789abcdef")
print(nfc.mifare_classic_read_block(4))
```

Optional pins are passed as configured `machine.Pin` objects:

```python
from machine import Pin

nfc = PN532(
    I2C(0, freq=100_000),
    irq=Pin(15, Pin.IN, Pin.PULL_UP),      # PN532 IRQ, active low
    reset=Pin(14, Pin.OUT, value=1),       # PN532 RSTPDN, active low
)
```

### Card arrival and removal

`CardWatcher` keeps a non-blocking card search running and turns it into events. Call `update()` regularly. It returns `CardWatcher.ARRIVED`, `CardWatcher.REMOVED` or `None`, and calls the optional callbacks:

```python
from pn532 import PN532, CardWatcher

watcher = CardWatcher(PN532(I2C(0, freq=100_000)))
watcher.on_card_arrived = lambda target: print("Card", target.uid_hex)
watcher.on_card_removed = lambda target: print("Removed", target.uid_hex)

while True:
    watcher.update()
    sleep_ms(50)
```

- A card resting on the reader is reported once. It counts as removed once it hasn't been detected for `removed_after_ms` (default 500 ms).
- After `ARRIVED`, the search pauses until the next `update()`, so the card can be read or written right away.
- Reader errors are raised from `update()`. The watcher restarts its search on the next call.

### Multiple readers with an I2C multiplexer

The PN532 address (`0x24`) is fixed, so several readers need an I2C multiplexer such as the TCA9548A. A multiplexer port works like an I2C bus: pass it to the driver instead of the bus. Each transaction made through a port first routes the multiplexer to it. Readers can then be used in any order, even with card searches running on all of them at once. [`examples/multiplexer.py`](examples/multiplexer.py) combines this with `CardWatcher` to print the UIDs read by several readers:

```python
from pn532 import PN532, TCA9548A

i2c = I2C(0, freq=100_000)
mux = TCA9548A(i2c)                # address 0x70-0x77
door = PN532(mux.get_port(0))
desk = PN532(mux.get_port(1))
```

Ports aren't tied to this driver. Any I2C driver that uses whole transactions (`writeto`, `readfrom_into`, `readfrom_mem`, `writeto_mem`, …) works through them:

```python
display = ssd1306.SSD1306_I2C(128, 64, mux.get_port(3))
```

To use the ports of a Modulino Hub, or any other `with`-style port, wrap them in `I2CPort`:

```python
from modulino import ModulinoHub
from pn532 import I2CPort

hub = ModulinoHub()
reader = PN532(I2CPort(hub.i2c_bus, hub.get_port(2)))
```

Things to keep in mind:

- The PN532 keeps working on a command (for example searching for a card) while the multiplexer serves other ports. Its IRQ line, if connected, doesn't go through the multiplexer and keeps working too.
- `TCA9548A` remembers the selected channel and only writes to the multiplexer when a different port is used. If other code also switches it (e.g. a Modulino Hub on the same multiplexer), any I2C error on a port makes the next transaction select the channel again. The PN532 driver retries, so it recovers by itself. You can also call `mux.invalidate()` after switching it from elsewhere.
- Pass `release_after_use=True` to disconnect all channels after each transaction. You need this when devices behind the multiplexer share an address with devices on the main bus or behind a second multiplexer.
- `with port:` keeps a channel selected across several calls, also with `release_after_use=True`. Blocks can be nested, also across ports.
- Wrapping doesn't work for the primitive operations `start()`, `stop()`, `readinto()` and `write()`, because they span several calls, so ports don't provide them.

### Error handling

All errors derive from `PN532Error`:

| Exception            | Raised when                                                         |
|----------------------|---------------------------------------------------------------------|
| `PN532TimeoutError`  | A command was not acknowledged or answered in time (it is aborted). |
| `PN532ProtocolError` | A response stayed corrupted after the configured retries.           |
| `PN532CardError`     | The PN532 reported a card error; the status is in `.code`, e.g. `0x14` for a wrong MIFARE key, `0x01` if the card did not answer. |

`read_passive_target()` returns `None` instead of raising when no card shows up. After a failed MIFARE authentication the card halts and must be selected again with `read_passive_target()`.

## ✅ Supported Boards

Any MicroPython board with an I2C bus (Raspberry Pi Pico, ESP32, STM32, Arduino boards running MicroPython, …). The driver only uses `machine.I2C`/`machine.SoftI2C` and `machine.Pin`.

## ⚙️ Installation

Install directly onto a board using `mpremote` + `mip`:

```bash
mpremote mip install github:sebromero/micropython-pn532
```

## 🧑‍💻 Developer Installation

Clone the repo and run an example without copying files to the board:

```bash
git clone https://github.com/sebromero/micropython-pn532.git
cd micropython-pn532
mpremote connect mount src run ./examples/read_uid.py
```

### Tests

The test suite drives the driver against a simulated PN532 (including injected bus and checksum faults) and runs on both CPython and the MicroPython unix port:

```bash
python3 tests/test_pn532.py
micropython tests/test_pn532.py
```

## 📄 License

[Mozilla Public License 2.0](LICENSE)
