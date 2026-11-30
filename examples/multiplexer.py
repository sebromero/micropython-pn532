"""
Read card UIDs from several PN532 readers on one I2C bus through a TCA9548A
multiplexer.

The PN532 address (0x24) is fixed, so each reader goes on its own multiplexer
port. A multiplexer port behaves like an I2C bus and is passed to the driver in
place of the bus. Using a Modulino Hub instead? Wrap its ports:

    from modulino import ModulinoHub
    from pn532 import I2CPort
    hub = ModulinoHub()
    reader = PN532(I2CPort(hub.i2c_bus, hub.get_port(0)))
"""

from time import sleep_ms

from machine import I2C
from pn532 import PN532, TCA9548A, CardWatcher

PORTS = (0, 1)  # multiplexer ports the readers are connected to

mux = TCA9548A(I2C(0, freq=100_000))
watchers = {port: CardWatcher(PN532(mux.get_port(port))) for port in PORTS}

print("Waiting for cards...")
while True:
    for port, watcher in watchers.items():
        event = watcher.update()  # non-blocking
        if event == CardWatcher.ARRIVED:
            print("Reader %d: UID %s" % (port, watcher.target.uid_hex))
        elif event == CardWatcher.REMOVED:
            print("Reader %d: card removed" % port)
    sleep_ms(50)
