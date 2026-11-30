"""
I2C multiplexer support (TCA9548A / PCA9548A and compatible).

A multiplexer port behaves like a ``machine.I2C`` bus: every transaction made
through it first routes the multiplexer to that port. It can therefore be
passed to any I2C driver, not only to :py:class:`pn532.PN532`::

    mux = TCA9548A(i2c)
    reader = PN532(mux.get_port(0))
    display = SSD1306_I2C(128, 64, mux.get_port(3))

:py:class:`I2CPort` turns any context-manager style port (for example a
``ModulinoHubPort``) into such a bus.

Only complete transactions are supported (``writeto``, ``readfrom_mem``, ...).
The primitive operations ``start()``, ``stop()``, ``readinto()`` and
``write()`` span several calls and are deliberately not provided.

* Author(s): Sebastian Romero
"""

from micropython import const  # type: ignore

_PORT_COUNT = const(8)


class _BusPort:
    """``machine.I2C`` compatible bus whose transactions run inside ``with self:``."""

    def __init__(self, i2c):
        self.i2c = i2c

    def scan(self):
        with self:
            return self.i2c.scan()

    def readfrom(self, *args, **kwargs):
        with self:
            return self.i2c.readfrom(*args, **kwargs)

    def readfrom_into(self, *args, **kwargs):
        with self:
            return self.i2c.readfrom_into(*args, **kwargs)

    def writeto(self, *args, **kwargs):
        with self:
            return self.i2c.writeto(*args, **kwargs)

    def writevto(self, *args, **kwargs):
        with self:
            return self.i2c.writevto(*args, **kwargs)

    def readfrom_mem(self, *args, **kwargs):
        with self:
            return self.i2c.readfrom_mem(*args, **kwargs)

    def readfrom_mem_into(self, *args, **kwargs):
        with self:
            return self.i2c.readfrom_mem_into(*args, **kwargs)

    def writeto_mem(self, *args, **kwargs):
        with self:
            return self.i2c.writeto_mem(*args, **kwargs)


class I2CPort(_BusPort):
    """Wrap a context-manager style multiplexer port as an I2C bus.

    Args:
        i2c: The bus the multiplexer is connected to.
        port: An object whose ``__enter__`` routes the bus to the device and
            whose ``__exit__`` releases it, e.g. ``ModulinoHub.get_port(n)``.

    Example::

        hub = ModulinoHub()
        reader = PN532(I2CPort(hub.i2c_bus, hub.get_port(2)))
    """

    def __init__(self, i2c, port):
        super().__init__(i2c)
        self._port = port

    def __enter__(self):
        self._port.__enter__()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        return self._port.__exit__(exc_type, exc_value, traceback)


class TCA9548APort(_BusPort):
    """One channel of a :py:class:`TCA9548A`, usable as an I2C bus.

    ``with port:`` keeps the channel selected for several transactions, also
    with ``release_after_use=True``. Blocks can be nested, also across ports.
    """

    def __init__(self, mux, port_number):
        super().__init__(mux.i2c)
        self.mux = mux
        self.port_number = port_number
        self._depth = 0

    def __enter__(self):
        # Always select (the cache makes this free when nothing changed), so
        # nesting blocks of different ports keeps routing correct.
        self.mux._select(1 << self.port_number)
        self._depth += 1
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self._depth -= 1
        if exc_type is not None and issubclass(exc_type, OSError):
            # The multiplexer may have been switched behind our back (or the
            # select failed): re-select on the next transaction.
            self.mux.invalidate()
        if self._depth == 0 and self.mux.release_after_use:
            try:
                self.mux.deselect_ports()
            except OSError:
                self.mux.invalidate()
                if exc_type is None:
                    raise
        return False

    def scan(self):
        """Addresses answering on this port (the multiplexer itself excluded).

        Devices connected to the main bus, in front of the multiplexer, are
        listed too.
        """
        return [a for a in super().scan() if a != self.mux.address]

    def __repr__(self):
        return "<TCA9548APort %d>" % self.port_number


class TCA9548A:
    """Driver for the TCA9548A / PCA9548A 8-channel I2C multiplexer.

    Args:
        i2c: The ``machine.I2C`` / ``machine.SoftI2C`` bus the multiplexer is on.
        address: I2C address, ``0x70`` to ``0x77`` depending on A0-A2.
        release_after_use: By default a channel stays selected after a
            transaction and the multiplexer is only written when another
            port is used. Set this to ``True`` to disconnect all channels after
            every transaction (or ``with`` block). That is needed when devices
            behind the multiplexer share an address with devices on the main
            bus or behind a second multiplexer.

    The selected channel is cached. If other code writes to the multiplexer,
    call :py:meth:`invalidate` afterwards; any I2C error on a port does so
    automatically, so drivers that retry (like :py:class:`pn532.PN532`)
    recover by themselves.
    """

    DEFAULT_ADDRESS = const(0x70)

    def __init__(self, i2c, address=DEFAULT_ADDRESS, release_after_use=False):
        self.i2c = i2c
        self.address = address
        self.release_after_use = release_after_use
        self._buffer = bytearray(1)
        self._mask = None  # unknown
        self._ports = [None] * _PORT_COUNT

    def _select(self, mask):
        if mask == self._mask:
            return
        self._mask = None  # unknown until the write has succeeded
        self._buffer[0] = mask
        self.i2c.writeto(self.address, self._buffer)
        self._mask = mask

    def invalidate(self):
        """Forget the cached channel; the next transaction selects it again."""
        self._mask = None

    def select_port(self, port_number):
        """Route the bus to ``port_number`` (0-7) only."""
        self._select(1 << self._check(port_number))

    def deselect_ports(self):
        """Disconnect all channels."""
        self._select(0)

    def get_port(self, port_number):
        """Return the :py:class:`TCA9548APort` for ``port_number`` (0-7).

        Repeated calls return the same object.
        """
        port = self._ports[self._check(port_number)]
        if port is None:
            port = TCA9548APort(self, port_number)
            self._ports[port_number] = port
        return port

    @staticmethod
    def _check(port_number):
        if not 0 <= port_number < _PORT_COUNT:
            raise ValueError("port must be between 0 and 7")
        return port_number
