"""
Card presence tracking on top of :py:class:`pn532.PN532`.

:py:class:`CardWatcher` turns the PN532's non-blocking card detection into
"card arrived" and "card removed" events, so applications don't have to keep
track of detection state, UIDs and timing themselves::

    watcher = CardWatcher(PN532(i2c))
    watcher.on_card_arrived = lambda target: print("Hello", target.uid_hex)
    watcher.on_card_removed = lambda target: print("Bye", target.uid_hex)
    while True:
        watcher.update()
        sleep_ms(50)

* Author(s): Sebastian Romero
"""

from time import ticks_diff, ticks_ms

from micropython import const  # type: ignore

from .pn532 import CardType, PN532Error


class CardWatcher:
    """Report cards arriving at and leaving a reader.

    The watcher keeps a card search running in the PN532. While a card stays
    in the field it is detected again on every :py:meth:`update`; it counts as
    removed once it has not been seen for ``removed_after_ms``.

    Args:
        reader: The :py:class:`pn532.PN532` to watch.
        card_type: Which cards to look for, see :py:class:`pn532.CardType`.
        removed_after_ms: How long a card may go undetected before it is
            reported as removed.

    Attributes:
        on_card_arrived: Optional callback, called with the new
            :py:class:`pn532.Target`.
        on_card_removed: Optional callback, called with the removed
            :py:class:`pn532.Target`.
        target: The card the last event was about (kept after removal).
        present: ``True`` while a card is on the reader.
    """

    ARRIVED = const(1)
    REMOVED = const(2)

    def __init__(self, reader, card_type=CardType.ISO14443A, removed_after_ms=500):
        self.reader = reader
        self.card_type = card_type
        self.removed_after_ms = removed_after_ms
        self.on_card_arrived = None
        self.on_card_removed = None
        self.target = None
        self.present = False
        self._searching = False
        self._last_seen = 0

    def update(self):
        """Check the reader without blocking. Call this regularly.

        Returns:
            :py:attr:`ARRIVED`, :py:attr:`REMOVED` or ``None`` if nothing
            changed. When a card arrives the search is paused until the next
            call, so the card can be read or written right away.

        Raises:
            PN532Error: If the reader fails. The search restarts on the next
                call, so the watcher can simply keep being updated.
        """
        now = ticks_ms()
        try:
            if not self._searching:
                self.reader.start_passive_target_detection(self.card_type)
                self._searching = True
            found = self.reader.get_passive_target()
        except PN532Error:
            self._searching = False
            raise

        if found is not None:
            self._searching = False  # search again on the next update
            self._last_seen = now
            if self.present and found.uid == self.target.uid:
                self.target = found
                return None
            if self.present:  # a different card replaced the previous one
                self._removed()
            self.target = found
            self.present = True
            if self.on_card_arrived is not None:
                self.on_card_arrived(found)
            return self.ARRIVED

        if self.present and ticks_diff(now, self._last_seen) > self.removed_after_ms:
            self._removed()
            return self.REMOVED
        return None

    def _removed(self):
        self.present = False
        if self.on_card_removed is not None:
            self.on_card_removed(self.target)
