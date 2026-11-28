.. _rlink:

Reliable link
#############

.. note::

   The reliable link is experimental: its API and its wire protocol may still change.

A reliable link carries messages between two processors that do not share memory, in order and
without loss or duplication, over a bus that offers none of that: a UART that drops bytes, an SPI
bus with a peer that may not be listening. It provides:

* One API, whatever bus a link runs on.
* Messages with a tag, a byte the link carries along for the receiver to tell them apart.
* Sessions: a peer that reboots or stops answering is detected and reported.
* Recovery from corrupted and lost frames.
* Flow control: a sender never sends into a full receiver.
* Sending from an interrupt context, and holding received messages.
* A :ref:`UART transport <rlink_uart>` and an :ref:`SPI transport <rlink_spi>`, with a small
  interface for further transports.

The :ref:`IPC service <ipc_service_backend_rlink>` runs on top of it.

Overview
========

The reliable link is a library. A link is an object that the macro of a transport defines, for the
bus that connects to the peer, which runs the same link at its end. Its user opens it and exchanges
messages with the :ref:`API <rlink_api>`, without regard for what is below:

.. mermaid::
   :caption: The layers of a reliable link
   :alt: Three layers, top to bottom: users of the link, such as the IPC service backend, call
         the reliable link API. Below the API, the link with its protocol core, on a UART
         transport or an SPI transport, each on its bus driver.

   ---
   config:
     flowchart:
       useMaxWidth: false
   ---
   flowchart TB
     user["Users<br/>IPC service backend, applications"]
     api["`**Reliable link API**`"]
     subgraph link["Link"]
       direction TB
       core["Protocol core<br/>sequence numbers, credits, sessions"]
       uart["UART transport<br/>COBS"]
       spi["SPI transport<br/>transactions, RDY and IRQ"]
       core --- uart
       core --- spi
     end
     user --- api
     api --- link

* The **API** is messages, sessions and callbacks on a ``struct rlink``, the same for every
  transport.
* The **protocol core** builds the frames to send and processes the frames received, without
  any I/O: a frame carries a sequence number, a cumulative acknowledgment and the receiver's free
  buffers as credits, so payloads lost on the way are sent again and a sender never sends into a
  full receiver. A session starts with a boot announcement, so a rebooted peer is detected without
  timeouts.
* The **link** runs the core: it calls the user back from a work queue, and one timer per link
  takes care of the retransmissions, the polls for credits and the boot
  announcements.
* A **transport** moves one frame at a time: as a stream where frames go each way on their own,
  or as transactions where one frame goes each way at a time.

Usage
=====

A link is defined at file scope with the macro of its transport, here on a UART with frames of 256
bytes and a retransmission timeout of 100 ms, and opened once:

.. code-block:: c

   #include <zephyr/rlink/rlink.h>
   #include <zephyr/rlink/uart.h>

   RLINK_UART_DEFINE(link0, DEVICE_DT_GET(DT_NODELABEL(uart1)), false, 256, 100, false);

   static void connected(struct rlink *link, void *user_data)
   {
           /* The peer is there: messages can be sent */
   }

   static void disconnected(struct rlink *link, void *user_data)
   {
           /* The peer rebooted or stopped answering */
   }

   static void received(struct rlink *link, uint8_t tag, const void *data, size_t len,
                        void *user_data)
   {
           /* A message of the peer, valid until the callback returns */
   }

   static const struct rlink_cb callbacks = {
           .connected = connected,
           .disconnected = disconnected,
           .received = received,
   };

   ret = rlink_open(&link0, &callbacks, NULL);
   ...
   ret = rlink_send(&link0, MY_TAG, "hello", 5);

Behavior
========

* :c:func:`rlink_open` starts the transport and returns, and the link starts looking for its peer. A
  link has one user, and stays open.
* The callbacks run on the work queue, one at a time: a callback that blocks stalls the callbacks of
  every link sharing the queue. A callback may call any function of the API.
* The :c:member:`rlink_cb.connected` callback tells that a session started, and
  :c:member:`rlink_cb.disconnected` that it ended: the peer rebooted, stopped answering or came back
  incompatible. The end of a session is always told before the start of the next. What was sent and
  not delivered when a session ends is lost.
* A message is a tag and data. The link does not interpret the tag: it tells the receiver what the
  message is, such as its type or the channel it is for.
* :c:func:`rlink_send` copies a message into a frame and returns, from any context.
  :c:func:`rlink_tx_reserve` and :c:func:`rlink_tx_commit` do the same in two steps, for a caller
  that writes the message in place. A reserved message cannot be given up, and holds up every
  message not sent yet until it is committed.
* Sending returns ``-ENOTCONN`` without a session. That lasts from the moment a session ends until
  the :c:member:`rlink_cb.connected` callback of the next one: what the user sends always belongs to
  the session it was told of.
* Sending returns ``-ENOMEM`` when the transmit buffers are full: room comes with the peer's
  acknowledgment, and the :c:member:`rlink_cb.tx_ready` callback tells when.
* The data passed to the :c:member:`rlink_cb.received` callback is valid until the callback returns,
  or until the message is released when it was held with :c:func:`rlink_rx_hold`. A hold is of one
  message, named with its tag, from its callback or while another hold keeps the frame it arrived
  in. A held message
  keeps a receive buffer, and the peer stops sending when none is left.

Configuration
=============

The library is configured using Kconfig, and a link with the arguments of the macro that defines
it. The transports add their own options, described on their pages.

Kconfig
-------

:kconfig:option:`CONFIG_RLINK` enables the library, and
:kconfig:option:`CONFIG_RLINK_UART` and :kconfig:option:`CONFIG_RLINK_SPI` its transports. The IPC
service backend selects the library. Its options apply to all links:

:kconfig:option:`CONFIG_RLINK_RX_BUFFERS` - receive frame buffers per link. One is always
armed for the next frame; the others hold received frames until their messages are delivered and
released, and are the credits given to the peer. One less than this is also the number of
payloads sent before the first is acknowledged, as a peer configured alike has no credits for
more.

:kconfig:option:`CONFIG_RLINK_MAX_RETRANSMITS` - timeouts in a row without an answer from the
peer after which the session ends.

:kconfig:option:`CONFIG_RLINK_DEDICATED_WORKQUEUE`,
:kconfig:option:`CONFIG_RLINK_DEDICATED_WORKQUEUE_STACK_SIZE` and
:kconfig:option:`CONFIG_RLINK_DEDICATED_WORKQUEUE_PRIORITY` - the work queue calling the
callbacks, shared by all links and enabled by default. Without it, the callbacks run on the
system work queue.

:kconfig:option:`CONFIG_RLINK_STATS` - count the frames, payloads, retransmissions, errors and
session changes of each link, read with :c:func:`rlink_stats_get` and cleared with
:c:func:`rlink_stats_reset`.

:kconfig:option:`CONFIG_RLINK_SHELL` - the ``rlink stats`` and ``rlink reset`` shell commands,
which show and clear these counters for one or all open links.

Link settings
-------------

Every link has a frame size: a number of bytes, a multiple of 4, the same on both sides. A frame
holds a 12 byte header, a 4 byte payload header and the messages, each with a 4 byte header, so the
largest message, as returned by :c:func:`rlink_max_msg_len`, is 20 bytes less than the frame size.

Every link also has a retransmission timeout: the time without acknowledgment after which a payload
is sent again, also the interval of the boot announcements and of the polls for credits. It is
longer than a frame takes on the wire both ways, with the peer's processing in between.

A link without CRCs is for a bus that delivers the frames intact, such as one that detects errors
itself: the link sends its frames without CRCs and checks none on the frames it receives, which
saves computing them over every payload, on both sides. Frames that are lost are still sent again,
but a corrupted frame is no longer detected. Both sides send CRCs or neither does: a peer set up
the other way is reported and never connects.

Devicetree
----------

A link can take its settings from a devicetree node, a child of the bus controller, with the
``_DT_DEFINE`` macro of its transport: the ``mtu``, ``retransmit-timeout-ms`` and ``no-crc``
properties, which the binding of the node gets by including ``rlink-uart.yaml`` or
``rlink-spi.yaml``. The nodes of the :ref:`IPC service backend <ipc_service_backend_rlink>` are such
nodes.

Limitations
===========

* A link has one user, the caller of :c:func:`rlink_open`, and cannot be closed.
* A message reserved with :c:func:`rlink_tx_reserve` cannot be given up: it must be committed, and
  no message queued after it is sent until it is.
* A message must fit in one frame: fragmentation is not supported.
* The link is not secured: no authentication, no encryption.

Detailed Protocol Specification
===============================

All multi-byte fields are little-endian. Both CRCs are CRC-16/MCRF4XX: polynomial 0x1021
reflected (0x8408), initial value 0xFFFF, no final XOR; the check value over ``123456789`` is
0x6F91. A link without CRCs sets the ``NO_CRC`` flag in every frame and sends both
CRC fields as 0.

Frame
-----

A frame is a header, covered by its own CRC, and an optional payload, covered by a second CRC
in a payload header of its own. A frame without payload is the 12 byte header alone. A
corrupted payload still delivers the acknowledgment and the credits in the header. A frame
shorter than the header, longer than the frame size, or whose header CRC does not match has no
valid header. With the ``NO_CRC`` flag, the header is valid when its CRC field is 0, and the
payload CRC is not checked.

.. mermaid::
   :caption: Frame header
   :alt: The 12 byte frame header: version, flags, sequence number, acknowledgment, credits, a
         reserved byte, the 16 bit payload length, the 16 bit frame size and the 16 bit header
         CRC.

   packet
     0-7: "Version"
     8-15: "Flags"
     16-23: "Sequence"
     24-31: "Ack"
     32-39: "Credits"
     40-47: "Reserved"
     48-63: "Payload length"
     64-79: "Frame size"
     80-95: "Header CRC-16"

.. list-table::
   :header-rows: 1

   * - Field
     - Description
   * - Version
     - Protocol version, 1.
   * - Flags
     - ``BOOT`` (bit 0): the sender started a session and waits for the acknowledgment.
       ``BOOT_ACK`` (bit 1): acknowledges the peer's ``BOOT``, once per announcement received.
       ``HDR_ERR`` (bit 2): the last frame received had no valid header, send the acknowledgment
       and credits again; sent at most once per retransmission timeout, and not while
       announcing a boot, so that a link corrupting every frame does not answer each with
       another. ``POLL`` (bit 3): the sender waits for
       credits and asks for a header back, as the one carrying them may have been lost.
       ``NO_CRC`` (bit 4): the frame carries no CRCs, their fields are 0; a receiver set up the
       other way reports the peer as mismatched. The other bits are sent as 0 and ignored.
   * - Sequence
     - Sequence number of the payload, when the payload length is not 0, modulo 256.
   * - Ack
     - The next sequence number expected from the peer: all payloads before it are acknowledged.
   * - Credits
     - Free receive buffers of the sender. The peer keeps the number of its payloads not covered
       by this header's ``Ack`` at or below this value.
   * - Payload length
     - Length of the payload, a multiple of 4, or 0 for a frame carrying only an acknowledgment,
       credits, a boot announcement or a poll.
   * - Frame size
     - The sender's frame size, ``mtu``.
   * - Reserved
     - Sent as 0, ignored on receipt.
   * - Header CRC-16
     - Over the first 10 bytes, or 0 with ``NO_CRC``.

A frame with a payload continues with a 4 byte payload header, which the payload length does not
count: the CRC-16 over the whole payload, or 0 with ``NO_CRC``, and two reserved bytes, sent as 0
and ignored on receipt. The CRC is ahead of the data it covers, at a fixed place in the frame, so
that the messages stay aligned to 4 bytes in a buffer aligned to 4 bytes.

.. mermaid::
   :caption: Payload header
   :alt: The 4 byte payload header: the 16 bit CRC of the payload and 16 reserved bits.

   packet
     0-15: "Payload CRC-16"
     16-31: "Reserved"

The payload follows: messages back to back, each starting at a multiple of 4 bytes and padded
to one. The messages fill the payload exactly: a payload that ends elsewhere is acknowledged and
dropped, as sending it again would not fix it.

.. mermaid::
   :caption: Message
   :alt: A message in the payload: a one byte tag, a reserved flags byte, the 16 bit data
         length, and the data, padded to a multiple of 4 bytes.

   packet
     0-7: "Tag"
     8-15: "Flags"
     16-31: "Data length"
     32-63: "Data, padded to a multiple of 4 bytes"

The tag and the data are what the user of the link sent, which the link does not look into. The
flags are 0: none are defined, and a payload with a message whose flags are not 0 is acknowledged
and dropped, as one whose messages do not fill it.

Session
-------

A side that starts announces its boot with the ``BOOT`` flag, in every frame until the peer
acknowledges it with ``BOOT_ACK``, repeating the announcement every retransmission timeout while
nothing answers. A peer receiving ``BOOT`` resets its sequence numbers, drops what it had queued,
tells its user that the session ended, and acknowledges. Until its own boot is acknowledged, a side
ignores the rest of what the peer sends: it belongs to an earlier session. Both sides may boot at
once: each then sees the other's ``BOOT``, and the session starts for each side once it has the
other's ``BOOT_ACK``.

.. mermaid::
   :caption: Session start and peer reboot
   :alt: Sequence diagram: A announces its boot, B resets and acknowledges, and both call
         connected(). Later B reboots and announces it; A calls disconnected(), resets and
         acknowledges, and both call connected() again.

   ---
   config:
     sequence:
       useMaxWidth: false
   ---
   sequenceDiagram
     participant A
     participant B
     A->>B: BOOT
     Note over B: reset session
     B->>A: BOOT, BOOT_ACK
     A->>B: BOOT_ACK
     Note over A,B: session 1, connected()
     Note over B: reboot
     B->>A: BOOT
     Note over A: disconnected(), reset session
     A->>B: BOOT_ACK
     Note over A,B: session 2, connected()

A valid header with another protocol version or frame size, or with another ``NO_CRC`` flag than the
receiver sends, is reported once and never starts a session. From a peer the session was established
with, it ends the session as a reboot would, and the boot announcement starts again.

Acknowledgments, retransmissions and credits
--------------------------------------------

Payloads are numbered and acknowledged cumulatively. A sender keeps at most a window of payloads
in flight, and never more than the peer's last credits allow. The receiver takes payloads in
order: a payload out of order, or arriving when the receiver has no free buffer, is dropped and
the current ``Ack`` is returned, so the sender sends it again.

A payload not acknowledged within the retransmission timeout is sent again with the ones after it. A
sender waiting for credits polls the peer for a header at the same interval, with ``POLL``, as the
header that returned the credits may have been lost. Every such timeout without a valid header from
the peer counts, also one in which the transport could not send, and any valid header starts the
count over: the timeout after :kconfig:option:`CONFIG_RLINK_MAX_RETRANSMITS` in a row ends the
session, the user is told, and the link announces its boot again. A peer that holds every buffer but
keeps answering the polls holds the session open for as long as it likes. A peer that is gone while
nothing waits for it is not noticed until something does.

.. mermaid::
   :caption: A lost payload
   :alt: Sequence diagram: A sends payload 0, which B acknowledges; A sends payload 1, which is
         lost; after the retransmission timeout A sends payload 1 again, and B acknowledges 2.

   ---
   config:
     sequence:
       useMaxWidth: false
   ---
   sequenceDiagram
     participant A
     participant B
     A->>B: seq 0
     B->>A: ack 1
     A--xB: seq 1
     Note over A: retransmission timeout
     A->>B: seq 1
     B->>A: ack 2

The receiver's credits are its free receive buffers. A buffer is freed once every message in it is
delivered and released, so a message held with :c:func:`rlink_rx_hold` holds a credit, with every
other message of its frame. When the credits advertised last were 0, a freed buffer is
advertised right away.

Transports
==========

.. toctree::
   :maxdepth: 1

   spi.rst
   uart.rst

Transport Interface
===================

A transport defines a link with :c:macro:`RLINK_DEFINE`, to which it gives its own configuration
and state, and implements :c:struct:`rlink_transport_api`, two operations: open, called from
:c:func:`rlink_open`, and kick, which tells it a frame is pending. It drives the link with
:c:func:`rlink_pending`, :c:func:`rlink_tx_prepare`, :c:func:`rlink_rx_buf` and
:c:func:`rlink_rx`, which may be called from any context; the CRCs of a payload are computed in
the caller's context, without the link locked. The interface is in
:zephyr_file:`include/zephyr/rlink/transport.h`.

.. mermaid::
   :caption: A transport exchanging frames
   :alt: Sequence diagram between the link and a transport: the link kicks the transport, which
         asks whether a frame is pending, gets the next frame from rlink_tx_prepare, sends
         it, receives a frame into the buffer from rlink_rx_buf and hands it to rlink_rx.

   ---
   config:
     sequence:
       useMaxWidth: false
   ---
   sequenceDiagram
     participant L as Link
     participant T as Transport
     participant B as Bus
     L->>T: kick()
     T->>L: rlink_pending()
     L-->>T: true
     T->>L: rlink_tx_prepare()
     L-->>T: frame
     T->>B: send frame
     B-->>T: frame received
     T->>L: rlink_rx_buf()
     L-->>T: buffer
     T->>L: rlink_rx(len, ok)
     L-->>T: events

.. _rlink_api:

API Reference
=============

.. doxygengroup:: rlink
   :inner:
