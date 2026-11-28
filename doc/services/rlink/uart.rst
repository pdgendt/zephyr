.. _rlink_uart:

Reliable link UART transport
############################

The UART transport of the :ref:`reliable link <rlink>` runs a link over a UART, between two
processors that run the same transport: the UART TX of one is connected to the UART RX of the
other. It works over any ``uart`` device, the host pseudo-terminals of ``native_sim`` included.

Usage
=====

:c:macro:`RLINK_UART_DEFINE` defines a link on a UART device:

.. code-block:: c

   #include <zephyr/rlink/uart.h>

   /* 256 byte frames, sent again after 100 ms, with CRCs, on a UART without flow control */
   RLINK_UART_DEFINE(link0, DEVICE_DT_GET(DT_NODELABEL(uart1)), false, 256, 100, false);

:c:macro:`RLINK_UART_DT_DEFINE` does the same from a devicetree node, a child of the UART whose
binding includes ``rlink-uart.yaml``, such as the node of the
:ref:`IPC service backend <ipc_service_backend_rlink>`:

.. code-block:: devicetree

   &uart1 {
      ipc0: ipc {
         compatible = "zephyr,ipc-rlink-uart";
         mtu = <256>;
         retransmit-timeout-ms = <100>;
      };
   };

The frame size, the retransmission timeout and the CRCs are described with the
:ref:`link <rlink>`. At 115200 baud a frame of 256 bytes takes about 25 ms on the wire, and a
timeout of 100 ms leaves the peer time to answer; a slower UART or a larger frame needs a longer
timeout.

Configuration
=============

Kconfig
-------

:kconfig:option:`CONFIG_RLINK_UART` enables the transport. The transport uses the asynchronous
UART API when :kconfig:option:`CONFIG_UART_ASYNC_API` is enabled and the UART can receive with it,
and the interrupt-driven API otherwise.

With the asynchronous API, each link receives into two buffers of
:kconfig:option:`CONFIG_RLINK_UART_RX_CHUNK_SIZE` bytes, handed over when full or after
:kconfig:option:`CONFIG_RLINK_UART_RX_IDLE_TIMEOUT_US` without a byte. The checks of a complete
frame run before the next buffer is handed over: at a high baud rate with large frames, larger
buffers leave them the time.

Framing
=======

.. mermaid::
   :caption: The UART transport
   :alt: The reliable link hands frames to the UART transport, which encodes them with COBS
         from a work item and sends them with the UART driver; bytes received by the driver
         are decoded straight into the link's receive buffer and handed back as frames. The
         UART line leads to the peer, which runs the same transport.

   ---
   config:
     flowchart:
       useMaxWidth: false
   ---
   flowchart TB
     link["Reliable link"]
     subgraph transport["UART transport"]
       direction LR
       enc["COBS encoder<br/>work item"]
       dec["COBS decoder<br/>into the receive buffer"]
     end
     uart["UART driver<br/>asynchronous or interrupt-driven API"]
     peer["Peer: the same transport"]

     link -- "frame to send" --> enc
     dec -- "frame received" --> link
     enc -- "encoded frame, 0x00" --> uart
     uart -- "received bytes" --> dec
     uart <-- "TX, RX" --> peer

Each frame is encoded with :abbr:`COBS (Consistent Overhead Byte Stuffing)` and ends with a
``0x00`` delimiter: the encoding adds at most one byte per 254, and the receiver finds the next
frame after any corruption at the next delimiter. A frame that does not decode, or that does not
fit the frame size, counts as a frame without a valid header, which the link recovers from by
asking the peer for its header again.

Frames are encoded and started from a work item; the interrupt handlers feed the decoder, which
hands a complete frame to the link, and complete transmissions. Hardware flow control, the
``hw-flow-control`` property of the UART node, is recommended but not required: bytes lost to an
overrun take a frame with them, and the frame is sent again. A peer that stops taking bytes ends the
session, as one that stops answering. The two APIs differ in what follows: with the asynchronous
API, a transmission that flow control holds for longer than the retransmission timeout is given up,
and the next frame, a boot announcement after the session ended, is tried in its place. With the
interrupt-driven API, the held frame stays, and nothing else goes out until the peer takes bytes
again.
