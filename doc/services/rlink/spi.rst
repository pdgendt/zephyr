.. _rlink_spi:

Reliable link SPI transport
###########################

The SPI transport of the :ref:`reliable link <rlink>` runs a link over an SPI bus, between the
processor that clocks the bus, the controller, and a processor whose SPI controller runs in
peripheral mode, the peripheral. Every transaction is one
frame each way, of the frame size, and two GPIO lines driven by the peripheral tell the controller
when to clock.

Usage
=====

:c:macro:`RLINK_SPI_DT_DEFINE` defines a link from a devicetree node whose binding includes
``rlink-spi.yaml``, in the controller or in the peripheral role: a child node of the SPI controller
connected to the peer on the controller, and of the SPI controller in peripheral mode on the
peripheral. The nodes of the :ref:`IPC service backend <ipc_service_backend_rlink>` are such nodes.
Both need two GPIO lines, driven by the peripheral:

* ``rdy-gpios`` is active while the peripheral has a transfer armed: the controller waits for it
  before each transaction, so it never clocks an unarmed peripheral.
* ``irq-gpios`` is active while the peripheral has something to send.

The peripheral sets both lines from interrupt context: when an SPI transfer completes, and when a
message is sent from an interrupt. On the peripheral, they must be on a GPIO controller that can
be driven from an interrupt, not on an expander behind an I2C or SPI bus.

.. code-block:: devicetree

   /* The controller */
   &spi1 {
      ipc0: ipc@0 {
         compatible = "zephyr,ipc-rlink-spi";
         reg = <0>;
         spi-max-frequency = <8000000>;
         rdy-gpios = <&gpio0 10 GPIO_ACTIVE_HIGH>;
         irq-gpios = <&gpio0 11 GPIO_ACTIVE_HIGH>;
         mtu = <1600>;
      };
   };

   /* The peripheral */
   &spi2 {
      ipc0: ipc@0 {
         compatible = "zephyr,ipc-rlink-spi-peripheral";
         reg = <0>;
         spi-max-frequency = <8000000>;
         rdy-gpios = <&gpio1 4 GPIO_ACTIVE_HIGH>;
         irq-gpios = <&gpio1 5 GPIO_ACTIVE_HIGH>;
         mtu = <1600>;
      };
   };

Both nodes have the ``mtu``, ``retransmit-timeout-ms`` and ``no-crc`` properties, described with the
:ref:`link <rlink>`. Every transaction is ``mtu`` bytes long; the default of 1600 bytes fits an
Ethernet frame.

Configuration
=============

:kconfig:option:`CONFIG_RLINK_SPI` enables the transport. The peripheral role needs an SPI driver
with :kconfig:option:`CONFIG_SPI_PERIPHERAL` and the asynchronous API,
:kconfig:option:`CONFIG_SPI_ASYNC`: without it, opening the link returns ``-ENOTSUP``.

:kconfig:option:`CONFIG_RLINK_SPI_STACK_SIZE` and
:kconfig:option:`CONFIG_RLINK_SPI_PRIORITY` - the transfer thread of each link, which runs the
transactions.

Transactions
============

.. mermaid::
   :caption: The SPI transport, both roles
   :alt: Two mirrored stacks, read from left to right: on the controller, the reliable link,
         the SPI transport with its transfer thread, then the SPI controller driver; on the
         peripheral the SPI driver in peripheral mode, the transport with its transfer thread,
         and the same link. The controller drives SCK, CS and its SDO to the peripheral, the
         peripheral drives its SDO to the controller, and the peripheral's transport drives the
         RDY and IRQ lines to the controller's transport.

   ---
   config:
     flowchart:
       useMaxWidth: false
   ---
   flowchart LR
     subgraph c["Controller"]
       clink["Reliable link"]
       ctr["SPI transport<br/>transfer thread"]
       cdrv["SPI controller driver"]
       clink <-- "frames" --> ctr <-- "transactions" --> cdrv
     end
     subgraph p["Peripheral"]
       pdrv["SPI driver<br/>peripheral mode, asynchronous API"]
       ptr["SPI transport<br/>transfer thread"]
       plink["Reliable link"]
       pdrv <-- "transactions" --> ptr <-- "frames" --> plink
     end
     cdrv -- "SCK, CS, SDO" --> pdrv
     pdrv -- "SDO" --> cdrv
     ptr -. "RDY, IRQ" .-> ctr

The data lines are named from each side's own perspective, as in the :ref:`SPI API <spi_api>`.
The two GPIO lines, driven by the peripheral, tell the controller when to clock:

``RDY``
   Raised once a transfer of ``mtu`` bytes is armed with the asynchronous SPI API, lowered when
   it completes. The controller never clocks while it is low.
``IRQ``
   Active while the armed frame carries something to send, or a message was queued since.

The controller clocks a transaction when ``RDY`` is active and either ``IRQ`` is active or it
has a frame of its own. No transaction runs while both sides are idle.

.. mermaid::
   :caption: SPI transactions
   :alt: Sequence diagram: the peripheral arms a transfer and raises RDY; a message is queued on
         the peripheral and it raises IRQ; the controller sees IRQ, waits for RDY and clocks a
         transaction, after which the peripheral lowers RDY, processes the frame, arms the next
         transfer and raises RDY again; the controller clocks a second transaction carrying its
         acknowledgment, after which IRQ is lowered.

   ---
   config:
     sequence:
       useMaxWidth: false
   ---
   sequenceDiagram
     participant C as Controller
     participant P as Peripheral
     Note over P: arm transfer
     P-->>C: RDY high
     Note over P: message queued
     P-->>C: IRQ high
     Note over C: wait for RDY
     C->>P: transaction 1: a frame each way
     P-->>C: RDY low
     Note over P: deliver, arm next
     P-->>C: RDY high
     C->>P: transaction 2: ack
     P-->>C: IRQ low
     P-->>C: RDY low

A frame is built before the transaction that carries it, so an acknowledgment arrives one
transaction after the payload; the acknowledging side asks for that transaction with ``IRQ``, or
clocks it. The timeouts of the :ref:`link <rlink>` only come into play when
a transaction is lost or the peer is gone: a peripheral that never raises ``RDY`` again, or a
controller that never clocks again, ends the session on the other side.

Limitations
===========

* The peripheral role needs the asynchronous SPI API: the peripheral arms a transfer and raises
  ``RDY`` only then, so the controller never clocks an unarmed peripheral.
* The controller must keep chip select asserted for a whole transaction of ``mtu`` bytes. A
  transaction cut short, or a chip select pulse without clocks, delivers no frame to the
  peripheral and counts as one lost transaction.
