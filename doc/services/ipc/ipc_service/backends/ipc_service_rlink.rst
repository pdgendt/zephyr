.. _ipc_service_backend_rlink:

Reliable link backend
#####################

.. note::

   The reliable link backend is experimental: its wire protocol may still change.

The reliable link backend runs the IPC service between two processors that do not share memory,
on top of a :ref:`reliable link <rlink>`, over a UART or an SPI bus. It supports:

* Multiple endpoints, bound by name.
* Holding RX buffers.
* Sending from an interrupt context.
* Detection of a peer reboot, and of a peer that stops answering.

Overview
========

The backend adds the endpoints to the link: their addresses, their binding by name, and their
unbinding when the session of the link ends. The link below it delivers the messages in order and
without loss, and tells when a session starts and ends. An instance is a device, a devicetree child
node of the bus controller that connects to the peer: it defines its link on that bus, and from
there on uses the :ref:`reliable link API <rlink_api>` and nothing else of the link.

.. mermaid::
   :caption: Two processors connected by the reliable link backend
   :alt: Two processors with mirrored stacks, read from left to right: in processor A, endpoints
         x and y, drawn with dashed borders, then one block headed IPC service API in bold with
         reliable link backend below it, then the reliable link; a line labelled UART, SPI and
         so on to the reliable link of processor B, then its backend block, then its endpoints
         x and y.

   ---
   config:
     flowchart:
       useMaxWidth: false
   ---
   flowchart LR
     subgraph a["Processor A"]
       ax(Endpoint x)
       ay(Endpoint y)
       aipc["`**IPC service API**
       Reliable link backend`"]
       alink[[Reliable link]]
       ax --- aipc
       ay --- aipc
       aipc --- alink
     end
     subgraph b["Processor B"]
       blink[[Reliable link]]
       bipc["`**IPC service API**
       Reliable link backend`"]
       bx(Endpoint x)
       by(Endpoint y)
       blink --- bipc
       bipc --- bx
       bipc --- by
     end
     alink -- "UART, SPI, ..." --- blink

     classDef endpoint stroke-dasharray: 5 3
     classDef backend stroke-width: 3px
     class ax,ay,bx,by endpoint
     class aipc,bipc backend

Configuration
=============

The backend is configured using Kconfig and devicetree.

Kconfig
-------

:kconfig:option:`CONFIG_IPC_SERVICE_BACKEND_RLINK` is enabled by default when the devicetree has
an instance. It selects the reliable link, and enables the transport of each instance when the bus
of that transport is enabled. Its options apply to all instances:

:kconfig:option:`CONFIG_IPC_SERVICE_BACKEND_RLINK_INIT_PRIORITY` - the initialization priority of
the instances in the ``POST_KERNEL`` level, after the UART, SPI and GPIO drivers they use.

:kconfig:option:`CONFIG_IPC_SERVICE_BACKEND_RLINK_NUM_EP` - endpoints per instance.

:kconfig:option:`CONFIG_IPC_SERVICE_BACKEND_RLINK_EPT_NAME_MAX` - longest endpoint name. The
peer needs at least the same limit: it drops the bind of a longer name with a warning, and the
endpoint never binds.

The buffers, the timeouts and the work queue that calls the endpoint callbacks are those of the
:ref:`link <rlink>`.

Devicetree
----------

An instance is a child node of the bus controller connected to the peer, with one compatible per
transport:

* :dtcompatible:`zephyr,ipc-rlink-uart`, under a UART, over the
  :ref:`UART transport <rlink_uart>`. The peer runs the same.
* :dtcompatible:`zephyr,ipc-rlink-spi`, under an SPI controller, and
  :dtcompatible:`zephyr,ipc-rlink-spi-peripheral`, under an SPI controller in peripheral mode, over
  the :ref:`SPI transport <rlink_spi>`. The peer runs the other role.

.. code-block:: devicetree

   &uart1 {
      ipc0: ipc {
         compatible = "zephyr,ipc-rlink-uart";
      };
   };

The ``mtu``, ``retransmit-timeout-ms`` and ``no-crc`` properties of the node are the settings of
its :ref:`link <rlink>`, the same on both sides; the SPI nodes also have the ``rdy-gpios`` and
``irq-gpios`` lines of their transport.

The largest message, as returned by :c:func:`ipc_service_get_tx_buffer_size`, is the largest
message of the link: 20 bytes less than the frame size.

Behavior
========

* :c:func:`ipc_service_register_endpoint` returns at once. The :c:member:`ipc_service_cb.bound`
  callback follows once the peer registers an endpoint of the same name, in this session or a
  later one.
* :c:func:`ipc_service_send` copies the message into a frame and returns, from any context. It
  returns ``-ENOMEM`` when the transmit buffers are full: room comes with the peer's
  acknowledgment, which the :c:member:`ipc_service_cb.received` callback of an echo endpoint
  follows closely enough to send from. It returns ``-EBUSY`` for an endpoint not bound, and for
  a bound one whose session just ended.
* After the :c:member:`ipc_service_cb.unbound` callback of an endpoint, the functions that take
  it return ``-ENOENT`` until it is registered again, :c:func:`ipc_service_deregister_endpoint`
  included: there is nothing left to deregister.
* The callbacks run on the work queue of the link, one at a time: a callback that blocks stalls
  the deliveries of every instance sharing the queue. The data passed to the
  :c:member:`ipc_service_cb.received` callback is valid until the callback returns, or until
  the message is released when it was held with :c:func:`ipc_service_hold_rx_buffer`. A hold is
  of one message, by the endpoint it was sent to, from its callback or while another hold keeps
  the frame it arrived in. The release is of the message alone: it also succeeds through the
  endpoint registered again after an unbind. An endpoint releases the messages it holds before
  it is deregistered: :c:func:`ipc_service_release_rx_buffer` takes no endpoint that is not
  registered, and a message that stays held keeps receive room from the link.
* The :c:member:`ipc_service_cb.unbound` callback is called when the peer deregisters the
  endpoint, and for every bound endpoint when the session of the link ends: the peer rebooted,
  stopped answering or came back incompatible. It is the signal that the peer is gone. The
  endpoint is released before the callback is called: to bind again, the application registers
  it again, which it can do from the callback. An endpoint that was registered and not bound
  yet stays registered through the sessions.
* :c:func:`ipc_service_deregister_endpoint` waits for the callbacks that the instance is
  running to return, so that no callback of the endpoint runs once it has returned: it must not
  be called while holding what such a callback waits for. Called from a callback, it returns at
  once.

Initialization
==============

The instances are initialized at
:kconfig:option:`CONFIG_IPC_SERVICE_BACKEND_RLINK_INIT_PRIORITY` in the ``POST_KERNEL`` level,
after the links they run on, which come after the UART, SPI and GPIO drivers, and not at
:kconfig:option:`CONFIG_IPC_SERVICE_REG_BACKEND_PRIORITY` as the backends that need no bus.
Code that opens an instance or registers endpoints from an initialization function must run
after that priority, or in the ``APPLICATION`` level.

Limitations
===========

* Deregistering an endpoint from an interrupt is not recommended: it cannot wait, and a
  callback of the endpoint already running may still complete afterwards.
* No-copy sending is not supported: :c:func:`ipc_service_send_nocopy`,
  :c:func:`ipc_service_get_tx_buffer` and :c:func:`ipc_service_drop_tx_buffer` return
  ``-EIO``.
* An instance cannot be closed.
* A message must fit in one message of the link: fragmentation is not supported.
* The :c:member:`ipc_service_cb.error` callback is not called.

Detailed Protocol Specification
===============================

The backend sends each of its messages as one message of the link, which delivers them in order
within a session. What the link itself puts on the wire is specified with the
:ref:`link <rlink>`.

Message
-------

A message of the backend is a message of the link whose tag is the receiver's endpoint address,
1 to 254, or 0 for the control channel. The backend adds no header of its own.

A control message is an operation byte and the sender's endpoint address, followed for ``BIND``
(1) by the endpoint name without terminator and for ``BIND_ACK`` (2) by the address of the
endpoint it answers; ``UNBIND`` (3) and ``UNBIND_ACK`` (4) carry the address alone. Control
messages are messages like any other: the link acknowledges them and sends them again like the
rest, so none is lost while the session lasts.

Endpoints
---------

Endpoint addresses are local: each side numbers its registered endpoints from 1. Binding tells
the peer which address belongs to which name.

.. mermaid::
   :caption: Endpoint binding
   :alt: Sequence diagram: A registers endpoint "echo" at address 1 and sends BIND; B has no such
         endpoint yet. B registers "echo" at address 3 and sends BIND; A matches the name, stores
         address 3, calls bound() and replies BIND_ACK naming address 3; B stores address 1 and
         calls bound().
         Later B deregisters it and sends UNBIND; A calls unbound() and replies UNBIND_ACK,
         after which B may give address 3 to another endpoint.

   ---
   config:
     sequence:
       useMaxWidth: false
   ---
   sequenceDiagram
     participant A
     participant B
     Note over A: register "echo" as 1
     A->>B: BIND 1 "echo"
     Note over B: no match, ignored
     Note over B: register "echo" as 3
     B->>A: BIND 3 "echo"
     Note over A: 1 is bound to 3, bound()
     A->>B: BIND_ACK 1 to 3
     Note over B: 3 is bound to 1, bound()
     A->>B: data to 3
     B->>A: data to 1
     Note over B: deregister 3
     B->>A: UNBIND 3
     Note over A: unbound()
     A->>B: UNBIND_ACK 3
     Note over B: 3 is free again

After a session of the link starts, every registered endpoint is announced with ``BIND``, and the
first side to see a matching name replies. Those are the endpoints that were not bound in the
session before, and the ones registered again from their ``unbound()`` callback. A ``BIND_ACK``
names the endpoint it answers: one for an address that is not registered, answering a bind withdrawn
since, is ignored rather than taken by an endpoint registered later under the same name. A
``BIND_ACK`` always precedes data from the replying side, and data is only delivered to an endpoint
bound in the session the message was sent in, so a reused endpoint address never receives what the
peer sent to its previous occupant. ``UNBIND`` is also sent for an endpoint that was announced but
never bound. The peer answers ``UNBIND_ACK`` once it has unbound the endpoint and sends nothing more
to the address, which is only then given to another endpoint: until the acknowledgment, what still
arrives for the address is dropped.
