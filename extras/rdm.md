# RDM

The RDM API lives in `qindesign::teensydmx::rdm`. It provides controller
transactions, UID discovery, a root-device responder, and a bidirectional Teensy
UART transport. Include the headers for the components your application uses:

| Header | Purpose |
| --- | --- |
| `RDM.h` | UIDs, messages, packet codec, transport interface |
| `RDMPort.h` | Interrupt-driven UART transport and DMX reception |
| `RDMController.h` | Request queue, response handling, DMX scheduling |
| `RDMDiscovery.h` | Bounded UID range search |
| `RDMResponder.h` | Discovery responses, built-in PIDs, application handlers |

This implementation has software tests and cross-board build coverage. Physical
timing, electrical behavior, interoperability, and E1.20 compliance have not
been verified on hardware. It is not a certification claim. Optional RDM PID
families and RDMnet are outside the built-in responder's scope.

## Hardware and port ownership

Use a bidirectional RS-485 transceiver with its RX output connected to the
Teensy's RX pin and its TX input connected to the Teensy's TX pin. Provide the
normal DMX termination and biasing appropriate to your interface. A transmit-only
DMX adapter cannot receive RDM replies.

`TeensyPort::begin()` requires a direction callback. It receives `true` to drive
the bus and `false` to listen. If DE and active-low /RE are tied together, a high
GPIO selects transmit and a low GPIO selects receive. Interfaces with separate
enable signals should set both appropriately in this callback. The callback must
be short and interrupt-safe.

The port exclusively owns the UART. Do not start a `Sender`, another `Receiver`,
another RDM port, or ordinary `HardwareSerial` operations on that UART while it
is active. Use a different serial port for debug output. RDM controller and
responder roles are separate bus roles; do not attach a responder to the
controller's port.

One PIT timer is reserved by `begin()` and released by `end()`. Startup fails
if no timer is available. Both existing timer backends are supported. The UART
remains configured throughout transactions; direction changes do not restart it.

If UART transmit completion is lost, a one-second watchdog disables TX
interrupts and the transmitter, discards pending TX data, releases the driver,
and restores RX. The port remains unhealthy and ignores stale completions;
`Controller::poll()` reports `kTransportError`. Recover explicitly with
`port.end()` followed by `port.begin(directionCallback)` after handling the
fault. Timer failures use the same recovery path.

## Custom transports and receive snapshots

Custom `Transport` implementations must implement
`ReceiveResult receive(uint8_t *out, size_t capacity)`. This replaces the former
three-argument `receive()` and the separate `receiveStarted()`, `receiveStart()`
and `lastReceiveEnd()` virtual methods; existing custom transports and callers
of those methods must migrate. Controller and responder application APIs are
unchanged.

The result describes the same receive state as the bytes copied to `out`:

* `observedAt` is the time captured with that state, using the wrapping clock
  of `now()`. It is required on every receive, even without activity; zero is
  valid. Custom transports must capture it in the same atomic operation as
  the receive state, before consuming a packet.
* `size` is the complete packet length copied, or zero when none is available.
* `activity` covers completed or partial packets and undecodable bus activity.
  `error` reports UART errors, collisions and buffer overflow.
* `start` and `end` describe packet start and actual last-slot end, in the same
  wrapping microsecond clock as `now()`. Their validity flags distinguish
  unavailable timestamps from a valid timestamp equal to zero.
* Partial packets remain in progress, with no valid end timestamp. Raw errors
  may have neither timestamp. Completed packets require both timestamps for
  controller validation; missing timing produces `kInvalidResponse`.
* Insufficient output capacity discards a completed packet with `error` set
  and `size` zero. Reading consumes reported errors, but not partial activity.

`TeensyPort` latches complete-packet timestamps before publishing its mailbox.
It captures metadata and copies/consumes the packet in one atomic section, with
at most 257 packet bytes copied directly to the caller. Later receive activity
cannot change the returned metadata. Discovery collision/idle detection retains
the final byte's timestamp rather than substituting the later detection time.
Custom transports must provide the same coherent snapshot guarantee; wrapping
the old independent getters does not suffice. Collection expires only when
`observedAt` is strictly past the applicable inclusive deadline. If an ISR
completes a packet just after an incomplete snapshot at or before that deadline,
the next poll evaluates its actual packet timestamps. A separate current-time
read is used for processing-time bus guards, not to expire the older snapshot.
Atomic-section duration and
interrupt behavior still require measurement on the target hardware.

## Controller

See [RDMController](../examples/RDMController/RDMController.ino) for a complete
example that discovers devices and reads `DEVICE_INFO` while refreshing DMX.

```cpp
namespace rdm = ::qindesign::teensydmx::rdm;
rdm::TeensyPort port{Serial1};
// Replace example UIDs with your assigned manufacturer ID and unique device IDs.
rdm::Controller controller{port, rdm::UID(0x7ff0, 1)};

void completed(const rdm::Controller::Result &result, void *) {
  if (result.status == rdm::Controller::Status::kSuccess) {
    // Process result.data[0..result.dataLength).
  }
}

// After port.begin(directionCallback):
// controller.get(rdm::UID(0x7ff0, 2), rdm::pid::kDeviceInfo, 0, completed);
// Call controller.poll() frequently from loop().
```

`get()`, `set()`, and `discoveryCommand()` copy the request and return whether it
was accepted. A full queue or invalid argument returns `false` without invoking
the callback. Each accepted request gets one completion callback unless its
owning controller is destroyed before completion. The transport must outlive
the controller. Callback contexts must remain alive until completion or
`cancel(context)`.

Call `poll()` frequently; it never waits for wire transmission. All completion
callbacks run in the foreground. A result reference is valid only during its
callback. Callbacks may enqueue requests; recursive `poll()` calls are ignored.
Use `cancel(context)` to cancel both queued and active requests for a particular
context. Cancellation lets a packet already on the wire finish and reserves the
remaining response window before another packet can start.

Explicit `GET:QUEUED_MESSAGE` calls must target root subdevice 0 and supply
exactly one selector byte: `kGetLastMessage` (1), `kAdvisory` (2), `kWarning` (3),
or `kError` (4). These are this implementation's supported queue selectors,
following E1.20-2006 section 10.3.1 and Table 10-1. `kNone`, unsupported selector
values, missing/extra data, and non-root queue reads return `false` immediately.
Rejected requests consume no queue capacity, send no packet, and invoke no
completion callback. Caller-supplied fields are never silently corrected;
other GET PIDs retain their generic parameter handling.

Responses are checked for checksum, lengths, addresses, transaction number,
command class, subdevice, PID, and response type. Ordinary GET timeouts permit
two retries before failing. SET requests are never automatically retried because
a lost acknowledgment does not establish whether the operation took effect. Broadcast
SET requests, including manufacturer broadcasts and all-subdevice SETs, finish
without expecting a reply. Broadcast GETs are rejected.

`ACK_TIMER` schedules a subsequent `QUEUED_MESSAGE` GET with `STATUS_ADVISORY`,
addressed to the root device even for a deferred subdevice operation. Queued
replies retain wire address and transaction checks, but may carry a different
PID, response command class, or subdevice. Only an entry matching all three
fields of the original operation completes it. Valid unrelated entries are
consumed and passed to an optional queued-message callback; their data and NACK
reasons do not enter the active result. The controller then fetches the next
entry with a new transaction number.

Register the callback with `setQueuedMessageCallback(callback, context)`. Its
signature is `void(const rdm::Message &, bool queuedReplay, void *context)`.
It runs only in foreground `poll()`, once for each consumed meaningful entry,
and receives the complete decoded header and parameter data. This includes
unrelated GET/SET replies, nonempty status records, NACKs, timers, and overflow
fragments. Inspect the response type before interpreting parameter data;
notifications are individual messages rather than aggregated overflow results.
Status ACKs with no parameter data are suppressed. A zero-length SET ACK is
still meaningful and is delivered. Malformed status envelopes/record lengths
and invalid wire replies are not delivered.

The message reference is valid only during the callback; copy it to retain it.
`queuedReplay` identifies automatic `GET_LAST_MESSAGE` recovery, whose cached
data may be stale. Delivery is per received entry, with no deduplication across
separate queue reads. Explicit application queue reads and the active
operation's matching reply go only to their completion callback.

The callback may enqueue requests, cancel requests, or replace/clear itself.
Cancellation invokes the affected completion callbacks synchronously; if the
active operation is cancelled, no further continuation is scheduled for it.
Recursive `poll()` calls are ignored. Replacement applies to subsequent
notifications. Configure the callback from foreground code and keep it short.
Passing `nullptr` clears it; with no callback, unrelated entries are discarded.
The callback does not initiate background queue polling. Polling remains
subject to the shared continuation and time limits, including after callbacks.
See the [controller example](../examples/RDMController/RDMController.ino) for a
notification handler.

As specified in [E1.20 section 10.3.1](https://tsp.esta.org/tsp/documents/docs/E1-20RDM_2006.pdf#page=56),
an empty queue returns `STATUS_MESSAGES`, possibly with no parameter data.
A status reply does not complete a different
deferred operation. The controller continues polling, waiting 100ms between
reads when no further entries are advertised, or at least 3ms when entries
remain. An explicit application `GET:QUEUED_MESSAGE` returns the received entry
directly, including replies for other subdevices.

If a queue reply is lost, corrupt, or malformed, the controller makes up to two
recovery reads using `STATUS_GET_LAST_MESSAGE`, with root addressing and new
transaction numbers. It never retries an advancing queue read as an ordinary
GET. Each new advancing read has its own recovery allowance, shared with the
transaction's total continuation and time limits. Recovery never resends the
original deferred SET. Ordinary non-queue GET retry behavior is unchanged.

E1.20's replay response cannot establish whether the preceding advancing
request reached the device. A valid cached reply might therefore belong to an
older operation, even when its PID, command class and subdevice match. Accepted
replay data sets `Result::queuedReplay`. A completion that would otherwise be
`kSuccess` or `kNack` instead reports `kUncertainResponse`; the decoded response,
aggregated data and NACK reason remain available. Read back device state or
apply application-specific verification before treating it as confirmation.
An intentional application `STATUS_GET_LAST_MESSAGE` read is a snapshot request
and does not set this flag unless automatic recovery was needed.

Explicit advancing queue reads retain their original ADVISORY, WARNING or
ERROR selector through `ACK_TIMER` continuations. A timer returned by
`GET_LAST_MESSAGE` may itself be an old cached timer; it cannot authorize an
advancing read. Continuing that combination is unsupported for both intentional
snapshots and automatic recovery: the request ends with `kInvalidResponse`,
without broadening the selector, advancing the queue, or resending a deferred
SET. A related decoded timer remains in `Result::response`. An unrelated
replayed timer is delivered to the queued-message callback if registered,
then the active request fails without copying that timer into its result.
Ordinary deferred GET/SET requests still use bounded ADVISORY polling.

An empty status ACK during recovery can be a cached empty reply or indicate
an unavailable cache; the wire response cannot distinguish them. An explicit
queue read exposes the decoded empty message with `queuedReplay` and
`kUncertainResponse`, without claiming cache availability or freshness.
A deferred operation resumes bounded advancing reads after 100ms because an
empty status reply cannot confirm the original operation. Intentional, timely
snapshot reads retain their normal snapshot semantics. Unrelated replay entries
use the queued-message callback with `queuedReplay` set (or are discarded if
none is registered). Polling continues without marking the active result as replayed. A cached matching
reply is returned as uncertain rather than repeatedly advancing the queue in
search of a supposedly fresher copy. Repeated recovery failures return
`kTimeout` for silence or `kInvalidResponse` for invalid replies.

`ACK_OVERFLOW` accumulates ordinary and deferred GET response fragments.
Continuation requests preserve the original PID, subdevice and parameter data;
wire correlation checks each fragment's identity before appending it. An
`ACK_TIMER` during an existing overflow sequence is rejected because switching
PIDs could restart the transfer. Explicit `GET:QUEUED_MESSAGE` overflow replies
are unsupported: the controller lacks the original PID's request parameters.
Recovered queued overflow fragments are also unsupported because they may
belong to an older transfer. Both cases return `kInvalidResponse` before adding
fragment data or fetching another queue entry. Use the original GET API to
retrieve multi-packet data. These continuation rules follow
[E1.20 section 6.3.2](https://tsp.esta.org/tsp/documents/docs/E1-20RDM_2006.pdf#page=36);
the replay selector is described in sections 10.3.1 and 10.3.2.

NACK reasons are returned separately. Aggregation is bounded by the response
buffer, follow-ups are limited to 64 across timers, queue reads, and overflow
fragments, and one logical transaction is limited to 30 seconds. Exhausting queue
polling or the transaction time budget returns `kTimeout`.

Expiration of the logical time budget reports `kTimeout` even while TX is still
in flight. It does not free the physical bus: outstanding normal exchanges
retain the 35ms response window plus the 3ms guard from actual request end.
Discovery uses its 5.8ms window and broadcasts use the 2.8ms no-reply wait,
each followed by the guard. Cancellation uses the same reservation rules.
When TX has not finished, the reservation is established after its actual end
timestamp becomes available. Requests between exchanges retain only the normal
guard; background DMX in flight is drained without adding a response window.
Longer existing reservations are preserved.

Malformed responses still fail validation; a fresh valid NACK for the operation
or the queue read returns `kNack`. Cancellation stops pending queue reads without
reissuing the original GET or SET.

The controller accepts response starts within 2.8ms of the request end, with
100us additional detection allowance before declaring silence. Normal packet
completion is bounded at 35ms, allowing maximum-length packets with inter-slot
gaps. Discovery collection is bounded at 5.8ms from request end. A complete
discovery packet ending exactly at that boundary is accepted; one ending later
returns `kInvalidResponse`. A timely packet remains valid when foreground
polling runs after the deadline. These decisions use the receive snapshot's
packet timestamps and rollover-safe elapsed arithmetic. Invalid discovery
encoding or raw receive errors still report `kCollision`.

The 5.8ms collection boundary is the controller's policy, based on the discovery
reservation in E1.20-2006 Table 3-2; that table specifies a minimum time before
the next controller packet, rather than a separate normative receive cutoff.
Subsequent controller packets have a conservative 3ms guard interval. Every
transmitted discovery-branch
request also reserves the bus until at least 5.8ms after its final stop bit,
even if a UID or collision is reported earlier. Both DMX and RDM honor the later
of that reservation and the existing guard. Cancellation preserves outstanding
response reservations. These are implementation limits; hardware
validation against the intended E1.20 revision is still required.

The bus guard applies to both DMX and RDM, independently of deferred-request
eligibility. Completed responses reserve 3ms from the transport's actual
receive-end timestamp before callbacks or continuations run. For continuations,
delayed foreground polling does not restart that reservation. Completion and
cancellation retain their additional guard from foreground processing time.
Timeouts reserve 3ms from the
collection decision; invalid or incomplete activity retains the full response
window even after receive flags are cleared. Raw errors without a packet-end
timestamp reserve from their detection time. Longer existing reservations,
including discovery and cancellation guards, are preserved across clock
rollover. Background DMX remains eligible once the bus guard expires during a
long `ACK_TIMER` delay, with the existing RDM fairness rule.

For reference, [E1.20-2006 Table 3-2](https://tsp.esta.org/tsp/documents/docs/E1-20RDM_2006.pdf#page=19)
measures controller spacing from packet end to the next packet start. Its
post-response minimum is 176us and its missing-response minimum is 3ms from
the request end. This implementation's 3ms post-response and post-timeout
guards are intentionally conservative; they are not an assertion that the
standard requires 3ms after every response.

`setDMX()` copies a frame, including its zero start code, into a separate buffer.
The scheduler gives overdue DMX priority between RDM transactions and during
ACK_TIMER delays. It never interrupts an RDM exchange. The refresh period is a
target, not a guarantee when responders use the bus or the application calls
`poll()` infrequently. After each DMX frame, a ready RDM request gets a turn even
if DMX is already overdue, so a full universe cannot starve RDM. Pass size zero
to disable background DMX.

## Discovery

`Discovery::start()` takes a caller-owned UID array, device and completion
callbacks, and an optional probe budget. The UID array must outlive discovery.
Call both `controller.poll()` and `discovery.poll()` in the main loop.

Discovery sends broadcast unmute three times, searches UID ranges, splits
collisions, and confirms mute before recording a device. A successfully muted
range is searched again so that devices behind proxies can be revealed.
Silence and failed mute operations have bounded retries. Devices which reply
outside a range, acknowledge mute but continue replying, or produce an
unsplittable collision cannot trap the search in an infinite loop.

The completion status distinguishes a complete search, cancellation, insufficient
device storage, and an incomplete search. The default budget is 4096 commands
and the range stack has 49 entries. A difficult or broken network may require a
larger command budget. An incomplete result must not be presented as an exhaustive
device list. `cancel()` leaves already discovered devices in the caller's array;
it does not automatically unmute the bus.

## Responder

See [RDMResponder](../examples/RDMResponder/RDMResponder.ino). Configure a
`Responder::DeviceInfo`, register custom handlers, call `responder.begin()`, and
attach `Responder::processPacket` to the port before calling `port.begin()`.
The responder must outlive its attachment; detach with
`port.setRequestHandler(nullptr, nullptr)` before destroying it.

Built-in root-device functionality includes:

* UID-range discovery and mute/unmute state.
* `DEVICE_INFO`, `SUPPORTED_PARAMETERS`, and empty `STATUS_MESSAGES`.
* Manufacturer, model, software-version, and device labels.
* `DEVICE_LABEL` GET/SET and `IDENTIFY_DEVICE` GET/SET.
* `DMX_START_ADDRESS` GET/SET when the device has a nonzero footprint.
* Address, parameter-length, command-class, and subdevice validation with NACKs.

This responder represents one root device, one personality, and no subdevices,
sensors, or proxies. Its device information reports that scope. Additional
device-specific behavior belongs in registered PID handlers. A UID must be
stable and unique; the application supplies it. Settings are held in RAM;
persistence is the application's responsibility.

Built-in requests are handled with bounded work in the UART interrupt so that
response timing does not depend on main-loop latency. Application PID handlers
run only from `responder.poll()`. An initial custom request is stored and replied
to with `ACK_TIMER`; its result is returned through `QUEUED_MESSAGE`. There is one
deferred-operation slot. Competing requests receive `NR_BUFFER_FULL` instead of
overwriting pending work. Broadcast custom SETs execute in `poll()` and leave no
queued reply. The latest queued reply is cached for `STATUS_GET_LAST_MESSAGE`
recovery. Call `poll()` even when no application changes are expected.

Custom handlers fill response type, parameter-data length, and parameter data.
Request-correlating header fields are restored by the library. Use
`Responder::nack()` for failures. `ACK_OVERFLOW` handlers must maintain their own
fragment cursor across repeated GETs. The library manages ACK_TIMER; a handler
returns a final ACK, NACK, or overflow fragment. The API limits each message to 231 data
bytes and supports eight registered custom PIDs. Built-in PIDs cannot be replaced.
PID-specific metadata, such as `PARAMETER_DESCRIPTION`, may be registered by the
application when needed.

Configuration-change callbacks also run from `poll()`. `startAddress()` and
`identifying()` expose the current values. All foreground APIs should be called
from one execution context; they are not general-purpose multithreaded APIs.

`port.readDMX()` retrieves a complete ordinary DMX frame, or a selected channel
range, on the same responder port. Channel zero is the start code. A frame is
completed at the following BREAK or after a one-second idle. There is one DMX
mailbox; unread frames are preserved while subsequent frames are discarded.
When buffers are reduced, only the configured number of slots is retained.

## Memory and Teensy LC

Limits can be changed with global build flags. Use identical definitions in all
translation units, including the library and the application:

| Macro | Default | Meaning |
| --- | --- | --- |
| `TEENSYDMX_RDM_QUEUE_SIZE` | 4 | Waiting requests, excluding the active request |
| `TEENSYDMX_RDM_RESPONSE_SIZE` | 1024 | Aggregated response parameter data |
| `TEENSYDMX_RDM_DMX_SIZE` | 513 | Controller DMX storage and responder DMX mailbox |

These buffers have fixed capacity. The existing Receiver and timer internals
still allocate their hardware helper objects at startup.

The complete controller/discovery example is too large for comfortable operation
on Teensy LC's 8KB RAM. The separate
[RDMControllerLC](../examples/RDMControllerLC/RDMControllerLC.ino) example uses
one queued request, a 64-byte result buffer, and 25-slot DMX buffers. It addresses
a known UID and does not instantiate discovery. Larger responses report
`kBufferFull`. Inspect static RAM, stack, and heap use before extending an LC
application; a successful link alone does not establish sufficient runtime RAM.

## Validation

Build the library for all configured boards with `pio run`. Example environments
also link the public controller and responder APIs:

```text
pio run -e rdm_controller_teensy41 -e rdm_responder_teensy41
pio run -e rdm_controller_teensylc
```

Run host tests with a C++14 compiler:

```powershell
./tests/run-rdm-tests.ps1 -Compiler /path/to/g++.exe
```

The tests include known discovery bytes, codec corruption, maximum lengths,
response matching, GET retries, SET behavior, broadcasts, NACKs, queued SET
results, overflow aggregation, queue pressure, cancellation, timer rollover,
DMX scheduling, collision discovery, port state transitions, and responder
turnaround. Regression tests cover missing transmit completion, stale completion
callbacks, restart after a fault, and discovery reservations with early replies,
collisions, silence, cancellation, delayed polling, and clock rollover. Tests
also cover overall deadline expiry across TX/response/delay states,
normal and discovery timing validation, absent timestamps, and receive activity
injected at snapshot boundaries. UART and timer stubs exercise the port logic
but do not emulate register behavior, interrupt latency, or analog collisions.

Before deploying, measure BREAK/MAB and driver turnaround with a scope or logic
analyzer. Exercise discovery with several real fixtures and an RDM splitter,
run responder interoperability tests, and repeat timing checks on each supported
UART family under application interrupt load.

Protocol references: [ESTA published standards](https://tsp.esta.org/freestandards),
[ESTA's original E1.20 timing tables](https://tsp.esta.org/tsp/documents/docs/E1-20RDM_2006.pdf),
and [Open Lighting discovery notes](https://wiki.openlighting.org/index.php/RDM_Discovery).
Use the intended current E1.20 edition as the authority for compliance decisions.
