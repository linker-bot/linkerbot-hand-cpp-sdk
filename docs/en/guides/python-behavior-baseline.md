# Python behavior baseline

[中文](../../zh/guides/python-behavior-baseline.md) · [Documentation index](../README.md)

The reference source is `linkerbot-hand-python-sdk` commit
`3a63e723b9a0046e9a60a58339b9f064ef5b70fd` (source version 2.0.0).
The versioned sections below record earlier migration stages. For the current
shared C++/Python scheduler, identity checks on reopen and RS485 timeout rules,
see the [usage guide](usage.md). The default `kAuto` policy now resolves to
`kPython`; references to explicit opt-in below apply to the named older releases.
The 0.3.12 scheduling update has limited hardware evidence documented in the
[release notes](../../../RELEASE_NOTES.md#0312); earlier batches retain their original validation scope.

Current O30 uses V25 only (CAN FD or Classic CAN). The explicitly selected
V25 and mounted-layout descriptions below are historical notes for the named releases.
See [current O30 capabilities](../reference/model-capabilities.md#o30).

## Tactile-stage angle scheduling (0.3.12)

This update builds on v0.3.11 and the pinned Python actor/transaction-runner behavior.
Only explicit `RuntimeBehavior::kPython` enables the new stage scheduler. Existing
public C++ APIs, enum values and Native defaults remain available. The minimum and
paired transport remain v0.3.4. Rebuild the SDK and downstream consumers with matching
headers and libraries. This is a behavior comparison, not complete cross-language equivalence.

### Protocol boundaries

| Model / protocol | Eligible boundary | Must remain uninterrupted |
| --- | --- | --- |
| L6 / O6 Classic | After a complete finger response, before the next finger request; four boundaries per acquisition | All rows of the current finger, including duplicate/conflict validation |
| L20Lite / L20 Classic | The same complete-finger boundary; Python reads fingers sequentially and publishes only the complete hand | Current finger assembly and each multi-frame angle batch; Native retains its existing request pattern |
| O30 HOP 0.0.4, explicit `O30Layout::kPythonV25` | After a complete sensor-selection echo, metadata read or sensor-data range, when a subsequent tactile stage exists | Every reply fragment covering the current HOP request; no insertion before the first request or after the final stage |
| L30 | No new yield boundary: the pinned Python tactile transaction does not enable yielding | Existing tactile operation |
| L6 HOP / O30 Mounted V36 | Not supported by the explicit Python policy; existing validation rejects these combinations | No new scheduling contract |

An idle gap between frames is not a safe boundary. Missing rows, conflicting payloads
and incomplete HOP ranges cannot trigger angle insertion or publish a partial hand.
Classic L6/L20Lite/L20 require 12 rows of 6 values per finger; O6 requires 10 rows of 4.

### Feedback, ordering and bounds

| Angle polling policy | Behavior at an eligible boundary |
| --- | --- |
| `kQueryOnly` | Serve due queries; command feedback does not postpone the query deadline |
| `kCommandFeedbackOnly` | Use verified actual-state command feedback; do not create a poll query or resend a target to obtain feedback |
| `kAdaptive` | Reuse sufficiently fresh actual-state command feedback, otherwise serve the due query |

Explicit angle getters remain active demand under every polling policy. Only feedback
declared to contain measured state can satisfy polling; target echoes and successful
physical sends are not measurements. O30 V25 declares its complete angle write response
as actual state; the Mounted V36 declaration is unchanged.

Each eligible boundary permits at most **four logical angle transactions**, including
ordinary failed attempts. A multi-frame angle batch counts once and remains atomic.
New arrivals and target replacement do not reset the count; the next boundary does.
Pending commands retain the existing latest-target replacement and receipt semantics.

An eligible command may run first when its actual-state feedback can satisfy pending
or due polling demand under the selected policy. Otherwise, simultaneously ready
commands and queries alternate, retaining the preference across boundaries. Queries
join the existing ReadCoordinator and coalesce with active readers. Removing poll-only
demand does not cancel those readers. A boundary may wait for an already-queued command
due within the next stage's estimate; its wait horizon does not grow with new arrivals.

The next-stage estimates are L6 11 ms, O6 2.4 ms, L20Lite/L20 4 ms and O30 3 ms.
For a finite recovery execution deadline, insertion requires strictly more remaining
time than that estimate; equality or insufficient time continues tactile work. The
deadline is never restarted. Ordinary getter caller waits remain independent of the
shared operation; each protocol stage retains its response window starting after
physical dispatch. Estimates are admission checks, not worst-case timing guarantees.

The four-transaction bound lets tactile work progress during continuous angle demand.
The existing execution gate continues to arbitrate between complete operations so
other reads and commands can progress. Stage work borrows the current device's logical
execution lease, without recursively acquiring it. All sends use the existing Session
writer; no additional send queue or physical writer is added. Waiting for replies does
not hold the physical send lock. This does not establish a hard real-time latency bound.

### Failure, lifecycle and device isolation

An inner angle protocol error or response timeout completes that inner task with its
own failure; tactile work can continue while the connection remains valid, matching
the Python reference. A transport error, closure or invalid connection generation
stops later stages and fails the outer operation. A failed acquisition never replaces
the previous complete tactile evidence with partial data; closed/faulted retained
snapshots still follow the existing unavailable-metadata contract.

Missing or malformed optional command feedback does not rewrite a real physical
`Dispatched` result as an unsent command. Logical success/latency accounting remains
separate from dispatch and does not count an unsuccessful inner task as successful.
Caller wait timeouts do not cancel shared work or duplicate completion statistics.

Stopping polling removes poll intent while preserving coalesced active readers.
Replacing a plan fences old-plan counters without discarding a successful underlying
sample. Close stops later stage admission and releases waiters while retaining the
real result of an already-claimed physical batch. Recovery/reopen invalidates old work,
does not replay motion targets, and resumes scheduling only after initialization.

Devices passed the same Session retain separate scheduling, cancellation, reply routes,
caches and statistics. Closing one HandDevice does not close an externally supplied
Session or cancel a peer's work. Physical Session recovery remains channel-wide and
must follow the existing shared-generation contract; it is not promised to be invisible
to peers. Separate SocketCAN interfaces are not automatically combined into one Session.
Classic protocols without transaction identifiers retain same-opcode late-reply ambiguity.

Offline coverage in [the scheduling regressions](../../../tests/hand/device/test_python_tactile_scheduling.cpp)
exercises the applicable models, all policies, incomplete stages, insertion bounds,
continuous demand, nested failures, timeouts, stop/replace, close/reopen, recovery,
shared-Session isolation and Native controls. Recorded validation and hardware coverage
are described in the [release notes](../../../RELEASE_NOTES.md#0312).

## Added native capabilities

- L6 unified position Kp/Kd, torque Kd, torque output and limit compensation.
  New L6 control setters and the added configuration getters reject malformed matching vector lengths. Existing native Manager defaults remain unchanged. Configuration replies retain returned bytes, including previous values and
  out-of-range evidence. Kp writes accept 0..200. Other added vectors accept
  six integer bytes. Torque output uses FIFO, including zero-valued transitions
  to position mode; it is never a latest target. Its default total budget is
  300 ms, with a 20 ms endpoint-local pre-send guard and a 20 ms post-dispatch guard, or 150 ms when
  any joint value is zero. These are timing assumptions inherited from Python,
  not new hardware measurements. An ACK can complete before the post-send guard ends; subsequent endpoint transactions wait. The guard is retained after a failed ACK and does not reserve the channel transmitter. Existing admission budgets still apply to subsequent commands.
- `save_parameters_confirmed(timeout=200ms)` for Classic L6/O6. It writes eight
  CF bytes and requires exactly `CF 01`. Missing ACKs time out; malformed ACKs
  fail with ProtocolError. `save_parameters()` keeps its previous wire and
  dispatch-only behavior. L6 HOP remains a separate protocol.
- L30 `calibrate(timeout=300ms)` disables, unlocks with the protocol password,
  then requests calibration. Each step requires a successful ACK; no later
  step is sent after failure. It does not re-enable the hand. The timeout is a
  total budget; Python's per-stage windows are not silently substituted.
- `O30Layout::kPythonV25` explicitly selects the Python whole-hand layout.
  Twenty public values map into one 25-byte object. Reads and writes require
  full response coverage. Torque limits and motion time are available through
  this layout; they are not advertised on the default mounted V36 path.
  Configuration ACKs are not published as configuration readback. Independent
  queries populate those caches. Angle ACKs publish actual state, not targets.

`submit_operation(operation, timeout)` admits supported operations asynchronously through the same FIFO, including ACK-gated enable/disable and dispatch-only clear-faults. Identity reads are rejected before admission; use `get_device_info()`. This entry point lets a future binding avoid a separate Python executor while legacy operation methods keep their synchronous behavior.

The new acknowledged operations share the existing per-device command executor
and the existing Session send path. No Python send queue or second native
physical transmitter is introduced. Native O30 Managers keep their existing
mounted layout; do not mix those layouts on one device.

## Explicit configuration

Set `HandDeviceConfig::o30_layout = O30Layout::kPythonV25` only for endpoints
using that layout. There is no inference from values or a successful short ACK.
Set `empty_polling_plan_disables = true` when an empty explicit polling plan
must disable polling. The existing no-argument `start_polling()` still requests
angles. Discovery runtime configuration carries both options.

Existing enum values, method signatures and native defaults remain available.
New struct members and variant alternatives require rebuilding the SDK and all
consumers; this release does not promise binary compatibility with old headers.
The minimum transport dependency remains v0.3.4 in the 0.3 minor line.

## Verification boundary

Offline checks exercise production codecs and FakeTransport, including returned
configuration bytes, rejection before I/O, explicit persistence ACKs, calibration
failure boundaries, V25 mapping and full-object ACK requirements. Existing
async vectors continue to document differences; passing them does not establish
cross-language equivalence for every operation or model.

Still required before replacing the accepted Python implementation:

- A pinned business configuration and same-input cross-language acceptance
  corpus for every deployed model, unit/range boundary and fault response.
- Deployed-configuration acceptance for the opt-in transaction policy below,
  plus automatic reconnect parity and the remaining deployment-specific behavior corpus. Native defaults remain
  separate from the Python policy; passing offline cases is not complete parity.
- A Python binding proving receipt retention on allocation/wrapping failure,
  GIL/callback/destructor/interpreter-exit safety, exception conversion and
  wall-clock timestamp conversion. Native steady timestamps are not Unix time.
- Multi-device hand/arm integration demonstrating one shared channel Runtime
  and independent device lifecycles. The current change does not integrate SDKs.
- Hardware acceptance on the deployed OS, adapter/driver, CAN backend, firmware
  and channel topology. The initial capability batches did not add hardware acceptance
  for persistence, calibration or torque-mode transitions; the 0.3.12 scheduling
  checks above do not establish those behaviors.

V25 requires an explicit side. Default request IDs are right `0x001` and left `0x002`, matching Python; `address` explicitly overrides them. The native mounted default is unchanged.

Classic protocol constructors explicitly select classic CAN, including when their Session uses an FD-capable adapter. Offline wire vectors resolve flags using the FD-backend default; mixed-device hardware acceptance remains pending.

## First compatibility patch (0.3.5)

`refresh_device_info(timeout)` reads and validates identity in the current generation without cancelling commands or restarting polling. Timeout and protocol errors leave admission unchanged. Identity mismatch or transport loss faults this facade, cancels outstanding work and invalidates its readable cache. The earlier `verify_identity()` and `get_device_info()` lifecycle semantics remain unchanged. Capability observations remain attached to their current generation.

`get_cached_snapshot()` is a zero-I/O cache read available before open, during recovery/fault/close and after close. Supported initial vector samples have their declared length and `valid=false`; zero-filled raw storage is unavailable data, not a measurement. Unsupported channels remain absent; descriptor-dependent tactile payloads are not synthesized. On generation loss, successfully retained raw evidence remains with unavailable metadata, joint projections are cleared and identity is omitted because native `DeviceIdentity` has no validity metadata. A transition attempts to retain the latest native cache; capture failure cannot prevent shutdown, so earlier retained evidence may remain. Failed initialization never exposes a partial candidate baseline.

The new cache uses local successful-open/recovery generations and a monotonic cache revision. These are independent of the retained native-generation policy of `get_snapshot()` and health. Bindings must not mix the two policies without explicit mapping. Physical Session/transport loss or a changed physical generation invalidates the retained cache until this device successfully initializes again. Legacy facade readiness/health policies remain separate. Repeated reads do not advance the revision without a visible change. Existing `get_snapshot()` still requires Ready. Feedback-filtered waiting and full per-channel Python sequence parity remain outside this patch.

Unified polling accepts measured speeds on L20Lite/L20/L30/O30 and voltages on O30. V25 torque-limit and motion-time freshness is 100 ms and 300 ms; equality at the threshold is still fresh. Mounted V36 defaults are unchanged. These capabilities use the existing native polling and Session transmitter; no Python send scheduler is introduced. Hand 0.3.5 retains the explicit transport 0.3.4 minimum independently of the hand patch number.

## Second compatibility patch (0.3.6)

Set `runtime_behavior = RuntimeBehavior::kPython` explicitly. This policy supports Classic L6, O6, L20Lite, L20, L30 and `O30Layout::kPythonV25`. Other native protocol selections keep their default policy; an incompatible explicit combination is rejected before transport construction. Discovery carries the same runtime fields. There is no Python binding or hand/arm integration in this patch.

Each device coordinates equivalent active reads, identity refreshes and polls. `read_waiter_capacity` defaults to 256 active callers; polls do not consume this capacity. Each active read keeps its own absolute caller deadline. Leaving a wait does not cancel a shared transaction. Unclaimed work with no remaining reader or poll demand is discarded; polling demand survives its internal wait timeout until the poll is cancelled. A caller arriving after publication needs a subsequent sample. Closing or recovering invalidates old waiters and prevents their results from serving a new generation. This is a device intent coordinator; the existing Session owns physical sending. Pending latest setters remain replaceable while another read owns the transaction lane. Results and errors published after an individual caller deadline remain timeouts for that caller, including when publication delays its wakeup. Admission and receipt retention are serialized with close. Already claimed physical batches, including reads, drain without truncation for both ACK policies; required-ACK commands still fail closed. Reopen and recovery resume the endpoint after draining. Retained closed profile runtimes cannot cancel the new device generation.

In this policy, setter admission does not start a response timer. Required response windows start at the physical batch receipt, and chained operations have separate stage windows. `response_timeout = std::nullopt` uses ordinary protocol windows; an explicit positive value overrides them. Identity uses `identity_timeout` independently, matching the Python initializer and refresh path. Its native default remains 1000 ms; explicitly use 200 ms to match the pinned Python default. Neither setting changes getter caller waits. Legacy Manager wait deadlines do not shorten the selected response-window policy. Classic identity sends C0/C1/C2/C4 in one batch with 5 ms gaps and one response window. Matching malformed responses fail with `ProtocolError`; unrelated frames remain unmatched. A sent request exhausting its required response window raises `ResponseTimeoutError`, a `TimeoutError` subtype. Failure retains successful cache evidence and fences late replies for the protocol guard. An early reply or error cannot precede the physical delivery decision. Native absolute timeout behavior remains the default.

Close rejects unclaimed work with `ClosedError`. A claimed dispatch-only batch may finish `Dispatched` after close starts, according to its actual physical receipt. Failed physical delivery remains failure. A command requiring an ACK fails closed when its generation ends; delivery alone cannot acknowledge it. Handle receipts remain available and old commands are never replayed. A C++ handle wait timeout still returns `false`; a future Python binding must translate that result to Python's `TimeoutError`.

`recover_for(timeout)` separates a caller's wait from the shared recovery execution. Concurrent callers join the running cycle. Preparation must drain within the first caller's preparation budget and `shutdown_timeout`; failed preparation cannot later reconnect. Once recovery starts, a caller timeout does not cancel it. `recovery_timeout` defaults to 5 s; `recovery_attempts` remains the existing explicit setting (native default 1, set 3 to match Python's default retry count). `recovery_quiet` defaults to 200 ms. Only response-window loss permits another initialization attempt. Quiet time is at least the failed stage's response window and late guard, and endpoint traffic restarts it without extending the total execution deadline. Initialization retries reuse the recovered transport. Identity, protocol, transport and total-budget failures stop the cycle. A subsequent explicit recovery can restore Ready from Faulted after identity and baseline verification; polling is restored only after initialization. No targets or discrete commands are replayed.

Configure capacity, command rate, protocol layout and timeout overrides from the accepted business configuration rather than inferring them from this policy name. Automatic reconnect, adaptive feedback equivalence, per-channel sequence mapping, Python allocation/GIL/exit behavior and deployed hardware acceptance remain separate work. The source pin above is a comparison reference, not evidence that the deployed Python build used that exact commit.

For example, these explicit runtime fields match the pinned reference defaults;
confirm the deployed business configuration before using them:

```cpp
using namespace linkerbot::hand;
using namespace std::chrono_literals;
HandRuntimeConfig runtime;
runtime.runtime_behavior = RuntimeBehavior::kPython;
runtime.command_rate_hz = 250.0;
runtime.discrete_queue_capacity = 16;
runtime.read_waiter_capacity = 256;
runtime.identity_timeout = 200ms;
runtime.response_timeout = std::nullopt;
runtime.shutdown_timeout = 2s;
runtime.recovery_attempts = 3;
runtime.recovery_timeout = 5s;
runtime.recovery_quiet = 200ms;
```


## Third compatibility patch (0.3.7)

The following additions apply to the explicit Python runtime policy; native defaults remain unchanged.

- Complete telemetry publications advance their own channel sequence even when no caller reads a snapshot. A coherent publication view supplies sample sequence, generation, receive time and response/report/command delivery metadata. Global snapshot revisions also include identity and observed capability changes. Repeated cache reads do not create acquisitions.
- `DeviceIdentity::meta` carries its own identity-read sequence and monotonic collection metadata. A successful `refresh_device_info()` advances identity without advancing telemetry channels. Retained caches preserve identity evidence with unavailable metadata after generation loss. This does not add the remaining Python raw/version detail fields.
- `wait_for_cached_snapshot(previous, timeout, wake_on_command_feedback = true)` reads retained state and performs no device I/O. Filtering suppresses command-only wakeups, not cache retention. A non-command update returns its coherent revision, including command data that preceded that revision. Timeout returns the current cache; close or recovery releases old-generation waiters. The original wait signature remains unambiguous; native wait behavior is retained.
- Matching Classic tactile rows validate length and compact/nibble row indices before assembly. Conflicting repeats fail the transaction without replacing the previous complete sample. Complete identical duplicates do not fabricate a new acquisition. Unrelated routes/types/opcodes stay unmatched.
- Force aggregation replaces all fields belonging to the completed query while retaining other queries and their original collection metadata. Scalar-only aggregate raw data follows the latest scalar query. L20Lite Python-policy scalar getters issue only their selected category query (0x20..0x23); the native aggregate query remains available on the native path.
- Firmware-optional observations belong to one device generation. Only a physically sent optional query that has not succeeded in that generation can degrade. Three timeout/protocol failures disable that query; an explicit unsupported response can disable it immediately. Transport failure and expired unsent callers do not establish unsupported firmware. Capability queries, force status and polling reflect the observation; other channels remain usable. Explicit recovery clears those observations. Required initialization remains required.
- `PollingChannel::angle_feedback` selects `kQueryOnly`, `kCommandFeedbackOnly` or `kAdaptive`; the Python-policy default is adaptive. Command-only mode requires a declared verified current-state response and never repeats motion targets. Query-only mode does not use command feedback to postpone queries. Adaptive mode postpones only redundant angle queries after verified feedback. Feedback, completed-read, timeout and missed-deadline metrics remain distinct. Reapplying an equivalent plan preserves deadlines and metrics. All physical frames still pass through the existing Session.

Python bindings must map retained snapshot and filtered wait APIs explicitly. GIL, callback, destructor/interpreter-exit and allocation-failure proof, wall-clock conversion and shared hand/arm channel integration are not provided by this native patch. Hardware acceptance remains separate. Automatic reconnect is not included.

## Fourth compatibility batch (0.3.8)

Only the explicit Python policy changes. `stop_polling()` removes future/unclaimed poll demand and waits up to `shutdown_timeout` for a polling transaction already claimed by the read coordinator. Stopping a poll does not cancel a coalesced active reader. A timed-out poll observer does not mean its transaction has finished. A stop timeout keeps the device open and leaves the desired plan disabled, including across recovery. Device-local draining never owns the shared Session sender. Native poll stop behavior and existing signatures remain unchanged.

Public Python-policy health generations, including channel ages and recent-error context, use the same successful facade generation as retained snapshots. Closing and recovery preparation preserve that generation until successful initialization advances it. Nested Session/transport generations retain their physical meaning. Optional-query degradation replaces only the error revision produced by that query and does not double-count failures or hide later errors. Successful initialization clears prior errors after baseline completion without erasing a newer native error.

`HandDeviceConfig::route_queue_capacity` and `HandRuntimeConfig::route_queue_capacity` are optional Python-only settings. Unset selects 256 frames per existing device route inbox; a positive override is propagated through discovery, direct creation and recovery. This differs from `read_waiter_capacity` (active caller capacity) and the Session's transmit capacity. Native construction retains its 512-frame default and rejects the new override. Conflicting capacity for an existing endpoint is rejected without rebinding it. Existing C++ signatures remain available; rebuild SDK and consumers after the appended configuration fields.

This batch is offline preparation. It does not add Python bindings, hand/arm integration or hardware acceptance. Tactile-stage angle scheduling, extended/raw identity fields, O30 field-by-field identity queries and optional automatic reconnect remain separate work.


## Fifth compatibility batch (0.3.10)

Only `RuntimeBehavior::kPython` uses the following health rules. Native counters, latency calculations and defaults are retained.

Polling counters describe the current plan's measurement window. Completing a query increments one read and one eligible feedback sample, even when multiple callers share the query. Publishing a report alone does not count a completed polling read. Angle command feedback follows the selected query-only, command-only or adaptive policy. Before a plan starts and after it stops, polling counters and requested rates are zero. Applying the same plan preserves the window; replacing it resets the window. Disabled optional queries retain their completed counts with zero active query rate.

Global transaction latency records one successful logical operation, including a multi-stage wire exchange, rather than one sample per native request stage. The window contains the most recent 2048 successful operations and uses Python's nearest-index, ties-to-even percentile selection. Timing starts at the first Session submission and includes its send wait. Failed logical operations do not advance successful latency or its timestamp. A caller timeout does not erase a later underlying completion. Successful identity wire acquisition is recorded before subsequent fingerprint validation. This device-local history survives close, reopen and recovery; a failed initial open discards its provisional history. It is independent between devices sharing a Session.

`HandHealth::force_fields` reports each field's requested rate, resolved query, active query rate, achieved query rate and observed support. Requested field intent is distinct from physical traffic. Unknown descriptor support is represented by an empty optional, with zero achieved field rate until observed. Fields sharing a query use the fastest requested interval, not a sum of rates. Independent L20Lite scalar categories retain separate query identities. Descriptor observations can remove unsupported fields from active polling without erasing desired field intent or unrelated counts. Health reads perform no device I/O.

`PollingChannel::force_fields` is an optional field-level selector on `kForce`. For example, `{{"fn", 20ms}, {"fns", 50ms}}` requests 50 Hz and 20 Hz respectively; if both share one wire query, that query runs at 50 Hz. An empty selector preserves the existing channel form and resolves Python's default force fields `fn` and `fns`. Intervals are positive representable whole milliseconds. Invalid or duplicate field names and unsupported explicit fields are rejected before replacing the active plan. Native policy rejects a nonempty field selector. Public methods remain available, but consumers must rebuild for the appended public structure fields.

Offline tests cover counter boundaries, logical success/failure, shared-device isolation, force projection and an independent Python percentile comparison over 6144 rolling-window updates. These tests do not establish hardware timing or throughput. Python bindings, hand/arm integration, tactile-stage angle scheduling and remaining identity/reconnect differences remain outside this batch.

Missing verified angle-command feedback preserves physical `Dispatched` status while recording one logical response timeout. It does not add successful transaction latency or advance the last successful transaction timestamp. Repeated missing feedback increments consecutive errors; a subsequent complete logical success clears that counter. This applies with or without an active polling plan. Native optional-feedback behavior is unchanged.

## Dispatch-only L20 compatibility patch (0.3.11)

The explicit Python policy removes Native optional reply decoders, response windows and correlation-key reservations from L20 speed, current-limit and fault-clear writes. Physical dispatch, command receipts, frames and inter-frame gaps are retained. The Native policy and verified angle feedback are unchanged. Python-policy response matching uses Session event order after physical claim, with a timestamp fallback when order metadata is unavailable, rather than queue admission. This prevents a late write reply received while a later read is still queued from completing that read.

Offline regressions cover no replies, idle late/malformed replies, repeated write/read pairs, close/reopen, explicit recovery and independent devices on one Session. No second sender is added. L20 has no wire transaction identifier: a matching late write reply received after read claim cannot be distinguished reliably from the read response. This is also a limitation of the pinned Python implementation; the patch does not claim to remove that protocol ambiguity or establish hardware timing.
