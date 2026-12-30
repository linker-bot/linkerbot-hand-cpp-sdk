# Release notes

## 2.1.1

Hand 2.1.0 and 2.1.1 are not source or binary compatible. Rebuild applications
and native bindings with matching Hand 2.1.1 headers and libraries. Upgrade
the Python SDK and its native extension together to 2.1.1. Transport C++
remains on 2.1.x (minimum 2.1.0). For installed builds, use
`find_package(linkerbot-hand-cpp 2.1.1 CONFIG REQUIRED)`.

- Remove `o30_tactile_batch_reads` from `HandRuntimeConfig` and
  `HandDeviceConfig` and `batch` from `cycle::HopPollAddress`. Check positional
  initializers. The new call is
  `cycle::HandCycle::set_hop_sensor_poll(period, id, fd, brs, legacy, timeout, guard)`.
  In `protocol::hop::SensorRound(sensors, can_fd)`, the flag indicates CAN FD.
- HOP CAN FD requests up to 255 bytes per tactile page and assembles the
  fragmented replies. Classic CAN reads at most five bytes per request.
  The SDK checks the selector acknowledgement and data coverage but no
  longer queries the selector at the end. Use only one tactile reader per hand.
- Use `get_stall_thresholds()` and `set_stall_thresholds()` for the 20 O30
  joint stop thresholds (0–255). The L6 RS485 joint stop current description
  changes without renaming the existing accessors.

## 2.1.0

Use Transport C++ 2.1.x (minimum 2.1.0). Rebuild the application and change
installed builds to `find_package(linkerbot-hand-cpp 2.1 CONFIG REQUIRED)`.

- Select `Model::kO6B` and the device's existing HOP bus mode. The SDK does
  not switch the O6B interface or save its CAN configuration to flash.
- If an A30 reports no side, supply the verified side explicitly. The CAN
  address is not proof of side. See [discovery](docs/en/reference/discovery.md).

## 2.0.0

Use Transport C++ 2.0.x (minimum 2.0.0) and rebuild downstream binaries.
For installed projects, request `find_package(linkerbot-hand-cpp 2.0 CONFIG REQUIRED)`.

- Read tactile data through `ForceSample::field("fn")` or iterate `fields`.
  The duplicate aggregate payloads are gone. Use `get_sensor_info()` for layout.
  `get_normal_force_resultant()` requires a device-reported FnS scalar per fingertip;
  the SDK never sums Fn matrix points.
- O30 uses V25. Remove `HandDeviceConfig::o30_layout` and specify the hand side.
- Classic CAN O6 reads configured speed with a one-byte `0x05` request and writes
  it with the same opcode followed by six values.

Hardware results under earlier releases refer to those builds only.

## 0.3.13

This release adds O6 HOP 0.0.4 support with explicit `O6Protocol::kHopV004`
for CAN FD and `O6Protocol::kHopV004Can` for CAN 2.0. The default O6
profile is Classic CAN.

- `HandDevice` supports O6 HOP joint commands, telemetry and tactile reads.
- `get_can_configuration()` and `set_can_interface_mode()` expose device-side
  CAN settings for O6 HOP, L6 HOP and O30. The `hop_can_mode` SocketCAN
  example reads settings and can explicitly request a mode change.
- The minimum and paired transport version is v0.3.4
  (`0e190032d65ed0b315337b45b3779cf4f650ed68`). Rebuild consumers with matching
  SDK headers and libraries.

On O6 firmware 5.0.1, candleLightFD passed ten HOP CAN FD checks, including
single-joint movement and restoration. MiniCANFD verified the C++ request
to switch from FD to CAN 2.0. The vendor API verified Classic frame I/O
and the return to FD. End-to-end C++ CAN 2.0 I/O on MiniCANFD and
power-cycle persistence remain unverified.
See the [O6 hardware record](docs/hardware-acceptance/o6/report.md#o6-hop-2026-11-25).

## 0.3.12

This patch extends the explicit Python runtime policy with angle scheduling at safe
tactile-stage boundaries and removes full health-report construction from unified
telemetry read completion. It builds on v0.3.11.

### Behavior and compatibility

- Under explicit `RuntimeBehavior::kPython`, service angle commands and queries between complete tactile protocol stages. Classic L6/O6/L20Lite/L20 yield between complete fingers; O30 HOP 0.0.4 with explicit V25 yields between complete sensor transactions. Never insert into incomplete rows, reply fragments or a multi-frame angle batch. L30 retains its no-yield behavior; L6 HOP and O30 Mounted V36 remain unsupported by this policy.
- Apply query-only, command-feedback-only and adaptive polling rules to the inserted work. Preserve active reads, read coalescing, latest-target replacement, actual-state feedback validation and plan-specific counters.
- Limit each boundary to four logical angle transactions. Alternate ready commands and queries except when eligible command feedback can satisfy polling demand. Preserve a fixed wait horizon, finite recovery deadlines and each stage's response window. The bound and existing operation arbitration provide progress under continuous demand, not hard real-time guarantees.
- Keep inner protocol/response failures local while the connection remains valid. Transport failure, close or invalid connection generation aborts later stages. Preserve complete cached evidence, real dispatch results, bounded shutdown, old-work isolation and no motion replay after recovery. Add nested lifecycle and shared-Session isolation regressions.
- After unified telemetry reads, obtain the runtime connection generation without constructing a full health report. Explicit `get_health()` still computes the complete diagnostic report; statistics collection and generation handling remain in place. This optimization also applies to the existing Native read path.

Public C++ APIs, enum values and Native scheduling/defaults remain compatible. All
physical sends use the existing Session writer; no send queue is added. O20, Python
bindings, automatic reconnect and hand/arm integration are outside this update.
The minimum and paired transport remain v0.3.4
(`0e190032d65ed0b315337b45b3779cf4f650ed68`). Rebuild the SDK and consumers with matching
headers and libraries. Details are in the [Python behavior baseline](docs/en/guides/python-behavior-baseline.md#tactile-stage-angle-scheduling-0312).

### Recorded local validation

| Evidence | Recorded result / revision scope |
| --- | --- |
| Tactile-stage regressions | 24 cases, 453 assertions passed on the source later committed as `05bc5b0`; covers the applicable models, all policies, bounds, fairness, failures, lifecycle and shared-Session isolation |
| Regression after the generation-read optimization | Release CTest 20/20 and Debug ASan+UBSan 10/10 passed on `05bc5b0` plus the patch now committed as `74aeceb` |
| macOS arm64 / AppleClang 21 / C++17 release validation | SOURCE/PREBUILT, installed/extracted consumers, public headers, documentation examples and ZIP audits passed before the performance patch; this is not final release-matrix evidence |
| O6 performance diagnosis | Before/after 10-second tight-loop reads: unified Native 965.03 to 1512.64 Hz; explicit Python 909.42 to 1448.92 Hz. These are diagnosis points, not sustained frequency limits |

These records describe the tested implementation revisions and local configurations.
They do not certify other platforms or the final release artifacts. The
[release guide](docs/en/guides/releases.md) describes the Report Card and twelve-target
package gates; CI and artifact verification provide release-level evidence.

### Hardware scope, 2026-11-12 to 2026-11-13

All three devices were tested separately on Ubuntu 24.04 x86_64, Linux SocketCAN,
Release builds and transport v0.3.4. Control commands repeated the initial measured
pose; no movement trajectory or mechanical tracking accuracy was tested.

| Device | Identity and connection | Tactile sample | Saturation result |
| --- | --- | --- | --- |
| O6 left | ID `0x28`; firmware V1.3.2, hardware V0.0.3; PCAN USB / `pcan_usb`, Classic 1 Mbps | Five 10×4 matrices, 200 bytes | 300.02 s, 12,349 complete acquisitions, maximum four inserted angle transactions per boundary |
| L20 right | ID `0x27`; firmware V3.0.6, hardware V4.0.1; PCAN USB / `pcan_usb`, Classic 1 Mbps | Five 12×6 matrices, 360 bytes | 300.057 s, 2,126 complete acquisitions, maximum four inserted transactions; each angle batch contains five frames |
| O30 right, V25 in all modes | Request/reply `0x001` / `0x401`; firmware 1.1.0, hardware V0.9.0, HOP 0.0.4; `gs_usb`, FD 1/5 Mbps without BRS | Five TSSP_JZG sensors, each 72 bytes with a 10×7 tactile matrix | 300.141 s, 733 complete acquisitions, maximum four inserted angle transactions per boundary |

Each device also passed query-only, command-feedback-only and adaptive groups of
30 seconds each, plus a 30-second Native control. Each of those groups completed
300 tactile acquisitions. Command-feedback-only generated no independent angle
queries; adaptive resumed queries after commands stopped. Native inserted no angle
sends within a tactile acquisition. Python framing/completion checks, tactile
integrity and continuing progress passed, with zero recorded API errors, protocol
violations or capture drops. Native retains dispatch semantics; Python's single
outstanding angle-response rule was not imposed on it.

**The five O30 scheduling hardware groups passed.** The tested path reads each
72-byte sensor payload through separate range requests; every observed HOP request
received one reply frame. Separate offline regressions cover multi-reply reassembly,
including a 72-byte object returned as 61+11 bytes, out-of-order fragments and
conflicting duplicates. Multi-reply reassembly coverage is offline; the physical
firmware exercised single-frame replies for each individual range request.

O6 used clean `05bc5b07bce9cebd937c9f791b6e6c3ec2f305f2`. L20/O30 used that commit
plus the generation-read patch, SHA256
`dfdd98b1384e0a3ad762ce717b5f5941f1f8a7ecf18e65f79df545f414fa51b4`.
The patch has been checked byte-for-byte against the `05bc5b0..74aeceb` diff, so those
two runs exercised the implementation now committed as `74aeceb`. They were not new
runs of a release tag or PR merge commit. Detailed reports, programs and raw evidence
remain in the development workspace's separate `benchmark/` archive (`results/`,
`l20-stage/` and `o30-stage/`); this repository contains the scope summary, not the captures.

Hardware validation limits:

- No new L6/L20Lite scheduling hardware acceptance; L6 identity discovery alone is not scheduling acceptance.
- No physical shared-Session multi-device acceptance, multi-device sustained run, close/recovery or injected malformed/missing/late-response timing tests. The current two-hand setup uses separate CAN interfaces. Offline regressions do not substitute for these hardware cases.
- Host receive timestamps are not hardware timestamps. These scheduling runs establish neither frequency maxima, dynamic motion accuracy, other firmware/driver combinations nor Windows hardware behavior. Active raw SocketCAN benchmarking was excluded; observation was passive.

## 0.3.11

- Under the explicit Python runtime policy, L20 speed, current-limit and fault-clear writes end at physical dispatch without retaining Native optional reply decoders or read-key reservations. Subsequent reads do not wait for an unused reply window.
- Python-policy response matching starts at physical send claim, using Session event order when available and timestamps as a compatibility fallback. Replies received before a queued read is claimed cannot complete that read. Idle L20 write replies are not published as telemetry. Classic L20 replies have no transaction identifier: a same-opcode late write reply received after a read is claimed remains indistinguishable from a read response, as in the Python reference.
- Keep Native optional feedback, existing public C++ APIs, frame contents and inter-frame delays unchanged. No additional sender or scheduling queue is introduced.

The minimum and paired transport remain v0.3.4 (`0e190032d65ed0b315337b45b3779cf4f650ed68`). Rebuild the SDK and downstream consumers to use the fix; no public structures or signatures are added in this patch.

Validation is offline and covers missing and late replies, repeated write/read sequences, close/reopen, explicit recovery, queued-read claim boundaries and device isolation on a shared Session. No new physical-device acceptance is claimed. Deployed firmware reply timing, adapters/drivers, physical timestamps and multi-device sustained operation require separate hardware validation. O20, Python bindings and hand/arm integration are outside this patch.

## 0.3.10

- Treat missing verified angle-command feedback as a logical timeout under the Python policy. Preserve the command's physical `Dispatched` outcome, exclude it from successful transaction latency and retain its error count until a complete logical success. Native optional-feedback accounting is unchanged.
- Project Python-policy polling counters independently of native transaction totals. Inactive plans report zero polling counters; active reads, verified angle command feedback and disabled optional queries retain their distinct accounting.
- Measure complete logical transactions from their first transport admission through successful completion, including transport waiting and multi-stage execution. Partial stage success does not add a completed logical transaction or clear a prior logical error. Keep the latest 2048 successful durations across close, reopen and recovery, with Python nearest-even percentile selection. Native latency accounting remains unchanged.
- Add Python-policy force-field health rows with requested, shared-query and achieved rates, query identity and observed support. Optional `PollingChannel::force_fields` entries select named fields at millisecond intervals. Shared queries use the fastest requested interval; field rows must not be summed as physical traffic. L20Lite scalar categories remain independent. Native configurations reject the new selector.

Existing C++ method signatures and Native defaults remain available. Public structure additions require rebuilding the SDK and downstream consumers with matching headers and libraries; binary compatibility with earlier headers is not claimed. The minimum and paired transport remain v0.3.4 (`0e190032d65ed0b315337b45b3779cf4f650ed68`).

Validation covers offline lifecycle, polling, command feedback, multi-stage failure, field-query resolution, bounded latency windows, source/prebuilt/installed consumers, sanitizers, complete static analysis and the twelve-target release matrix. No new physical-device acceptance is claimed. Deployed adapters/drivers, firmware, physical timestamps, mixed CAN/FD topology and multi-device duration tests require separate hardware validation. O20, Python bindings and hand/arm integration are outside this patch. Tactile-stage angle scheduling, extended identity parity and optional automatic reconnect remain separate work.

v0.3.9 was tagged but not published. Post-merge verification found that missing command feedback could add a successful latency sample; this patch includes that correction. The v0.3.9 tag remains unchanged.

## 0.3.9

Tagged but not published; superseded for publication by 0.3.10.

- Project Python-policy polling counters independently of native transaction totals. Inactive plans report zero polling counters; active reads, verified angle command feedback and disabled optional queries retain their distinct accounting.
- Measure complete logical transactions from their first transport admission through successful completion, including transport waiting and multi-stage execution. Partial stage success does not add a completed logical transaction or clear a prior logical error. Keep the latest 2048 successful durations across close, reopen and recovery, with Python nearest-even percentile selection. Native latency accounting remains unchanged.
- Add Python-policy force-field health rows with requested, shared-query and achieved rates, query identity and observed support. Optional `PollingChannel::force_fields` entries select named fields at millisecond intervals. Shared queries use the fastest requested interval; field rows must not be summed as physical traffic. L20Lite scalar categories remain independent. Native configurations reject the new selector.

Existing C++ method signatures and Native defaults remain available. Public structure additions require rebuilding the SDK and downstream consumers with matching headers and libraries; binary compatibility with earlier headers is not claimed. The minimum and paired transport remain v0.3.4 (`0e190032d65ed0b315337b45b3779cf4f650ed68`).

Validation covers offline lifecycle, polling, command feedback, multi-stage failure, field-query resolution, bounded latency windows, source/prebuilt/installed consumers, sanitizers, complete static analysis and the twelve-target release matrix. No new physical-device acceptance is claimed. Deployed adapters/drivers, firmware, physical timestamps, mixed CAN/FD topology and multi-device duration tests require separate hardware validation. O20, Python bindings and hand/arm integration are outside this patch. Tactile-stage angle scheduling, extended identity parity and optional automatic reconnect remain separate work.

## 0.3.8

- Bound Python-policy `stop_polling()` by `shutdown_timeout`. Remove unclaimed poll demand, release poll observers and wait for already-claimed polling transactions to finish. Keep coalesced active readers and other devices running. A stop timeout leaves the device open and its polling intent disabled; recovery does not restore the stopped plan.
- Project Python-policy health and channel-age generations onto the facade's successful open/recovery generation, matching retained snapshots across close, reopen and recovery. Physical Session generations remain separate. Native health projection is unchanged.
- Record an optional query's final `UnsupportedFirmwareError` in health without counting its underlying failure twice. Count post-decode unsupported results once when native metadata reads succeeded. Associate the update with that native failure's revision so a later error cannot be overwritten. Successful initialization clears prior errors only when no newer native error followed its last successful transaction.
- Add optional `route_queue_capacity` to device and discovery runtime configuration for the Python policy. The unset Python value selects 256 routed receive frames per device; a positive override reaches the existing Runtime inbox and survives recovery. Native defaults remain 512, and Native configurations reject the new Python-only override. Invalid capacity is rejected before transport creation. No receive layer or physical send queue is added.

Existing C++ method signatures and Native defaults remain available. Public configuration additions require rebuilding the SDK and downstream consumers with matching headers and libraries; binary compatibility with earlier headers is not claimed. The minimum and paired transport remain v0.3.4 (`0e190032d65ed0b315337b45b3779cf4f650ed68`).

Validation uses offline FakeTransport lifecycle, coalesced-reader, shared-Session isolation, error-ordering and inbox-overflow regressions, source/prebuilt/installed consumers, sanitizers, complete static analysis and the twelve-target release matrix. These checks do not add physical-device acceptance. Deployed adapters/drivers, firmware, physical timestamps, mixed CAN/FD topology and multi-device duration tests require separate hardware validation. O20, Python bindings and hand/arm integration are outside this patch; tactile-stage angle scheduling, extended identity parity and optional automatic reconnect remain separate work.

## 0.3.7

- Extend the explicit `RuntimeBehavior::kPython` policy with publication-based channel sequences and coherent retained snapshots. Cache readers do not advance acquisition counters. Identity reads carry independent sample metadata; closed Python-policy caches retain identity evidence with invalid metadata.
- Add `wait_for_cached_snapshot(previous, timeout, wake_on_command_feedback)` without overloading the existing two-argument wait signature. Filtered waits use the last non-command publication, retain command feedback in the current cache, and wake when their device generation ends. These waits perform no device I/O.
- Reject matching malformed Classic tactile rows in the Python policy, including invalid lengths, row markers and conflicting duplicates. Unrelated routes and opcodes remain unmatched. Correct force aggregation so one query replaces its own fields and scalar raw data follows the latest scalar query while matrix evidence from other queries remains available.
- Read L20Lite fingertip scalar categories independently in the Python policy. Track firmware-optional failures per channel and generation: only sent, unverified optional queries can degrade after repeated response/protocol failures; a previously successful channel is not disabled by later response loss. Disable only that channel and restore probing after explicit recovery.
- Add query-only, command-feedback-only and adaptive angle feedback policies to unified polling. Only verified current-state command feedback fulfills the requested angle rate. Equivalent plans are no-ops. Polling uses the existing native runtime and transport Session; no second physical send queue is added.

Native behavior remains the default. The policy covers Classic L6, O6, L20Lite, L20, L30 and explicitly selected O30 V25. Existing C++ method signatures remain available; public metadata and configuration additions require rebuilding the SDK and downstream consumers with matching headers and libraries. The minimum and paired transport remain v0.3.4 (`0e190032d65ed0b315337b45b3779cf4f650ed68`). Binary compatibility with earlier headers is not claimed.

Validation uses offline FakeTransport regressions, Python reference contracts, native/source/prebuilt/installed consumers, sanitizers, complete static analysis and the twelve-target release matrix. No new physical-device acceptance is claimed. Adapter/driver/firmware, physical timestamps, deployed tactile layouts, mixed CAN/FD channels and long-duration multi-device behavior require separate hardware validation. O20, Python bindings, automatic reconnect and hand/arm integration are outside this patch. Extended identity raw/version field parity and O30 field-by-field identity requests remain separate work.

## 0.3.6

- Add an explicit `RuntimeBehavior::kPython` policy for the unified facade. The native policy remains the default. Classic L6, O6, L20Lite, L20, L30 and explicit O30 V25 are in scope; L6 HOP and mounted O30 retain their existing native path.
- Coalesce equivalent active reads, identity refreshes and polling by device. Callers retain independent wait deadlines and bounded admission. A result or error published after a caller deadline does not replace that caller's timeout. Unclaimed reads without remaining demand are discarded; polling demand remains independent of internal waiter timeouts. A timed-out reader cannot cancel another reader's transaction. Latest setters remain replaceable until the device transaction lane is available. The existing transport Session remains the physical sender.
- Start required response windows after physical batch completion, retain a separate recovery execution deadline, and buffer early replies/errors until delivery is known. Classic identity uses one four-request batch with the Python 5 ms spacing. Protocol defaults and an explicit ordinary response-window override are available without changing native timeout defaults. Identity windows use `identity_timeout` independently; legacy Manager waits do not shorten the selected policy.
- Reject matching malformed Classic vector, bank and identity responses in the opt-in path. Preserve the last successful cache and apply finite late-response guards. Unrelated routes and opcodes remain unmatched.
- Under the opt-in policy, serialize endpoint admission and receipt retention with close. Drain all frames of an already claimed physical batch, including read and required-ACK batches; a required-ACK command still fails closed. Preserve the physical outcome of a claimed dispatch-only command during close. Unclaimed commands fail closed; a required-ACK command cannot become successful from delivery alone. No command is replayed on reopen or recovery. Closed runtime references cannot gate or cancel a reopened profile endpoint.
- Let concurrent callers join an explicit recovery cycle, with independent waits. Retry response-window loss only, after an endpoint quiet period, without reopening the transport for every initialization attempt. Protocol, identity and transport failures stop the cycle. Failed preparation cannot start a later reconnect; explicit recovery is also allowed from Faulted.

The minimum and paired transport remain v0.3.4 (`0e190032d65ed0b315337b45b3779cf4f650ed68`). Rebuild the SDK and downstream consumers with matching headers and static libraries. Existing signatures and native default behavior remain available; binary compatibility with earlier headers is not claimed.

Validation is offline unless a separate hardware record states otherwise. FakeTransport regressions and pinned Python behavior vectors cover the changed transaction and lifecycle paths. Native/source/prebuilt/installed consumers, sanitizers, static analysis and the twelve-target package matrix remain release gates. No new physical-device acceptance is claimed. Deployed adapters, drivers, firmware, timestamps and mixed-device channel behavior still require hardware acceptance. O20, Python bindings, automatic reconnect/adaptive feedback parity and hand/arm integration are not included.

## 0.3.5

- Add unified polling for measured speeds on L20Lite, L20, L30 and O30, and voltages on O30, using the existing native polling and Session send path.
- Correct explicit O30 V25 torque-limit and motion-time freshness to 100 ms and 300 ms. Apply these bounds to projected snapshots and health. Mounted V36 remains unchanged.
- Add `refresh_device_info()` for an identity read that preserves queued commands, polling and the current generation on success. Timeout/protocol failures leave readiness unchanged; identity mismatch or transport loss faults admission and invalidates the readable cache. Existing `get_device_info()` and `verify_identity()` retain their earlier lifecycle behavior.
- Add `get_cached_snapshot()` for zero-I/O reads in all lifecycle states. Initial supported vectors are shaped and invalid. Generation loss retains raw evidence with invalid metadata, clears joint projections and omits identity. Physical connection loss or a changed shared Session generation cannot revalidate old evidence. Successful open/recovery replaces the cache; failed initialization cannot publish a partial baseline. Existing `get_snapshot()` still requires Ready.
- Keep hand and transport patch versions independent within the supported minor line. Source, prebuilt, installed-consumer and release checks retain the explicit transport 0.3.4 minimum.

The paired transport remains v0.3.4 (`0e190032d65ed0b315337b45b3779cf4f650ed68`). Rebuild the SDK and downstream consumers with matching headers and static libraries. Existing C++ signatures and native defaults remain available; no new binary compatibility guarantee is made.

Validation covers native builds, FakeTransport lifecycle/concurrency regressions, source/prebuilt/installed consumers, sanitizers, static analysis and the twelve-target package matrix. No new physical-device acceptance is claimed. The new polling channels, identity refresh, recovery/cache transitions and deployed adapter/driver/firmware combinations require separate hardware validation. Existing hardware records retain their original scope. O20, Python bindings, hand/arm integration and complete Python runtime equivalence are outside this patch.

## 0.3.4

- Explicitly mark Classic L6/O6/L20Lite/L20 protocol frames as classic CAN so an FD-capable shared Session cannot promote them to FD through backend defaults. Existing classic-link behavior is retained.
- Add unified L6 position Kp/Kd, torque Kd, torque-output and limit-compensation commands and samples. Keep returned configuration bytes rather than substituting requested values. Torque output uses FIFO and bounded mode-transition guards derived from the Python reference.
- Add `submit_operation()` for nonblocking operation admission through the existing bounded FIFO; retain the earlier synchronous operation methods.
- Add asynchronous `save_parameters_confirmed()` for Classic L6/O6. Require the explicit `CF 01` reply. Keep the existing `save_parameters()` behavior unchanged.
- Add L30 calibration as an ACK-gated disable, unlock and calibrate sequence. A failed stage prevents later writes; calibration does not re-enable the hand.
- Add an explicit O30 Python V25 layout for compact whole-hand commands and telemetry, including torque limits and motion time. Keep the default mounted V36 path and native Managers unchanged. Require complete response coverage and distinguish configuration queries from write ACKs.
- Add an explicit empty-polling-plan disable option, propagated through discovery. Keep existing no-argument polling defaults.
- Add same-input outgoing-frame vectors from Python SDK commit `3a63e723b9a0046e9a60a58339b9f064ef5b70fd`, FakeTransport failure-boundary regressions and installed-consumer coverage. Record remaining migration requirements in the Python behavior baseline guide. O20 and Python hand/arm integration are not included.

The minimum transport dependency and bundled baseline remain v0.3.4 (`0e190032d65ed0b315337b45b3779cf4f650ed68`). Rebuild the SDK and every downstream consumer with matching headers and libraries. New public struct fields and variant alternatives do not preserve binary compatibility with older builds. Existing C++ method signatures, enum values and default protocol paths remain available.

Verification uses native builds, offline regressions, package consumers, sanitizers and static analysis. This release does not add physical-device acceptance. Persistence, calibration, torque-mode transitions, V25 behavior, deployment adapter/driver/firmware combinations and long-duration multi-device operation remain subject to hardware validation. Existing hardware records retain their original scope. The added interfaces do not establish complete Python behavioral equivalence or Python binding safety.

## 0.3.3

- Require transport 0.3.4 or newer in the 0.3 minor line for source builds, parent-provided targets, prebuilt selection and installed CMake consumers. Keep the version floor in one CMake definition, independent of the hand patch version. Existing same-minor compatibility and the requirement not to use a transport patch older than hand are retained.
- Reject an older transport target already loaded by the parent of an installed consumer, even when a compatible package file is found.
- Apply the same floor to release validation and package collection. Add source/prebuilt/parent-target rejection tests and installed-package minimum, older-patch and newer-patch regressions using the exported package template.
- Retain existing C++ API signatures, runtime defaults, protocol behavior and scheduling. The supported legacy transport package and target aliases remain available.

Rebuild hand and downstream applications with matching transport headers and libraries. The release bundles transport v0.3.4 (`0e190032d65ed0b315337b45b3779cf4f650ed68`); do not mix the new headers with earlier objects or libraries. Binary ABI compatibility with earlier transport SDKs is not promised.

Native SDK builds, offline regressions, installed consumers, sanitizers and static analysis do not establish new physical-device acceptance. No new hardware/firmware/driver combination, physical timing or device soak is qualified. Vendor drivers are not bundled. Existing hardware records retain their original scope.

## 0.3.2

- Run the compiler-configuration compatibility matrix as a separate required CTest item, with its own process budget; retain the fast package audit and device-test limits.
- Read the current SDK version in package-compatibility validation instead of assuming 0.3.0.
- Use transport v0.3.4 (`0e190032d65ed0b315337b45b3779cf4f650ed68`) as the source and prebuilt validation baseline. The bundled SDK pairs these exact sources; standalone consumers retain the existing same-minor, minimum-version package policy.
- Give the interstage deadline-selection regression sufficient host-scheduling headroom while retaining its delayed reply beyond the angle budget. Production deadlines are unchanged.
- Update build, installation and release documentation. Device protocols, public hand API signatures, runtime defaults and scheduling are unchanged by this dependency update.

Rebuild the hand library and downstream applications with matching transport headers and libraries. Transport v0.3.4 adds public structure fields; do not mix old objects or libraries with the new headers. Binary ABI compatibility with earlier transport SDKs is not promised.

The release matrix builds and consumes native Ubuntu 20.04/22.04/24.04/26.04 x86_64/ARM64 Release packages and Windows x64/ARM64 Debug/Release packages. Verify the release manifest and checksums and select the matching platform and runtime. Vendor drivers are not bundled.

Offline tests, installed consumers, sanitizers and static analysis do not establish new physical-device acceptance. No new hand/arm hardware combination, driver/firmware combination, physical timing or long-duration device run is qualified by this release. Existing hardware records retain their original scope.

The v0.3.1 tag was created during release validation, which subsequently found a stale package-test version. No v0.3.1 Release was published; its tag is retained and this release uses a new immutable tag.
