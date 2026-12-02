# Protocol

**Status:** specified and software-verified on the host. Physical UART behavior is
BLOCKED without hardware.
**Requirements:** PRO-01 … PRO-06.

## 1. Scope

This document defines the operational link between one Master and three Slave
modules over UART. It also defines the diagnostic frames used by the bench
bridge and Web Serial tool.

There is exactly one parser family on the operational UART: framed binary.
ASCII command mode is not allowed on this link because it introduces ambiguous
resynchronization after a corrupted binary packet.

## 2. Physical Layer

| Property | Value | Status |
|----------|-------|--------|
| Electrical | 3.3 V UART, 8N1 | Fixed target |
| Baud | `460800` preferred; fallback `115200` during bring-up | `TBD` on final wiring |
| Master → modules | Teensy `Serial5`, `Serial4`, `Serial3` | From hardware contract |
| Slave UART | STM32 `Serial1` on `PB6` TX / `PB7` RX | Locked |
| Flow control | None; bounded frames and sequence numbers | Fixed |

Baud rate is a build configuration value. Changing it requires loopback and
error-rate evidence at the actual cable length.

## 3. Frame Layout

All multi-byte fields are little-endian.

| Offset | Size | Field | Rule |
|--------|------|-------|------|
| 0 | 1 | SOF | `0xAA` |
| 1 | 1 | Version | `1` for this contract |
| 2 | 1 | Message type | Known enum only |
| 3 | 1 | Source | `0` master, `1..3` module IDs |
| 4 | 1 | Destination | `0` master, `1..3` module IDs, `0xFF` broadcast |
| 5 | 2 | Sequence | Wraps modulo 65536 |
| 7 | 2 | Payload length | `0..64` |
| 9 | 4 | Timestamp | Milliseconds, producer monotonic clock |
| 13 | N | Payload | Type-specific |
| 13+N | 2 | CRC-16/CCITT-FALSE | Over bytes 0 through `12+N` |

Header size is **13 bytes**. Maximum frame is **79 bytes**. Encoders and parsers
must assert these constants at compile time.

### CRC

CRC-16/CCITT-FALSE: initial value `0xFFFF`, polynomial `0x1021`, no reflection,
no final XOR. The CRC covers the header and payload, excluding the CRC itself.

### Sequence And TTL

- Each producer increments sequence per transmitted frame.
- A receiver may discard an old duplicate or out-of-order command.
- Operational commands carry an application-level TTL or validity deadline.
- Timestamp is for ordering and diagnostics; it must not be used as a substitute
  for a local receive watchdog.

## 4. Message Types

| Value | Name | Direction | Purpose |
|-------|------|-----------|---------|
| 1 | `kModuleCommand` | Master → slave | Steering, drive, mode, TTL, flags |
| 2 | `kModuleFeedback` | Slave → master | Angle, speed, ticks, health |
| 3 | `kGripperCommand` | Master internal/host → FSM | Requested action, not raw valve |
| 4 | `kGripperState` | Master → host | State, load count, faults |
| 5 | `kChassisStatus` | Master → host | Mode, override, E-Stop, health |
| 6 | `kDiagnostic` | Either | Bench counters, scope samples |
| 7 | `kParameterSet` | Host/bridge → endpoint | Validated parameter write |
| 8 | `kParameterGet` | Host/bridge → endpoint | Parameter read |
| 9 | `kParameterValue` | Endpoint → host | Applied value and flags |
| 10 | `kAck` | Receiver → sender | Accepted request |
| 11 | `kNack` | Receiver → sender | Rejected request with code |

Payload sizes are frozen: command 8, feedback 12, parameter set 8, get 4, value 12,
ack 0, nack 1, diagnostic 2/18/6. `kDiagnostic` is the only variable-size type and
is validated by `kind`. Gripper command/state and chassis status are zero-length
until their owning phases.

Frozen values (`shared/include/tr/protocol.hpp`):

| Group | Values |
|-------|--------|
| `NackCode` | `kCrc=1` (reserved, never emitted), `kLength=2`, `kVersion=3`, `kType=4`, `kSequence=5`, `kRange=6`, `kBusy=7`, `kAddress=8`, `kUnknownParameter=9`, `kReadOnly=10`, `kScope=11`, `kUnsupported=12` |
| `CommandMode` | `kIdle=0`, `kVelocity=1`; 2..127 reserved and rejected, 128..255 invalid |
| Command flags | bit0 `enable`, bit1 `brake`, bit2 `clear-fault`, bit3 `clamped`; bits 4..7 must be zero |
| Feedback quality | bit0 steer encoder ok, bit1 drive encoder ok, bit2 AS5600 ok, bit3 zero valid, bit4 estimator degraded, bit5 command clamped, bit6 stale, bit7 watchdog tripped; bits 8..15 zero |
| Fault | `0` none, `255` unknown; 1..254 reserved per phase |
| Homing | `0` unknown, `1` waiting-absolute, `2` ready, `3` encoder-only, `4` AS5600-only, `5` fault |
| Parameter IDs | `0x0001..0x00FF` protocol, `0x0100..0x01FF` master, `0x0200..0x02FF` slave common, `0x0300 + 0x20*(id-1)` module |
| Diagnostic kinds | `0` request, `1` counters (18 bytes), `3` parameter activity (6 bytes); kind 2 reserved |

## 5. Module Command Payload

Frozen fixed payload of 8 bytes, covered by golden vectors:

| Offset | Type | Field | Unit |
|--------|------|-------|------|
| 0 | `int16` | Steering angle | 0.0001 rad |
| 2 | `int16` | Drive velocity | 0.001 m/s |
| 4 | `uint16` | TTL | ms |
| 6 | `uint8` | Control mode | enum |
| 7 | `uint8` | Flags | enable, brake, clear-fault |

Quantization is saturation-and-flag with half-away-from-zero rounding
(`shared/include/tr/quantize.hpp`). Steering is wrapped to `(-pi, pi]` before
scaling and clamped to `+/-31415` counts, so `pi*10000` cannot decode outside the
frozen domain. Out-of-range values set `clamped` in the same frame; they never
wrap silently. A zero TTL, a reserved mode, or a reserved flag bit is
`Nack(kRange)` with no actuation.

## 6. Module Feedback Payload

Frozen fixed payload of 12 bytes:

| Offset | Type | Field | Unit |
|--------|------|-------|------|
| 0 | `int16` | Steering angle measured | 0.0001 rad |
| 2 | `int16` | Drive velocity measured | 0.001 m/s |
| 4 | `int32` | Cumulative drive ticks | ticks |
| 8 | `uint16` | Sensor quality flags | bitfield |
| 10 | `uint8` | Fault code | enum |
| 11 | `uint8` | Homing/AS5600 state | enum |

Cumulative ticks are signed and wrap-safe at the application layer. The protocol
must not rely on a 32-bit counter never overflowing during a match.

Quality bit names and positions are frozen in the table in §4. After a clamped
command bit 5 is set; after a watchdog trip bits 6 and 7 are set together.

## 7. Parser State Machine

```text
SOF -> HEADER COMPLETE -> LENGTH BOUND -> FRAME COMPLETE -> CRC -> IDENTITY
 ^           |                |               |              |        |
 └─── resync from the next SOF ───────────────────────────────┴────────┘
```

Rules:

1. A non-SOF byte is discarded and counted as a framing error, one per byte.
2. With 13 header bytes present, a declared length above 64 rejects immediately as
   `kBadLength`; the parser does not wait for the declared payload.
3. The frame is complete only once `13 + length + 2` bytes are present.
4. CRC is verified over the declared frame. A mismatch is `kBadCrc` and the frame
   is discarded without applying any payload byte.
5. Only after a valid CRC are version, type, source and destination classified, in
   that order. A bad-CRC frame never produces a version, type, or address verdict.
6. A bad-CRC frame never elicits a reply: its identity is not trustworthy enough
   to address one. `kVersion`, `kLength`, `kType` and `kAddress` may be answered
   with one `Nack`, and only when the source is a real module and the destination
   is not broadcast.
7. After any reject the parser rescans from the next SOF, so a real frame hiding
   inside a bogus declared payload is recovered.
8. A partial frame is dropped when the receive watchdog fires; there is no second
   inter-byte timeout.
9. The parser never blocks waiting for more bytes and never allocates.

## 8. Watchdogs And Staleness

| Link | Timeout | Safe response |
|------|---------|---------------|
| Master → slave | 120 ms (`protocol.command_timeout_ms`) | Zero drive, hold steering, set stale and watchdog_tripped, latch until `enable` + `clear-fault` |
| Slave → master | 150 ms (`protocol.feedback_timeout_ms`) | Mark module stale; never change a transmitted command |
| ROS command | 200–300 ms | Cancel auto command, manual remains available |
| IMU | 50–100 ms | Hold heading or degrade per mode |

Values are configuration, but the safe response is not. A timeout must produce a
deterministic state, an observable status bit, and a recovery condition.

## 9. Diagnostics And Tuning

Tuning is not a second wire protocol. It uses the same frame with:

- `kParameterGet` / `kParameterSet`,
- `kParameterValue`,
- `kAck` / `kNack`,
- bounded `kDiagnostic` samples.

Every write is validated against the frozen registry range, access mode, scope,
reserved bytes and flag bits. The endpoint returns the applied value in
`kParameterValue` and then acknowledges by sequence with an empty `kAck`. A
rejection returns exactly one `kNack` and mutates nothing.

Diagnostics expose counters and parameter activity only. There is no raw waveform
or scope-sample kind, and no build-version field exists on the wire.

Counter payload (18 bytes): `kind`, `scope`, then eight saturating `uint16`
counters `rx_frames`, `tx_frames`, `crc_errors`, `framing_errors`, `seq_rejects`,
`ttl_drops`, `nacks_sent`, `watchdog_trips`. A kind-0 request with scope 0 returns
counters; scope 1 returns parameter activity (`kind`, `scope`, `last_param_id`,
`last_writer`, `last_status`); any other scope is `kNack(kScope)`.

## 10. Versioning

- Minor compatible changes add a new message type or optional diagnostic field.
- Changing any existing byte layout requires a version increment.
- A receiver rejects versions it does not understand with one `kNack(kVersion)`
  after the declared frame's CRC is valid, then resynchronizes.
- Version handling is reject-only: there is no Hello, Capabilities, or negotiation
  state, and a bad-CRC frame of an unknown version gets no reply at all.
- Golden vectors are checked into the repository and shared by host tests,
  firmware tests, and the tool.

## 11. Test Matrix

| Case | Expected |
|------|----------|
| Valid command/feedback | Decode, dispatch, sequence advances |
| CRC bit flip | Reject whole frame, count error |
| Truncated header/payload | Need more within bounded buffer |
| Oversized length | Reject, no allocation |
| Unknown version/type | Reject, Nack where possible |
| Duplicate or older sequence | One `Nack(kSequence)`, no actuation, state unchanged |
| Timestamp in future/past | No panic; local watchdog remains authoritative |
| Long noise burst | Resync at next SOF within bounded time |
| Baud mismatch | Timeout, safe stop, observable |

## 12. Open Items

- Final baud rate and cable shielding must be measured (`OD-02`).
- Payload quantization and mechanical limits require measured geometry (`OD-01`,
  `OD-03`).
- Parameter persistence is RAM-only in Phase 1 (D-23). Flash/EEPROM persistence,
  wear handling and record CRC are Phase 2 work; a persistence flag now returns
  `Nack(kUnsupported)`.

## 13. Host Verification

The wire contract is proven on the host by these CTest targets:

| Target | Proves |
|--------|--------|
| `tr_protocol_test` | Framing, validation, one classification order, capacity bounds |
| `tr_messages_test` | Frozen enums, payload sizes, quantization, clamp, tick and sequence arithmetic |
| `tr_stream_parser_test` | Reject matrix, resync, split vs bulk, decode/parser agreement, all ten fault kinds |
| `tr_golden_vectors_test` / `tr_golden_vectors_in_sync` | Frozen bytes and drift |
| `tr_command_gate_test` | 119/120 ms boundary, latch, TTL 1/50/65535, clamp |
| `tr_bench_link_test` / `tr_bench_sim_test` | Endpoints, byte-identical snapshots, parameter and diagnostic dispatch |
| `tr_pty_loopback_test` | The same bytes over a real pseudo-terminal |
| `tr_fault_*` (ten names) | Each fault case individually |
| `tr_parameter_config_check` | Registry, YAML and schema agree |

Physical UART error rate at 460800 and the parser's STM32 flash/RAM footprint are
BLOCKED until hardware exists.
