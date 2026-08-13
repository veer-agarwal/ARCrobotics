# 0022: Use the Reference Code ST Frame

- Status: accepted
- Date: 2026-08-12

## Context

The pinned sentry reference contains two different descriptions of the `ST`
MCU telemetry frame. Prose describes 27 bytes. The MCU producer, Jetson parser,
and protocol self-test all use 39 bytes. The missing 12 bytes are the three
measured chassis velocity values.

The developer selected the code as the protocol authority.

## Decision

Use the `ST` layout from `nyu_rm_sentry` commit
`11a24d8aa36d67cb55ef2d5186067a3c5facf2b4`:

```text
<2s6fBBHBHHBB + uint16 CRC
```

The frame is 39 bytes and uses little-endian values:

| Bytes | Field |
|---|---|
| 0-1 | ASCII `ST` |
| 2-25 | Commanded and measured `vx`, `vy`, and `wz` as six float32 values |
| 26 | MCU robot-status bit mask |
| 27 | Referee game progress |
| 28-29 | Stage remaining time |
| 30 | Robot ID |
| 31-32 | Current HP |
| 33-34 | Shooter heat |
| 35 | Team color |
| 36 | Attacked state |
| 37-38 | CRC16, low byte first |

The CRC starts at `0xFFFF`, uses the reflected polynomial `0x8408`, has no
final XOR, and covers bytes 0 through 36. The reference check value for
`123456789` is `0x6F91`. Do not call this standard CRC-16/X-25 without stating
the changed final-XOR parameter.

Use this golden frame in a future clean transport test:

```text
53 54 cd cc 4c 3f cd cc 4c be 00 00 96 44 33 33 33 3f
cd cc cc bd 00 c0 94 44 03 04 dc 00 6b 58 02 23 00 01
01 9f 3b
```

The physical `ST` path supplies `/game_status` and `/robot_status`. It does not
supply `/all_robot_hp`.

## Alternatives

- The 27-byte prose layout is rejected because it cannot decode the frames
  produced and tested by the pinned code.
- Copying the backup serial bridge is deferred. Its ownership and license are
  separate from the wire-layout decision.

## Effects

- Future bridge and codec work has one exact byte contract.
- Robotless message and mission tests can proceed without a serial transport.
- A later protocol change must add a new decision record and golden vector.

## Open risks

- The current robot firmware can use a different revision from the pinned
  reference. Confirm its protocol before the first connected write test.
- Chassis velocity axes and units still require a hardware integration test.
