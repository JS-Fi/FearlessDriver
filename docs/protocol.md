# Rajalla wire protocol — v0

Status: **v0, used by the phase-0 probe and by the v0.2 drive link (mod 0.2.0).**
v0.2 only adds optional fields and the `event` message; `v` stays `0`. Fields marked
*(later)* are reserved for phase 1+ and are not sent yet.

## Transport

- UDP, one JSON object per datagram, UTF-8.
- The **brain listens** on a fixed port (default `47800`, all interfaces).
- The **game initiates**: it binds an ephemeral local port and sends to the brain.
  The brain always replies to the datagram's source address. This way the game PC
  needs no inbound firewall rule (replies pass the stateful firewall).
- Datagram size: keep `state` under 4 KB; hard limit 16 KB. Larger payloads are
  not sent over UDP (findings go to a file).
- No retransmission. Every message is either idempotent or superseded by the next.

## Common fields

Every message has:

| Field | Type | Meaning |
|---|---|---|
| `type` | string | Message type, see below |
| `v` | int | Protocol version. This document: `0` |
| `seq` | int | Sender's own counter, starts at 1, +1 per message sent (all types share one counter per sender and session) |
| `session` | string | Session id chosen by the game in `hello`; echoed by the brain |

Receivers ignore unknown fields. A message with a different `v` is rejected
(brain answers `hello` with `ok: false`; the game stops the session).

## Units and frames

- SI units: m, m/s, m/s², rad, rad/s, s.
- **Vehicle-local frame:** x forward, y left, z up (right-handed). All positions and
  velocities sent to the brain are in this frame, relative to the player vehicle's
  reference point. Absolute world coordinates are never relied on (BeamNG.Earth
  shifts the world origin while driving).
- Time: `t_game` = game simulation time (s). `t0`/`t_send` = sender's wall clock
  (s, float); only ever compared with the **same** sender's clock, so the two
  machines need no clock sync.

## Messages

### `hello` (game → brain)
Starts a session. The probe sends it until `hello_ack` arrives (max 5 tries, 400 ms
apart). The v0.2 link retries 5 times 0.4 s apart, then once per 5 s until `hello_ack`
arrives. The link sends no `state` or `event` before the acknowledgement and does not
buffer them. Session ids: the probe uses `<date>_<time>_<random>`, the link uses
`link_<timestamp>_<random>`.
```json
{"type": "hello", "v": 0, "seq": 1, "session": "20261121_153012_4821",
 "mod_version": "0.1.0", "game_version": "0.40.0.0",
 "vehicle": {"model": "etk800", "config": "vehicles/etk800/854t_A.pc"},
 "t_game": 512.34}
```

### `hello_ack` (brain → game)
```json
{"type": "hello_ack", "v": 0, "seq": 1, "session": "20261121_153012_4821",
 "ok": true, "brain_version": "0.1.0", "profile": null, "rate_hz": 20}
```
`ok: false` + `error` string if the version does not match. `profile` is the loaded
car profile name or `null` *(profiles: later)*.

### `ping` (game → brain) / `pong` (brain → game)
Round-trip latency measurement. The brain answers immediately.
```json
{"type": "ping", "v": 0, "seq": 7, "session": "…", "t0": 1700000000.123}
{"type": "pong", "v": 0, "seq": 5, "session": "…", "ping_seq": 7, "t0": 1700000000.123, "t_brain": 1700000312.456}
```
The game computes `rtt = now() - t0` with its own clock.

### `state` (game → brain, 20–50 Hz; the v0.2 link sends at most 20 Hz)
```json
{"type": "state", "v": 0, "seq": 1234, "session": "…", "t_game": 512.34, "t_send": 1700000000.5,
 "veh": {
   "speed": 31.2,
   "vel_local": [31.1, 0.4, 0.0],
   "acc_local": [-2.1, 6.8, 0.1],
   "yaw_rate": 0.42,
   "steer": -0.18, "throttle": 0.0, "brake": 0.35,
   "wheel_speeds": [30.9, 31.0, 31.6, 31.5],
   "gear": 4, "rpm": 5200, "damage": 0.0
 },
 "route": {
   "points_local": [[5.0, 0.1], [10.0, 0.4]],
   "half_widths": [3.5, 3.5],
   "speed_limits": [22.2, 22.2],
   "dist_to_goal": 4820.0
 },
 "others": [
   {"id": 17, "pos_local": [42.0, -3.4], "vel_local": [-20.0, 0.0], "len": 4.6, "wid": 1.9}
 ],
 "driver_override": false,
 "mode": "probe"}
```
- Any `veh` field the game cannot read is omitted (not `null`).
- `route` is omitted when no route is set. `points_local` are 2-D (x, y) in the
  vehicle-local frame, ordered along the route.
- `mode`: `probe` (phase-0 probe); `manual` / `starting` / `driving` / `stopping` /
  `parked` (v0.2 game-side state). The brain does not validate it. *(later)* `fallback`.
- Optional fields sent by the v0.2 link: `driver` (`ai` / `player`), `run_id`,
  `vframe` and `ge_frame`. `driver_override` is *(later)*.
- Keepalive state: if no new sample has arrived for 1 s, the link sends one `state` per
  second without `veh` and `route`: `{"type":"state", …, "mode":"manual","t_send":…,"idle":true}`.

### `cmd` (brain → game)
Answer to a `state`.
```json
{"type": "cmd", "v": 0, "seq": 1201, "session": "…", "state_seq": 1234, "t_brain": 1700000312.9,
 "mode": "echo", "steer": 0.0, "throttle": 0.0, "brake": 0.0,
 "target_speed": null, "debug": {}}
```
- `state_seq` = the `seq` of the `state` this command answers. The game measures
  state→cmd latency from it.
- `mode: "echo"` (v0.1): neutral command, **the game must not apply it.**
  *(later)* `mode: "drive"` commands are applied.

Game-side rules *(apply from phase 1 when commands are applied)*:
- Only the newest `cmd` is valid: a `cmd` whose `state_seq` is lower than the last
  applied one is dropped.
- Watchdog: no valid `cmd` within ~150 ms → fallback (game AI takes over or the car
  brakes in a controlled way).
- `driver_override: true` ends AI mode immediately, on the game side, without
  waiting for the brain.

### `probe_summary` (game → brain)
Short result of a phase-0 probe run (< 8 KB) so it is visible on the brain computer at once.
The full findings are written to a JSON file in the game's user folder.
```json
{"type": "probe_summary", "v": 0, "seq": 300, "session": "…",
 "summary": {"socket": "require('socket')", "rtt_ms": {"min": 1.2, "p50": 2.0, "p95": 4.1, "max": 9.8, "loss": 0.0},
             "route_points": 312, "map_nodes": 18234, "findings_file": "rajalla/probe/findings_20261121_153012.json"}}
```
The brain prints it and stores it; `summary` is free-form.

### `event` (game → brain)
A game-side event (the same record the game writes to its own log). Sent immediately,
at most 32 per frame; the rest are dropped and counted game-side.
```json
{"type":"event","v":0,"seq":42,"session":"link_…","event":"ai_on","t_send":1700000000.5,
 "data":{"ge_frame":1234,"ge_t":51.2,"veh_id":1001,"run_id":"…","ge_state":"driving"}}
```
No answer. Event names include `ai_start_sent`, `ai_on`, `ai_refused`, `override`,
`takeover_effective`, `stopping`, `parked`, `released`, `stopped`, `aggression`,
`arrival`, `ai_mode`, `route_done` (with `dist_to_goal` and `action` for the run's car), `route_continue`
(the game AI's route ended farther than 30 m from the goal and got the next route: `dist_to_goal`, `nodes`,
`source`, `tries`, `by`), `route_end_request`, `vehicle_error`, `status`, `vehicle_switch`,
`reclaim_sent` and `reclaim_skipped`. The game-log-only records (`log_dropped`,
`log_stats`, `link_stats`) are not sent. The `data` fields depend on the event;
receivers ignore unknown names.

### `bye` (game → brain)
Ends the session. No answer. Reasons used by the v0.2 link: `level_start`,
`vehicle_switch`, `mission_end`, `unload`, `probe`, `reconnect` (console) and `error`
(best effort after a network failure; a new session follows 5 s later).
```json
{"type": "bye", "v": 0, "seq": 301, "session": "…", "reason": "probe_done"}
```

## Brain-side behaviour

- One session per (source address, `session`). A new `hello` from the same address
  replaces the old session.
- Messages before `hello` (other than `hello`) are counted and ignored.
- Malformed JSON, missing `type`, or unknown `type` → counted, logged, never a crash.
- `event` is accepted, logged and printed as an INFO line (`data` truncated to 200
  characters); it is never answered. `state` is answered with `cmd` `echo`, whatever its `mode`.
- Status line: once per second (`--status-interval`, 0 = off) per session that received a
  `state` with `veh` since the last line or whose `mode` changed.
- Every received and sent message is appended to a JSON Lines log under `data/`.

## Versioning

Any change that a v0 receiver would misread bumps `v`. Adding optional fields does
not.
