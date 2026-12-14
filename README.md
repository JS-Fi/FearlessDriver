# Fearless Driver — a learning AI driver for BeamNG.drive

> A hobby project: how good a computer driver can be trained using BeamNG's real driving physics, when the goal is to drive as fast as possible toward a set destination while staying on the road and avoiding other traffic.

**License:** GNU General Public License v3.0 (see `LICENSE`). You may use, modify and share the mod; modified versions must be shared under the same license.

> **Heads-up:** this is 100% AI slop. Every line was written by AI coding agents (Anthropic's Claude and OpenAI's Codex), directed and play-tested by one hobbyist. If vibe-coded projects make you see red, turn back now.

**Quick install:** download the zip from [Releases](https://github.com/JS-Fi/FearlessDriver/releases), drop it into BeamNG.drive's `mods/` folder, bind two buttons and press one. Details below in *Installation and usage*.

**`brain/` is optional and does not drive. Despite the name, today it is a live log and log-analysis toolkit.** All driving happens inside the mod (Lua in the game): route, line, speed, overtakes and meetings. If you start `python3 -m brain`, it shows and records the car's live state over UDP; the `brain.acceptance.*` reports and `brain.dataset` analyse the game logs afterwards. The name comes from the original plan (a Python brain computing the commands); learned driving parts may come later.

---

## Installation and usage

Everything a player needs is in the mod zip. The Python brain, the development tools and the rest of this repository are for development only.

### Requirements

- BeamNG.drive 0.40 or newer (developed and tested on 0.40.x on a Linux PC; Windows should work the same but is untested).
- Any map with a road network: the Freeroam maps (e.g. Utah, West Coast USA) or BeamNG.Earth for real-world roads and long GPS routes.
- A controller button or key for the AI on/off action.

### Install

1. Download `fearless_driver_<version>.zip` from [Releases](https://github.com/JS-Fi/FearlessDriver/releases). Every release is an alpha.
2. Put the zip, **as it is (do not unzip)**, into the `mods/` folder of the game's user folder. The launcher's *Manage User Folder → Open* shows where it is; typically
   - Windows: `%LOCALAPPDATA%\BeamNG\BeamNG.drive\current\mods`
   - Linux (native): `~/.local/share/BeamNG/BeamNG.drive/current/mods`
3. Start the game and check under *Mods* that *Fearless Driver* is enabled.
4. Bind the actions: *Options → Controls → Bindings*, category *Gameplay*:
   - **Fearless Driver: AI on/off** (required): starts and stops the AI.
   - **Fearless Driver: menu** (recommended): opens the mod's page in the quick menu.
   - Optional: *Fearless Driver: level + / -* (the old aggression actions, same bindings) and *Fearless Driver: shadow log on/off* (logs what the own AI would decide while you drive).
5. Using a PlayStation controller through Steam? Turn Steam Input off for BeamNG (*Steam → Library → BeamNG.drive → Properties → Controller → Disable Steam Input*); otherwise the button presses may not reach the game.

To update, replace the zip with the new one. To uninstall, delete the zip; the folder `fearless/` in the user folder holds the settings, learned car profiles and logs and can be deleted too.

### Drive

1. Load a map and spawn a car.
2. Open the big map (**M**) and set a GPS destination.
3. Drive as you like, then press **AI on/off**. The AI takes the car and drives it to the destination as fast as the car and the road allow, through traffic, overtaking and avoiding obstacles. At the destination it stops and sets the handbrake.
4. **You can take over at any moment:** any steering, throttle or brake input of yours hands the car back to you at once. Pressing AI on/off again also stops the AI.

### Menu (Fearless Driver: menu)

The menu opens the *Fearless Driver* page of the quick menu (also found on its Sandbox page). The most useful items:

- **Driver: own AI / game AI.** The own AI is this mod's driver (default). The game AI is BeamNG's built-in AI with this mod's obstacle stop.
- **Level − / +.** The one driving level, 30–150 % in 10 % steps, default 100 % (the learned Fearless). Above 100 % the own AI tries to exceed its limits on purpose in some passes and learns from it (calmer levels below 100 % follow in a later version; for now they drive as 100 %). The game AI's aggression follows the level (30 % = 0.3, 100 % = 0.6, 150 % = 1.0). The level is changed while driving too.
- **Driving line: shown / hidden.** Draws the planned line and the point where the AI plans to stop.
- **Line choice: full road / road centre.** The own AI cuts bends across the full road width when no traffic is in sight, or keeps to the centre line.
- **Obstacle detection / Obstacle evasion: on / off.** Detection stops for obstacles on the road; evasion drives around them when there is room.
- **Profile car.** Measures the car's grip with test manoeuvres in an open, flat area (optional; the own AI also learns while it drives).
- **Forget this car's learning.** Resets what the own AI has learned about the current car configuration.

The full menu reference is in section 14 (*Developer workflow*, the Menu table).

### Good to know

- **It is an alpha and it is bold on purpose.** It drives at the limit, overtakes eagerly and will sometimes crash or stop where it does not need to.
- **It learns each car.** Grip, braking and gears are learned per car configuration and per surface, so the first runs with a new car are more careful. Learned profiles live in `fearless/profiles/` in the user folder.
- **Frame rate matters.** The obstacle scan casts a fixed number of rays per frame, so the top speed it allows grows with fps (about 425 km/h at 50 fps on asphalt).
- **Logs grow.** Every session writes a log to `fearless/logs/` in the user folder; delete old ones now and then.
- **Gearboxes:** the own AI shifts manual and sequential gearboxes itself when the game's automatic clutch is on; with an automatic it uses D.

## 1. Goal

- The player drives normally and presses a button, and the AI takes the car and drives it to the set destination (e.g. a BeamNG.Earth GPS route).
- The AI drives **as fast as the car can take**: staying on the road, avoiding other traffic and not crashing.
- The AI learns **per car**, from data, where the car's grip limit lies. Crashes, off-road excursions and spins are data about failure.
- Any steering or pedal movement by the player returns control to the player immediately.

### Non-goals (at least at first)
- Learning from camera images. The game's "privileged" mode is used: the road graph, vehicle positions and sensors. The AI sees the positions and speeds of all cars from the game (including an oncoming car behind a truck); this "better than the player" perception is accepted.
- Obeying traffic rules. The aim is to drive fast, not legally. A rules mode can be added later. At junctions there is no right of way, only timing (before or behind); overtaking on the inside of a bend or across a solid line is allowed when visibility is sufficient.
- Multiplayer.

---

## 2. Environment

| Part | Choice | Notes |
|---|---|---|
| Game | BeamNG.drive 0.40 (Steam) | BeamNG.Earth is built for drive, not for tech |
| Map | BeamNG.Earth + stock maps | Earth builds the game's road graph from real roads, so the game AI and traffic work |
| Game machine | Any PC that runs BeamNG.drive (Windows or Linux) | Game, physics, rendering and the mod, which does all the driving |
| Brain / analysis (optional) | Any computer with Python 3.11+, the same PC or another one | Live telemetry, log reports, datasets; later training |
| Connection (optional) | localhost or local network, UDP | Only for the live brain link. On another computer a cable is better than Wi-Fi |

BeamNG.tech + BeamNGpy is a fallback for heavy automated training on stock maps. Notes:
- Tech is a separate install and lags behind drive in version.
- The BeamNGpy version is chosen according to the tech version.
- Earth does not necessarily work in tech.

---

## 3. Architecture

```
┌──────────────── Game PC (Windows or Linux) ─────────────────┐
│ BeamNG.drive (+ BeamNG.Earth, optional)                     │
│                                                             │
│  ┌─ GE Lua extension ───────────┐  ┌─ Quick menu ─────────┐ │
│  │ state: MANUAL / AI           │◀─│ AI on/off, settings  │ │
│  │ route from the road graph    │  └──────────────────────┘ │
│  │ other vehicles, logs         │                           │
│  │ UDP link (optional) ──────────────────────┐              │
│  └──────────────┬───────────────┘            │              │
│                 │ queueLuaCommand            │              │
│  ┌──────────────▼───────────────┐            │              │
│  │ Vehicle Lua extension        │            │              │
│  │ own AI: line, speed, traffic,│            │              │
│  │ overtakes, obstacles, gears, │            │              │
│  │ grip learning                │            │              │
│  │ steering / throttle / brake  │            │              │
│  │ player input → hand back     │            │              │
│  └──────────────────────────────┘            │              │
└──────────────────────────────────────────────┼──────────────┘
                                               │ UDP: car state (optional)
┌──── Same PC or another computer (optional) ──▼──────────────┐
│ brain/ – Python: live log, log reports, datasets            │
│ (does not send driving commands)                            │
└─────────────────────────────────────────────────────────────┘
```

The original plan had the brain compute the driving commands over UDP. Today the mod drives on its own inside the game, and the brain only observes and analyses; see 4.2.

### Principles
1. **Safety stays in the game.** The Lua mod never blindly trusts the network. If no command arrives within about 150 ms, it falls back to a fallback mode: the game's own AI takes control or the car brakes in a controlled way.
2. **Navigation is a solved problem.** The route is taken from the game's road graph. The part to be learned is local driving at the limit and evasive manoeuvres.
3. **All observations are relative to the car.** Earth moves the world origin during a run, so absolute coordinates jump.
4. **The brain is location-independent.** The same protocol works on localhost on the game PC and over the local network from another computer.
5. **Dependence on Earth is kept to a minimum.** Earth is in beta and updates almost daily. Only the game's standard road graph and, where needed, Earth's route are used, not its internal structures.

---

## 4. Components

### 4.1 Lua mod (`mod/`)
Starting points, to be checked against the game's source code (the `lua/` folder in the game installation):

| Need | Probable location | Status |
|---|---|---|
| GE extension | `lua/ge/extensions/fearless/*.lua` | to check |
| Vehicle extension | `lua/vehicle/extensions/fearless/*.lua` | to check |
| UI app | `ui/modules/apps/FearlessDriver/` | to check, Vue-based UI (0.37+) |
| Road graph | `map.getMap()` (nodes + links, widths) | to check |
| Player car | `be:getPlayerVehicle(0)` | to check |
| Sensors | `electrics.values`, `obj:getVelocity()`, `sensors.gx/gy/gz` | to check |
| Control | `input.event("steering"/"throttle"/"brake", …)` | to check |
| Game's own AI | `ai.setMode`, `ai.setAggression`, `ai.setSpeedMode` | to check |
| UDP | LuaSocket in the game's Lua environment | **to be investigated first** |
| Earth GPS route | Earth's mod / the game's navigation route | **to be investigated from the Earth repository** |

### 4.2 `brain/` — optional live log and log analysis (does not drive)
- `server.py`: UDP server that receives the car's state while you drive and logs it with latency (protocol in [docs/protocol.md](docs/protocol.md)). It sends no driving commands; the mod works the same without it.
- `acceptance/`: offline reports over the game logs: `score`, `meets`, `overtakes`, `bends`, `laps`, `maneuvers`, `tune`, `cost` (`python3 -m brain.acceptance.<report> data/pc/logs --all`).
- `dataset/`: builds a training dataset from the logs (`python3 -m brain.dataset`), for learned parts later.
- The planned planner, control, traffic and profile modules of the original design live in the mod instead (Lua).

### 4.3 Training and analysis (`training/`, planned — not in the repo yet)
- The grip limit is fitted from test-manoeuvre data.
- A predictor model for loss of control.
- Later, reinforcement learning on top of the classical controller (residual policy).
- Log visualisation (g-g diagram, track, slides).

---

## 5. Protocol (v0)

UDP + JSON. Simple at first; later switched to MessagePack or binary if needed.

**Game → brain (`state`, 20–50 Hz)**
```json
{
  "type": "state", "seq": 1234, "t_game": 512.340,
  "veh": {
    "config": "etk800/sport_M",
    "speed": 31.2,
    "vel_local": [31.1, 0.4, 0.0],
    "acc_local": [-2.1, 6.8, 0.1],
    "yaw_rate": 0.42,
    "steer": -0.18, "throttle": 0.0, "brake": 0.35,
    "wheel_speeds": [30.9, 31.0, 31.6, 31.5],
    "gear": 4, "rpm": 5200,
    "damage": 0.0
  },
  "route": {
    "points_local": [[5.0, 0.1], [10.0, 0.4], "..."],
    "half_widths": [3.5, 3.5, "..."],
    "speed_limits": [22.2, 22.2, "..."],
    "dist_to_goal": 4820.0
  },
  "others": [
    {"id": 17, "pos_local": [42.0, -3.4], "vel_local": [-20.0, 0.0], "len": 4.6, "wid": 1.9}
  ],
  "driver_override": false
}
```

**Brain → game (`cmd`)**
```json
{
  "type": "cmd", "seq": 1234, "t_brain": 1700000000.123,
  "steer": -0.21, "throttle": 0.0, "brake": 0.42,
  "target_speed": 27.5,
  "debug": {"a_lat_limit": 8.9, "mode": "corner_entry"}
}
```

**Rules**
- On the game side only the latest `cmd` is valid. A command whose `seq` is too old is rejected.
- Watchdog: if no new command has arrived within about 150 ms, the game switches to the fallback mode.
- `driver_override: true` → AI mode ends immediately.
- The handshake (`hello`) contains the protocol version and the car configuration, so that the brain loads the right profile.

---

## 6. Data collection and labelling

### 6.1 Logs
- Samples are saved at 20 Hz (route preview every 5th sample, numbers to 3 decimals), events always immediately; `input` is plain numbers per channel and `input_meta` ({filter, source}) only for changed channels (all five in the first sample after a reset), to a file (JSON Lines at first, Parquet later): the whole `state` + `cmd` + who was driving (player / AI / game AI).
- Written to the game's user folder and copied to the development computer for analysis.

### 6.2 Event detection
| Event | Condition (initial guess, to be tuned) |
|---|---|
| Collision | `damage` change > threshold within one tick |
| Off-road | distance from the route centre line > lane half-width + margin |
| Spin / loss of control | yaw rate deviates from the expected value for the steering angle by > threshold, or slip angle > threshold |
| Grip lost | wheel speed difference (slip) > threshold continuously |

### 6.3 Labelling
- **The moment of the crash is too late a signal.** The 1–3 s preceding an event are labelled as "too much" data.
- Crashes are separated by cause:
  - **grip**: off-road or spin without another party → tells about the car's limits
  - **traffic**: a hit on another car → tells about anticipation, not grip
- A successful run close to the limit is the most valuable data.

---

## 7. Learning approach

### 7.1 Phase A – car profile (grip limit)
Automatic test manoeuvres on a flat area (e.g. Gridmap):
- circle driving at increasing speed → maximum lateral acceleration as a function of speed
- full braking from different speeds → maximum deceleration
- full accelerations → traction limits
- fast steering movements → response time, yaw-rate gain

The result is a **g-g-v diagram** (friction ellipse as a function of speed) and a response model. The profile is saved as JSON per configuration, because even the same car with different tyres is in practice a different car.

### 7.2 Phase B – classical driving at the limit
- Speed profile from the route curvature: `v_max(s) = sqrt(a_lat_max(v) / |κ(s)|)`, followed by a forward and backward pass with braking and acceleration limits.
- Aggressiveness × limit is driven (e.g. 0.7–0.95).
- Steering: pure pursuit → Stanley → MPC.
- Avoidance: prediction of other cars at constant speed, and a lateral offset is added to the route or speed is reduced.

### 7.3 Phase C – learned parts
1. **Loss-of-control predictor:** model (state, command) → P(control is lost within the next N s). Works as a safety limit for the planner.
2. **Residual RL:** a reinforcement-learning policy learns corrections on top of the classical controller.
   - Reward: progress along the route per unit of time.
   - Penalties: off-road, damage, hard sliding.
   - A run ends on a crash.
3. Training on stock maps. The Lua mod can itself reset and teleport the car, so an automatic trial-and-error loop is possible in drive too, without BeamNGpy.

### 7.4 Phase D – Earth
- On Earth the car is driven, not heavily trained: the world is streamed from the network, and resetting is not fast.
- **Surface calibration:** a short test series on Earth (e.g. a circle in a car park) and scaling the profile according to the surface's grip.
- The player's own driving is collected as extra data to refine the profile.

---

## 8. Phases and milestones

| # | Phase | Done when… |
|---|---|---|
| 0 | **Investigations** | UDP works from the game's Lua; the road graph and Earth's GPS route can be read; control inputs work |
| 1 | **Mod skeleton** | UI button, MANUAL/AI state machine, control returns on player input, data logger |
| 2 | **MVP: game AI + tuning** | The game's own AI drives the Earth route; the mod tunes aggressiveness/speed cap in real time |
| 3 | **Car profiling** | Automatic test manoeuvres on Gridmap → profile JSON for one car |
| 4 | **Own controller (Lua, localhost)** | Own speed + steering drives a stock-map route without traffic |
| 5 | **Brain on another computer** | The same controller in Python on another computer over UDP; watchdog tested by cutting the network |
| 6 | **Traffic** | Avoidance works in the game's traffic; crashes are classified |
| 7 | **Learned parts** | Loss-of-control predictor + residual RL on stock maps |
| 8 | **Earth** | Surface calibration, long runs on real roads, comparison |

---

## 9. Metrics – "how good will it get?"

Reference points on the same route and car:
1. the game's own AI at different aggressiveness levels
2. the player
3. own controller (phase B)
4. own controller + learned parts (phase C)

| Metric | Description |
|---|---|
| Time to finish | the main speed metric |
| Events / 100 km | crashes, off-road excursions, spins (classified) |
| Limit utilisation | mean and peak |a| / the profile's limit in bends |
| Success rate | runs to the finish without events |
| Control returns | how often the watchdog or the player had to step in |
| Transferability | does the profile work on another map / on Earth without retraining |

Standard routes are kept as a test set: a few stock-map routes and a few Earth routes (e.g. a familiar road from the home area).

---

## 10. Directory structure

```
fearless/
├── README.md · HANDOFF.md (current state) · PROGRESS.md (history)
├── CHANGELOG.md              # version history
├── docs/
│   ├── v0.2-plan.md          # v0.2 plan and interfaces
│   ├── v0.3-plan.md          # v0.3 plan (own driver, profiling, learning)
│   ├── protocol.md           # exact description of the protocol (v0)
│   ├── findings.md           # results of the investigations and observations of the game
│   ├── api-notes.md          # API investigation
│   ├── release-notes.md      # detailed per-version notes (0.4.14 and earlier)
│   └── acceptance-tests.md   # in-game acceptance tests per version
├── mod/fearless_driver/      # → <user folder>/mods/unpacked/fearless_driver/ (tools/sync_mod.sh)
│   ├── scripts/fearless/modScript.lua             # loads the extensions
│   ├── lua/ge/extensions/fearless/
│   │   ├── main.lua          # fearless_main: state, actions, route, notifications
│   │   ├── log.lua           # fearless_log: JSONL log
│   │   ├── link.lua          # fearless_link: optional brain link
│   │   └── net.lua, util.lua # UDP and helper functions
│   ├── lua/ge/extensions/core/input/actions/fearless.json   # bindable actions
│   └── lua/vehicle/extensions/fearless/
│       ├── vdrive.lua        # fearless_vdrive: driving loop, handover, watchdog
│       └── vinput.lua        # fearless_vinput: player input detection
├── brain/                    # Python live log + log analysis (stdlib only): server, protocol, acceptance, dataset
├── tests/                    # Python tests (test_*.py) and tests/lua/ (fake game + Lua tests)
├── tools/                    # sync_mod.sh, fetch_logs.sh, fetch_game_lua.sh, fake_game.py, local.env.example
├── reference/                # the game's Lua source (ignored by git)
└── data/                     # .gitignore – logs
```

Coming later: `brain/planner`, `control`, `traffic`, `profiles`, `training/` and the UI app `ui/modules/apps/FearlessDriver/` (do not exist yet).

---

## 11. Risks

| Risk | Impact | Mitigation |
|---|---|---|
| The game's Lua has no usable UDP | The brain cannot reach the other computer | Investigated first; fallback is a file-based or TCP bridge, or the brain entirely in Lua |
| Earth's GPS route cannot be read | Setting the destination becomes harder | Own map/click feature on top of the road graph |
| Earth changes constantly | The mod breaks on updates | Dependence only on the game's road graph |
| Wi-Fi latency spikes | Jerkiness or a safe state at the limit | Cable, watchdog, smoothing on the Lua side |
| Reward hacking (RL) | Shortcuts across grass, pushing traffic | Strict on-road definition from the road graph, damage penalty, traffic collision = failure |
| Surface grip on Earth differs | Profile too optimistic | Surface calibration, conservative initial aggressiveness |
| Overfitting to one map or route | Poor generalisation | Test set from several maps |

---

## 12. Open questions (phase 0)

- [ ] Is LuaSocket (UDP) available in GE and/or vehicle Lua in drive 0.40? To which address can it be bound?
- [ ] How does Earth store the GPS route set on the M map, and can another mod read it?
- [ ] Which road graph fields are available in Earth (width, lanes, speed limit)?
- [ ] The best way to detect player input during AI mode (controller, keyboard, wheel)?
- [ ] Latency and frequency of communication between vehicle Lua and GE Lua?
- [ ] Does the game's own AI expose the path it plans, which could be used as a reference?
- [ ] The licence terms of Earth and BeamNG mods, if the project is published.

---

## 13. Sources

- BeamNG documentation: https://documentation.beamng.com/
- BeamNGpy (fallback for training): https://github.com/BeamNG/BeamNGpy
- BeamNG.gym (Gymnasium environments, an example of an RL setup): https://github.com/BeamNG/BeamNG.gym
- BeamNG.Earth: https://sourceforge.net/projects/beamng-earth/ (source code on GitHub)
- The game's own Lua source: `<BeamNG-install>/lua/` – the best documentation for internal APIs
- API investigation from public sources with confidence levels: [docs/api-notes.md](docs/api-notes.md)

---

## 14. Status and running

**Version 0.4.15 — fast-car meetings, verge tolerance, junction deadlock and route laps (not yet tested in game).** The speed cap for a fast car's meeting is relaxed between a 0.6 and 0.8 m body gap, and the car no longer brakes needlessly for every oncoming car. The full-road-width line is used only when there is enough clear view to return to its own lane. A brush against the verge during an overtake or an evasion no longer stops the car over a few centimetres. A dead end at a junction retries reversing. A shift of the coordinate system keeps the traffic clock so that overtakes continue. Earth routes get an identifier and a lap report (`brain.acceptance.laps`), and lane changes are logged as `maneuver` rows (`brain.acceptance.maneuvers`).

**Version 0.4.39 (alpha, not yet tested in game):** smoother lane changes without a sudden steering jerk, and a pass blocked by an oncoming car leaves the oncoming lane by the earlier way (on ahead or back behind the passed car) without stopping or swinging out there. 0.4.38: no throttle/brake pumping behind a slow or standing car, a pass never stops in the oncoming lane, no pass is started into a blind bend only to be aborted, no lane change right behind a car just ahead in that lane, and a slow crossing car turning away no longer stops the car. 0.4.37: smoother lane changes and bolder overtakes and cornering that scale with the driving level, no steering wobble at crawl speed, no pedal pumping in narrow-road meetings, a slow car drifting into the lane is braked for, and an obstacle that drops out of the scan for a moment is still stopped for. 0.4.36: the encounter summary logs near-miss surrogates, escalation level 3 crawls over a low static obstacle, three crash knobs learn in shadow, the learner takes a continuous near-miss severity, below 100 % driving level the car drives calmly at road pace and passes only with more sight (30-40 % never overtakes a moving car), and after a lost pass the car returns at once when the way back would be too late. 0.4.35: after a long wait behind standing cars the car may use more of a flat shoulder to get past, and a yield to a slowly crossing car no longer drops for a moment and leaves the car unable to stop. 0.4.34: the length of a long pass is drawn only among the lengths that fit, and a far oncoming car no longer stops a pass from being free. 0.4.33: the car eases aside within its lane for an oncoming car that is too close laterally (swerve on by default), a car that is frozen but reports a speed counts as standing, the route is kept on a backwards reset, a side-flip draw that cannot happen is redrawn as the k knob, the learn report shows calibration, and the experiment share at 110 / 130 / 150 % is 0.4 / 0.6 / 0.7. 0.4.32: no brake chatter for a wide oncoming car that keeps its lane, and a pass of two cars can drop into the gap between them when an oncoming car appears. 0.4.31: after a data mode reset backwards the car keeps its route to the original goal instead of a random detour. 0.4.30: the wait behind a standing car is timed reliably, so the tighter squeeze and the wider shoulder of 0.4.29 come after about 10 and 17 s as meant. 0.4.29: after a longer wait behind a standing car, the car may squeeze past more tightly or use a little more of a level shoulder. 0.4.28: a car standing across the lane after a crash is passed like a parked car instead of being waited behind. 0.4.27: on wide multi-lane roads the car can use its whole own side (the width cap follows the map's lane counts). 0.4.26: on gravel and dirt the grip estimate now rises from slides the car recovers from and from clean ABS braking, instead of staying at a cautious start value; the after-drive learning check no longer rejects a better model on a skewed comparison. 0.4.25 added the driving level above 100 % with bend overshoot experiments, near-side passes on a flat grass, gravel or dirt shoulder, and no phantom full stop for a far car just respawned by traffic.

**Version 0.4.23 (alpha, not yet tested in game):** the pass model now learns which side to pass on (oncoming lane or near-side shoulder) and how boldly to start. Learning runs after a drive with `tools/learn_after_drive.sh`; a new model drives only after it has beaten the current one in data mode (champion and challenger), and only the learned file `passnet_weights.lua` goes to the PC automatically (`tools/deploy_learned.sh`). The full list is in [`CHANGELOG.md`](CHANGELOG.md).

**Version 0.4.22 (alpha, not yet tested in game):** passes at motorway speed start early: a pass line's ground check gets more rays the faster the car goes, so it is ready in ~0.3 s instead of 1.5–2 s; the car being passed no longer causes a short needless brake once the own car is beside it.

**Version 0.4.21 (alpha, partly tested in game):** a trained pass model (`brain/learn/`, weights in `lua/common/fearless/passnet_weights.lua`) helps decide when to overtake, inside the rules' hard limits; data mode off = drives as learned, data mode on = also experiments. Delete the weights file to drive by the rules alone. Since 0.4.23 the weights file is retrained and promoted with `tools/learn_after_drive.sh` (champion/challenger). Also new: motorway lane choice, closer following, passing with momentum and passing over the near-side shoulder (the last one in the simulation only so far); the full list is in [`CHANGELOG.md`](CHANGELOG.md).

**Version 0.4.20 (alpha, not yet tested in game):** bends on cambered roads are read on their real height difference (no false braking on a sloped straight); data mode picks its next target ahead of the car; the overtakes report recognises left-hand traffic; bolder passing (a committed pass's return is not aborted by a freshly seen car); narrow meetings are driven past slowly at the road's edge when the oncoming car fits instead of stopping dead; and data mode explores bolder passes and tighter meetings in about one case in five, logged per decision for the neural-network dataset.

**Version 0.4.19 (alpha, not yet tested in game):** a data-collection mode (key, saved setting, default off) that keeps the own AI driving unattended by restarting after a stop and recovering a stuck or damaged car; narrow-road standoffs squeeze past, wait for a parked car or reverse to a wider spot; a speed cap at full steering lock and no throttle in the air; overtakes that hold their speed, wait for a braking lead and stop refusing the same pass; sharp turns judged by the road's own arc; and quicker acceleration on fast roads.

**Version 0.4.18 (alpha, not yet tested in game):** a sharp blind turn on an empty road is driven on the full-width arc instead of stopping, a refused turn entry retries or backs up before parking, overtakes hesitate less (a window rebuild keeps a prepared pass, a started pass goes back only for a real threat), and more learning data: mark keys for good/bad moments, the owner's own meetings in the shadow log, a per-source dataset split, stop/slowdown episodes with causes and per-section frame spike counts.

**Version 0.4.17 (alpha, not yet tested in game):** fixes for three permanent stops found in the 0.4.16 game test: creeping past a standing car that pokes into the own lane beside a full oncoming queue, sidestepping onto level ground in a narrow dirt-road standoff, no false loss-of-control stop in a slow hairpin, and a bounded recovery (drive on) after a loss-of-control stop.

**Version 0.4.16 (alpha):** per-frame cost profiling (`cost` log rows every 10 s from the GE and vehicle Lua VMs, report `python3 -m brain.acceptance.cost`), and a gentler pass return with a curvature limit when the oncoming lane is clear or the meeting is at least 3 s away.

Detailed notes for 0.4.14 and earlier: [docs/release-notes.md](docs/release-notes.md). Version history: [CHANGELOG.md](CHANGELOG.md). In-game acceptance tests per version: [docs/acceptance-tests.md](docs/acceptance-tests.md).

| Part | Where | Running / tests (in the repo root) |
|---|---|---|
| Driving mod (Lua) | `mod/fearless_driver/` | `luajit tests/lua/run_tests.lua` (fake game, does not need the game) |
| Live log and log analysis (Python 3.11+, stdlib only) | `brain/` | `python3 -m brain` · tests `python3 -m unittest discover -s tests` |
| Network test without the game | `tools/fake_game.py` | `python3 tools/fake_game.py --host <brain computer IP>` |
| Sync to the PC (SSH + rsync) | `tools/*.sh` | `tools/sync_mod.sh`, `tools/fetch_logs.sh`, `tools/fetch_game_lua.sh` (settings in `tools/local.env`) |

- Results of the investigations and preparations: [docs/findings.md](docs/findings.md)
- v0.2 plan: [docs/v0.2-plan.md](docs/v0.2-plan.md)
- v0.3 plan: [docs/v0.3-plan.md](docs/v0.3-plan.md), obstacle evasion [docs/v0.3.3-evasion-plan.md](docs/v0.3.3-evasion-plan.md), top speed [docs/v0.3.4-topspeed-plan.md](docs/v0.3.4-topspeed-plan.md), grip learning and gears [docs/v0.3.5-grip-plan.md](docs/v0.3.5-grip-plan.md), driving line [docs/v0.3.6-line-plan.md](docs/v0.3.6-line-plan.md), car profiling [docs/v0.3.7-profiling-plan.md](docs/v0.3.7-profiling-plan.md)
- v0.4 plan (traffic awareness): [docs/v0.4-traffic-plan.md](docs/v0.4-traffic-plan.md)
- Protocol: [docs/protocol.md](docs/protocol.md)
- Development tools: Python 3.11+ and LuaJIT (e.g. `brew install luajit` on macOS or the `luajit` package on Linux).

### Developer workflow (game PC + separate development computer)

**Once:**

1. Preparations as in the investigation: SSH to the PC, `tools/local.env`, the development computer's firewall prompt (see [docs/findings.md](docs/findings.md) → "Once: preparations").
2. Bind the actions: Options → Controls → Gameplay → *Fearless Driver: AI on/off* and *Fearless Driver: menu* → e.g. PS4 controller buttons. Optionally *Fearless Driver: level +* and *Fearless Driver: level -* (the actions keep their old ids, so existing bindings survive). The mod does not provide default bindings.
3. Brain link address (optional): the file `fearless/config.json` in the game's user folder on the PC (the same folder as `BEAMNG_USER_DIR` in `tools/local.env`; logs go to the same `fearless/` folder). Contents `{"host": "192.168.1.10", "port": 47800}` — the brain computer's IP as numbers, `port` is mandatory. Without the file the link is off and AI driving still works. The file can be created from the development computer with one command in the repo root:

   ```bash
   source tools/local.env && ssh -o AddressFamily=inet "$PC_USER@$PC_HOST" "mkdir -p '$BEAMNG_USER_DIR/fearless' && printf '%s\n' '{\"host\": \"192.168.1.10\", \"port\": 47800}' > '$BEAMNG_USER_DIR/fearless/config.json'"
   ```

   In addition: from the Lua console (GE - Lua) the address can be changed for this game session: `fearless_link.connect("192.168.1.10", 47800)`; `fearless_link.reconnect()` reads the file again.
4. Turn Steam Input off for BeamNG: Steam → Library → BeamNG.drive → Properties → Controller → *Disable Steam Input*. If Steam takes over the PS4 controller, the game sees the controller but the inputs do not reach the game (observed on 22 Nov).

**Every time:**

1. Development computer (optional): the brain in the repo root `python3 -m brain` → a status line once a second while running.
2. Development computer: `tools/sync_mod.sh` when the mod has changed (copies the mod to the game PC over SSH; the PC must be on).
3. PC: BeamNG.drive, the *Fearless Driver* mod enabled (Mods), Freeroam Utah or West Coast USA.
4. Set the GPS destination on the big map (M), drive normally and press the bound button.
5. Finally, on the development computer: `tools/fetch_logs.sh` → logs to the folder `data/pc/logs/*.jsonl`.

**Menu (*Fearless Driver: menu*):** opens the *Fearless Driver* page of the game's quick menu (radial menu); the same page is also found on the quick menu's Sandbox page. A second press closes the menu.

| Item | What it does |
|---|---|
| Start AI / Stop AI | Starts or stops the selected driver (same as the AI on/off button) |
| Driver: own AI / game AI | Changes the driver starting from the next run |
| Level − / + (both drivers) | The driving level (30–150 %, step 10 %, default 100 %): above 100 % the own AI experiments in passes and meetings (share and sight scales by level; 110 % = the old data mode's experiments); the game AI's aggressiveness follows (0.3–1.0) |
| Driving line: shown / hidden | Draws the route the AI follows and the point where it intends to stop |
| Line choice: full road / road centre (own AI) | The own AI straightens bends across the full road width (default) or drives the road centre line as in 0.3.5. From the next run |
| Obstacle detection: on / off | Obstacle detection from the next run (default on) |
| Obstacle evasion: on / off (own AI) | The own AI goes around an obstacle (at most 40 m long) if it fits past; when off, it stops in front of the obstacle as in 0.3.2. From the next run (default on). Requires obstacle detection |
| Profile car / Stop profiling (own AI) | Measures the car's grip with test manoeuvres in an open, flat area (car stationary, AI stopped, traffic off, no other cars within 300 m). The mod checks the area with rays and drives the manoeuvres that fit: M1 steering, M2 acceleration–braking on a straight, M3 grip circles 20/40/80/150 m. Between manoeuvres the car is repaired and moved to the start position (*"returning to the start"*). During profiling the item is *Stop profiling*; results up to that point are kept. Takes about 5–8 min |
| Profile: none / Profile: *N* runs, *X* km | State of the car's learning profile: number of runs and kilometres driven. Selecting the item shows a notification with the car's name, the learned surfaces and confidence, and the number of learning events for the own AI and the game AI. After profiling, the notification also shows the time of the latest profiling and the lateral grip limit. *Profile: none* if there is no profile (*"no profile for this car"*) |
| Forget this car's learning | Resets this car's profile (this exact configuration) to defaults. Does not work while the AI is driving (*"Fearless Driver: stop the AI first - the learning was not forgotten"*); on success *"Fearless Driver: <car> - learning forgotten"* |

Settings persist across game sessions in the file `fearless/settings.json` (the same user folder as `config.json`). Learned profiles are saved in the files `fearless/profiles/<car model>/<hash>.json` in the same user folder (hash = the car's configuration; all part and tuning changes, including tyre pressures, make a new profile).

**Limitations (0.3.6):**
- **Grip learning:** the limit is first computed from the game's friction estimate (at most 70 %) and rises toward a hundred and beyond only as the car actually holds; the driving level (menu) now replaces the old limit cap. Passive learning needs bends, braking and acceleration where the limit constrains: on a gentle route the limit does not learn and does not rise over time (the log states the reason). The limit search is bold (10 % steps, only in slow bends below about 180 km/h), so several slides may occur; after a slide the limit falls immediately and the search pauses.
- **A wrongly learned limit** can lead to leaving the road. Mitigation: a slide and an early abort cut the estimate immediately, traction control and counter-steering remain, and the cap and *Forget this car's learning* are available. Damage freezes learning: a damaged car is not learned from, and the estimates it lowered are not saved.
- **Changing surface** (e.g. from asphalt to sand): learning is per surface, and the limit changes only when the wheels are on the new surface. The material is not seen in advance, so when coming onto a slippery surface the speed is at first still according to the previous surface; the stopping guarantee is conditional on the surface as before.
- Ctrl+R (run reset) loses the latest at most 30 s of learning, because the profile is saved every 30 s and at the end of a run.
- Stopping ability and the obstacle stop do not learn to be faster, only slower (brakes heating up, a braking shortfall). The models for brakes, driving resistance and sand slip are only measured and logged, and do not control the car.
- **Gears:** the own AI shifts only in manual and sequential cars where the game's automatic clutch is on. In an automatic, DCT and CVT car the gearbox is realistic and the game's own automatic shifts in the D or S position of the selector (S is kept if it was selected before the run; otherwise D, and the original position is restored when stopped at the end of the run; `gear_mode` = auto in the log). In an electric car and with the automatic clutch off the own AI uses the arcade gearbox as before. Low-range gears and special gearbox modes are ignored. A fault (the gear does not change, the engine stalls or over-revs) → arcade until the end of the run. For the duration of the run the gearbox is set to the realistic mode and restored at the end.
- **Shift inhibit in a bend:** a shift is not made when lateral load is over half of the limit (a break in drive in a bend would be a risk), so a bend may be entered in too high a gear. The over-rev protection still always shifts. The start gear is learned per surface (e.g. 2nd on sand).
- If the own AI is started with a manual car that is coasting in neutral, the run uses the arcade gearbox to the end (in the log `gear_fallback` with the reason `neutral`): in neutral the revs do not show which gear would suit the speed. Start the run from a standstill or with a gear engaged.
- The fake car is not the game: the learning and gear tests have been run with a fake car (no game), so a real car's behaviour (gearbox, engine braking, brake heat) is verified only in a game test.
- **Driving line (0.3.6):** the line is the minimum-curvature line within the road edges, not a time optimum: on the fake car (no game) full road is only about 3 % faster than the centre line (the target was 5 %), and in long bends the line may be slightly slower than ideal. In sharp bends the line computation is approximate. The width is at most 6 m from the centre line in either direction, and the limit narrows by a 0.4 m margin and by the tracking error (at least 0.2 m, growing according to what is measured during the run).
- **Road edge:** the edge probe sees only the shape of the terrain (ditch, kerb, step, no ground), not the material: flat grass or gravel next to the road can look like road until the wheels feel a different material (then that side's margin grows by 0.3 m). When the line exceeds the given road width twice in 10 s, the own AI drives the centre line to the end of the run (*"road edge unclear"*). An unprobed edge does not widen the line, so at the start of a run and at high speed the line may be narrower. BeamNG.Earth's road width may be wrong; the edge probe and the guard mitigate this, but cutting onto the verge is possible.
- **Limit search on the full-road line** narrows the outer edge of the bend by 0.65 m for the duration of the search, so during the search the line is slightly narrower.
- **Thin margin:** the counter-steer test (the rear steps out in a bend) passes narrowly on the fake car (slip angle about 18°); the behaviour of a rear-wheel-drive car is verified in a game test.
- The game AI does not avoid other cars but stops for an obstacle. The own AI drives in traffic from 0.4.0 onward (see *Traffic (0.4.0)* below); profiling still refuses if traffic is on (*"traffic is on - profiling not started"*).
- Changing the driver, obstacle detection, obstacle evasion and the line choice (*Line choice*) takes effect from the next run. The level and the driving line change immediately. Data mode is now only auto recovery (restart, repair, new destinations); the experiments come from the level.
- Obstacle detection sees at most 1.5 km ahead. With obstacle detection on, the own AI drives at most at the speed at which it has time to confirm an obstacle and stop with an emergency brake. At most 200 rays are fired per frame, so the reach, and thus the top speed, depends on the frame rate: on asphalt 24 / 50 / 60 fps → about 80 / 118 / 129 m/s (about 290 / 425 / 465 km/h); less on gravel. A sustained fps drop lowers the speed in about a second, a single hitch does not. An obstacle is stopped for calmly when it fits, otherwise braking is as hard as needed (on asphalt at most about 0.8 g). A car without ABS or with weak brakes may brake more weakly than planned (part 3 of profiling measures the real braking). The car knows only the surface under it: if the road becomes more slippery (e.g. from asphalt to gravel) between the car and the obstacle, the hard stop may fall short.
- The game AI has no speed cap; if it drives faster than the radar reach, it may detect an obstacle too late (if its own stop brakes at about 0.8 g, at lower speeds it has time).
- If the obstacle scan fails during a run, the own AI stops in a controlled way (*"Fearless Driver: obstacle scan failed, stopping"*), because speed is sized on the radar. The game AI continues.
- BeamNG.Earth: the map loads during the run. If poles or signs appear only closer than the radar reach, a distant obstacle may come too late → hard braking or a crash (a deliberate choice: top speed right away, visibility is measured from the log).
- BeamNG.Earth: the game's own route for the car is about 1 km; it is extended with Earth's whole GPS route so that the plan reaches far enough. Distant crests show in the speed plan only once they enter the game's own route (about 1 km). If the extension fails, the plan stays about 1 km long and the top speed about 88 m/s (about 315 km/h).
- Noise in the route points is smoothed. A noisy crest may then be underestimated by up to about 15 % (the grip margin is enough), and residual noise on a straight may limit the top speed slightly.
- Steering learns the car's understeer in bends. If the car accelerates straight to top speed before any bend, the first gentle bend at top speed may throw the car about 0.5 m off the line.
- At high speed the own AI brakes harder than planned (the safe direction), because it does not yet know the real power of the car's brakes and air drag. 0.3.5 only measures them into the log; they will enter the control later.
- The top-speed tests have been run with a fake car (no game); a real car at 400 km/h (aerodynamics, tyres) may behave differently.
- A structure over the road lower than 2 m (e.g. a low canopy) may show up as an obstacle.
- **Obstacle evasion (0.3.6):**
  - An obstacle is a constraint of the driving line: the line goes around it at the learned grip, and the side is chosen by the shortest driving time (road before verge). A detour is accepted only if the car fits past with a 0.5 m gap and stays inside the road or the measured verge, and if the speed fits under the braking envelope computed backward; otherwise the car stops. If the stop no longer fits, the detour is driven as a last resort (log `last_resort`).
  - The car goes around via the verge only if the terrain measured with rays is flat (height difference to the road at most 0.25 m, no steps or ditches, slope at most 15 %), and grip is computed for the whole detour according to the verge (μ 0.55). The rays do not tell the material: rubble under 0.15 m and slippery grass remain a risk.
  - The car passes an obstacle that fills the whole road only if the verge has at least about 3 m clear.
  - A **long obstacle** is measured in 8 m steps up to 40 m; a longer obstacle, or one reaching across the road → stop. If the side next to the obstacle stays occupied up to the edge of the measuring area, that side is never passed. The gap is chosen by the obstacle's narrowest point, so the line does not follow a widening obstacle. In a tight bend (radius under about 60 m) a curved long obstacle is read as too long → stop. The measurement takes about 0.5 s (20 m) – 0.7 s (40 m).
  - During a detour a new route window is taken into use only if its part deviating from the road runs within 0.3 m of the line probed by the terrain test; otherwise the car drives the probed line to the end, which may delay taking a new window into use on the return. On a verge braking is limited to the verge's grip (μ at most 0.55), not to the road's emergency braking ability.
  - Once the car's nose has passed the obstacle, the detour's braking reserve is no longer used in the speed plan: if the route window shortens just then, the car brakes harder than planned afterward (at most with its stopping ability).
  - The long-obstacle measurement treats an unclear continuation as long until the end is confirmed (safe direction: stop). If a narrower tall part is a separate piece that starts inside the wide part, the rays see only the rear face of the wide part and the obstacle can still be measured as short.
  - The detour decision and re-solve are heavy: the decision frame 4–11 ms, a re-solve while stopped 15–22 ms (a single hitch is possible).
  - A thin sign may be wider than its pole above 1.2 m height, which the rays do not see; the obstacle's footprint is seen only at the heights of the rays.
  - A low long obstacle may look short from its roof, but the probe recognises it as long.
  - If the probe does not see an obstacle that the radar detected (e.g. a thin horizontal structure between the probe's measuring heights), the car stops and does not try to go around.
  - The fake car's steering delay is about 0.15 s, the real car's about 0.4 s: a late-detected obstacle at high speed may be tighter in the game than in the tests.
- **Traffic (0.4.0):**
  - The game's AI is unpredictable: traffic cars change speed and turn without warning. The prediction is made at constant speed and corrected at 10 Hz, so collisions may occasionally happen.
  - If the game moves (respawns) a car into an already-seen gap, it may hit unavoidably.
  - On a narrow two-way road (e.g. gravel roads) a meeting is done slowing down; the verge is used only on a probed strip.
  - Parked cars are taken into account only within a 400 m radius and near the path.
  - On an empty road (full road) the line cuts the oncoming lane in bends without a reservation.
  - On a blocked road or in a blind bend at a parked car the wait may continue indefinitely (log `TRAFFIC_WAIT`); the run does not end and the car does not park, but continues when the road clears.
  - When following closely, an overtake may be delayed by several rejected attempts (about 6 s on a hill), and more at 24 fps.
  - On a multi-lane road the own line runs in the middle of its own half, not in a single lane: an overtaker in the neighbouring lane could touch.
  - If the map has no lane information, no overtake is made. (From 0.4.3 an overtake works also without lane information when there is room on the overtaking side.)
  - The divider time rule of an overtake (1 s) applies only when approaching faster than 3 m/s; the limit is tuned to an integration test, the margin is small.
  - After an evasion is interrupted, the window's line curves ~0.4 s toward the evasion path (anchor); the probe and the acceptance do not rely on it.
  - A narrow road without lane information (e.g. a dirt road): assumed two-way from 0.4.2, see *Narrow meeting (0.4.2)*.
  - Moving cars are tracked to 600 m. An overtake and a detour using the oncoming lane are accepted only if the visibility needed by the whole reservation fits this range; a long or slow overtake may therefore be left undone.
  - If an oncoming car appears during an overtake and the return behind the leader does not fit at the following safe gap, the car returns behind the leader anyway at a shorter gap (log `softB`) rather than staying in the oncoming lane.
  - If a crossing car stops unexpectedly after a "I'll go behind" decision, the vehicle guard may be late (a slow touch is possible).
  - A turning crossing car may cause wobbly braking.
  - Compute time at its peak is about 2.4–4.2 ms per frame in dense traffic (target 2 ms).
  - The tests have been run with fake cars (no game); the behaviour of the game's traffic is verified only in a game test.
- **Car profiling (0.3.7):**
  - The area check sees, with rays, the terrain slope and fixed obstacles at 0.5 m and 1.0 m height, but not other cars, thin objects between the rays, bushes, water or the surface material. Fallbacks: a damage guard, leaving the area and the 300 m no-cars rule. A manoeuvre whose surface changes midway (e.g. grass at the edge of a car park) teaches only the surface on which it was measured; mixed contact gives no limit.
  - The manoeuvres assume the car follows the planned track accurately; 10 m is reserved for the circle's area.
  - M1's (steering) area is checked for a steering-gain estimate of 75–125 % in 5 % steps, because the car measures the real value only at the start of the manoeuvre. If the measured value falls outside the checked range, M1 is skipped (log `maneuver_end` `why = "g0_low"`); the first own run saves the correct value, so the next profiling runs M1. Tracks between the steps differ from the checked ones only a little, but they are not checked separately. The check uses about 5,000 more rays (about 15 frames).
  - Profiling stops (*"the car moved from the checked start"*) if the car has moved or turned from the checked start position before the manoeuvre (over 2 m sideways or vertically, e.g. a reset or driving during the area check).
  - One measurement gives full confidence (the Fearless line): a limit recognised late may be slightly optimistic. The limit is cut to 0.97 of the measured value, and the first slide of a run lowers it immediately. Stopping ability does not rise from profiling.
  - Large circles need a big field (r 150 m → about 320 m diameter): e.g. in Utah only small circles fit, and lateral grip at high speeds is left to be learned while driving.
  - At the end of profiling the brakes and tyres may be hot; the repair between manoeuvres restores damage (including the player's earlier part damage).
  - M3's start gear is computed from the engine-to-speed ratio learned in the previous own run; without an earlier run the usual start gear is used, in which case a small circle may hit the 1st gear's over-rev limit.
  - If the player's handbrake is written without a source within 5 s after the return, it is not recognised as a takeover of control; steering, throttle and brake are always recognised. Profiling is not done with the game AI.
  - The tests have been run with a fake car (no game); the timing of the move, repair and reset is verified in a game test.

- **Line, pedals and slide (0.4.2):**
  - A missing road width is filled from neighbours only across a short gap (from the width in memory); across a long gap the line returns to the centre softly as before. A failed line solve continues on the previous path shifted onto the car. Loss of grip is not logged for 2 s after a path jump, so the learning of a genuine slide may be missed then.
  - Pedals: a small deceleration is done by lifting the throttle (engine braking and drag), the brake only after hysteresis. The tracking's target speed rises smoothed and falls immediately; tracking may therefore stay slightly farther behind for a moment.
  - Controlled slide: a rear slide that stays within limits (angle under 15°, speed deficit at most 5 %) does not lower grip. The limit is tuned on the fake car; real-car slides (especially rear-wheel drive on sand) are verified in a game test. A front slide (understeer) teaches as before. The time meter is the run's plan, not the real time of the road section.
  - Loose-surface TCS allows more wheelspin (0.8 + 0.2·v); acceleration on sand may look like wheelspin, which is intended.
- **Narrow meeting (0.4.2):**
  - A road without lane information is assumed two-way: at an oncoming car the own line stays on the right half. If the road is narrow, the own edge moves farther out with a small margin and the car slows to at most 8 m/s (`narrowMeet`); log `meet` (candidate, probe, drop).
  - The car goes onto the verge only onto a strip probed with rays (flat, no ditch, no steps, no obstacles and no cars); the rays do not see the material, stones under 0.15 m or soft ground. The strip is re-probed if the line deviates from it by over 0.3 m.
  - A stopped oncoming car is gone around via the verge with a deviation of at most 2.5 m. If neither fits, the car stops at the right edge and waits (the oncoming car may still end up waiting for it).
  - The oncoming car's prediction is constant speed and line; an oncoming car turning unexpectedly into the middle of the road is left to the vehicle guard.
  - An overtake where the car is too close to the leading car (no gap for the return) may be left undone; fix later.
