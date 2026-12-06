# BeamNG.drive Lua API notes for "Rajalla" (probe mod)

Compiled 2026-11-21 from public sources only; nothing here was run in the game. **Summary of what is still unverified:** whether `require("socket")` works in *vehicle* Lua (only GE confirmed); exact numeric values of `FILTER_*` beyond 0/1/2 and whether any `FILTER_AI` exists; units/sign of `sensors.gx/gy/gz` (frame known, units only "g" per a forum reply); existence of `obj:getYawAngularVelocity` (the confirmed call is `obj:getRollPitchYawAngularVelocity()`); `ai.setAggression` / `ai.driveInLane` as standalone functions (aggression and driveInLane are confirmed only as `ai.driveUsingPath` arguments); whether the AI's planned path can be read out; `onUpdate` third arg `dtRaw`; `FS:findFiles` argument order beyond (path, pattern); `input.state` structure; the Proton user-folder path; `core_modmanager` mod-list getter name; `-luasocket` launch flag (old OutGauge-era advice, probably obsolete); detecting player input while the AI drives. **Biggest design risk:** GE Lua luasocket is sandboxed by a host allowlist (item 1) — a LAN brain works only if its address is an IPv4 literal in a private range.

**Confirmed in the game (first run, 2026-11-21, native Linux 0.40.6.0.312033, level `utah`, vehicle `bx`; findings `data/pc/probe/findings_20261121_213817.json`):**
- GE `require("socket")` works (also `libs/luasocket/socket.socket`; `socket.core` does not). UDP `setsockname`/`setpeername` to a LAN IPv4 literal works, and game PC → brain computer datagrams arrive. The clock is `socket.gettime`.
- `core_groundMarkers` is loaded, and the route was read (105 points). `map.getMap()`: 3502 nodes; `map.findClosestRoad` returns (name, idx, dist). `getPlayerVehicle(0)` and `veh:getID()` work.
- The console runs as `GELua(Sandboxed)`; `rajalla_probe` is reachable from it.
- **Extension loader renames deprecated lifecycle names** (`lua/common/extensions.lua`, `deprecatedExtensions`): an exported `init` or `onLoad` becomes `onExtensionLoaded` (and is executed on load). `activated` becomes `onPlayersChanged`, `onRaceWaypoint` becomes `onRaceWaypointReached`, and `onScenarioRaceCountingDone` becomes `onCountdownEnded`. The rename happens only if the replacement name is not already exported. `onUnload` is also deprecated. Never export these names from mod modules.
- Runs 2–3 (`findings_20261121_215155/215516.json`): vehicle-Lua `require("socket")` also works. `FILTER_KBD=0`, `FILTER_PAD=1`, `FILTER_DIRECT=2`, `FILTER_KBD2=3`, and `FILTER_AI="FILTER_AI"` (a string, with its own branch in `input.lua`). `sensors.gx/gy/gz` are **m/s² including gravity** (`gz` ≈ −9.80 at rest). `obj:getID()` matches GE's id. Vehicle `updateGFX(dt)` gets real dt (~0.041 s at 24 fps).
- **Input sources** (`lua/vehicle/input.lua:717`): `event(itype, value, filter, angle, lockType, osClockHP, source)` stores `lastInputs[source or "local"][itype]` and, unless `allowedInputSources[itype]` blocks the source, `state[itype] = {val, filter, angle, lockType, osClockHP, source}`. `kbdSteer` and `padAccelerateBrake` call the local `event`, so an `input.event` wrapper misses them, but `lastInputs["local"]` does not. The stock AI calls `input.event(x, v, "FILTER_AI", nil, nil, nil, "ai")` (`ai.lua:437`).
- The game's own Lua source is now in `reference/beamng/` (fetched from the PC, ignored by git). Prefer it over the public sources below.

Version context of the sources: the mods and docs by the BeamNG.Earth author target game **0.39.4 (native Linux, Steam)** and one code comment mentions **0.40** behaviour. Source labels: [GAME-COPY] = a mod repo carrying a (possibly modified) copy of game Lua; [MOD] = working code in a 2026 mod; [ANALYSIS] = third-party notes written while reading the 0.39.4 game files (file:line references given by the author, not re-checked by me); [DOC] = official documentation.

Key sources (reused below):
- S1 BeamNG.Earth repo (MIT, v0.39.4 era): https://github.com/TecnaGamer/BeamNG.Earth (mod under `mod/beamng_earth/`, analysis under `docs/research/`, `docs/ARCHITECTURE.md`)
- S2 CareerSplitScreen mod (Oct 2026, contains copies of game `core/groundMarkers.lua`, a `modScript.lua`, an input-action JSON): https://github.com/FarazK-007/BeamNG-CareerSplitScreen
- S3 Mobile-controller mod (May 2026, GE UDP + virtual input): https://github.com/tasbaris/ADB-BeamNG-Mobile-Controller
- S4 BeamNGpy (official, BeamNG GmbH) examples: https://github.com/BeamNG/BeamNGpy
- S5 Telemetry mod (vehicle Lua, tested 0.35): https://github.com/OfficialLambdax/BeamNG-Telemetry
- D1 https://documentation.beamng.com/modding/programming/extensions/ ; D2 https://documentation.beamng.com/modding/programming/virtualmachines/ ; D3 https://documentation.beamng.com/modding/input/actions/ ; D4 https://documentation.beamng.com/modding/protocols

---

## 1. LuaSocket

**1a. require path (GE Lua): `require("socket")`.** Confidence: **confirmed** (working mod code, 0.39/0.40 era).
```lua
local socket = require("socket")      -- S3 mobileController.lua, line 2
udp = socket.udp(); udp:settimeout(0); udp:setsockname("127.0.0.1", 5555)
```
Also `socket = require('socket')` then `socket.tcp()`, `sock:settimeout(0)`, `sock:connect(host, port)` in S1 `net.lua`.
Sources: https://raw.githubusercontent.com/tasbaris/ADB-BeamNG-Mobile-Controller/main/mobileController.lua ; https://github.com/TecnaGamer/BeamNG.Earth/blob/main/mod/beamng_earth/lua/ge/extensions/beamngEarth/net.lua

**1b. Other candidate paths.** `require("libs/luasocket/socket.socket")` appears in a 2020 forum post (older game): confidence **likely (old)**; I did not need it because `require("socket")` is confirmed. `socket.core` is the native module (`luaopen_socket_core` compiled into the exe per S1 analysis); an old (2014) thread shows "module 'socket.core' not found" on a broken install — irrelevant now. Use `require("socket")` only. Sources: https://www.beamng.com/posts/856797/ (no path in it; the path was in search-result text only), https://beamng.com/threads/need-luasocket-core-dll.9772

**1c. Vehicle Lua.** OutGauge (`lua/vehicle/protocols/outgauge.lua`) and MotionSim run in vehicle Lua and send UDP (official doc), so sockets exist there. The exact `require` line used there: **unverified** (game source not available; presumably `require("socket")`). Recommendation: do all networking in GE Lua; use vehicle Lua only for sensors, forwarded via `obj:queueGameEngineLua`. Source: D4 https://documentation.beamng.com/modding/protocols — confidence for "UDP is possible in vehicle Lua": **confirmed (doc)**; for the require string: **unverified**.

**1d. How built-in OutGauge opens/sends UDP.** Not obtainable: game Lua not public; only the doc (D4): custom protocols are Lua files in `lua/vehicle/protocols/<name>.lua` (since 0.32), enabled in Options > Other > Protocols; OutGauge default 127.0.0.1:4444 (per community, see S3 README). Snippet from source: **unverified**. Use S3's pattern instead (1a).

**1e. Non-blocking.** `udp:settimeout(0)` then `udp:receive()` in a loop each frame until nil: **confirmed** (S3 drains all packets per frame and keeps only the latest). TCP non-blocking connect/receive with `settimeout(0)` also confirmed (S1 net.lua). `receivefrom()`: **unverified** in game code (standard LuaSocket API; should exist). `socket.gettime()`: **unverified** in game code (standard LuaSocket; S1 uses `hptimer`/`os.time` elsewhere). For a monotonic clock in vehicle Lua S5 uses `HighPerfTimer()` (confirmed in 0.35 code). Sources: S3 (above), S5 https://github.com/OfficialLambdax/BeamNG-Telemetry

**1f. IMPORTANT: luasocket host allowlist (sandbox).** Reverse engineering of the Linux exe (0.39.4) by the BeamNG.Earth author: every host passes `luasocket_sandbox`. Allowed: `localhost`, `127.0.0.1`, `*`, `0.0.0.0`, private IPv4 `10/8`, `172.16/12`, `192.168/16`, `beamng.com`, `*.beamng.com`, `replicator`, `api.openstreetmap.org` and two hard-coded BeamNG IPs. Anything else logs `unable to parse IP: {} - DENIED`; connecting to the internet gave "connect restricted" (probe-confirmed with `socket.tcp():connect(...)`, localhost TCP worked). Host appears to be parsed as an IPv4 literal (`%hi.%hi.%hi.%hi`), so **use an IP literal such as 192.168.x.y, not an mDNS/DNS name** (the name case is inferred, not tested). Retail builds reportedly keep the sandbox on even with `-disable-sandbox`. Confidence: **likely** (binary disassembly + one runtime probe, third party; LAN UDP to a private IP untested by them). Sources: https://github.com/TecnaGamer/BeamNG.Earth/blob/main/docs/research/2026-10-09-research-raw.json , https://github.com/TecnaGamer/BeamNG.Earth/blob/main/docs/ARCHITECTURE.md (table "Hard engine facts" + "Phase 0 probe results"). Probe item for the mod: send one UDP datagram to the brain's private IP and log the result.

---

## 2. Mod entry point

**2a. `scripts/<modname>/modScript.lua`** is executed (via `dofile`) by `core/modmanager.lua` after the mod is mounted ([ANALYSIS]: `FS:findFiles('/scripts/', 'modScript.lua')`, modmanager.lua:704-711). Working examples:
```lua
-- S2 scripts/careerSplitScreen/modScript.lua
extensions.load("careerSplitScreen")
setExtensionUnloadMode("careerSplitScreen", "manual")
-- S1 scripts/beamng_earth/modScript.lua (preferred form, see 2b)
setExtensionUnloadMode('beamngEarth_core', 'manual')
```
Confidence: **confirmed** (mod code in 2026 mods). Sources: https://raw.githubusercontent.com/FarazK-007/BeamNG-CareerSplitScreen/HEAD/scripts/careerSplitScreen/modScript.lua ; https://github.com/TecnaGamer/BeamNG.Earth/blob/main/mod/beamng_earth/scripts/beamng_earth/modScript.lua

**2b. `load()` vs `extensions.load()`.** `load("x")` as a global extension loader: **unverified / not seen**; do not use (Lua's own `load` is a chunk compiler). `extensions.load("name")` is the documented call (D1). S1's modScript comment says: the mod manager loads every extension flagged `'manual'` right after the modScripts run, and calling `extensions.load` inside modScript **logs a deprecation warning per call** — so the clean pattern is **only** `setExtensionUnloadMode('<ext>', 'manual')` in modScript (name string form). Confidence: **confirmed** (comment in working mod; doc for extensions.load). Sources: D1 https://documentation.beamng.com/modding/programming/extensions/ ; S1 modScript above.

**2c. `setExtensionUnloadMode`** is a **global function** (not `extensions.` field). Accepts the extension name string (S1, S2) or the module table `M` (BeamNGpy example: `setExtensionUnloadMode(M, 'manual')` inside `onInit`, comment "needed for the extension to survive through level loads"). Confidence: **confirmed**. Source: https://raw.githubusercontent.com/BeamNG/BeamNGpy/master/examples/modInterface/gameEngineCode.lua

**2d. Naming rule.** File path under `lua/ge/extensions/` with `/` replaced by `_`: `lua/ge/extensions/rajalla/probe.lua` -> `rajalla_probe`. Confirmed by D1 example (`myMod_myExtension` -> `extensions/myMod/myExtension.lua`) and by S1 (`beamngEarth/core.lua` = `beamngEarth_core`, `beamngEarth/autodrive.lua` in vehicle = `beamngEarth_autodrive`). Extension becomes a global of that name once loaded (`beamngEarth_api`, `core_groundMarkers`). Use `rajalla_probe.fn()` rather than `extensions.rajalla_probe.fn()` (D1: the latter is slower and auto-loads). Confidence: **confirmed**. Sources: D1, S1.

**2e. Survive level load.** Only if set to manual unload mode (2c): confirmed by the BeamNGpy example comment and S1. Without it, GE extensions are unloaded on level change. Confidence: **confirmed**.

**2f. Other conventions.** Hooks are plain `M.onXxx` functions called through `extensions.hook`: `onExtensionLoaded`, `onUpdate`, `onGuiUpdate`, `onExtensionUnloaded`, `onSerialize`, `M.state` (D1). Custom hooks: `extensions.hook("onMyEvent")`. `M.dependencies = {...}` auto-loads other extensions (D1). `onInit` is also used by the BeamNGpy example. A vehicle extension in a folder named `auto` (`lua/vehicle/extensions/auto/Telemetry.lua`) is auto-loaded in each vehicle (S5; naming of that global was `Telemetry`): **likely**.

---

## 3. Vehicles from GE

All **confirmed** in working mod code (S1/S2) unless marked.
- `getPlayerVehicle(0)` global: used in S1 `map3d.lua`, S2. `be:getPlayerVehicle(0)` documented in D2. Both work. Returns nil when none.
- `be:getPlayerVehicleID(0)` (S1 `be:getPlayerVehicleID(0)`); `be:getObjectByID(id)` and global `getObjectByID(id)` both used.
- Iteration: `for _, veh in ipairs(getAllVehicles())`; also `for i = 0, be:getObjectCount() - 1 do local o = be:getObject(i)` (0-based).
- `veh:queueLuaCommand(str)` runs `str` in that vehicle's VM, e.g. `veh:queueLuaCommand('ai.setMode("stop")')` (S1 `gps.lua`). `be:queueAllObjectLua(str)` runs in all vehicles (D2, S1).
- `veh:getJBeamFilename()` (S1, S2: returns e.g. "unicycle"); `veh:getPath()` returns `vehicles/<model>/` (BeamNGpy example); `veh.JBeam` (model) and `veh.partConfig` (config file) as fields (S1 mpsession.lua: `model = veh.JBeam, config = veh.partConfig`).
- `veh:getPosition()` (vec3), `veh:getDirectionVector()`, `veh:getVelocity()` (vec3, m/s; `:len()`/`:length()`), also `veh:getVelocityXYZ()` seen in S2. Wrap results with `vec3(...)` where a table is needed.
- Vehicle -> GE: `obj:queueGameEngineLua("code")` (D2, S5, S1). GE -> vehicle code runs as a string; use `string.format`.
- Large data vehicle->GE: serialize with `serialize(tbl)` in vehicle Lua and call a GE function with it (S5 pattern `Telemetry.sendReadout(%d,%s)`); GE-side JSON via `jsonEncode`.
- Mailboxes: `be:sendToMailbox(addr, data)` (GE) / `obj:getLastMailbox(addr)` (vehicle) (D2, confirmed doc).
Sources: https://github.com/TecnaGamer/BeamNG.Earth/tree/main/mod/beamng_earth/lua/ge/extensions/beamngEarth ; https://github.com/FarazK-007/BeamNG-CareerSplitScreen ; D2 https://documentation.beamng.com/modding/programming/virtualmachines/

---

## 4. GPS / navigation route

**4a. Route object.** `core_groundMarkers` is a GE extension; `core_groundMarkers.routePlanner` is a route-planner instance created by `require('/lua/ge/extensions/gameplay/route/route')()` ([GAME-COPY] S2 `groundMarkers.lua` line 14). Planned route: `core_groundMarkers.routePlanner.path` = array of `{pos = vec3, wp = <navgraph node name or nil>, linkCount, fixed, distToTarget = metres remaining along route}`. `path[1]` is the vehicle's current projection, `path[1].distToTarget` = distance to target (`getPathLength()` returns it). Confidence: **confirmed** for `routePlanner.path`, `.pos`, `.distToTarget` (copy of game file); `wp`/`linkCount`/`fixed` **likely** ([ANALYSIS] of route.lua 0.39.4). Caveat: S2's file is a modified copy; the same fields are used by S1 `gps.lua` against the stock game ("planner's path ... {pos, distToTarget, wp, fixed}"), which adds support.
Sources: https://raw.githubusercontent.com/FarazK-007/BeamNG-CareerSplitScreen/HEAD/lua/ge/extensions/core/groundMarkers.lua ; https://github.com/TecnaGamer/BeamNG.Earth/blob/main/docs/research/2026-10-10-long-distance-gps.md (section 1)

**4b. Setting/clearing.** `core_groundMarkers.setPath(wp, options)`; `wp` = navgraph node name, `vec3`, `{x,y,z}` table, or a list of these; `setPath(nil)` clears. Options seen: `clearPathOnReachingTarget`, `step`, `color`, `renderDecals`, `async`, `onComplete`, `cutOffDrivability`. `setFocus(...)` is **deprecated** and just forwards to `setPath`. Other functions: `getPathLength()`, `currentlyHasTarget()`, `getTargetPos()`, `M.endWP` (list of target waypoints; the last element is the destination), `sendToApp()` (sends `NavigationGroundMarkersUpdate` guihook with flat x,y marker array). Confidence: **confirmed** (game-file copy; S1 calls `gm.setPath(target, {clearPathOnReachingTarget=false})` against stock game).

**4c. Big map (M key) flow.** [ANALYSIS] `freeroam/bigMapMode.lua`: a click fires `extensions.hook("onSetBigmapNavFocus", pos)`, then `core_groundMarkers.setPath(pos, {clearPathOnReachingTarget = true})`, then recomputes the displayed route from `routePlanner.path`. So a mod can **poll `core_groundMarkers.currentlyHasTarget()` / `routePlanner.path`**, or implement `M.onSetBigmapNavFocus(pos)` in its extension to be told the destination. Hook name: **likely** (analysis only; I saw no mod code implementing it). Minimap route drawing reads `routePlanner.path`, with an override hook `onMinimapRouteOverride` ([ANALYSIS]).
Source: https://github.com/TecnaGamer/BeamNG.Earth/blob/main/docs/research/2026-10-10-long-distance-gps.md (section 1.5)

**4d. `gameplay_route` / Route class.** The class file is `/lua/ge/extensions/gameplay/route/route.lua`; methods seen: `setupPathMulti`, `setupPathMultiJob`, `setRouteParams`, `trackVehicle`, `clear`, `calcDistance`, `recalculateRoute` (re-plans when >18 m off the line, [ANALYSIS]), `unflagFirstFixedNode`. Confidence: **likely**. A planner leaves a re-plan on its own; the route is on the local navgraph only.
**4e. `freeroam_bigMapMode`:** extension exists (`toggleBigMap()` action in stock `actions/gameplay.json`, [ANALYSIS]); detailed API unverified.

**4f. BeamNG.Earth and the standard GPS** (item 11): it uses the stock big map + `core_groundMarkers.setPath` for arrows, with the full route computed in its companion server (OSRM) and exposed through `beamngEarth_api.gpsRoute()` (see 11).

---

## 5. Road graph

**5a. `map.getMap()` structure** — [ANALYSIS] of `lua/ge/map.lua` 0.39.4, partially seen in mod code:
- `map.getMap().nodes[name] = { pos = vec3, radius = <half road width, m>, links = { [otherName] = edge }, normal, ... }`. `.pos` confirmed in S2 code (`map.getMap().nodes[w].pos`); `radius` use confirmed in a forum vehicle-VM post (`mapmgr.mapData.radius`).
- Edge (table shared by both endpoints): `drivability` (0..1), `oneWay` (bool), `lanes` (string like `"--++"`, `+` = along inNode->outNode), `speedLimit` (**m/s**; may be auto), `inNode`, `outNode`, `inPos`, `outPos`, `inRadius`, `outRadius`, `type`, `hiddenInNavi`, `gatedRoad`, `noMerge`. Lane width = 2*radius / #lanes. `rules.rightHandDrive == true` means **left-hand traffic** (UK/JP), per the analysis.
Confidence: **likely**. Source: https://github.com/TecnaGamer/BeamNG.Earth/blob/main/docs/research/2026-10-10-navgraph-traffic-signals.md (section 2.2) ; official map.json field docs (drivability, oneWay, speedLimit m/s, lanes): https://documentation.beamng.com/modding/levels/level_formats/map/ (**confirmed** for the JSON side; Lua tables mirror it).

**5b. `map.findClosestRoad(pos)`** returns **two node names** `n1, n2` (the edge) — S1 `local n1, n2 = map.findClosestRoad(p)` (confirmed usage). A third return value (distance/projection) is **unverified**. Vehicle-side search weights height (`wZ = 1.85`, [ANALYSIS]).
**5c. `map.objects[id]`** (GE table refreshed from tracked vehicles): fields seen in mods: `damage` (number, game damage figure; `map.objects[gid].damage`, S1 mpsession.lua). Also `pos`, `vel`, `dirVec` are used by `gameplay_traffic` ([ANALYSIS], one frame may be missing after `map.reset`). Confidence: `damage` **confirmed**, `pos/vel/dirVec` **likely**.
**5d. `map.getGraphpath()`** returns the graphpath object; `.graph[nodeName]` gives branches (used for turn arrows, [ANALYSIS]). Vehicle VM has its own copy: `mapmgr.mapData` with `.positions`, `.radius`, `.graph`, kd-tree; `mapmgr.findBestRoad(pos, dir)`; `mapmgr.requestMap()`. Confidence: **likely**.
**5e. `map.reset(customNodes)`** can inject a custom navgraph (BeamNG.Earth does this); `be:queueAllObjectLua('mapmgr.requestMap()')` to refresh vehicles. **likely**. Not needed for Rajalla unless the map is custom.
Gap: no complete field dump of `map.lua` was found; the probe should `dumps()` one node and one edge to confirm.

---

## 6. Vehicle control and input

**6a. `input.event` signature (vehicle Lua):** `event(itype, ivalue, filter, angle, lockType, osClockHP, source)`, exported as `M.event`; itype strings: `"steering"`, `"throttle"`, `"brake"`, `"clutch"`, `"parkingbrake"`. Confidence: **likely** (a gist of a recent/modified `input.lua`; older posts show 3-argument calls `input.event("throttle", v, 2)`). Sources: https://gist.github.com/GettingWhiter/38d585e1517e38845053f199f47493be ; D3.

**6b. Filter constants.** Numbers per docs and old `ai.lua` quote: **0 = keyboard, 1 = gamepad, 2 = direct** (D3 binding docs: "0 for Key filter, 1 for Pad filter, 2 for Direct"); `FILTER_KBD`, `FILTER_PAD`, `FILTER_DIRECT`, `FILTER_KBD2` (keyboard drift) are **globals** used unqualified in `input.lua`; values beyond 0-2 (KBD2 probably 3) **unverified**. `FILTER_AI`: appears only as the string literal `"FILTER_AI"` in a gist of unknown age; **unverified** whether current game has it. Sources: https://documentation.beamng.com/modding/input/vehicle-specific-bindings/ (via search snippet), gist above.

**6c. How the stock AI applies control.** `ai.lua driveCar` (posted copy, edited by user, older game version):
```lua
local function driveCar(steering, throttle, brake, parkingbrake)
  input.event("steering", -steering, 1)
  input.event("throttle", throttle, 2)   -- commented out in the user's edit
  input.event("brake", brake, 2)         -- commented out in the user's edit
  input.event("parkingbrake", parkingbrake, 2)
```
So the AI writes through the same `input.event` path (steering with filter 1, pedals filter 2). Confidence: **likely** (old, user-modified quote, not the stock file). Source: https://www.beamng.com/posts/1161461

**6d. Player input -> vehicle.** Input actions (JSON in `lua/ge/extensions/core/input/actions/*.json`; vehicle actions in `vehicles/<v>/input_actions*.json`) run code in a context `ctx`: `tlua` (GE), `vlua` (active vehicle), `bvlua` (all vehicles), `elua`. Vehicle bindings use e.g. `"onChange": "input.event('throttle', VALUE, FILTERTYPE)"`; `VALUE` and `FILTERTYPE` are substituted before running. Confidence: **confirmed** (D3). Also `input.state[itype]` holds `{val, filter, ...}` per input in the gist version; exact public structure **unverified**.

**6e. Injecting driving inputs without touching ai.lua.** Two routes: (i) vehicle Lua `input.event("steering", v, 2)` etc. (works as direct filter; **likely**, same as AI); (ii) GE virtual device: `extensions.core_input_virtualInput.createDevice(name, id, nAxes, nButtons, 0)` then `.emit(devInst, "axis", i, "change", value)` / `"button"`, `"down"|"up"`; `deleteDevice(inst)` on unload. Confidence: **confirmed** (S3, May 2026 code). Axis values are 0..1 (steering remapped from -1..1 to 0..1 there). Source: https://raw.githubusercontent.com/tasbaris/ADB-BeamNG-Mobile-Controller/main/mobileController.lua

**6f. Detecting player input while AI drives.** Reading `input.steering/throttle/brake` in vehicle Lua gives the *current resulting* input, which reflects either user or AI (forum, BeamNG.tech staff thread); `electrics.values.steering_input/throttle_input/brake_input` are the logged inputs (BeamNGpy thread). Separating human from AI input: **unverified**; `ai.isDriving()` exists (used in the gist's `updateGFX`: `if ... not ai.isDriving() then`). Probe suggestion: compare `input.*` against own commanded values. Sources: https://forum.beamng.tech/t/vehicle-ai-control/422 ; gist above.

---

## 7. Vehicle sensors (vehicle Lua)

**`electrics.values`** keys (BeamNGpy doc lists them; BeamNGpy renames some, original keys in brackets): `wheelspeed` (m/s), `airspeed` (m/s), `steering` (degrees at wheel, "output"), `steering_input`, `throttle`, `throttle_input`, `brake`, `brake_input`, `clutch`, `clutch_input`, `parkingbrake`, `gear` (string/number), `gearIndex`, `rpm`, `fuel` (0-1), `fuelVolume`, `oil_temperature`=`oiltemp`, `water_temperature`=`watertemp` (C), `engineLoad`, `esc/tcs/abs`, `absActive/tcsActive/escActive`, `highbeam`, `lights_state`, `signal_L/signal_R`, `hazard_enabled`, `ignition`, `running`, `reverse`, `odometer` (m). Units confirmed in comments only for speeds (m/s), temperatures (C), steering (deg). Confidence: **confirmed** (BeamNGpy source docstring + S5 code); gear value type **unverified**. Sources: https://raw.githubusercontent.com/BeamNG/BeamNGpy/master/src/beamngpy/sensors/electrics.py (content seen via repo tree) ; S5.

**`sensors.gx/gy/gz`**: forum reply: acceleration in G, local vehicle frame (and a poster found x is longitudinal rather than lateral; gravity not included). Official GForces sensor doc: vehicle frame **+X left, +Y backward, +Z up**, raw `gx,gy,gz`, smoothed `gx2,gy2,gz2`, units not stated. Confidence: **unverified** for units/sign in Lua; the doc covers only the tech sensor. Sources: https://beamng.com/threads/pulling-out-vehicle-acceleration-in-a-mod.47994/ ; https://documentation.beamng.com/beamng_tech/sensors/gforces/ . Safer: derive acceleration from successive `obj:getVelocity()`.

**Kinematics:** `obj:getPosition()`, `obj:getRotation()` (wrap in `quat()`), `obj:getDirectionVector()`, `obj:getDirectionVectorUp()`, `obj:getVelocity()` (vec3, m/s) — **confirmed** (S5). `obj:getRollPitchYawAngularVelocity()` — **likely** (forum; one user reported nil in a camera script). `obj:getYawAngularVelocity()`: **unverified**. `obj:getSmoothRefVelocityXYZ()` seen in a forum AI script (likely). Position/yaw conventions: +X east-ish axes are map-defined; no rule found.
**Damage:** GE `map.objects[id].damage` (number) **confirmed** (S1); vehicle-side `beamstate.damage`: **unverified**.
**Per-wheel:** `wheels.wheels[i]` (pairs) with `name`, `radius`, `hubRadius`, `wheelSpeed` (m/s), `angularVelocity`, `lastSlip`, `slipEnergy`, `hasTire`, `isBroken`, `contactMaterialID1`, `absActive` — **confirmed** (S5, 0.35). `wheelRotators`: unverified.
**Hooks / loading in vehicle Lua:** extension module with `M.updateGFX(dt)` (per frame; S5 declares it without arguments, a forum script `updateGFX(dtGFX)`), `M.onReset`, `M.onExtensionLoaded`, `M.onInit` — **confirmed**. Place file in `lua/vehicle/extensions/<dir>/<file>.lua`, then load from GE: `veh:queueLuaCommand('extensions.load("rajalla_vprobe")')` (S1 does `if not beamngEarth_autodrive then extensions.load("beamngEarth_autodrive") end` via queueLuaCommand) — **confirmed**. Vehicle extensions do **not** survive vehicle reload automatically (S1 re-loads when needed); reloaded after Ctrl+R: **likely**; the `auto/` subfolder auto-loads (S5): **likely**. Vehicle `log('I', tag, msg)` works (S5). Per-vehicle VM = one thread per vehicle (D2).

---

## 8. Game AI API (vehicle Lua)

Confirmed in working code (S1 `autodrive.lua`, 0.39/0.40; BeamNGpy docs):
- `ai.setMode(mode)`: modes seen `'stop'`, `'manual'`, `'traffic'`, plus `'chase'`, `'flee'`, `'random'`, `'span'` (BeamNGpy). `ai.setMode('manual')` then `driveUsingPath`.
- `ai.setSpeedMode('limit'|'set'|'legal')` and `ai.setSpeed(mps)` (`'limit'` = never exceed, `'set'` = try to hold; `'legal'` = use road speed limits, S1 `speeding.lua`: `ai.setSpeedMode("limit") ai.setSpeed(%.2f)`).
- `ai.setStopPoint(nil, distanceMeters)` (S1) ; `ai.setPath(listOfNodeNames)` appends **only** if `list[1]` equals the current path's last node (S1 comment).
- `ai.driveUsingPath{ wpTargetList = {...nodeNames...}, driveInLane = 'on', avoidCars = 'on', aggression = 0.3, routeSpeedMode = 'set'|'limit'|'legal', routeSpeed = mps, noOfLaps, wpSpeeds }` — **confirmed** (S1 call and BeamNGpy docstring: aggression 0.3-1, 0.3 = normal driving, 1 = limit of traction). `driveInLane`: `'on'|'off'`.
- `ai.setTarget(vehName)` chase/flee: BeamNGpy `set_target(target, mode)`; direct Lua name **unverified**. `ai.setAvoidCars("on")`: forum, **likely**. `ai.setAggression(x)` as a function: BeamNGpy exposes `set_aggression`, so the Lua function very likely exists; **unverified** at Lua level. `ai.driveInLane(...)` as a function: **unverified**; use the table argument.
- 0.40 note (S1 code comment): explicit `path =` input leaves the lane segment unseeded (AI aims at the road centre); `wpTargetList` with every adjacent node seeds it. 
- Every `map.reset` makes the AI forget its path; reissue (S1 analysis). When `mapmgr.mapData` changes, `currentRoute` is dropped ([ANALYSIS]).
- **Reading the AI's planned path:** the AI keeps `ai.currentRoute`-like internal state ([ANALYSIS] mentions `currentRoute`, `manualPath`); a documented getter is **unverified**. For a mod, log what it was commanded to do (the node list) instead. `ai.isDriving()` confirmed (gist).
Sources: https://github.com/TecnaGamer/BeamNG.Earth/blob/main/mod/beamng_earth/lua/vehicle/extensions/beamngEarth/autodrive.lua ; https://github.com/BeamNG/BeamNGpy (`src/beamngpy/api/vehicle/ai.py`) ; https://github.com/TecnaGamer/BeamNG.Earth/blob/main/docs/research/2026-10-10-long-distance-gps.md (section 2)

---

## 9. GE helpers

- `jsonEncode(tbl)` / `jsonDecode(str)` — **confirmed** (S1 uses both; `pcall(jsonDecode, data)`).
- `jsonReadFile(path)` / `jsonWriteFile(path, tbl, pretty)` — **confirmed** (S1: `jsonWriteFile(file, {consent=...}, true)`; third arg = pretty/compact).
- `readFile(path)` / `writeFile(path, string)` — **confirmed** (S1: `writeFile('/temp/bne_keepup.csv', ...)`, `readFile(msg.path)`).
- **Paths:** root-relative VFS paths like `/temp/...` and `/settings/...` resolve in the **user folder** (writes land there); `FS:getUserPath()` returns it. Confidence: **likely** (several mods write to `/temp/`, `/settings/`; probe: write and `FS:fileExists`). Sources: S1 `addons.lua`, `mpsession.lua`, `report.lua`.
- `log(level, origin, msg)` with level `'I'|'W'|'E'|'D'` — **confirmed** (BeamNGpy example, S1, S5). Logs: user folder `current/beamng*.log` (and `beamng.log`).
- `ui_message(msg, ttl, category, icon)` global — **confirmed** (S2: `ui_message(text, 6, "error", "gamepad")`; S1 `ui_message(text, 10, 'cat')`).
- `guihooks.trigger(eventName, data)` — **confirmed**; examples `guihooks.trigger('Message', {msg=..., ttl=5.0, category=..., icon=...})` and `'toastrMsg'` (BeamMP docs: https://docs.beammp.com/beamng/lua-snippets/).
- Game version: globals `beamng_versiond` and `beamng_versionb` (S1 reads `rawget(_G,'beamng_versiond')`); format unverified — **likely**. (`beamng_version` alone, `getGameVersion()`: not seen.)
- `FS:findFiles(path, pattern, ...)` — path first, then a pattern (seen as `FS:findFiles('/scripts/', 'modScript.lua')` in a comment); the third arg (depth) and fourth (recursive flag): **unverified**. `FS:fileExists(path)` confirmed (S1), `FS:getUserPath()` confirmed.
- `getMissionFilename()`: **unverified** (not seen). `getCurrentLevelIdentifier()` — **confirmed** (S2; returns nil when no level loaded).
- `core_modmanager`: exists (`updateZipMod`, `onFileChanged`, `workOffChangedMod` seen); mod-list getter name **unverified**.
- `onUpdate` hook: `M.onUpdate(dtReal, dtSim)` signature seen (S2) and `onUpdate(dt)`/`onUpdate(dtReal)` in others; third `dtRaw`: **unverified**. `onGuiUpdate` and `onPreRender(dt)` exist. Level lifecycle hooks seen: `onClientEndMission`, `onVehicleSwitched(oldId, newId[, player])`, `onAnyMissionChanged(state)`, `onSettingsChanged`.
- `hptimer`/`HighPerfTimer()` for timing (S1, S5); `os.time()` available.
- Built-in dev MCP server (Options > Advanced > enable MCP -> http://127.0.0.1:29292/mcp, tools `run_lua`, `get_logs`, `screenshot`): useful to test in the running game from Python later — **confirmed** by S1 analysis (probed). Source: https://github.com/TecnaGamer/BeamNG.Earth/blob/main/docs/ARCHITECTURE.md
Sources: S1 files under `mod/beamng_earth/lua/ge/extensions/beamngEarth/`, S2.

---

## 10. UI apps and custom input actions (brief)

- **UI stack in 0.39:** Vue 3 is the main UI; **AngularJS 1.5.8 is still shipped** and hosts legacy apps (`ui/modules/apps/<Name>/app.{js,html,css}`); two Angular mods still worked in the author's install. Official app-creation docs still describe AngularJS and the path `<userfolder>/ui/modules/apps`. **HUD app descriptor: `ui/modules/apps/<Folder>/app.json`**, plus `app.vue` with `"vue": true` for Vue apps. Vue mods under `ui/ui-vue/mods/<modname>/` (optional `index.js` with `onLoad/onUnload`, `.vue` compiled at runtime). Confidence: **confirmed** (file listing + mod examples, [ANALYSIS]); Angular still working in 0.40: **likely**. Sources: https://github.com/TecnaGamer/BeamNG.Earth/blob/main/docs/research/2026-10-10-world-map-ui.md ; https://documentation.beamng.com/modding/ui/app_creation
- **JS -> GE Lua:** `bngApi.engineLua("code")` (Angular global) and `useBridge().api.engineLua(cmd)` (Vue) — **confirmed** ([ANALYSIS], BeamNGAPI.js). GE -> UI: `guihooks.trigger(name, data)`.
- **Custom keybindable action:** a JSON file `lua/ge/extensions/core/input/actions/<uniqueName>.json` (merged from the VFS, so mods can add actions). Working file from S2:
```json
{ "career_splitscreen_toggle": { "cat": "gameplay", "order": 100, "ctx": "tlua",
  "onDown": "if careerSplitScreen then careerSplitScreen.toggle() end",
  "title": "Toggle Career Split-Screen", "desc": "..." } }
```
Required fields: `title`, `desc`, `order`, `cat` (valid cats in `lua/ge/extensions/core/input/categories.lua`); handlers `onDown/onUp/onChange/onRelative`; `ctx` default `tlua`; `isCentered` for -1..1 axes. Confidence: **confirmed** (D3 + working mod). Sources: https://documentation.beamng.com/modding/input/actions/ ; https://raw.githubusercontent.com/FarazK-007/BeamNG-CareerSplitScreen/HEAD/lua/ge/extensions/core/input/actions/careerSplitScreen.json . Note (forum, 2024): input_actions.json is gradually being replaced by `*.interaction.json` for in-world interactions; the `actions/*.json` format above is what the 2026 mod uses.

---

## 11. BeamNG.Earth

- **Source:** https://github.com/TecnaGamer/BeamNG.Earth (MIT; default branch `main`; Python companion server `earthd` + the mod in `mod/beamng_earth/`). Forks: https://github.com/poirpjsojrhgshj/BeamNG.NRails ; data repo https://github.com/TecnaGamer/BeamNG.Earth-data ; live-GPS add-on https://github.com/Leopri2008/BeamNG.Earth-LiveGPS . Confidence: **confirmed**.
- **Structure:** mod folder `beamng_earth` with `scripts/beamng_earth/modScript.lua` (flags extensions manual), GE extensions `lua/ge/extensions/beamngEarth/*.lua` -> names `beamngEarth_core`, `_gps`, `_navgraph`, `_net`, `_api`, `_dashboard`, `_map3d`, ...; vehicle extensions `lua/vehicle/extensions/beamngEarth/autodrive.lua` -> `beamngEarth_autodrive`. Game talks to its Python companion over **localhost TCP via luasocket** (`settimeout(0)`, reconnect every 2 s); "the game's Lua cannot reach the internet", hence the companion.
- **GPS route:** it uses the **standard** system: user picks a destination (its own world map GUI and the stock big map/minimap); the server plans the full route (OSRM), and the mod feeds the game's `core_groundMarkers.setPath(point, {clearPathOnReachingTarget=false})` with the farthest reachable point ahead, then adds the rest of the route to every path point's `distToTarget` (`addRest`, see 11b) to show the true remaining distance. Autodrive: `autodrive.lua` passes node-name lists to `ai.driveUsingPath{wpTargetList=...}` / `ai.setPath`. Public mod API `beamngEarth_api` (`gpsRoute()`, `gps()`, `gpsSet`, `gpsSetRoute(points)`, `pose()`, events `onBeamNGEarth...`) in https://github.com/TecnaGamer/BeamNG.Earth/blob/main/docs/ADDONS.md . Confidence: **confirmed** (code + docs). Practical consequence for Rajalla: on this map the *local* `routePlanner.path` only covers the ~1 km navgraph window around the car, so for a long drive the full route is in `beamngEarth_api.gpsRoute()` (points, distance, steps), not in `routePlanner.path`.
- **User folder, Linux:** native Linux build: `~/.local/share/BeamNG/BeamNG.drive/current` (game install `~/.local/share/Steam/steamapps/common/BeamNG.drive`); mods in `<user>/current/mods/` and unpacked mods in `<user>/current/mods/unpacked/<name>/`; logs `current/beamng*.log`; `-userpath` launch arg exists. Confidence: **confirmed** (docs of S1, native 0.39.4). **Proton (Windows build) user folder:** S1 README only says it supports the Windows build under Proton; the exact `compatdata/.../AppData/Local/BeamNG/BeamNG.drive` path is **unverified**. S1 notes the native Linux build exists and runs with Vulkan (probes were run on it).
- Development aid from S1: with MCP enabled in Options, `run_lua` over http://127.0.0.1:29292/mcp gives scripted access to GE Lua (including `be:`/`map.` calls) — handy for verifying everything marked unverified above once the game can be run.

### 11b. `beamngEarth_api.gpsRoute()` (tarkistettu lähteestä 2026-11-23, API 1.8, 0.3.4 tehtävä 6)
Lähteet (`main`): `docs/ADDONS.md`, `mod/beamng_earth/lua/ge/extensions/beamngEarth/api.lua`, `gps.lua`,
`server/routing.py`. Kaikki **varmistettu koodista**, ellei toisin mainita.
- **Kutsu:** `local api = rawget(_G, "beamngEarth_api")`; `api.version()` → `major, minor` (nyt 1, 8;
  nimet muuttuvat vain pääversiossa). Reitin geometria + muunnos vaatii `api.has("routeGeometry")` ja
  `api.has("transform")` (1.6). `gpsRoute()` (api.lua:270) → nil ilman reittiä, muuten **syväkopio**
  `{version, points, dist, dur, elev, legs, steps}`; piste = `{lat, lon}` (WGS84, **ei z:aa**), `elev` =
  `{{matka_m, korkeus_m}, ...}` tai nil.
- **Hinta:** kopio jopa 6 000 pisteestä joka kutsulla → ei 2 Hz:llä. ADDONS.md:n malli: kysele
  `api.gps().routeVersion` (halpa) ja hae `gpsRoute()` vain sen muuttuessa.
- **Koordinaatit:** `api.toGame(lat, lon, h)` → x, y, z nykyisessä ankkurikehyksessä (sama kuin
  `pose().x/y/z` ja autojen sijainnit); z tulee ellipsoidikorkeudesta h, ei maastosta. Kehys vaihtuu
  ankkurin siirrossa (`onBeamNGEarthRebased`) → muunnetut pisteet vanhenevat.
- **Laajuus:** koko matka lähtöpaikasta maaliin, myös jo ajettu osa; auton kohtaa reitillä ei kerrota
  (projisoi itse). Viimeinen piste = todellinen maali, vaikka se olisi ladatun maailman ulkopuolella.
- **Tiheys ja tarkkuus:** OSRM:n viiva yksinkertaistettuna 4 m:n toleranssilla (routing.py:22–23,
  enintään 6 000 pistettä) → tiheä mutkissa, harva suorilla (satoja metrejä). Ei kohdistettu pelin
  teihin eikä navigraafiin; ei leveyksiä (vain `steps[].lanes` risteyksissä). Pelimaailma on samasta
  OSM-datasta, joten sivupoikkeama oletettavasti pieni (mittaamaton; Earth itse sietää 25 m).
- **Reitin vaihto:** uusi suunnitelma (uusi maali, yli 120 m reitiltä, jumiutuminen) kasvattaa
  `routeVersion`ia; erillistä tapahtumaa ei ole. Epäonnistunut uudelleensuunnittelu pitää vanhan.
  `gpsClear` / uusi maali → `gpsRoute()` nil, kunnes uusi reitti on valmis.
- **Earthin oma `routePlanner.path`:** nuolet ohjataan kauimpaan paikallisen graafin tavoittamaan
  reitin pisteeseen (`LOOKAHEAD_M` 1 500 m); ≥ 25 m/s tai ilman graafia Earth kirjoittaa 1 500 m:n
  "viivanuolet" suoraan `routePlanner.path`iin (z säteellä maahan), ja polkuun lisätään reitin
  seuraavat 2 000 m (`TAIL_M`). Paikallinen polku voi siis olla 1–3,5 km. **Korjaus yllä olevaan:**
  `calcDistance`a ei korvata, vaan `addRest` lisää reitin loppumatkan jokaisen polkupisteen
  `distToTarget`iin → **polun viimeisen pisteen `distToTarget` > 0 = reitti jatkuu, piste ei ole maali**
  (hetkellisesti 0 pelin oman uudelleensuunnittelun jälkeen, kunnes `addRest` ajetaan).
- **Maailman latautuminen kaukana:** ei selviä lähteestä (graafi ~1 km, maasto lohkoittain) → tuntematon.
- **Muut:** `gps()` → `{lat, lon, name, remaining, eta, planning, waypoints, legs, off, routeVersion}`
  tai nil; `pose()` → `{lat, lon, alt, heading, speed, ..., x, y, z, anchorLat, anchorLon}`.


### 11c. BeamNG.Earth 1.11.0 beta (2026-12-04, API 1.13; tarkistettu 2026-12-05)
Lähteet: releases, CHANGELOG.md, docs/ADDONS.md, `api.lua` (`main`). PC:llä asennettu 4.12. 23:17, API 1.13 →
5.12. pelitesti ajettiin jo tällä (Earthin reittijatke käytössä 6 ikkunassa, far_m enintään 1 399 m).
- **Yhteensopiva:** `version()` = 1, 13 (minorit 1.9–1.11 varattuja, eivät julkaistuja); `has("routeGeometry")`,
  `has("transform")`, `gps().routeVersion`, `gpsRoute()`, `toGame()` ja `onBeamNGEarthRebased` ennallaan.
  Uusia kykyjä: `rebase`, `frameChange` (`fromOldFrame`), `groundHeight(x, y)` → z, kind, `collisionReady`, `weather`.
- **Huomioitavaa meille:**
  - Talvi (Experimental) ei näy `weather()`-kutsussa eikä mistään API:sta; näkyy vain tien materiaalina (jää, lumi),
    jonka `brain.acceptance.score` raportoi pintaosuuksina (esim. `asph98,ice2`). Asiakas pitää talven pois (5.12.).
  - Sää oletuksena päällä (märät tiet, talvi, paikallinen lumi, tien tila) → pito voi olla alempi kuin kuivan asfaltin
    oletuksemme. Lokissa ei ole säätä → opetusaineisto sekoittaa märän ja kuivan.
  - `core_terrain.getTerrainHeight` ja `be:getSurfaceHeightBelow` palauttavat nyt piirretyn maan myös
    maastolohkon ulkopuolella → materiaalireunojen haku (`matext.onTerrainWith`, main.lua) voi tulkita lohkon
    ulkopuolen maastoksi. 5.12.: 0 virhettä, oikeellisuutta lohkon ulkopuolella ei mitattu.
  - `gps().queue` = monipysähdysreitti: `gpsRoute()` päättyy seuraavaan pysähdykseen, jolloin farroute pitää sitä maalina.
  - Ankkurin siirrossa autot siirtyvät; ei omaa siirtoa hookissa (emme tee). `fromOldFrame` mahdollistaisi muunnoksen
    uudelleenhaun sijaan (ei tarpeen).
  - Lisäosarekisteri (BeamNG.Earth-data) ja `beamngEarth_addon.json`-asetukset: listaus Earthin Add-ons-sivulle olisi
    mahdollinen, ei tarvetta nyt.
  - Sää lokitetaan `wx`-tapahtumana (`api.has("weather")` + `api.weather()`, kevyt puhdas luku; vain lokitus, ajoon ei
    vaikutusta; ei Earth-karttaa → ei rivejä). Kentät: `on` (1/0), `why` (`first` / `change` / `run`), `rain`, `snow`
    (2 desimaalia), `code` (WMO), `tempC`, `windMs`, `gustMs`, `rainMmH`, `snowCmH` (1 des.), `visM` (kokonaisluku);
    tyhjät kentät jätetään pois. `on = 0` = sää pois tai ei vielä raporttia. Luku enintään 5 s välein (geT);
    rivi kun lokissa ei ole vielä riviä, päällä/pois vaihtuu, `code` vaihtuu, |Δrain| tai |Δsnow| ≥ 0,1 tai
    |ΔtempC| ≥ 1 (verrattuna viimeksi lokitettuun), sekä pakotettuna jokaisen ajon alussa (`why = run`).
    Tien märkyyttä tai lumipeitettä ei saa luettua mistään.

---

## GE v0.2 (tarkistettu pelin lähteestä 0.40.6, 2026-11-22)

- **`io.open`-polut:** pelin `writeFile`, `readFile` ja `jsonWriteFile` käyttävät suoraan `io.open`ia virtuaalipoluilla (`common/utils.lua:439-490`, `900-925`). Selvitysmodin `jsonWriteFile("/rajalla/probe/...")` päätyi pelissä käyttäjäkansioon (`data/pc/probe/`), joten `/rajalla/logs/...` + `io.open(polku, "a")` kirjoittaa käyttäjäkansioon: **todennäköinen** (polun ohjaus on moottorin C++-koodissa, ei Lua-lähteessä). Virheessä `io.open` palauttaa `nil, viesti` (pelin `writeFile` lukee näin). Eräkirjoituksen malli `ge/extensions/gameplay/rally/vehicleCapture.lua:33-49` (`"a"`, `jsonEncode` per rivi, `close`).
- **`FS:directoryCreate(polku[, true])`:** käytössä `ge/main.lua:1109`, `1497` (yksi argumentti) ja selvitysmodissa kahdella. Palautusarvo varmistamaton; kutsu `pcall`issa.
- **`os.clockhp()`:** sekunteja, molemmissa VM:issä (`common/extensions.lua` mittaa sillä, `ge/main.lua:987`, `vehicle/ve_utils.lua:15-34` HighPerfTimer). **Varmistettu.**
- **`extensions.load` jo ladatulle laajennukselle** (`common/extensions.lua:506-515`, `554-650`): palauttaa olemassa olevan moduulin, ei lataa uudelleen eikä kutsu `onExtensionLoaded`ia uudelleen; tyhjentää koukkuvälimuistin. Siksi `extensions.load("rajalla_vdrive")` ennen jokaista `start`ia on turvallinen. **Varmistettu.**
- **Koukkujen argumentit** (`ge/main.lua`): `onVehicleSpawned(vid, v)` (1161), `onVehicleSwitched(oldId, newId, player)` (1175, puuttuva auto = −1), `onVehicleDestroyed(vid)` (1203), `onAiModeChange(vehicleID, newAiMode)` (1221), `onAiRouteDone(vehicleID)` (1225), `onClientStartMission(levelPath)` (831) ja `onClientEndMission(levelPath)` (845, `hookNotify`). **Varmistettu.**
- **Laukeaako `onVehicleSpawned` Ctrl+R:ssä:** `be:reloadVehicle` on C++:aa. `core/vehicle/manager.lua:130-131` kommentoi, että auto poistetaan latauksessa ja lisätään uudelleen (`be:addObject`), joten `vehicleSpawned` laukeaa todennäköisesti. **Varmistamaton**, tarkistetaan pelin lokista (`reclaim_sent`/`reclaim_skipped`-tapahtumat).
- **Vieraat ohjaajat:** `gameplay_missions_missionManager.getForegroundMissionId()` palauttaa id:n tai nil (`missionManager.lua:1541`), `scenario_scenarios.getScenario()` skenaariotaulun tai nil (`scenarios.lua:1440`, `2438`), `gameplay_taxi.isTaxiRideActive()` totuusarvon (`taxi.lua:1869`, `1876`). **Varmistettu.** Laajennukset eivät ole aina ladattuina, joten haetaan `rawget`illa.
- **`jsonEncode` ja NaN:** pelin kooderi kirjoittaa inf:n `9e999`:ksi ja NaN:n ja −inf:n `-9e999`:ksi (`common/utils.lua:304-310`); vec3-cdata `{"x":..,"y":..,"z":..}`; funktiot ym. `null`. Ei kaadu, mutta tiukat lukijat voivat hylätä. `rajalla_log` korvaa ei-äärelliset arvot ennen enkoodausta (`rajalla_util.sanitize` → `"nan"`/`"inf"`). **Varmistettu.**
- **Toimintotiedosto:** `core/input/actions.lua:50-68` lukee kaikki `lua/ge/extensions/core/input/actions/*.json` `jsonReadFile`illa (VFS, joten modi voi lisätä oman). Muoto `{"nimi": {"cat", "order", "ctx": "tlua", "onDown", "title", "desc"}}`; pelin omat tiedostot käyttävät `cat`-arvoa `"gameplay"` (Options → Controls → Gameplay) ja käännösavaimia, mutta selväkielinen `title` toimii modeissa (§10). **Varmistettu** (näkymä valikossa tarkistetaan pelissä).
- **Taksin reittimuunnos** (`taxi.lua:302-306`, `662-755`): `rajalla_main` toteuttaa saman omana koodinaan. Huom: taksin `getAiPath` ei lisää sitä solmua, jossa paikallinen maksimi havaitaan (solmu jää väliin); toteutus seuraa taksia, koska AI reitittää peräkkäisten kohteiden välillä itse.

---

## 0.3.7 profiler (tarkistettu pelin lähteestä 0.40.6, 2026-11-24)

Lähde `reference/beamng/lua/` (vain luku). C++-puolta ei näe; päätelmät merkitty.

### Korjaus + siirto: valinta `spawn.safeTeleport(..., resetVehicle = true)`
- Signatuuri `safeTeleport(veh, pos, rot, checkOnlyStatics_, visibilityPoint_, removeTraffic_, centeredPosition, resetVehicle, player, unlimitedSafeSpawnRange)` (`ge/spawn.lua:659`). `resetVehicle` oletus `true` (`:662`). Kääntää `rot = quat(0,0,1,0) * rot` (`:664`), joten kutsuja antaa auton oman suunnan `quatFromDir(dir, up)` kuten pelin "recover in place" (`flowgraph/nodes/vehicle/recoverInPlace.lua:41`) ja `ge/main.lua:1369`. `quatFromDir` = `common/mathlib.lua:1159`.
- `resetVehicle = true` → `veh:setPosRot(...)` + `veh:resetBrokenFlexMesh()` (`spawn.lua:675-678`), sitten `setSafePosition` (`:679-686`, `:548`): rajauslaatikko maahan säteillä (`getBBOnGround` `:332`, "replacement for autoplace" `:329`) → **maahan asetus sisältyy**, ei erillistä snapia. Jos paikka leikkaa staattisen esineen, `placeVehRec` siirtää autoa ruudukossa (`:384-428`); `checkOnlyStatics_ = true` ohittaa muiden autojen leikkaustarkistuksen (`:222`), `removeTraffic_ = false` ei siirrä liikennettä (`:510`). Lopuksi `setClusterPosRelRot(-1, ...)` + `applyClusterVelocityScaleAdd(..., 0)` (nopeus nollaan) + `setOriginalTransform` (`:526-528`).
- **Korjaa:** pelin "Repair here" = `safeTeleport(veh, pos, rot, nil, nil, nil, nil, true)` (`core/recoveryPrompt.lua:243-253`, nimike `ui.mission.panel.repair`); "Flip upright" sama `false`:lla ei korjaa (`:147`). Flowgraphin `moveTo` käyttää `repairVehicle`-haarassa joko `safeTeleport`(reset) tai `vehicleSetPositionRotation`, ja ilman korjausta `safeTeleport(..., false)` (`flowgraph/nodes/vehicle/moveTo.lua:53-65`). Päätelmä (C++): `setPosRot` / `setPositionRotation` tekee fysiikkaresetin = korjauksen.
- **`onReset`-kutsuja autossa: 1.** `setPosRot` → auton `onVehicleReset` → `extensions.hook("onReset")` kerran (`vehicle/main.lua:448-454`); klusterisiirto kutsuu eri koukkua `onSetClusterPosRelRot` (`vehicle/main.lua:439-444`, GE `ge/main.lua:1181-1183`), ei `onReset`iä. GE saa `onVehicleResetted` (`ge/main.lua:1186-1188`). (Yksi reset per kutsu: **todennäköinen**, C++ ei näy; testataan pelissä lokista.)
- **Hylätty vaihtoehto** `requestReset(RESET_PHYSICS)` (auton `obj:`, `vehicle/scriptai.lua:793`) + GE `setPositionRotation` (`ge/ge_utils.lua:459-466`): kaksi erillistä asynkronista kutsua, jälkimmäinen todennäköisesti resetoi itsekin (moveTo käyttää sitä korjaushaarassa) → 2 `onReset`iä ja järjestys arvaamaton; ei maahan asetusta ("NOTE: Not centered", `moveTo.lua:59`).
- Paikka: `pos` tulkitaan `veh:getPosition()`-pisteenä (`spawn.lua:476-478`), joten tallennetaan `getPosition()`, `getDirectionVector()`, `getDirectionVectorUp()` ja siirretään takaisin samoilla.

### GE:n staattinen säde
- **`castRayStatic(origin, dir, maxDist[, flag])`** on GE:n globaali ja palauttaa **etäisyyden**; ei osumaa → `>= maxDist` (`spawn.lua:193`, `:247`, `:299-300`; `core/cameraModes/steadycam.lua:22-27`: `if hit >= reach then return nil`). `dir` yksikkövektori kaikissa paitsi `spawn.lua:191-193` (pituus = maxDist) → käytä yksikkövektoria. Neljäs argumentti `true` (`cameraModes/external.lua:151`) merkitys varmistamaton → ei käytetä. Vain staattinen geometria: `spawn.isIntersecting` tarkistaa autot erikseen ja staattiset `castRayStatic`illa (`spawn.lua:216-235`) → **autoja (myös omaa) ei osu**. Argumentit vec3 (cdata); käytä kahta uudelleenkäytettyä vec3:a kuten `vobstacle.lua:192-200`.
- `Engine.castRay(origin, target, includeTerrain, renderGeometry)` on olemassa ("SLOW", palauttaa `nil` tai taulun `pt`, `norm`, ...; `ge/ge_utils.lua:1327-1338`, `mcp/tools/scene.lua:150-158`) → ei profilointiin. `be:castRay(a, b)` vain vanhassa skenaariossa (`scenario/busdriver.lua:324`, palautusarvon merkitys epäselvä) → ei käytetä. `be:castRayStatic`ia ei ole lähteessä.
- Auton `obj:castRayStatic(pos, dir, dist)` (`vehicle/ai.lua:481`) jää käyttämättä: GE:n globaali riittää 0.40.6:ssa. Puuttuessa (muu versio) profilointi kieltäytyy (`no_raycast`).

### Resetin käsijarru
- Järjestys `onVehicleReset`issa (`vehicle/main.lua:448-489`): ensin `extensions.hook("onReset")` (`:454`, meidän `vdrive.onReset`), sitten `input.reset()` (`:474`: `M.lastInputs = {}`, `vehicle/input.lua:694-697`), viimeisenä `controller.resetLastStage()` (`:484`) → `vehicleController.resetLastStage` → `setParkingBrakeOnSpawn()` (`vehicleController.lua:951-952`, `:854-861`; oletus `smartParkingBrakeActiveUponSpawn = true`, `:139`, `:1006`) → `smartParkingBrake(1)` suodattimella `FILTER_DIRECT` (= 2, `common/inputFilters.lua:9`) → "isAxis" → `input.event("parkingbrake", 1, FILTER_DIRECT)` **ilman lähdettä** (`vehicleController.lua:425-450`) → `source = "local"` (`input.lua:723`) → `lastInputs["local"].parkingbrake = 1` ja `input.state.parkingbrake.val = 1`.
- **Ei luovuta seuraavaa ajoa:** (1) tapahtuma kulkee `fearless_vinput`in kääreen läpi resetin hetkellä, kun `vdrive.onReset` on jo päättänyt ajon (`vdrive.lua:1168-1175`, `run = nil` → `onPlayerInput` palauttaa `"pass"`, `vdrive.lua:640-643`). PARKED-ajokin päättyy `onReset`issa (`handOver`), joten GE:n kannattaa vapauttaa pysäköity ajo ennen siirtoa (muuten auto lähettää `stopped reset`). (2) Seuraava `start` ottaa kyselyn perustasoksi `pollSeen = localInputsNow()` (`vdrive.lua:729`), jossa `parkingbrake = 1` on jo mukana; `pollTick` luovuttaa vain muuttuneesta arvosta (`vdrive.lua:903-939`). Oma kuljettaja kirjoittaa lähteellä `"fearless"`, joten `"local"`-arvo ei muutu. `inputHeld` ei katso käsijarrua (`vdrive.lua:52`, `:703-708`). **Ehto:** `start` vasta resetin jälkeen (asettuminen < 2 m lähtöpaikasta takaa, ettei start ohita resettiä).
- Valemaailman `W.resetVehicle` (`tests/lua/fake_world.lua:620-630`) ei tee pelin käsijarrukirjoitusta; vanha `test_vdrive_lifecycle` "reset mid-drive" odottaa `parkingbrake.val == 0` → käytös lisätään vain valinnaisena (`opts.parkingBrake`), ks. `docs/briefs/task-9.3-design.md`.

### Autot ja liikenne GE:ssä
- `getAllVehicles()` = kaikki `be:getObject(i)`, `i = 0 .. be:getObjectCount() - 1`, myös passiiviset (`ge/ge_utils.lua:503-514`); aktiiviset `activeVehiclesIterator` / `veh:getActive()` (`:552-572`). Id `veh:getID()` (myös `getId`, `spawn.lua:672`), paikka `veh:getPosition()`. Lista sisältää myös rekvisiitan (Prop) — 300 m:n kielto koskee niitäkin (säde ei näe niitä).
- `trafficActive()` (`fearless/main.lua:464-477`): `gameplay_traffic.getState()` ≠ `"off"` tai `getTrafficAmount() > 0` → `"traffic"`, `gameplay_parking.getParkedCarsAmount() > 0` → `"parked"` (pelin funktiot `gameplay/traffic.lua:297`, `:301`, `gameplay/parking.lua:462`). **Varmistettu.**

## 0.4.0 liikenne (tarkistettu pelin lähteestä 0.40.6, 2026-11-24)

Lähde `reference/beamng/lua/` (vain luku). C++-puolta ei näe; päätelmät merkitty.

### Muut autot autossa: `mapmgr.getObjects()`
- Jokainen pyörällinen auto lähettää tilansa GE:lle joka fysiikkaruutu: `mapmgr.init` kytkee `sendTracking`in, kun `wheels.wheelCount > 0` (`vehicle/mapmgr.lua:173-177`); kutsu `vehicle/main.lua:92` ("must be before ai"). **Ei riipu pelin AI:sta** eikä `avoidCars`ista (`avoidCars` suodattaa vain pelin AI:n oman käytön, `vehicle/ai.lua:2666-2672`). Liikenne- ja pysäköidyt autot ovat tavallisia autoja → mukana. Piilotetut/epäaktiiviset (allas, `setActiveAmount`, `gameplay/traffic.lua:773`, `gameplay/parking.lua:453`) eivät aja auton Luaa → eivät mukana (päätelmä).
- GE kokoaa `map.objectData`-viestit tauluun `M.objects[id]` ja lähettää sen postilaatikkoon `objUpdate` joka GE-ruutu, kun `dtSim > 0` (`ge/map.lua:3645-3650`). Auto lukee `mapmgr.getObjects()` → `obj:getLastMailboxToBuffer("objUpdate", buf)` + `lpack.decode`, kerran per simulaatioaika (`vehicle/mapmgr.lua:179-191`). Tyhjä postilaatikko → tyhjä taulu.
- Palautus = **taulu id → tila** (`for plID, vI in pairs(mapmgr.getObjects())`, `ai.lua:2666`), **myös oma auto** (ohita `plID == objectId`). Kentät (`ge/map.lua:3838-3861`): `id`, `active` (= `playerInfo.anyPlayerSeated` lähettäjässä, **ei** "olemassa", `mapmgr.lua:130`), `damage` (kokonaisluku), `states` (`horn`, `lightbar`, `hazard_enabled`, `ignitionLevel` 0/1, `turnsignal` — vain nollasta poikkeavat), `uiState`, `objectCollisions` (id → 1), `pos`, `vel`, `dirVec`, `dirVecUp` (vec3 lpackin jälkeen; pelin AI käyttää suoraan vec3:na, `ai.lua:2683-2697`), `isParked`, `view`. **Ei mittoja.**
- `pos` = `object:getPositionXYZ()` = auton origo (ei keskipiste). Keskipiste: `obj:getObjectCenterPositionXYZ(id)` (`ai.lua:230-237`, OBB-rakennus) tai pelin AI:n tapa etupäästä `obj:getObjectFrontPositionXYZ(id)` + `dirVec` (`ai.lua:2692-2704`). Mitat vieraalle id:lle: `obj:getObjectInitialLength(id)`, `obj:getObjectInitialWidth(id)`, `obj:getObjectInitialHeight(id)` (`ai.lua:235-237`, `:2689-2690`); toimivat millä tahansa `getObjects`in id:llä (pelin AI kutsuu niitä kaikille). Pelin AI lisää pituuteen 0,3.
- `isParked`: GE `object.isParked and true` (`ge/map.lua:3850`), arvo dynaamisesta kentästä `"true"` (`gameplay/parking.lua:619`). Asettamattoman kentän arvo (nil vai `""`) ei näy lähteestä — `""` olisi Luassa tosi → **älä luota pelkkään `isParked`iin**: pysäköity = `isParked` **ja** nopeus < 1 m/s, tai nopeus < 0,3 m/s ≥ 5 s (suunnitelma §3.2).
- Respawn/katoaminen: liikenne siirtää autoja näkymättömiin (`gameplay/traffic.lua` respawn) → sama id, sijainti hyppää; poistettu auto puuttuu taulusta. Seuranta: ei päivitystä 1 s → poisto, hyppy > 30 m / 0,2 s → uusi seuranta (§10.1).

### Kaistat ja ajopuoli
- GE-reunan kentät (`ge/map.lua:691-705`): `oneWay`, `lanes`, `inNode`, `outNode`, `inPos`, `outPos`, `inRadius`, `outRadius`, `speedLimit`, `type`, `drivability`. `lanes` täytetään latauksessa aina (`:708-709`, puuttuessa `getEdgeLaneConfig` säteestä `:548-564`).
- `lanes`-merkkijono: merkit **vasemmalta oikealle** katsottuna suuntaan `inNode → outNode`; `+` = ajaa `inNode → outNode`, `-` = vastaan, `0` tuntematon (`flipLanes` `ge/map.lua:166-172`, `ai.lua:1131-1137`). Esim. oikeanpuoleinen liikenne `"-+"`, 2+1-tie `"-++"`. Kulku `outNode → inNode` → merkkijono käännetään ja merkit vaihdetaan (`ai.lua:1155-1175`: `edge.inNode == fromNode and lanes or flipLanes(lanes)`). Tiedostosta (`road.lanesLeft/Right`, `:630-642`); yksisuuntainen `-`-alkuinen käännetään latauksessa.
- Säteestä: `numOfLanesFromRadius(r1, r2) = max(1, floor(min(r1, r2)·2/3,61 + 0,5))`; kaksisuuntaisella puolet kumpaankin (`max(1, floor(n·0,5))`) (`ge/map.lua:542-560`).
- Ajopuoli: `map.getRoadRules().rightHandDrive` (GE, `ge/map.lua:149-157`; oletus `false` = oikeanpuoleinen liikenne, tasotiedoston `roadRules`); autossa `mapmgr.rules.rightHandDrive` (`vehicle/mapmgr.lua:63`). `true` → vasemmanpuoleinen liikenne, säteestä tehdyt kaistat `"+-"`.

### Säde ja maasto
- `castRayStatic` **osuu maastoon** (päätelmä, vahva): `vehicle/scriptai.lua:90` mittaa maan korkeuden pyörien alta säteellä alaspäin millä tahansa kartalla, `ge/spawn.lua:299` ja `core/cameraModes/droneChase.lua:32` samoin maahan. → Mäen harja näkyy säteelle; polun `z`-tarkistus jää varmistukseksi (§3.7). Pelin AI käyttää samaa näkölinjatestiin (`ai.lua:4233`) ja ohitustilan sivusäteisiin (`ai.lua:5257`).
- Autoja säde ei näe (0.3.7-merkintä yllä); pelin AI lisää autot itse OBB-leikkauksella (`ai.lua:474-482`).
