# q137b: the first crash knobs learn in shadow (option 1 of q137_crash_knobs.md)

Owner (12.12.): crashes are accepted at first, but the model should learn little by little to avoid them. 13.12.:
"take all of those" (the whole queue, q137 learning included); bridges / map holes stay out of learning (LEFT_OUT,
recover.py stall windows; those are offline-dataset filters and do not touch this online tuner).

Scope: option 1 of `docs/briefs/q137_crash_knobs.md` ("per-knob bounded nudges, the tune.lua stair") for the three
knobs with the clearest crash story, **in shadow**: tuned and logged, never applied (`tune.applied` gives the default
for a `shadow` param). No driving behaviour changes. Un-shadowing a knob is a later, separate step (it needs the
car to read the knob through `VEH.tuned` and an owner decision).

## Knobs (fearless/tune PARAMS, all `kind = "stair"`, `shadow = true`, `v = 1`)

| name | default | min..max (safety bound) | bold | up | down | n_up | hold |
|---|---|---|---|---|---|---|---|
| `evade_margin` (EV.MARGIN) | 0.6 | 0.35..0.9 | -1 | 0.05 | 0.15 | 5 | 5 |
| `squeeze_gap` (style.squeezeGap) | 0.25 | 0.15..0.5 | -1 | 0.02 | 0.06 | 5 | 5 |
| `lead_confirm_s` (GD.LEAD_CONFIRM_S) | 0.3 | 0.1..0.6 | +1 | 0.05 | 0.1 | 3 | 5 |

`bold = +1` for `lead_confirm_s`: a longer confirmation is bolder (fewer phantom brakes, a later brake for a real
lead); a contact veto moves it 2 x down = shorter.

## The car's `knob_sample` event (vown.lua, one line per outcome)

`c.send("knob_sample", st.runId, {knob = <name>, outcome = <string>, id = <track/obstacle id>, ...})`

1. **Evade / squeeze** (helper `VEH.knobEvade(c, f)`, called from `evadeIo`'s `send` beside `VEH.standEvade`):
   - phase `start` with `f.src ~= "pass"` and not `f.over` (q134c crawl is another thing): open
     `st.knobEv[f.id] = {knob = f.squeeze and "squeeze_gap" or "evade_margin", dmg0 = VEH.damageNow(), t0 = st.t,
     margin = f.margin}` (an existing open entry for the same id is replaced).
   - phase `reject` for an open id (rejected, aborted or replaced: the evasion ended without a `done`): the entry is
     dropped silently, no sample (a later crash must not label it `contact`).
   - phase `done` for an open id: an entry older than `KNOB_OPEN_S` is stale (dropped, no sample); otherwise outcome `contact` when `VEH.damageNow() - dmg0 >= VEH.HIT_DAMAGE`, else `clean`;
     fields `min_clear = f.min_clear`, `dmg` (the rise, 2 decimals), `t` (s since the start), `margin`. Close it.
   - the run's crash (`VEH.tick`, the `c.crash(r)` branch, beside `VEH.obsSampleEnd(c, "contact")`): every open,
     non-stale (<= `KNOB_OPEN_S`) entry closes with `contact`.
   - an entry without a `done` (abandoned, replaced plan) is dropped silently after `VEH.KNOB_OPEN_S = 60` s; at most
     8 open entries (oldest dropped). No dmg reading (nil `damageNow`): the entry is not opened.
2. **Lead confirmation** (helper `VEH.knobLead(c, phase, id, v)`, called in `leadStep` where `lead new` / `lead
   gone` are sent; `v` = own speed):
   - `new`: the track is a young unknown respawn (`tr.spawn and not tr.spawn.known`, track age
     `T.clock - tr.first < VEH.KNOB_YOUNG_S = 1.0` by the traffic clock, as guard.lua's q133a check) -> remember
     `st.knobLead = {id, t0 = st.t, v0 = v, vMin = v, gen = VEH.trackGen(id)}`; any other lead clears `st.knobLead`.
   - every frame while it is the lead: `vMin = min(vMin, v)`.
   - the memory is bound to the track generation: a step / gone / crash that finds another `VEH.trackGen(id)` is
     not this lead's case (nothing sent; the memory is dropped).
   - `gone` of that id first checks the hit: a damage rise (`st.knobHitT`) in `[t0, t0 + KNOB_CONTACT_S]` is a
     `contact` (never a phantom). Otherwise `gone` within `VEH.KNOB_FLICKER_S = 1.0` s of its `new` and `v0 - vMin >= VEH.KNOB_BRAKE_DV = 1.0`
     m/s (it cost speed): outcome `phantom`, fields `life`, `dv`. Cleared on any gone.
   - a damage rise (`VEH.hitStep`'s `rise`, and the run's crash) while `st.knobLead` is open and within
     `VEH.KNOB_CONTACT_S = 3.0` s of its `new`: outcome `contact`, cleared.

Constants are `VEH.*` (vown.lua is at the 200-locals limit: no new top-level locals).

## Classification (`fearless/tune` `classify("knob_sample", rec)`)

| knob | outcome | tune |
|---|---|---|
| `evade_margin`, `squeeze_gap` | `contact` | stair `contact` (veto) |
| `evade_margin`, `squeeze_gap` | `clean` | stair `bolder_ok` |
| `lead_confirm_s` | `contact` | stair `contact` (veto) |
| `lead_confirm_s` | `phantom` | stair `worse` (the cautious setting cost a brake) |
| anything else (unknown knob / outcome) | | nothing |

GE `main.lua` sends `knob_sample` through `M.tuneSample` like `meet_sample` / `stand_sample` (own runs only);
`tools/tune_replay.lua` replays it too.

## Known limits (accepted, shadow)

- Credit is coarse: any damage rise during an evade counts against its margin, also a hit by a third car.
- The clean outcome moves the knob bolder every `n_up` clean evades; only contacts move it back (asymmetric 2 x
  veto + hold). In shadow this only shows where the stair would go; un-shadowing needs a look at the logged
  `tune` change records first.
- Learned values are global (`key "*"`); per-surface keys (option 4) later.
- (Codex re-review, accepted) A young lead that disappears in the same frame as a light hit can be sent as
  `phantom` before `VEH.hitStep` records the damage (leadStep runs first). Rare, and in shadow only; a heavy hit is
  the run's crash and is a contact.
- (Codex re-review, fixed) A reject of an open entry drops every open entry: an aborted merged evasion (A + B)
  rejects only B.
