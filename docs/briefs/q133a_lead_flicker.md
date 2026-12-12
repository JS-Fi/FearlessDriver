# q133a: lead flicker (a respawned car read as a lead for one sample)

## Root cause (owner's drives 11 Dec 2026)
- 79 of 251 new leads were gone again within 1 s; 24 of the 48 in drive A came with a brake > 0.5, most at 60-73 m/s.
- The typical case is a car the game respawned 150-360 m ahead (`fearless/traffic` `tr.spawn`, q126). Its first one or two
  samples carry its old velocity and heading, often from behind us and so in our direction. `classOf` reads it as "lead",
  `GD.leadStop` takes it with vL 0 (speed unknown, `vUnk`), 15 (`SPAWN_V` guess) or the stale speed. The stop is within the
  own stopping reach at 60+ m/s, so the profile brakes at full. 0.1 s later the car is classed oncoming and the lead is gone.
  Examples: A 738.29 (24567, 209 m, vl 0, 73 m/s, brake 1.0), A 1023.12, A 1666.37, C 383.46 (crash precursor), A 367.64
  and 1607.23 (vl 15).
- The existing `vUnk` skip only works beyond the own stop's reach plus `VUNK_S`, about 370-420 m at 64-73 m/s. Almost every
  respawn is nearer than that.

## Fix (guard.lua `leadStop`)
`M.LEAD_CONFIRM_S = 0.3`. A track with `tr.spawn`, a velocity that is not yet settled (`spawn.known` false) and an age under
`LEAD_CONFIRM_S` by the traffic clock is not a lead when its rear is farther than `TR.SPAWN_MIN` (100 m) from the own front.
After that it is picked as before. A settled velocity (`spawn.known`, about 0.2 s for a car that really drives
10+ m/s) is picked at once. Nearer than 100 m nothing changes, because the game never respawns that close.

The guard's swept check (`GD.check`) is not changed. On crash A 462.72 it braked on the lead's first frame (`veh_brake` 1),
so the real slow lead at 185 m still brakes at the same moment. A car that drove into view (no respawn) is a lead on
its first sample, as before.

## Tests (tests/lua/test_guard.lua)
- A respawn read as a lead on its old velocity, 214 m ahead at 72 m/s, then oncoming 0.1 s later: never a lead.
- A slow car 185 m ahead from 76 m/s:
  - driven into view: a lead on its first observation;
  - respawned: no lead on the first sample, but `GD.check` brakes for it; a lead after `LEAD_CONFIRM_S`, or earlier once its
    velocity is settled.
- The 0.4.8 fix D test now expects the confirmation at 144 m before the reach rule applies.

## Review (Codex, 12 Dec 2026) and the accepted trade-off
- Serious, accepted: a real slow respawn the guard does not yet brake for gets its lead stop 0.2-0.3 s later. In Codex's
  replay that was 72 m/s, a lead at 15 m/s, 240 m and stopA 7.5: 11.4 m of gap lost. That stop was already beyond the
  braking capability without the delay. Every phantom brake in the owner's drives had the same geometry, so this delay is
  the cost of the fix. The owner chose boldness: no top-speed cap, and crashes in these cases are accepted.
- Minor, theoretical, not changed:
  - A held lead whose track jumps loses its hold for the confirmation time.
  - A track lost for over 1 s and back (`gen > 1`) waits too.
  - Without `T.clock` the filter is off.
  - `VEH.wishLead`'s pass prediction can miss a young respawn for 0.3 s.
- Test added: past `LEAD_CONFIRM_S` the 0.4.8 `vUnk` reach rule alone still skips a far unknown-speed respawn.
