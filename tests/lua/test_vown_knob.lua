-- The shadow crash knobs' samples (q137b, docs/briefs/q137b_shadow_learn.md): the car's "knob_sample" line per
-- evade / squeeze (VEH.knobEvade), per young lead's confirmation (VEH.knobLead) and at the run's crash
-- (VEH.knobCrash). The helpers are driven directly on a run's state with a fake damage reading; the
-- evade io's hook is covered by test_vown_evade.lua.
local T = require("testlib")
local H = require("ge_drive")
local vown, newGame, startOwn = H.vown, H.newGame, H.startOwn

local KEYS = {"t", "traffic", "knobEv", "knobLead", "knobHitT"}

local function onRun(f)
  local game = newGame({})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  T.ok(st and V, "a run's state")
  local saved, dn = {}, V.damageNow
  for _, key in ipairs(KEYS) do saved[key] = st[key] end
  st.t, st.knobEv, st.knobLead, st.knobHitT = 100, nil, nil, nil
  local dmg = {v = 10}
  V.damageNow = function() return dmg.v end
  local ok, err = pcall(f, st, V, dmg)
  V.damageNow = dn
  for _, key in ipairs(KEYS) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end

local function sink()
  local logs = {}
  return logs, {send = function(kind, _, f) if kind == "knob_sample" then logs[#logs + 1] = f end end}
end

T.test("vown knob: an evade start then done without damage is one clean evade_margin sample", function()
  onRun(function(st, V)
    local logs, c = sink()
    V.knobEvade(c, {phase = "start", id = "o1", margin = 0.6})
    st.t = st.t + 4
    V.knobEvade(c, {phase = "done", id = "o1", min_clear = 0.7123})
    T.eq(#logs, 1, "one sample")
    T.eq(logs[1].knob, "evade_margin", "knob")
    T.eq(logs[1].outcome, "clean", "outcome")
    T.eq(logs[1].id, "o1", "id")
    T.eq(logs[1].min_clear, 0.71, "clearance")
    T.eq(logs[1].dmg, 0, "rise")
    T.eq(logs[1].t, 4, "duration")
    T.eq(logs[1].margin, 0.6, "margin")
    T.eq(st.knobEv.o1, nil, "closed")
    V.knobEvade(c, {phase = "done", id = "o1"})
    T.eq(#logs, 1, "a second done sends nothing")
  end)
end)

T.test("vown knob: a squeeze start is the squeeze_gap knob; a damage rise of HIT_DAMAGE is a contact", function()
  onRun(function(st, V, dmg)
    local logs, c = sink()
    V.knobEvade(c, {phase = "start", id = "o2", squeeze = true})
    dmg.v = dmg.v + V.HIT_DAMAGE - 1
    V.knobEvade(c, {phase = "done", id = "o2"})
    T.eq(logs[1].knob, "squeeze_gap", "knob")
    T.eq(logs[1].outcome, "clean", "one under the threshold")
    V.knobEvade(c, {phase = "start", id = "o3", squeeze = true})
    dmg.v = dmg.v + V.HIT_DAMAGE
    V.knobEvade(c, {phase = "done", id = "o3"})
    T.eq(logs[2].outcome, "contact", "at the threshold")
    T.eq(logs[2].dmg, V.HIT_DAMAGE, "the rise")
  end)
end)

T.test("vown knob: a pass, a crawl over (q134c), a missing damage reading and a missing start open nothing", function()
  onRun(function(st, V, dmg)
    local logs, c = sink()
    V.knobEvade(c, {phase = "start", id = "p1", src = "pass"})
    V.knobEvade(c, {phase = "start", id = "p2", over = true})
    dmg.v = nil
    V.knobEvade(c, {phase = "start", id = "p3"})
    dmg.v = 10
    V.knobEvade(c, {phase = "done", id = "p1"})
    V.knobEvade(c, {phase = "done", id = "p2"})
    V.knobEvade(c, {phase = "done", id = "p3"})
    V.knobEvade(c, {phase = "reject", id = "p4"})
    T.eq(#logs, 0, "nothing sent")
    T.ok(st.knobEv == nil or next(st.knobEv) == nil, "nothing open")
    -- no reading at the done: no evidence, the entry goes
    V.knobEvade(c, {phase = "start", id = "p5"})
    dmg.v = nil
    V.knobEvade(c, {phase = "done", id = "p5"})
    T.eq(#logs, 0, "no sample without a reading")
    T.eq(st.knobEv.p5, nil, "closed")
  end)
end)

T.test("vown knob: the run's crash closes every open evade and a young lead's confirmation with a contact", function()
  onRun(function(st, V)
    local logs, c = sink()
    V.knobEvade(c, {phase = "start", id = "a"})
    V.knobEvade(c, {phase = "start", id = "b", squeeze = true})
    st.knobLead = {id = 7, t0 = st.t - 1, v0 = 20, vMin = 20}
    V.knobCrash(c)
    local by = {}
    for _, l in ipairs(logs) do by[l.id] = l end
    T.eq(#logs, 3, "three samples")
    T.eq(by.a.knob .. by.a.outcome, "evade_margincontact", "the evade")
    T.eq(by.b.knob .. by.b.outcome, "squeeze_gapcontact", "the squeeze")
    T.eq(by[7].knob .. by[7].outcome, "lead_confirm_scontact", "the lead")
    T.eq(st.knobEv, nil, "evades cleared")
    T.eq(st.knobLead, nil, "lead cleared")
    V.knobCrash(c)
    T.eq(#logs, 3, "nothing left for a second call")
  end)
end)

T.test("vown knob: bounded state, at most 8 open entries (the oldest goes) and stale ones dropped after 60 s", function()
  onRun(function(st, V)
    local logs, c = sink()
    for i = 1, 10 do
      st.t = st.t + 1
      V.knobEvade(c, {phase = "start", id = "e" .. i})
    end
    local n = 0
    for _ in pairs(st.knobEv) do n = n + 1 end
    T.eq(n, V.KNOB_MAX_OPEN, "capped")
    T.eq(st.knobEv.e1, nil, "the oldest dropped")
    T.eq(st.knobEv.e2, nil, "the next oldest too")
    T.ok(st.knobEv.e10 ~= nil, "the newest kept")
    -- the same id again replaces its entry (no growth)
    V.knobEvade(c, {phase = "start", id = "e10"})
    n = 0
    for _ in pairs(st.knobEv) do n = n + 1 end
    T.eq(n, V.KNOB_MAX_OPEN, "a replaced entry does not grow the table")
    st.t = st.t + V.KNOB_OPEN_S + 1
    V.knobEvade(c, {phase = "start", id = "fresh"})
    n = 0
    for _ in pairs(st.knobEv) do n = n + 1 end
    T.eq(n, 1, "the stale ones dropped silently")
    T.eq(#logs, 0, "no sample for them")
  end)
end)

-- A traffic table with one track: a young unknown respawn (age s on the traffic clock) or a settled car.
local function traffic(st, young, age)
  st.traffic = {clock = 50, tracks = {[7] = {first = 50 - age, spawn = young and {known = false} or {known = true}}}}
end

T.test("vown knob: a young lead gone within a second after the own car shed 1 m/s is a phantom", function()
  onRun(function(st, V)
    local logs, c = sink()
    traffic(st, true, 0.2)
    V.knobLead(c, "new", 7, 20)
    T.ok(st.knobLead and st.knobLead.id == 7, "remembered")
    st.t = st.t + 0.3
    V.knobLead(c, "step", 7, 19)
    st.t = st.t + 0.3
    V.knobLead(c, "step", 7, 18.5)
    V.knobLead(c, "gone", 7, 18.5)
    T.eq(#logs, 1, "one sample")
    T.eq(logs[1].knob .. logs[1].outcome, "lead_confirm_sphantom", "the sample")
    T.eq(logs[1].id, 7, "id")
    T.eq(logs[1].life, 0.6, "life")
    T.eq(logs[1].dv, 1.5, "speed shed")
    T.eq(st.knobLead, nil, "cleared")
  end)
end)

T.test("vown knob: no phantom for a small speed drop, a late gone, a settled lead or another lead's gone", function()
  onRun(function(st, V)
    local logs, c = sink()
    traffic(st, true, 0.2)
    V.knobLead(c, "new", 7, 20)
    st.t = st.t + 0.5
    V.knobLead(c, "step", 7, 19.5)
    V.knobLead(c, "gone", 7, 19.5)
    T.eq(#logs, 0, "0.5 m/s is no cost")
    V.knobLead(c, "new", 7, 20)
    V.knobLead(c, "step", 7, 15)
    st.t = st.t + 1.5
    V.knobLead(c, "step", 7, 15)
    V.knobLead(c, "gone", 7, 15)
    T.eq(#logs, 0, "gone after 1.5 s")
    traffic(st, false, 0.2)
    V.knobLead(c, "new", 7, 20)
    T.eq(st.knobLead, nil, "a known-velocity spawn is not remembered")
    V.knobLead(c, "step", 7, 10)
    V.knobLead(c, "gone", 7, 10)
    traffic(st, true, 3)
    V.knobLead(c, "new", 7, 20)
    T.eq(st.knobLead, nil, "an old track is not remembered")
    traffic(st, true, 0.2)
    V.knobLead(c, "new", 7, 20)
    V.knobLead(c, "step", 7, 10)
    V.knobLead(c, "gone", 8, 10)
    T.eq(#logs, 0, "another id's gone: nothing")
    T.eq(st.knobLead, nil, "and the memory is cleared")
    -- a new non-young lead replaces a remembered young one
    traffic(st, true, 0.2)
    V.knobLead(c, "new", 7, 20)
    traffic(st, false, 5)
    V.knobLead(c, "new", 7, 20)
    T.eq(st.knobLead, nil, "any other lead clears it")
  end)
end)

T.test("vown knob: a damage rise within 3 s of a young lead's start is a lead_confirm_s contact, a later one is not", function()
  onRun(function(st, V)
    local logs, c = sink()
    traffic(st, true, 0.2)
    V.knobLead(c, "new", 7, 20)
    st.t = st.t + 1
    st.knobHitT = st.t -- (what VEH.hitStep's rise records)
    V.knobLead(c, "step", 7, 18)
    T.eq(#logs, 1, "one sample")
    T.eq(logs[1].knob .. logs[1].outcome, "lead_confirm_scontact", "the sample")
    T.eq(st.knobLead, nil, "cleared")
    V.knobLead(c, "new", 7, 20)
    st.t = st.t + 4
    st.knobHitT = st.t
    V.knobLead(c, "step", 7, 20)
    T.eq(#logs, 1, "a rise 4 s after the start is another thing")
    T.eq(st.knobLead, nil, "and the memory ends")
    -- a hit before the lead began does not count
    st.knobHitT = st.t - 10
    V.knobLead(c, "new", 7, 20)
    V.knobLead(c, "step", 7, 20)
    T.eq(#logs, 1, "an earlier hit is no evidence")
    T.ok(st.knobLead ~= nil, "still watching")
  end)
end)

T.test("vown knob: a reject drops the entry, so a later crash labels nothing (a rejected pole 63 s earlier)", function()
  onRun(function(st, V)
    local logs, c = sink()
    V.knobEvade(c, {phase = "start", id = "pole"})
    st.t = st.t + 63
    V.knobEvade(c, {phase = "reject", id = "pole", reason = "blocked"})
    T.eq((st.knobEv or {}).pole, nil, "closed by the reject")
    T.eq(#logs, 0, "no sample for a reject")
    V.knobEvade(c, {phase = "reject", id = "never_opened"}) -- harmless
    V.knobEvade(c, {phase = "start", id = "now"})
    V.knobCrash(c)
    T.eq(#logs, 1, "only the evade still open at the crash")
    T.eq(logs[1].id, "now", "the open one")
    -- a reject soon after the start (an aborted record) also closes it
    V.knobEvade(c, {phase = "start", id = "quick"})
    st.t = st.t + 2
    V.knobEvade(c, {phase = "reject", id = "quick", reason = "recover"})
    V.knobCrash(c)
    T.eq(#logs, 1, "the aborted one labels nothing")
  end)
end)

T.test("vown knob: a stale entry (> 60 s) gives no sample on the done and the crash paths", function()
  onRun(function(st, V, dmg)
    local logs, c = sink()
    V.knobEvade(c, {phase = "start", id = "old1"})
    V.knobEvade(c, {phase = "start", id = "old2"})
    st.t = st.t + V.KNOB_OPEN_S + 1
    V.knobEvade(c, {phase = "done", id = "old1", min_clear = 1})
    T.eq(#logs, 0, "a stale done: nothing")
    T.eq(st.knobEv.old1, nil, "and the entry is gone")
    dmg.v = dmg.v + 200
    V.knobCrash(c)
    T.eq(#logs, 0, "a stale entry at the crash: nothing")
    T.eq(st.knobEv, nil, "state cleared")
  end)
end)

T.test("vown knob: a hit and then the young lead gone before the next step is a contact, not a phantom", function()
  onRun(function(st, V)
    local logs, c = sink()
    traffic(st, true, 0.2)
    V.knobLead(c, "new", 7, 20)
    st.t = st.t + 0.4
    V.knobLead(c, "step", 7, 18)
    st.t = st.t + 0.2
    st.knobHitT = st.t -- the hit, then the lead vanishes before the next step
    V.knobLead(c, "gone", 7, 18)
    T.eq(#logs, 1, "one sample")
    T.eq(logs[1].outcome, "contact", "contact")
    T.eq(logs[1].knob, "lead_confirm_s", "knob")
    T.eq(st.knobLead, nil, "cleared")
  end)
end)

T.test("vown knob: another track generation under the lead's id is not its case (step, gone and crash)", function()
  onRun(function(st, V)
    local logs, c = sink()
    traffic(st, true, 0.2)
    st.traffic.tracks[7].gen = 1
    V.knobLead(c, "new", 7, 20)
    T.eq(st.knobLead and st.knobLead.gen, 1, "bound to the generation")
    st.t = st.t + 0.4
    V.knobLead(c, "step", 7, 18)
    st.traffic.tracks[7].gen = 2
    V.knobLead(c, "gone", 7, 17)
    T.eq(#logs, 0, "gone of another generation: nothing")
    traffic(st, true, 0.2)
    st.traffic.tracks[7].gen = 1
    V.knobLead(c, "new", 7, 20)
    st.traffic.tracks[7].gen = 2
    st.knobHitT = st.t
    V.knobLead(c, "step", 7, 20)
    T.eq(#logs, 0, "a step of another generation with a hit: nothing")
    T.eq(st.knobLead, nil, "memory dropped")
    st.traffic.tracks[7].gen = 1
    V.knobLead(c, "new", 7, 20)
    st.traffic.tracks[7].gen = 2
    V.knobCrash(c)
    T.eq(#logs, 0, "a crash with another generation: nothing")
  end)
end)

T.test("vown knob: a merged evasion's reject drops every open entry; another candidate's reject keeps them", function()
  onRun(function(st, V)
    local logs, c = sink()
    -- (q137b re-review) A and B merged into one record; its abort sends the reject for B only
    V.knobEvade(c, {phase = "start", id = "A"})
    V.knobEvade(c, {phase = "start", id = "B"})
    V.knobEvade(c, {phase = "reject", id = "B", reason = "recover"})
    V.knobCrash(c)
    T.eq(#logs, 0, "A belonged to the aborted record: no contact for it")
    -- a candidate that was never opened is rejected while an evasion runs: the open one stays
    V.knobEvade(c, {phase = "start", id = "C"})
    V.knobEvade(c, {phase = "reject", id = "other", reason = "no_gap"})
    T.ok(st.knobEv and st.knobEv.C ~= nil, "C still open")
    V.knobCrash(c)
    T.eq(#logs, 1, "C labelled at the crash")
    T.eq(logs[1].id, "C", "the open one")
  end)
end)

T.test("vown knob (q103 re-review): a departure build restores the calm ceiling the driven plan was built with", function()
  onRun(function(st, V)
    local has = false
    for _, k in ipairs(V.DEPART_KEYS) do if k == "paceCeil" then has = true end end
    T.ok(has, "paceCeil is saved and restored around VEH.departProf")
  end)
end)
