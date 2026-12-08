local T = require("testlib")
local H = require("ge_drive")

local function fixture()
  local game = H.newGame()
  local runId = H.startOwn(game)
  local driver = H.vown(game)
  local st, veh = driver.debugState(), driver.debugVeh()
  local events = {}
  local c = {send = function(name, id, fields)
    if name == "dec" or name == "dec_out" or name == "meet_sample" then
      T.eq(id, runId, "decision run")
      events[#events + 1] = {name = name, fields = fields}
    end
  end}
  st.t = 0
  st.traffic = {tracks = {[42] = {gen = 3}}}
  st.lead = {id = 42, vL = 12.345, gap = 0}
  return st, veh, c, events, driver, runId
end

T.test("decision log: skip, start, done share one id and outcome", function()
  local st, veh, c, events = fixture()
  veh.passSkip(c, 42, "busy", nil, 20.123, 3.5)
  st.t = 1.5
  veh.passSkip(c, 42, "busy", nil, 22, 3.5)
  T.eq(#events, 1, "identical skip grouped")
  T.deepEq(events[1], {name = "dec", fields = {dv = 1, kind = "pass", fv = 2, did = "p1",
    seq = 1, tgt = 42, gen = 3, act = "wait", why = "busy", x = {v = 20.12, vL = 12.35, gapL = 0, hw = 3.5}}},
    "only computed features present")
  veh.passSkip(c, 42, "horizon", {cars = 2}, 22, 3.5)
  T.eq(events[2].fields.seq, 2, "reason change")
  local plan = {ids = {42}, vL = 12, dPass = 50.129, tPass = 2.01}
  st.t, st.hitDmg, st.pass = 2.25, {d = 10.1}, {id = 42}
  veh.passLog(c, {phase = "start", id = 42, sight_by = "seen", back = false}, nil, plan, 23)
  T.deepEq(events[3], {name = "dec", fields = {dv = 1, kind = "pass", fv = 2, did = "p1", seq = 3, tgt = 42,
    gen = 3, act = "start", why = "seen", x = {v = 23, vL = 12, gapL = 0, ids = 1, gapMode = 0, dPass = 50.13,
      tPass = 2.01, okB = 0}}}, "start fields")
  st.t, st.hitDmg = 6.75, {d = 12.5}
  veh.passDecisionLead(c, nil)
  veh.passLog(c, {phase = "done", id = 42, gap = 5.612})
  veh.passLog(c, {phase = "done", id = 42})
  veh.passDecisionRunEnd(c)
  T.eq(#events, 4, "exactly one outcome")
  T.deepEq(events[4], {name = "dec_out", fields = {did = "p1", res = "done", t_wait = 2.25,
    t_man = 4.5, gap = 5.61, dmg = 2.4}}, "completed pass")
end)

T.test("decision log: a replaced generation and a vanished lead both close as gone", function()
  local st, veh, c, events = fixture()
  veh.passSkip(c, 42, "busy")
  st.t, st.traffic.tracks[42].gen = 2, 4
  veh.passDecisionLead(c, 42)
  veh.passSkip(c, 42, "busy")
  st.t, st.lead = 3, nil
  veh.passDecisionLead(c, nil)
  T.deepEq(events[2].fields, {did = "p1", res = "gone", t_wait = 2}, "generation changed")
  T.eq(events[3].fields.did, "p2", "new opportunity even with an identical legacy skip key")
  T.eq(events[3].fields.gen, 4, "new generation")
  T.deepEq(events[4].fields, {did = "p2", res = "gone", t_wait = 1}, "lead disappeared")
  T.eq(#events, 4, "both opportunities closed")
end)

T.test("decision log: run end closes the opportunity and the next run restarts numbering", function()
  local st, veh, c, events, driver, runId = fixture()
  veh.passSkip(c, 42, "busy")
  st.t = 3
  driver.stopped({id = runId}, c)
  T.deepEq(events[2].fields, {did = "p1", res = "end", t_wait = 3}, "run ended while waiting")
  driver.beginStop({id = runId}, "ge_stop", c)
  veh.passLog(c, {phase = "start", id = 42})
  driver.debugState().t = 1
  driver.stopped({id = runId}, c)
  T.eq(events[3].fields.did, "p1", "new run counter")
  T.deepEq(events[4].fields, {did = "p1", res = "end", t_wait = 0, t_man = 1}, "run ended during pass")
  T.eq(#events, 4, "both opportunities closed")
end)

T.test("decision log: abort keeps its reason and a confirmed return snapshot inside the pass", function()
  local st, veh, c, events = fixture()
  veh.passLog(c, {phase = "start", id = 42})
  st.t = 2
  local cand = {t = 1.9, snap = {onc_t = 3.25}}
  st.opp, st.oppCand = {t0 = 0.1, why = "pass", id = 42}, cand
  veh.passLog(c, {phase = "abort", id = 42, why = "ground"})
  veh.passDecisionFlush(c)
  T.eq(#events, 1, "wait for the in-pass leave to be confirmed")
  st.t = 2.1
  veh.oppLeave(c, 20, nil, cand)
  veh.passDecisionFlush(c)
  veh.passDecisionRunEnd(c)
  T.deepEq(events[2].fields, {did = "p1", res = "abort", why = "ground", t_wait = 0, t_man = 2, onc_t = 3.25},
    "abort time and return snapshot")
  T.eq(#events, 2, "exactly one outcome")
end)

T.test("decision log: a started decision whose pass vanished without an end closes as lost", function()
  local st, veh, c, events = fixture()
  st.pass = {id = 42}
  veh.passLog(c, {phase = "start", id = 42})
  st.t = 1
  veh.passDecisionLead(c, 42)
  T.eq(#events, 1, "still passing")
  st.pass, st.t = nil, 2
  veh.passDecisionLead(c, 42)
  T.deepEq(events[2].fields, {did = "p1", res = "abort", why = "lost", t_wait = 0, t_man = 2}, "orphan closed")
  veh.passSkip(c, 42, "busy")
  T.eq(events[3].fields.did, "p2", "the next opportunity opens")
end)

T.test("decision log: a narrow meeting logs go, slow and stop before its passed sample", function()
  local st, veh, c, events = fixture()
  local tr = st.traffic.tracks[42]
  local k, pr = {speed = 20.123}, {s = 0, hw = 2.612}
  st.dims = {halfWidth = 1.06, front = 3.7, rear = 0.9}
  st.laneMeet = {id = 42, narrow = true, class = "oncoming", gap = 30.126}
  st.plan = {lim = "vehicle"}
  veh.meetSampleStep(c, k, pr)
  T.deepEq(events[1], {name = "dec", fields = {dv = 1, kind = "meet", fv = 1, did = "m1",
    seq = 1, tgt = 42, gen = 3, act = "go", why = "free", x = {v = 20.12, d = 30.13, hw = 2.61,
      own_w = 2.12, strip = 0, standing = 0, k_fgap = 0.6, k_nmeet = 12, k_fastv = 30}}},
    "unavailable features are absent")
  st.t = 2
  veh.meetSampleStep(c, k, pr)
  T.eq(#events, 1, "repeat stays grouped after the reason interval")

  st.t = 2.1
  tr.speed, tr.wid, tr.stillFor = 12.126, 2.031, 0
  st.meetLane = {id = 42, strip = true}
  st.meetCap = {id = 42, src = "gap", v = 12.124, gap = 0.346}
  veh.meetSampleStep(c, k, pr)
  T.deepEq(events[2], {name = "dec", fields = {dv = 1, kind = "meet", fv = 1, did = "m1",
    seq = 2, tgt = 42, gen = 3, act = "slow", why = "cap_gap", x = {v = 20.12, onc_v = 12.13, d = 30.13,
      hw = 2.61, own_w = 2.12, onc_w = 2.03, strip = 1, standing = 0, oncStill = 0, cap = 12.12,
      capGap = 0.35, k_fgap = 0.6, k_nmeet = 12, k_fastv = 30}}}, "cap and current track features")

  st.t, k.speed, tr.stillFor = 2.2, 0, 0.1
  st.narrowStop = {id = 42, room = 0, need = 2.736}
  st.laneMeet, st.meetCap, tr.ds, pr.hw = nil, nil, 7.345, nil
  tr.x, tr.y, k.x, k.y, k.fx, k.fy = 0, 10, 0, 0, 0, 1
  veh.meetSampleStep(c, k, pr)
  T.deepEq(events[3], {name = "dec", fields = {dv = 1, kind = "meet", fv = 1, did = "m1",
    seq = 3, tgt = 42, gen = 3, act = "stop", why = "narrow_stop", x = {v = 0, onc_v = 12.13, d = 7.35,
      own_w = 2.12, onc_w = 2.03, strip = 1, holds = 0, standing = 1, oncStill = 1, room = 0, need = 2.74,
      k_fgap = 0.6, k_nmeet = 12, k_fastv = 30}}}, "the stop bypasses the reason interval")
  st.t, pr.s, tr.myaw = 3, 30, -math.pi / 2
  veh.meetSampleStep(c, k, pr)
  T.eq(#events, 4, "three decisions and one sample")
  T.eq(events[4].name, "meet_sample", "the sample is the only outcome")
  T.eq(events[4].fields.outcome, "passed", "fully past")
  T.eq(events[4].fields.did, "m1", "sample shares the meeting id")
end)

T.test("decision log: overlapping meetings rate-limit their own reasons and flush with their ids", function()
  local st, veh, c, events, driver, runId = fixture()
  local k = {speed = 10}
  st.dims = {halfWidth = 1}
  st.traffic.tracks[42].ds = 22
  st.laneMeet = {id = 42, narrow = true, class = "oncoming"}
  st.meetCap = {id = 42, src = "gap"}
  veh.meetSampleStep(c, k)
  T.eq(events[1].fields.x.d, nil, "missing gap of the current lane meeting stays absent")
  st.t, st.meetCap.src = 0.5, "gap_lo"
  veh.meetSampleStep(c, k)
  T.eq(#events, 1, "reason-only change inside one second is suppressed")

  local other = {id = 43, narrow = true, class = "oncoming"}
  st.t, st.laneMeet, st.guardStand = 0.75, other, {id = 43}
  st.vehBrake = {action = "brake"}
  veh.meetSampleStep(c, k)
  T.eq(events[2].fields.did, "m2", "overlapping meeting has its own id")
  T.eq(events[2].fields.seq, 1, "overlapping meeting starts at sequence one")
  T.eq(events[2].fields.why, "veh_guard", "guard applies to its counterpart")
  st.t = 1
  veh.meetSampleStep(c, k)
  T.eq(events[3].fields.did, "m1", "one second since the first meeting's last decision")
  T.eq(events[3].fields.seq, 2, "reason-only change advances the sequence")
  T.eq(events[3].fields.why, "cap_gap_lo", "current cap reason")

  st.t, st.bo, st.meetCap.src = 2, {id = 43}, nil
  veh.meetSampleStep(c, k)
  local latest = {}
  for i = 4, #events do latest[events[i].fields.did] = events[i].fields end
  T.eq(latest.m1.why, "cap", "cap without a source")
  T.eq(latest.m2.why, "backoff", "back-off takes precedence over guard")
  T.eq(#events, 5, "one new reason per meeting")

  st.bo = nil
  driver.stopped({id = runId}, c)
  T.eq(#events, 7, "each meeting emits only its run-end sample")
  local samples = {}
  for i = 6, 7 do
    T.eq(events[i].name, "meet_sample", "no dec_out at run end")
    T.eq(events[i].fields.outcome, "run_end", "open meeting closed by the run")
    samples[events[i].fields.id] = events[i].fields.did
  end
  T.deepEq(samples, {[42] = "m1", [43] = "m2"}, "both samples carry their own ids")

  driver.beginStop({id = runId}, "ge_stop", c)
  st = driver.debugState()
  st.dims, st.laneMeet = {halfWidth = 1}, other
  veh.meetSampleStep(c, k)
  T.eq(events[8].fields.did, "m1", "new run restarts meeting numbering")
end)
