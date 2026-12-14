local T = require("testlib")
local H = require("ge_drive")

local function fixture()
  local game = H.newGame()
  local runId = H.startOwn(game)
  local driver = H.vown(game)
  local st, veh = driver.debugState(), driver.debugVeh()
  local events = {encs = {}}
  local c = {send = function(name, id, fields)
    if name == "enc" then
      T.eq(id, runId, "enc run")
      events.encs[#events.encs + 1] = fields
    elseif name == "dec" or name == "dec_out" or name == "meet_sample" then
      T.eq(id, runId, "decision run")
      events[#events + 1] = {name = name, fields = fields}
    end
  end}
  st.t, st.oppV = 0, nil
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
    seq = 1, tgt = 42, gen = 3, act = "wait", why = "busy", x = {v = 20.12, vL = 12.35, gapL = 0, hw = 3.5}, level = 100}},
    "only computed features present")
  veh.passSkip(c, 42, "horizon", {cars = 2}, 22, 3.5)
  T.eq(events[2].fields.seq, 2, "reason change")
  local plan = {id = 42, mode = "oncoming", ids = {42}, vL = 12, dPass = 50.129, tPass = 2.01}
  st.t, st.hitDmg, st.pass, st.oppV = 2.25, {d = 10.1}, {id = 42}, 23
  veh.passLog(c, {phase = "start", id = 42, sight_by = "seen", back = false}, nil, plan, 23)
  T.deepEq(events[3], {name = "dec", fields = {dv = 1, kind = "pass", fv = 2, did = "p1", seq = 3, tgt = 42,
    gen = 3, act = "start", why = "seen", x = {mode = "oncoming", v = 23, vL = 12, gapL = 0, ids = 1, gapMode = 0,
      dPass = 50.13, tPass = 2.01, okB = 0}, arm = "champ",
    opt = {side = "far", tail = veh.style().reserveTail, gapS = 0, runT = veh.style().runT, src = "champ", p = 1},
    cand = {"far"}, dvDec = 11, level = 100}}, "start fields")
  st.t, st.hitDmg = 6.75, {d = 12.5}
  veh.passDecisionLead(c, nil)
  veh.passLog(c, {phase = "done", id = 42, gap = 5.612})
  veh.passLog(c, {phase = "done", id = 42})
  veh.passDecisionRunEnd(c)
  T.eq(#events, 4, "exactly one outcome")
  T.deepEq(events[4], {name = "dec_out", fields = {did = "p1", res = "done", t_wait = 2.25,
    t_man = 4.5, gap = 5.61, dmg = 2.4, side = "far", dvDec = 11, level = 100}}, "completed pass")
  T.deepEq(events.encs, {{arm = "champ", opt = events[3].fields.opt, t0 = 0, t1 = 6.75, ts = 6.75, ["end"] = "passed", behind = 2.25,
    starts = 1, aborts = 0, crash = false, near = false}}, "the encounter: passed, behind = the start less t0")
end)

-- An encounter with a plan row (the arm is drawn with the plan) for lead 42.
local function prep(veh, c, id, v)
  veh.passLog(c, {phase = "prep", id = id}, nil, {id = id, mode = "oncoming", ids = {id}, vL = 12, dPass = 50, tPass = 2}, v or 20)
end

T.test("encounter log: q132b a later plan of the same lead and generation keeps the encounter's arm", function()
  local st, veh, c = fixture()
  prep(veh, c, 42)
  local enc = st.enc
  T.ok(enc and enc.arm, "the first plan row drew an arm")
  enc.arm, enc.mid = "draw", "m1"
  prep(veh, c, 42)
  T.eq(st.enc, enc, "the same encounter")
  T.eq(enc.arm, "draw", "the arm of the first plan stays")
  T.eq(enc.mid, "m1", "and its model")
end)

T.test("encounter log: an abort then a pass is one encounter with two starts and one abort", function()
  local st, veh, c, events = fixture()
  prep(veh, c, 42)
  local plan = {id = 42, mode = "oncoming", ids = {42}, vL = 12, dPass = 50, tPass = 2}
  st.t, st.pass = 1, {id = 42}
  veh.passLog(c, {phase = "start", id = 42}, nil, plan, 23)
  st.t = 2
  veh.passLog(c, {phase = "abort", id = 42, why = "ground"})
  st.pass = nil
  T.eq(#events.encs, 0, "the lead stays: not over")
  st.t = 3
  prep(veh, c, 42)
  st.t, st.pass = 4, {id = 42}
  veh.passLog(c, {phase = "start", id = 42}, nil, plan, 22)
  st.t = 7
  veh.passLog(c, {phase = "done", id = 42})
  T.eq(#events.encs, 1)
  local e = events.encs[1]
  T.eq(e["end"], "passed")
  T.eq(e.starts, 2)
  T.eq(e.aborts, 1)
  T.eq(e.t0, 0)
  T.eq(e.t1, 7)
  T.eq(e.behind, 4, "the completed pass's start less t0")
  T.eq(events[#events].name, "dec_out", "after the last outcome")
end)

T.test("encounter log: a replaced lead is dropped, a lost track or generation is gone, a run end is run_end", function()
  local st, veh, c, events, driver, runId = fixture()
  st.traffic.tracks[43] = {gen = 1}
  prep(veh, c, 42)
  st.t = 2
  veh.passDecisionLead(c, nil)
  T.eq(#events.encs, 0, "no lead for a moment: still tracked, not over")
  veh.passDecisionLead(c, 43)
  T.eq(#events.encs, 1)
  T.deepEq({events.encs[1]["end"], events.encs[1].t1, events.encs[1].behind, events.encs[1].starts},
    {"dropped", 0, 0, 0}, "another lead took over while 42 is tracked; it ended when 42 was last the lead (t 0)")
  T.eq(events[#events].fields.res, "gone", "its decision closed first")
  prep(veh, c, 43)
  st.t, st.traffic.tracks[43].gen = 3, 2
  veh.passDecisionLead(c, 43)
  T.eq(events.encs[2]["end"], "gone", "the generation changed")
  st.traffic.tracks[43] = nil
  prep(veh, c, 42)
  st.t, st.traffic.tracks[42] = 4, nil
  veh.passDecisionLead(c, nil)
  T.eq(events.encs[3]["end"], "gone", "the track is lost")
  st.traffic.tracks[42] = {gen = 3}
  prep(veh, c, 42)
  st.t = 5
  veh.passDecisionRunEnd(c)
  veh.passDecisionRunEnd(c)
  T.eq(#events.encs, 4, "one summary per encounter")
  T.deepEq({events.encs[4]["end"], events.encs[4].t0, events.encs[4].t1}, {"run_end", 4, 5})
end)

T.test("encounter log: a hit during the encounter is a crash, one before it is not", function()
  local st, veh, c, events = fixture()
  prep(veh, c, 42)
  st.t = 1
  st.enc.crash = true -- (what VEH.hitStep's rise marks on the open encounter)
  veh.passDecisionRunEnd(c)
  T.eq(events.encs[1].crash, true, "a hit rose between t0 and t1")
  prep(veh, c, 42)
  st.t = 3
  veh.passDecisionRunEnd(c)
  T.eq(events.encs[2].crash, false, "the earlier hit is not this encounter's")
end)

T.test("encounter log: the summary carries ts, the vehicle clock it is sent at", function()
  local st, veh, c, events = fixture()
  prep(veh, c, 42)
  st.t = 5
  veh.passDecisionRunEnd(c)
  T.eq(events.encs[1].ts, 5)
  T.eq(events.encs[1].t1, 5)
end)

T.test("encounter log: a run-stopping crash marks the open encounter (q131 review F5)", function()
  local st, veh, c, events, _, runId = fixture()
  prep(veh, c, 42)
  st.t = 2
  local tc = {mode = "disabled", send = c.send, watchdog = function() return false end,
    crash = function() return "stop", "crash" end}
  local a, why = veh.tick({id = runId, state = "running"}, tc)
  T.eq(a, "stop")
  T.eq(why, "crash")
  T.eq(st.enc.crash, true, "the open encounter")
  veh.passDecisionRunEnd(c)
  T.eq(events.encs[1].crash, true, "the summary says crash")
end)

T.test("encounter log: an encounter of plan-less wait rows has its arm in format 2 (q131 review F7)", function()
  local st, veh, c, events = fixture()
  veh.pnState = {on = 0, format = 2}
  veh.passSkip(c, 42, "horizon", {cars = 2}, 22, 3.5)
  st.t = 3
  veh.passDecisionRunEnd(c)
  T.eq(#events.encs, 1, "the summary is sent")
  T.eq(events.encs[1].arm, "champ")
  T.eq(events.encs[1].opt, nil)
  -- outside format 2 the summary stays dropped (unchanged)
  local st2, veh2, c2, events2 = fixture()
  veh2.pnState = {on = 0, format = 1}
  veh2.passSkip(c2, 42, "horizon", {cars = 2}, 22, 3.5)
  veh2.passDecisionRunEnd(c2)
  T.eq(#events2.encs, 0)
  T.ok(st2 ~= nil)
end)

T.test("decision log: a changed option side, void or candidate list is a new wait row (q131 review F8)", function()
  local st, veh, c, events = fixture()
  local function plan(side, void, cand)
    return {id = 42, mode = side, ids = {42}, vL = 12, dPass = 50, tPass = 2, optVoid = void, cand = cand}
  end
  veh.passLog(c, {phase = "skip", why = "sight", id = 42}, nil, plan("oncoming", true, {"far"}), 20)
  st.t = 1
  veh.passLog(c, {phase = "skip", why = "sight", id = 42}, nil, plan("oncoming", true, {"far"}), 20)
  T.eq(#events, 1, "the same row is grouped")
  st.t = 2
  veh.passLog(c, {phase = "skip", why = "sight", id = 42}, nil, plan("near", nil, {"far", "near"}), 20)
  T.eq(#events, 2, "the side and cand changed")
  st.t = 3
  veh.passLog(c, {phase = "skip", why = "sight", id = 42}, nil, plan("near", true, {"far", "near"}), 20)
  T.eq(#events, 3, "void changed")
end)

T.test("encounter log: a late oncoming car (onc_t < 1 s) marks near, and the summary follows the delayed outcome", function()
  local st, veh, c, events = fixture()
  prep(veh, c, 42)
  local plan = {id = 42, mode = "oncoming", ids = {42}, vL = 12, dPass = 50, tPass = 2}
  st.t, st.pass = 1, {id = 42}
  veh.passLog(c, {phase = "start", id = 42}, nil, plan, 23)
  st.t = 2
  local cand = {t = 1.9, snap = {onc_t = 0.75}}
  st.opp, st.oppCand = {t0 = 0.1, why = "pass", id = 42}, cand
  veh.passLog(c, {phase = "done", id = 42})
  veh.passDecisionFlush(c)
  T.eq(#events.encs, 0, "the outcome waits for the leave")
  st.t = 2.1
  veh.oppLeave(c, 20, nil, cand)
  veh.passDecisionFlush(c)
  T.eq(events[#events].name, "dec_out")
  T.eq(events[#events].fields.onc_t, 0.75)
  T.eq(#events.encs, 1)
  T.eq(events.encs[1].near, true)
  T.eq(events.encs[1]["end"], "passed")
end)

T.test("decision log: a pass measures the least body gap beside the car, the speed surplus at the lane's leave", function()
  local st, veh, c, events = fixture()
  st.dims = {halfWidth = 1, front = 3, rear = 1}
  local plan = {id = 42, mode = "oncoming", ids = {42}, vL = 12, dPass = 50, tPass = 2}
  st.t, st.pass, st.oppV = 1, {id = 42}, 23
  veh.passLog(c, {phase = "start", id = 42}, nil, plan, 25, nil, {tm = 1.234})
  local dec = st.passDecision
  local car = {s = 50, v = 12, hl = 2, d = 3.5, hw = 1}
  veh.passBeside(dec, {s = 30}, 0, car) -- own front 33 < the car's rear 48: not beside
  T.eq(dec.gapSMin, nil, "not beside")
  veh.passBeside(dec, {s = 49}, 0.5, car)
  veh.passBeside(dec, {s = 52}, 1.5, car)
  veh.passBeside(dec, {s = 56}, 3.5, car) -- the own rear (55) is past the car's front (52): not beside
  T.near(dec.gapSMin, 0, 1e-9, "|0.5 - 3.5| - 2 = 1 and |1.5 - 3.5| - 2 = 0: the least")
  st.t = 3
  dec.dv0 = 4.5
  veh.passLog(c, {phase = "done", id = 42})
  local out = events[#events].fields
  T.deepEq({out.side, out.gapS_min, out.tail_pred, out.dv0, out.dvDec}, {"far", 0, 1.23, 4.5, 11})
end)

T.test("decision log: a replaced generation and a vanished lead both close as gone", function()
  local st, veh, c, events = fixture()
  veh.passSkip(c, 42, "busy")
  st.t, st.traffic.tracks[42].gen = 2, 4
  veh.passDecisionLead(c, 42)
  veh.passSkip(c, 42, "busy")
  st.t, st.lead = 3, nil
  veh.passDecisionLead(c, nil)
  T.deepEq(events[2].fields, {did = "p1", res = "gone", t_wait = 2, level = 100}, "generation changed")
  T.eq(events[3].fields.did, "p2", "new opportunity even with an identical legacy skip key")
  T.eq(events[3].fields.gen, 4, "new generation")
  T.deepEq(events[4].fields, {did = "p2", res = "gone", t_wait = 1, level = 100}, "lead disappeared")
  T.eq(#events, 4, "both opportunities closed")
end)

T.test("decision log: run end closes the opportunity and the next run restarts numbering", function()
  local st, veh, c, events, driver, runId = fixture()
  veh.passSkip(c, 42, "busy")
  st.t = 3
  driver.stopped({id = runId}, c)
  T.deepEq(events[2].fields, {did = "p1", res = "end", t_wait = 3, level = 100}, "run ended while waiting")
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
  T.deepEq(events[2].fields, {did = "p1", res = "abort", why = "ground", t_wait = 0, t_man = 2, onc_t = 3.25, level = 100},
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
  T.deepEq(events[2].fields, {did = "p1", res = "abort", why = "lost", t_wait = 0, t_man = 2, level = 100}, "orphan closed")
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
      own_w = 2.12, strip = 0, standing = 0, k_fgap = 0.6, k_nmeet = 12, k_fastv = 30}, level = 100}},
    "unavailable features are absent; the level the meeting was drawn under")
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
      capGap = 0.35, k_fgap = 0.6, k_nmeet = 12, k_fastv = 30}, level = 100}}, "cap and current track features")

  st.t, k.speed, tr.stillFor = 2.2, 0, 0.1
  st.narrowStop = {id = 42, room = 0, need = 2.736}
  st.laneMeet, st.meetCap, tr.ds, pr.hw = nil, nil, 7.345, nil
  tr.x, tr.y, k.x, k.y, k.fx, k.fy = 0, 10, 0, 0, 0, 1
  veh.meetSampleStep(c, k, pr)
  T.deepEq(events[3], {name = "dec", fields = {dv = 1, kind = "meet", fv = 1, did = "m1",
    seq = 3, tgt = 42, gen = 3, act = "stop", why = "narrow_stop", x = {v = 0, onc_v = 12.13, d = 7.35,
      own_w = 2.12, onc_w = 2.03, strip = 1, holds = 0, standing = 1, oncStill = 1, room = 0, need = 2.74,
      k_fgap = 0.6, k_nmeet = 12, k_fastv = 30}, level = 100}}, "the stop bypasses the reason interval")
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

T.test("encounter log: q155 near surrogates (min gap and time to reach behind the lead, hardest braking)", function()
  local st, veh, c, events = fixture()
  st.traffic.tracks[43] = {gen = 1}
  prep(veh, c, 42)
  -- following 42: 30 m at 25 vs 15 m/s, then braking 4 m/s^2 in 0.05 s frames down to 20 m/s, 12 m at 20 vs 16 m/s
  local v = 25
  veh.encSample(42, 30, v, 15)
  for i = 1, 25 do
    st.t, v = i * 0.05, v - 0.2
    veh.encSample(42, 30 - i * 0.7, v, 15)
  end
  veh.encSample(42, 12, 20, 16)
  st.t = 1.3
  veh.encSample(43, 2, 20, 0) -- another lead: not sampled, and its frame breaks the derivative
  st.t = 1.35
  veh.encSample(42, 12, 5, 16) -- (no derivative across the other lead's frame)
  st.t = 1.4
  veh.encSample(42, 12, 4.5, 16) -- a 10 m/s^2 step, smoothed
  st.t = 1.45
  veh.encSample(42, 12, -40, 16) -- a teleport-sized step: no braking
  st.traffic.tracks[42].vUnk = true
  veh.encSample(42, 13, 30, 0) -- a guessed lead speed: no time to reach
  st.traffic.tracks[42].vUnk = nil
  st.t, st.pass = 1.5, {id = 42}
  veh.encSample(42, 1, 20, 16) -- a started pass closes on the lead by design: not a near gap
  st.t, st.pass = 2, nil
  veh.passDecisionRunEnd(c)
  local e = events.encs[1]
  T.eq(e.gap_min, 12, "the smallest gap behind the lead")
  T.eq(e.ttc_min, 2.5, "the smallest gap / closing speed: 12.5 m at 5 m/s, the braking's end")
  T.ok(e.a_min <= -4 and e.a_min > -6, "the hardest braking, smoothed: " .. tostring(e.a_min))
  T.eq(e.onc_min, nil, "no return near an oncoming car")
end)

T.test("encounter log: q155 a new track generation of the same id is not sampled into the old encounter", function()
  local st, veh, c, events = fixture()
  prep(veh, c, 42)
  veh.encSample(42, 30, 20, 15)
  st.t, st.traffic.tracks[42].gen = 1, 4
  veh.encSample(42, 3, 20, 0)
  veh.passDecisionLead(c, 42)
  T.eq(events.encs[1]["end"], "gone")
  T.eq(events.encs[1].gap_min, 30, "the new generation's 3 m is not the old encounter's")
  T.eq(events.encs[1].ttc_min, 6)
end)

T.test("encounter log: q155 the oncoming time at a return is its smallest over the decisions", function()
  local st, veh, c, events = fixture()
  prep(veh, c, 42)
  local enc = st.enc
  enc.open = enc.open + 2
  veh.passDecisionOutcome(c, {out = {did = "x1"}, oncT = 2.5, enc = enc})
  veh.passDecisionOutcome(c, {out = {did = "x2"}, oncT = 1.4, enc = enc})
  st.t = 1
  veh.passDecisionRunEnd(c)
  T.eq(events.encs[1].onc_min, 1.4)
  T.eq(events.encs[1].near, false, "1.4 s is not under ENC_NEAR_T")
end)

T.test("encounter log: q155 without samples the surrogates are absent (an older summary's shape)", function()
  local st, veh, c, events = fixture()
  prep(veh, c, 42)
  st.t = 1
  veh.passDecisionRunEnd(c)
  local e = events.encs[1]
  T.eq(e.gap_min, nil)
  T.eq(e.ttc_min, nil)
  T.eq(e.a_min, nil)
end)
