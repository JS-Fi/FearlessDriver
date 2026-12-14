-- fearless/tune (docs/self-tune-plan.md 9): the pure self-tuning module.
local T = require("testlib")
local E = require("env")

local TU = E.newEnv().require("fearless/tune")

local W, S, F = "stand_wait_s", "standoff_s", "meet_free_gap"
local WP, FP = TU.PARAMS[W], TU.PARAMS[F]

local function raw(state, name, key)
  local s = state[name]
  return s and s.keys[key or "*"] or nil
end

T.test("tune: a fresh state gives the defaults, applied too", function()
  local st = TU.new()
  for _, name in ipairs(TU.NAMES) do
    T.eq(TU.value(st, name), TU.PARAMS[name].default, name .. " default")
  end
  T.eq(TU.value(st, "nope"), nil, "unknown name")
  T.eq(TU.applied(st, W), WP.default, "applied default")
end)

T.test("tune: the registry is sane (defaults inside the bounds, steps positive)", function()
  for _, name in ipairs(TU.NAMES) do
    local P = TU.PARAMS[name]
    T.ok(P.min < P.default and P.default < P.max, name .. " default inside")
    T.ok(P.kind == "stair" or P.kind == "track", name .. " kind")
    T.ok(P.v >= 1 and P.hold >= 1, name .. " version and hold")
    if P.kind == "stair" then
      T.ok(P.up > 0 and P.down > P.up and P.n_up >= 2 and (P.bold == 1 or P.bold == -1), name .. " stair fields")
    else
      T.ok(P.max_step > 0 and P.window >= TU.MIN_SAMPLES and (P.sign == 1 or P.sign == -1), name .. " track fields")
    end
  end
end)

T.test("tune stair: bolder_ok needs n_up in a row, then one up step in the bold direction", function()
  local st = TU.new()
  T.eq(TU.stair(st, W, "*", "bolder_ok"), nil, "1st")
  T.eq(TU.stair(st, W, "*", "bolder_ok"), nil, "2nd")
  local ch = TU.stair(st, W, "*", "bolder_ok")
  T.ok(ch, "3rd moves")
  T.eq(ch.name, W, "record name")
  T.eq(ch.key, "*", "record key")
  T.near(ch.old, 3.0, 1e-9, "old")
  T.near(ch.new, 2.75, 1e-9, "a wait gets shorter when bolder")
  T.eq(ch.why, "bolder_ok", "why")
  T.eq(ch.n, WP.n_up, "n")
  T.eq(raw(st, W).n, 0, "the count restarts")
  T.near(TU.value(st, W), 2.75, 1e-9, "value")
end)

T.test("tune stair: worse counts like bolder_ok (the same n_up, not immediate)", function()
  local st = TU.new()
  T.eq(TU.stair(st, W, "*", "worse"), nil, "1st")
  T.eq(TU.stair(st, W, "*", "bolder_ok"), nil, "2nd, mixed")
  local ch = TU.stair(st, W, "*", "worse")
  T.ok(ch and ch.new < ch.old and ch.why == "worse", "the third moves bolder")
end)

T.test("tune stair: ok does nothing and keeps the count; bad steps cautious and resets", function()
  local st = TU.new()
  TU.stair(st, W, "*", "bolder_ok")
  TU.stair(st, W, "*", "bolder_ok")
  T.eq(TU.stair(st, W, "*", "ok"), nil, "ok")
  T.eq(raw(st, W).n, 2, "count kept")
  local ch = TU.stair(st, W, "*", "bolder_ok")
  T.ok(ch and ch.new < ch.old, "the ok did not reset the count")
  TU.stair(st, W, "*", "bolder_ok")
  local bad = TU.stair(st, W, "*", "bad")
  T.ok(bad and bad.new > bad.old, "bad is cautious (a longer wait)")
  T.near(bad.new - bad.old, WP.down, 1e-9, "one down step")
  T.eq(raw(st, W).n, 0, "bad resets the count")
  T.eq(raw(st, W).hold, 0, "bad does not hold")
end)

T.test("tune stair: asymmetry, one bad outweighs a run of good ones", function()
  local st = TU.new()
  for _ = 1, WP.n_up do TU.stair(st, W, "*", "bolder_ok") end
  local v1 = TU.value(st, W)
  TU.stair(st, W, "*", "bad")
  T.ok(TU.value(st, W) > WP.default, "back above the start: down > up")
  T.ok(TU.value(st, W) - v1 > WP.up, "the cautious step is larger")
  -- a for-loop run bolder needs WP.n_up outcomes per step; the cautious needs one
  local st2, steps = TU.new(), 0
  for _ = 1, 12 do if TU.stair(st2, W, "*", "bolder_ok") then steps = steps + 1 end end
  T.eq(steps, 4, "12 good outcomes make 4 steps")
end)

T.test("tune veto: a big cautious step, a hold with no bolder move", function()
  local st = TU.new()
  local ch = TU.stair(st, S, "*", "contact")
  T.ok(ch and ch.why == "contact", "contact is a veto")
  T.near(ch.new - ch.old, 2 * TU.PARAMS[S].down, 1e-9, "2 x down")
  T.eq(raw(st, S).hold, TU.PARAMS[S].hold, "hold set")
  local v = TU.value(st, S)
  -- the hold swallows the bolder outcomes (no count either)
  for _ = 1, TU.PARAMS[S].hold do
    T.eq(TU.stair(st, S, "*", "bolder_ok"), nil, "held")
  end
  T.near(TU.value(st, S), v, 1e-9, "nothing moved during the hold")
  T.eq(raw(st, S).n, 0, "no count during the hold")
  -- then the count starts again
  TU.stair(st, S, "*", "bolder_ok")
  TU.stair(st, S, "*", "bolder_ok")
  T.ok(TU.stair(st, S, "*", "bolder_ok"), "n_up after the hold moves bolder")
  -- bad during a hold still steps cautious
  TU.veto(st, S, "*", "test")
  T.ok(TU.stair(st, S, "*", "bad"), "bad is allowed in a hold")
end)

T.test("tune veto: the why is kept; at the cautious bound the value stays but the hold is set", function()
  local st = TU.new()
  local ch = TU.veto(st, W, "*", "damage")
  T.eq(ch.why, "damage", "why")
  for _ = 1, 10 do TU.veto(st, W, "*", "damage") end
  T.eq(TU.value(st, W), WP.max, "at the safe maximum")
  T.eq(TU.veto(st, W, "*", "damage"), nil, "no change at the bound")
  T.eq(raw(st, W).hold, WP.hold, "hold still set")
end)

T.test("tune track: needs MIN_SAMPLES, then converges to the target in clamped steps", function()
  local st = TU.new()
  for i = 1, TU.MIN_SAMPLES - 1 do T.eq(TU.track(st, F, "*", 1.6), nil, "sample " .. i) end
  T.near(TU.value(st, F), FP.default, 1e-12, "no step yet")
  local prev, steps = TU.value(st, F), 0
  -- observed median 0.9 > target 0.8: the value moves DOWN (sign +1, bolder)
  for i = 1, 200 do
    local ch = TU.track(st, F, "*", 0.9)
    local v = TU.value(st, F)
    T.ok(math.abs(v - prev) <= FP.max_step + 1e-9, "step at most max_step")
    T.ok(v >= FP.min and v <= FP.max, "bounds")
    if ch then
      steps = steps + 1
      T.ok(ch.q ~= nil and ch.n >= TU.MIN_SAMPLES and ch.why == "track", "record fields")
    end
    prev = v
  end
  T.ok(steps > 0, "it moved")
  T.ok(TU.value(st, F) < FP.default, "bolder = lower value for an above-target quantile")
  -- observed median far under the target pushes up, clamped
  local st2 = TU.new()
  for _ = 1, 10 do TU.track(st2, F, "*", 0.0) end
  T.near(TU.value(st2, F), FP.default + 6 * FP.max_step, 1e-9, "one clamped step per sample from the 5th (6 of 10)")
  for _ = 1, 500 do TU.track(st2, F, "*", 0.0) end
  T.eq(TU.value(st2, F), FP.max, "stops at the safe maximum")
end)

T.test("tune track: a quantile equal to the target leaves the value alone", function()
  local st = TU.new()
  for _ = 1, 40 do TU.track(st, F, "*", FP.target) end
  T.near(TU.value(st, F), FP.default, 1e-9, "no drift")
end)

T.test("tune track: the window keeps the latest samples; junk samples are ignored", function()
  local st = TU.new()
  for i = 1, FP.window + 20 do TU.track(st, F, "*", i / 100) end
  T.eq(#raw(st, F).w, FP.window, "window cut")
  T.near(raw(st, F).w[#raw(st, F).w], (FP.window + 20) / 100, 1e-9, "newest last")
  local n = #raw(st, F).w
  T.eq(TU.track(st, F, "*", 0 / 0), nil, "NaN")
  T.eq(TU.track(st, F, "*", math.huge), nil, "inf")
  T.eq(TU.track(st, F, "*", "x"), nil, "string")
  T.eq(#raw(st, F).w, n, "window untouched")
end)

T.test("tune track: a veto steps cautious (up for the gap) and holds the bolder moves", function()
  local st = TU.new()
  for _ = 1, 10 do TU.track(st, F, "*", 0.8) end
  local ch = TU.veto(st, F, "*", "contact")
  T.near(ch.new - ch.old, 2 * FP.max_step, 1e-9, "2 x max_step, cautious direction")
  local v = TU.value(st, F)
  -- samples far above the target would push bolder (down): held
  for _ = 1, FP.hold do TU.track(st, F, "*", 2.0) end
  T.ok(TU.value(st, F) >= v - 1e-9, "no bolder move in the hold")
  for _ = 1, 5 do TU.track(st, F, "*", 2.0) end
  T.ok(TU.value(st, F) < v, "bolder moves again after the hold")
end)

T.test("tune: bounds hold under 1000 random outcomes", function()
  math.randomseed(20261204)
  local st = TU.new()
  local keys = {"*", "asphalt", "dirt"}
  local outcomes = {"bolder_ok", "ok", "worse", "bad", "contact", "garbage"}
  for i = 1, 1000 do
    local name = TU.NAMES[math.random(#TU.NAMES)]
    local P = TU.PARAMS[name]
    local key = keys[math.random(#keys)]
    local old = TU.value(st, name, key)
    local ch
    local r = math.random(3)
    if P.kind == "stair" then
      ch = TU.stair(st, name, key, outcomes[math.random(#outcomes)])
    elseif r == 1 then
      ch = TU.veto(st, name, key, "rnd")
    else
      ch = TU.track(st, name, key, math.random() * 3 - 0.5)
    end
    local v = TU.value(st, name, key)
    T.ok(v >= P.min and v <= P.max, name .. " in bounds at " .. i)
    if ch then T.ok(ch.new >= P.min and ch.new <= P.max and ch.old == old, "record at " .. i) end
    if not ch then T.near(v, old, 1e-12, "no record, no change at " .. i) end
  end
  -- the state is still clean-able as is
  T.deepEq(TU.clean(TU.dump(st)), st, "state survives clean")
end)

T.test("tune: keys fall back to *, then the default; a key entry starts from the fallback", function()
  local st = TU.new()
  for _ = 1, 3 do TU.stair(st, W, "*", "bolder_ok") end -- * = 2.75
  T.near(TU.value(st, W, "asphalt"), 2.75, 1e-9, "falls back to *")
  T.near(TU.value(st, W), 2.75, 1e-9, "nil key is *")
  TU.stair(st, W, "asphalt", "bad")
  T.near(TU.value(st, W, "asphalt"), 2.75 + WP.down, 1e-9, "the key's own entry started from *")
  T.near(TU.value(st, W, "*"), 2.75, 1e-9, "* untouched")
  T.near(TU.value(st, W, "dirt"), 2.75, 1e-9, "another key still falls back")
  T.near(TU.value(TU.new(), W, "asphalt"), WP.default, 1e-9, "empty: default")
  T.eq(TU.stair(st, W, "ok", "ok"), nil, "ok on a missing key makes no entry")
  T.eq(raw(st, W, "ok"), nil, "no entry made by ok")
  T.eq(TU.stair(st, W, 5, "bad"), nil, "a bad key is refused")
  T.eq(TU.stair(st, "nope", "*", "bad"), nil, "an unknown name")
  T.eq(TU.stair(st, F, "*", "bad"), nil, "a stair call on a track")
  T.eq(TU.track(st, W, "*", 1), nil, "a track call on a stair")
end)

T.test("tune: the number of keys is bounded", function()
  local st = TU.new()
  for i = 1, TU.MAX_KEYS + 5 do TU.stair(st, W, "k" .. i, "bad") end
  local n = 0
  for _ in pairs(st[W].keys) do n = n + 1 end
  T.eq(n, TU.MAX_KEYS, "capped")
end)

T.test("tune: shadow applied gives the default while value gives the tuned one", function()
  T.ok(FP.shadow == true and WP.shadow == false, "registry: the gap in shadow, the waits applied")
  local st = TU.new()
  for _ = 1, 40 do TU.track(st, F, "*", 0.0) end
  T.ok(TU.value(st, F) > FP.default, "tuned moved")
  T.eq(TU.applied(st, F), FP.default, "applied is the default in shadow")
  for _ = 1, 3 do TU.stair(st, W, "*", "bolder_ok") end
  T.eq(TU.applied(st, W), TU.value(st, W), "a non-shadow param applies the tuned value")
end)

T.test("tune clean: garbage never errors and gives a state", function()
  for _, g in ipairs({1, "x", true, 0 / 0, {}, {1, 2, 3}, {[W] = 5}, {[W] = "x"}, {[W] = {keys = 5}},
    {[W] = {v = 1, keys = {"a", "b"}}}, {[W] = {v = 1, keys = {["*"] = "bad"}}},
    {[W] = {v = 1, keys = {["*"] = {value = "x"}}}}}) do
    local ok, st = pcall(TU.clean, g)
    T.ok(ok and type(st) == "table", "survives " .. tostring(g))
    T.eq(TU.value(st, W), WP.default, "defaults after " .. tostring(g))
  end
  T.eq(TU.clean(nil) ~= nil, true, "nil")
end)

T.test("tune clean: values clamped, non-finite dropped, unknown names and old schema dropped", function()
  local st = TU.clean({
    [W] = {v = WP.v, keys = {["*"] = {value = 99, n = 99, hold = 99}, big = {value = -5, n = 1, hold = -3},
      nan = {value = 0 / 0}, inf = {value = math.huge}, [""] = {value = 2}, [7] = {value = 2}}},
    [S] = {v = TU.PARAMS[S].v + 1, keys = {["*"] = {value = 4, n = 0, hold = 0}}}, -- another schema
    unknown_param = {v = 1, keys = {["*"] = {value = 4}}},
    [F] = {v = FP.v, keys = {["*"] = {value = 0.7, hold = 2, w = {0.5, 0 / 0, "x", 1.5, math.huge, 0.9}}}},
  })
  local e = raw(st, W)
  T.eq(e.value, WP.max, "clamped high")
  T.eq(e.n, WP.n_up - 1, "count capped")
  T.eq(e.hold, WP.hold, "hold capped")
  T.eq(raw(st, W, "big").value, WP.min, "clamped low")
  T.eq(raw(st, W, "big").hold, 0, "negative hold")
  T.eq(raw(st, W, "nan"), nil, "NaN dropped")
  T.eq(raw(st, W, "inf"), nil, "inf dropped")
  T.eq(raw(st, W, ""), nil, "empty key dropped")
  T.eq(st[S], nil, "old schema dropped")
  T.eq(st.unknown_param, nil, "unknown name dropped")
  T.deepEq(raw(st, F).w, {0.5, 1.5, 0.9}, "bad samples dropped")
  -- an oversized window is cut to the latest samples
  local w = {}
  for i = 1, 200 do w[i] = i end
  local cut = TU.clean({[F] = {v = FP.v, keys = {["*"] = {value = 0.7, w = w}}}})
  T.eq(#raw(cut, F).w, FP.window, "window truncated")
  T.eq(raw(cut, F).w[FP.window], 200, "keeps the newest")
end)

T.test("tune dump: a plain table that clean accepts back unchanged", function()
  local st = TU.new()
  for _ = 1, 3 do TU.stair(st, W, "*", "bolder_ok") end
  TU.stair(st, W, "*", "worse")
  TU.stair(st, S, "wet", "contact")
  for i = 1, 12 do TU.track(st, F, "*", 0.4 + i / 50) end
  TU.veto(st, F, "*", "x")
  local d = TU.dump(st)
  T.deepEq(d, st, "the dump equals the state")
  T.ok(d ~= st and d[W] ~= st[W], "a copy")
  T.deepEq(TU.clean(d), st, "round trip")
  local json = require("json")
  T.deepEq(TU.clean(json.decode(json.encode(d))), st, "round trip through JSON")
  -- the copy is independent
  TU.stair(st, W, "*", "bad")
  T.ok(raw(d, W).value ~= raw(st, W).value, "independent")
end)

-- classify: the samples' outcomes, shared by GE and tools/tune_replay.lua ------------

local function cls(event, rec) return TU.classify(event, rec) end

local function only(list, kind, name, arg, msg)
  T.eq(#list, 1, msg .. ": one outcome")
  T.deepEq(list[1], {kind = kind, name = name, arg = arg}, msg)
end

T.test("tune classify stand_sample: contact, bad, bolder_ok, nothing", function()
  local function stand(f)
    local r = {outcome = "done", cens = true, cens_why = "passed", stood_s = 4}
    for k, v in pairs(f) do r[k] = v end
    if f.cens == false then r.cens_why = nil end -- an uncensored sample has no cens_why
    return r
  end
  only(cls("stand_sample", stand({})), "stair", W, "bolder_ok", "went round the standing queue")
  only(cls("stand_sample", stand({outcome = "passed"})), "stair", W, "bolder_ok", "outcome passed counts as done")
  only(cls("stand_sample", stand({contact_dmg = true})), "stair", W, "contact", "damage rise")
  only(cls("stand_sample", stand({outcome = "contact", cens_why = "contact"})), "stair", W, "contact", "outcome contact")
  only(cls("stand_sample", stand({contact_dmg = true, cens = false})), "stair", W, "contact", "contact beats moved off")
  only(cls("stand_sample", stand({outcome = "aborted"})), "stair", W, "bad", "aborted")
  only(cls("stand_sample", stand({outcome = "aborted", cens = false, cens_why = nil, outcome_why = "oncoming"})),
    "stair", W, "bad", "aborted round the queue, the lead moved off")
  T.eq(#cls("stand_sample", stand({outcome = "aborted", cens = false, cens_why = nil, outcome_why = "queue_moving"})),
    0, "the queue moved off while the car waited: nothing")
  T.eq(#cls("stand_sample", stand({outcome = "aborted", cens_why = "lost", outcome_why = "lead_changed"})), 0,
    "the lead changed while the car waited: nothing")
  T.eq(#cls("stand_sample", stand({outcome = "aborted", cens_why = "released", outcome_why = "wait_released"})), 0,
    "the wait released: nothing")
  only(cls("stand_sample", stand({cens = false, cens_why = nil})), "stair", W, "bad",
    "the lead moved off while the car went round")
  T.eq(#cls("stand_sample", stand({outcome = "aborted", cens_why = "run_end"})), 0, "a run's end is no evidence")
  T.eq(#cls("stand_sample", stand({cens_why = "released"})), 0, "done, not passed: nothing")
  T.eq(#cls("stand_sample", stand({outcome = "other"})), 0, "an unknown outcome: nothing")
end)

T.test("tune classify meet_sample: standoff outcomes and the free-gap binding", function()
  local function meet(f)
    local r = {decision = "drive", contact_dmg = false, outcome = "passed", gap_min = 0.9, bind = "meet_cap", bsrc = "gap"}
    for k, v in pairs(f) do r[k] = v end
    return r
  end
  only(cls("meet_sample", meet({})), "track", F, 0.9, "the gap curve bound, a clean pass")
  only(cls("meet_sample", meet({contact_dmg = true})), "veto", F, "contact", "the gap curve bound, damage")
  T.eq(#cls("meet_sample", meet({bsrc = "narrow"})), 0, "another source bound")
  T.eq(#cls("meet_sample", meet({bind = "lead"})), 0, "another limit bound")
  T.eq(#cls("meet_sample", meet({bind = "none", bsrc = nil})), 0, "nothing bound")
  T.eq(#cls("meet_sample", meet({outcome = "lost"})), 0, "not passed: no gap evidence")
  T.eq(#cls("meet_sample", meet({gap_min = false})), 0, "no gap")
  local so = cls("meet_sample", meet({decision = "standoff_pass", bind = "none", bsrc = nil}))
  only(so, "stair", S, "bolder_ok", "a standoff squeezed past cleanly")
  only(cls("meet_sample", meet({decision = "standoff_pass", contact_dmg = true, bind = "none", bsrc = nil})),
    "stair", S, "contact", "a standoff squeeze with damage")
  local both = cls("meet_sample", meet({decision = "standoff_pass"}))
  T.eq(#both, 2, "a standoff squeeze bound by the gap curve: both")
  T.eq(both[1].name, S, "the standoff first")
  T.eq(both[2].name, F, "then the gap")
end)

T.test("tune classify: missing fields (an old car) and garbage give nothing", function()
  T.eq(#cls("stand_sample", {outcome = "done", wait_s = 3}), 0, "a stand_sample without cens")
  T.eq(#cls("meet_sample", {decision = "standoff_pass", outcome = "passed"}), 0, "a standoff without contact_dmg")
  T.eq(#cls("meet_sample", {decision = "slow", outcome = "passed", gap_min = 0.7}), 0, "no bind")
  T.eq(#cls("meet_sample", {}), 0, "empty")
  T.eq(#cls("other_event", {outcome = "done", cens = true}), 0, "another event")
  T.eq(#cls("meet_sample", nil), 0, "nil")
  T.eq(#cls("stand_sample", "x"), 0, "a string")
  T.eq(#cls("meet_sample", {bind = "meet_cap", bsrc = "gap", outcome = "passed", gap_min = 0 / 0}), 0, "NaN gap")
end)

T.test("tune sanitize: known names inside their ranges, the rest dropped", function()
  local p = TU.PARAMS
  local out = TU.sanitize({stand_wait_s = 99, standoff_s = 0.001, meet_free_gap = 0.7, bogus = 1,
    tuned = {stand_wait_s = 2.5, meet_free_gap = "x", standoff_s = 0 / 0, extra = 3}})
  T.eq(out.stand_wait_s, p[W].max, "clamped to the max")
  T.eq(out.standoff_s, p[S].min, "clamped to the min")
  T.eq(out.meet_free_gap, 0.7, "kept")
  T.eq(out.bogus, nil, "unknown name dropped")
  T.deepEq(out.tuned, {stand_wait_s = 2.5}, "bad tuned numbers and names dropped")
  T.deepEq(TU.sanitize("garbage"), {tuned = {}}, "a non-table")
  T.deepEq(TU.sanitize({stand_wait_s = "3", standoff_s = true}), {tuned = {}}, "non-numbers dropped")
end)

-- (q137b) the shadow crash knobs ----------------------------------------------------

T.test("tune classify knob_sample: each knob and outcome row of docs/briefs/q137b_shadow_learn.md", function()
  only(cls("knob_sample", {knob = "evade_margin", outcome = "contact"}), "stair", "evade_margin", "contact", "evade contact")
  only(cls("knob_sample", {knob = "evade_margin", outcome = "clean"}), "stair", "evade_margin", "bolder_ok", "evade clean")
  only(cls("knob_sample", {knob = "squeeze_gap", outcome = "contact"}), "stair", "squeeze_gap", "contact", "squeeze contact")
  only(cls("knob_sample", {knob = "squeeze_gap", outcome = "clean"}), "stair", "squeeze_gap", "bolder_ok", "squeeze clean")
  only(cls("knob_sample", {knob = "lead_confirm_s", outcome = "contact"}), "stair", "lead_confirm_s", "contact", "lead contact")
  only(cls("knob_sample", {knob = "lead_confirm_s", outcome = "phantom"}), "stair", "lead_confirm_s", "worse", "lead phantom")
  T.eq(#cls("knob_sample", {knob = "lead_confirm_s", outcome = "clean"}), 0, "clean is no lead outcome")
  T.eq(#cls("knob_sample", {knob = "evade_margin", outcome = "phantom"}), 0, "phantom is no evade outcome")
  T.eq(#cls("knob_sample", {knob = "bogus", outcome = "contact"}), 0, "unknown knob")
  T.eq(#cls("knob_sample", {knob = "evade_margin", outcome = "bogus"}), 0, "unknown outcome")
  T.eq(#cls("knob_sample", {}), 0, "empty")
  T.eq(#cls("knob_sample", nil), 0, "nil")
end)

T.test("tune: the three crash knobs are shadow stairs, tuned but applied at their default", function()
  local want = {evade_margin = {0.6, -1}, squeeze_gap = {0.25, -1}, lead_confirm_s = {0.3, 1}}
  for name, w in pairs(want) do
    local P = TU.PARAMS[name]
    T.ok(P.kind == "stair" and P.shadow == true and P.default == w[1] and P.bold == w[2], name .. " registry")
    local st = TU.new()
    local moved = nil
    for _ = 1, P.n_up do moved = TU.stair(st, name, "*", "bolder_ok") or moved end
    T.ok(moved and moved.new ~= P.default, name .. " the tuned value moves bolder")
    T.ok((moved.new - P.default) * P.bold > 0, name .. " in the bold direction")
    T.eq(TU.value(st, name), moved.new, name .. " tuned")
    T.eq(TU.applied(st, name), P.default, name .. " applied stays the default")
    TU.veto(st, name, "*", "contact")
    T.ok(TU.value(st, name) * P.bold < moved.new * P.bold, name .. " a contact moves it cautious")
    T.eq(TU.applied(st, name), P.default, name .. " still applied at the default")
  end
end)
