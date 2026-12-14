-- q137 (docs/briefs/q137_crash_knobs.md): the crash-related knobs in force are logged once per run as a
-- "crash_knobs" event (fearless_vown VEH.crashKnobsLog), a read-only groundwork for learning them later.
local T = require("testlib")
local S = require("sim")
local CL = require("chain_lib")
local P = require("fearless/path")
local PR = require("fearless/profile")
local H = require("ge_drive")

local function unit(tune)
  local nodes = {}
  for y = 0, 400, 10 do nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = 3} end
  local raw = P.build(nodes, {hw = 3, smoothIter = 0, smoothZIter = 0})
  local game = CL.newGame({speed = 0})
  CL.start(game, nodes, raw, 0, PR.defaults("test|knobs|0", {model = "test", config = "knobs", hash = "0"}), "line = full")
  S.step(game)
  local vown = CL.vown(game)
  local st = vown.debugState()
  st.tune = tune
  local sent = {}
  local c = {send = function(kind, _, f) sent[#sent + 1] = {kind = kind, f = f} end}
  return vown.debugVeh(), st, c, sent
end

T.test("crash_knobs: the values in force are the style's and the modules' constants", function()
  local VEH, st, c, sent = unit()
  st.knobSig = nil
  VEH.crashKnobsLog(c, "start")
  T.eq(#sent, 1, "one event")
  T.eq(sent[1].kind, "crash_knobs")
  local f, sty = sent[1].f, VEH.style()
  T.eq(f.why, "start")
  T.eq(f.tuned, 0, "no tuned values sent")
  T.eq(f.min_gap, sty.minGap) T.eq(f.obs_delay, sty.obsDelay) T.eq(f.side_gap, sty.sideGap)
  T.eq(f.stuck_wait, sty.stuckWait) T.eq(f.squeeze_gap, sty.squeezeGap) T.eq(f.squeeze_v, sty.squeezeV)
  T.eq(f.react, VEH.GD.REACT) T.eq(f.lead_confirm_s, VEH.GD.LEAD_CONFIRM_S)
  T.eq(f.cross_stop_gap, VEH.CR.STOP_GAP)
  T.eq(f.evade_margin, 0.6) T.eq(f.edge_extra, 0.4) T.eq(f.edge_extra3, 1)
  T.eq(f.escalate_s, "8/15/30")
  T.eq(f.stand_wait_s, VEH.STAND_WAIT_S, "the default without a tuned value")
  T.eq(f.standoff_s, VEH.STANDOFF_S)
end)

T.test("crash_knobs: a tuned value is the effective one, and a second call with the same values logs nothing", function()
  local VEH, st, c, sent = unit({stand_wait_s = 1.5})
  st.knobSig = nil
  VEH.crashKnobsLog(c, "start")
  T.eq(sent[1].f.stand_wait_s, 1.5, "tuned stand_wait_s")
  T.eq(sent[1].f.standoff_s, VEH.STANDOFF_S, "standoff_s untuned")
  T.eq(sent[1].f.tuned, 1)
  VEH.crashKnobsLog(c, "again")
  T.eq(#sent, 1, "unchanged values: no repeat")
  st.tune = {stand_wait_s = 2.0}
  VEH.crashKnobsLog(c, "tune")
  T.eq(#sent, 2, "a changed value logs again")
  T.eq(sent[2].f.stand_wait_s, 2.0)
  T.eq(sent[2].f.why, "tune")
end)

T.test("crash_knobs: a run logs it once at its start", function()
  local game = H.newGame({segments = {{len = 300}}})
  H.startOwn(game)
  for _ = 1, 120 do H.step(game) end
  local evs = H.events(game, "crash_knobs")
  T.eq(#evs, 1, "one crash_knobs event in the run")
  T.eq(evs[1].rec.why, "start")
  T.eq(evs[1].rec.min_gap, 4)
end)
