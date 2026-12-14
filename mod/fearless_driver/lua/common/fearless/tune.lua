-- fearless/tune: the self-tuning thresholds' pure part (docs/self-tune-plan.md
-- 9; L2b of docs/learning-plan.md). Runs in both VMs and in the offline tests:
-- no game API, no I/O (fearless_tunestore keeps the state and the file in GE).
--
-- A marked threshold tunes itself from driving outcomes inside coded safe
-- ranges. Two update styles, both asymmetric (a bad outcome weighs more than
-- a good one, like fearless/grip) and with a veto for real contact:
--   * "stair": discrete outcomes. n_up consecutive "bolder_ok" / "worse"
--     (the cautious setting cost something with nothing gained) take one `up`
--     step in the bold direction; one "bad" takes one `down` step cautious
--     and resets the count; "ok" changes nothing and keeps the count;
--     "contact" is a veto.
--   * "track": a stream of measurements. The window's q-quantile is compared
--     with the target (the customer's own driving) and the value takes one
--     small clamped step: gain * (quantile - target), at most max_step.
--     No step before MIN_SAMPLES samples.
--   * veto: a big cautious step (2 x down, or 2 x max_step) and a hold of
--     `hold` further samples during which no bolder move happens.
-- All values stay inside [min, max]: those ranges are SAFETY BOUNDS coded
-- here, not tuning results; the tuning itself starts from `default`. A
-- param flagged `shadow` is tuned and logged but not applied: applied()
-- gives its default (the shadow phase of docs/self-tune-plan.md 9, item 9).
--
-- State (plain tables, JSON-safe): state[name] = {v = the param's schema
-- version, keys = {[key] = entry}}; key "*" = everywhere, any other key a
-- finer class (the surface later). entry = {value, hold}, plus n (the stair's
-- consecutive count) or w (the track's recent samples, oldest first).
-- value(key) falls back to "*", then to the default. Every mutating call
-- returns a change record {name, key, old, new, why, n} or nil when the
-- value did not change (state such as counts and windows still moved):
-- n = the stair's count the change consumed, or the track's sample count;
-- a track's record also carries q (the quantile compared with the target).
local M = {}

local floor, max, min, huge = math.floor, math.max, math.min, math.huge

M.MIN_SAMPLES = 5   -- a track takes no step before this many samples
M.MAX_KEYS = 16     -- keys per param (garbage and growth bound)
M.MAX_KEY_LEN = 32
local SAMPLE_LIM = 1e6   -- |observed sample| bound in a loaded window
local DECIMALS = 1e4     -- values and samples are kept to 4 decimals

-- The registry. Common fields: v = schema version of the param's SEMANTICS
-- (raise it when the rule or the meaning of the value changes: clean() then
-- drops the stored state of that param once), default, min / max = the safety
-- bounds, kind, shadow. A stair has bold = -1 | +1 (the value's direction of
-- the bolder setting: a wait is bolder when shorter, so -1), up / down = the
-- bold and the cautious step, n_up, hold. A track has q, target, gain,
-- max_step, window, hold and sign (+1: an observed quantile ABOVE the target
-- moves the value DOWN, which is the bolder direction; -1: the reverse), so
-- its bold direction is -sign and the cautious step is +sign.
M.PARAMS = {
  -- How long the own car waits for a standing queue to move before it goes
  -- round it (s).
  stand_wait_s = {v = 1, kind = "stair", shadow = false, bold = -1,
    default = 3.0, min = 1.0, max = 6.0,  -- learnable (L2b); the range is a safety bound
    up = 0.25, down = 0.75, n_up = 3, hold = 5}, -- learnable (L2b)
  -- How long both cars stand face to face before the own car resolves it (s).
  standoff_s = {v = 1, kind = "stair", shadow = false, bold = -1,
    default = 2.0, min = 0.8, max = 5.0,  -- learnable (L2b); the range is a safety bound
    up = 0.2, down = 0.6, n_up = 3, hold = 5}, -- learnable (L2b)
  -- The side gap (m) the meeting's speed ceiling treats as free; tracked
  -- towards the median clean gap of the customer's own passes. In shadow:
  -- logged beside the applied value first.
  meet_free_gap = {v = 1, kind = "track", shadow = true, sign = 1,
    default = 0.6, min = 0.2, max = 1.2,  -- learnable (L2b); the range is a safety bound
    q = 0.5, target = 0.8, gain = 0.2, max_step = 0.05, -- learnable (L2b)
    window = 30, hold = 10},
  -- The crash knobs of docs/briefs/q137b_shadow_learn.md, tuned in shadow (logged, never applied: the car does
  -- not read them through VEH.tuned yet). EV.MARGIN: the clearance the evade plans past an obstacle (m); a
  -- smaller margin is bolder.
  evade_margin = {v = 1, kind = "stair", shadow = true, bold = -1,
    default = 0.6, min = 0.35, max = 0.9,  -- learnable (q137b); the range is a safety bound
    up = 0.05, down = 0.15, n_up = 5, hold = 5}, -- learnable (q137b)
  -- style.squeezeGap: the side gap (m) a squeeze past a blocker keeps; smaller is bolder.
  squeeze_gap = {v = 1, kind = "stair", shadow = true, bold = -1,
    default = 0.25, min = 0.15, max = 0.5,  -- learnable (q137b); the range is a safety bound
    up = 0.02, down = 0.06, n_up = 5, hold = 5}, -- learnable (q137b)
  -- GD.LEAD_CONFIRM_S: how long a young respawned car is watched before it counts as a lead (s); a longer
  -- confirmation is bolder (fewer phantom brakes, a later brake for a real lead).
  lead_confirm_s = {v = 1, kind = "stair", shadow = true, bold = 1,
    default = 0.3, min = 0.1, max = 0.6,  -- learnable (q137b); the range is a safety bound
    up = 0.05, down = 0.1, n_up = 3, hold = 5}, -- learnable (q137b)
}

-- Sorted names, for deterministic iteration.
M.NAMES = {}
for name in pairs(M.PARAMS) do M.NAMES[#M.NAMES + 1] = name end
table.sort(M.NAMES)

local function isFinite(n) return type(n) == "number" and n == n and n ~= huge and n ~= -huge end

local function round(v) return floor(v * DECIMALS + 0.5) / DECIMALS end

local function clampTo(P, v) return max(P.min, min(P.max, v)) end

function M.new() return {} end

-- Reading ----------------------------------------------------------------------

local function entryOf(state, name, key)
  local s = type(state) == "table" and state[name]
  local keys = type(s) == "table" and s.keys
  return type(keys) == "table" and keys[key] or nil
end

-- The tuned value of name for key (nil for an unknown name): the key's entry,
-- else the "*" entry, else the default; always inside [min, max].
function M.value(state, name, key)
  local P = M.PARAMS[name]
  if not P then return nil end
  local e = entryOf(state, name, key or "*") or entryOf(state, name, "*")
  local v = e and e.value
  if not isFinite(v) then return P.default end
  return clampTo(P, v)
end

-- The value the car should use: the default while the param is in shadow.
function M.applied(state, name, key)
  local P = M.PARAMS[name]
  if not P then return nil end
  if P.shadow then return P.default end
  return M.value(state, name, key)
end

-- Writing ----------------------------------------------------------------------

local function countKeys(s)
  local n = 0
  for _ in pairs(s.keys) do n = n + 1 end
  return n
end

-- The entry of (name, key), made from the fallback value when missing; nil
-- when the param has too many keys already.
local function entryFor(state, name, key, create)
  local P = M.PARAMS[name]
  local s = state[name]
  if type(s) ~= "table" or type(s.keys) ~= "table" or s.v ~= P.v then
    if not create then return nil end
    s = {v = P.v, keys = {}}
    state[name] = s
  end
  local e = s.keys[key]
  if e or not create then return e end
  if countKeys(s) >= M.MAX_KEYS then return nil end
  e = {value = M.value(state, name, key), hold = 0}
  if P.kind == "stair" then e.n = 0 else e.w = {} end
  s.keys[key] = e
  return e
end

local function validKey(key)
  if key == nil then return "*" end
  if type(key) ~= "string" or key == "" or #key > M.MAX_KEY_LEN then return nil end
  return key
end

-- Sets e.value, returns the change record or nil when it did not move.
local function move(e, P, name, key, newValue, why, n)
  local old = e.value
  local nv = round(clampTo(P, newValue))
  if nv == old then return nil end
  e.value = nv
  return {name = name, key = key, old = old, new = nv, why = why, n = n}
end

-- A veto: the evidence of real harm. One big cautious step and `hold` samples
-- without a bolder move.
function M.veto(state, name, key, why)
  local P = M.PARAMS[name]
  key = validKey(key)
  if not P or not key or type(state) ~= "table" then return nil end
  local e = entryFor(state, name, key, true)
  if not e then return nil end
  e.hold = P.hold
  local n = e.n or #e.w
  local target
  if P.kind == "stair" then
    e.n = 0
    target = e.value - P.bold * 2 * P.down
  else
    target = e.value + P.sign * 2 * P.max_step
  end
  return move(e, P, name, key, target, why or "veto", n)
end

-- One discrete outcome of a stair param: "bolder_ok" (the bolder setting
-- would have done, or did, fine), "worse" (the cautious setting cost
-- something: the bolder one is called for, like bolder_ok), "ok", "bad"
-- (the bolder setting hurt) or "contact" (veto).
function M.stair(state, name, key, outcome)
  local P = M.PARAMS[name]
  key = validKey(key)
  if not P or P.kind ~= "stair" or not key or type(state) ~= "table" then return nil end
  if outcome == "contact" then return M.veto(state, name, key, "contact") end
  local e
  if outcome == "ok" then
    e = entryFor(state, name, key, false)
    if e and e.hold > 0 then e.hold = e.hold - 1 end
    return nil
  elseif outcome == "bolder_ok" or outcome == "worse" or outcome == "bad" then
    e = entryFor(state, name, key, true)
  end
  if not e then return nil end
  local held = e.hold > 0
  if held then e.hold = e.hold - 1 end
  if outcome == "bad" then
    local n = e.n
    e.n = 0
    return move(e, P, name, key, e.value - P.bold * P.down, "bad", n)
  end
  if held then return nil end -- no bolder move (and no count) during the hold
  e.n = e.n + 1
  if e.n < P.n_up then return nil end
  local n = e.n
  e.n = 0
  return move(e, P, name, key, e.value + P.bold * P.up, outcome, n)
end

-- The q-quantile of a list (linear interpolation).
local function quantile(list, q)
  local s = {}
  for i = 1, #list do s[i] = list[i] end
  table.sort(s)
  local pos = 1 + q * (#s - 1)
  local lo = floor(pos)
  local hi = min(#s, lo + 1)
  return s[lo] + (pos - lo) * (s[hi] - s[lo])
end
M.quantile = quantile

-- One measurement x of a track param: into the window, then one clamped step
-- from the window's quantile versus the target (none before MIN_SAMPLES).
function M.track(state, name, key, x)
  local P = M.PARAMS[name]
  key = validKey(key)
  if not P or P.kind ~= "track" or not key or type(state) ~= "table" or not isFinite(x) then return nil end
  local e = entryFor(state, name, key, true)
  if not e then return nil end
  local w = e.w
  w[#w + 1] = round(max(-SAMPLE_LIM, min(SAMPLE_LIM, x)))
  while #w > P.window do table.remove(w, 1) end
  local held = e.hold > 0
  if held then e.hold = e.hold - 1 end
  if #w < M.MIN_SAMPLES then return nil end
  local qv = quantile(w, P.q)
  local delta = max(-P.max_step, min(P.max_step, -P.sign * P.gain * (qv - P.target)))
  if held and delta * -P.sign > 0 then delta = 0 end -- no bolder move during the hold
  local ch = move(e, P, name, key, e.value + delta, "track", #w)
  if ch then ch.q = round(qv) end
  return ch
end

-- Classifying the car's samples ------------------------------------------------

-- The tuning outcomes of one sample event of the own AI's run (the car's
-- `meet_sample` / `stand_sample` / `knob_sample`, key "*"): a list of {kind, name, arg} for
-- fearless_tunestore.record (kind "stair" / "track" / "veto"), in order. A
-- sample without the fields the rule reads (an older car) gives {}. Shared by
-- GE and tools/tune_replay.lua; docs/self-tune-plan.md 9.
--   stand_sample (needs the boolean `cens`, a self-tune (a) field; the
--   car's outcomes are contact | done | aborted, "passed" is read as done):
--     contact_dmg, or outcome contact                 stand_wait_s: contact
--     outcome aborted after the car started round    stand_wait_s: bad
--       (startedRound), or the lead seen moving off   (an abort while still
--       while the car went round (cens false, done)    waiting is no evidence)
--     outcome done, cens_why passed                   stand_wait_s: bolder_ok
--   meet_sample:
--     decision standoff_pass, contact_dmg false       standoff_s: bolder_ok
--     decision standoff_pass, contact_dmg true        standoff_s: contact
--     bind meet_cap and bsrc gap (the free-gap curve bound):
--       contact_dmg true                              meet_free_gap: veto
--       outcome passed, gap_min a number              meet_free_gap: track gap_min
--     (a sample another limit bound does nothing for meet_free_gap)
--   knob_sample (q137b; knob + outcome, the shadow crash knobs):
--     evade_margin / squeeze_gap: contact -> contact, clean -> bolder_ok
--     lead_confirm_s: contact -> contact, phantom -> worse
--     (an unknown knob or outcome gives nothing)
-- A stand_sample's abort came after the car had started round the queue (cens_why
-- passed, or the lead moved off and the close reason is not one of the waiting's own:
-- VEH.standStep closes a wait the queue ended with queue_moving / wait_released /
-- lead_changed). An abort while still waiting says nothing about the wait.
local WAIT_ENDS = {queue_moving = true, wait_released = true, lead_changed = true}
local function startedRound(rec)
  if rec.cens_why == "passed" then return true end
  return rec.cens == false and rec.outcome_why ~= nil and not WAIT_ENDS[rec.outcome_why]
end

function M.classify(event, rec)
  local out = {}
  if type(rec) ~= "table" then return out end
  if event == "stand_sample" then
    if type(rec.cens) ~= "boolean" then return out end
    local oc = rec.outcome
    local done = oc == "done" or oc == "passed"
    local arg
    if rec.contact_dmg == true or oc == "contact" then
      arg = "contact"
    elseif (oc == "aborted" and startedRound(rec)) or (rec.cens == false and done) then
      arg = "bad"
    elseif done and rec.cens_why == "passed" then
      arg = "bolder_ok"
    end
    if arg then out[#out + 1] = {kind = "stair", name = "stand_wait_s", arg = arg} end
  elseif event == "meet_sample" then
    if rec.decision == "standoff_pass" and type(rec.contact_dmg) == "boolean" then
      out[#out + 1] = {kind = "stair", name = "standoff_s", arg = rec.contact_dmg and "contact" or "bolder_ok"}
    end
    if rec.bind == "meet_cap" and rec.bsrc == "gap" then
      if rec.contact_dmg == true then
        out[#out + 1] = {kind = "veto", name = "meet_free_gap", arg = "contact"}
      elseif rec.outcome == "passed" and isFinite(rec.gap_min) then
        out[#out + 1] = {kind = "track", name = "meet_free_gap", arg = rec.gap_min}
      end
    end
  elseif event == "knob_sample" then
    -- (q137b) the car's shadow knobs: contact is a veto, a clean evade says the bolder margin would have done,
    -- a phantom lead says the cautious (short) confirmation cost a brake. Anything else is no evidence.
    local knob, oc = rec.knob, rec.outcome
    local arg
    if knob == "evade_margin" or knob == "squeeze_gap" then
      arg = (oc == "contact" and "contact") or (oc == "clean" and "bolder_ok") or nil
    elseif knob == "lead_confirm_s" then
      arg = (oc == "contact" and "contact") or (oc == "phantom" and "worse") or nil
    end
    if arg then out[#out + 1] = {kind = "stair", name = knob, arg = arg} end
  end
  return out
end

-- The values of a start command's `tune` option made safe: {[name] = number
-- inside [min, max], tuned = {...}} for the known names only; anything else
-- (an unknown name, a non-number, a non-finite value) is dropped. Never raises.
function M.sanitize(t)
  local out, tuned = {}, {}
  local function read(src, dst)
    if type(src) ~= "table" then return end
    for _, name in ipairs(M.NAMES) do
      if isFinite(src[name]) then dst[name] = round(clampTo(M.PARAMS[name], src[name])) end
    end
  end
  read(t, out)
  read(type(t) == "table" and t.tuned or nil, tuned)
  out.tuned = tuned
  return out
end

-- Loading and saving -----------------------------------------------------------

local function cleanEntry(P, raw)
  if type(raw) ~= "table" or not isFinite(raw.value) then return nil end
  local e = {value = round(clampTo(P, raw.value)), hold = 0}
  if isFinite(raw.hold) then e.hold = max(0, min(P.hold, floor(raw.hold))) end
  if P.kind == "stair" then
    e.n = 0
    if isFinite(raw.n) then e.n = max(0, min(P.n_up - 1, floor(raw.n))) end
  else
    e.w = {}
    if type(raw.w) == "table" then
      local list = {}
      for i = 1, #raw.w do
        if isFinite(raw.w[i]) then list[#list + 1] = round(max(-SAMPLE_LIM, min(SAMPLE_LIM, raw.w[i]))) end
      end
      for i = max(1, #list - P.window + 1), #list do e.w[#e.w + 1] = list[i] end
    end
  end
  return e
end

-- A state from a loaded table of unknown quality; never raises. Unknown
-- names, another schema version, bad keys and non-finite values are dropped,
-- values clamped, windows cut.
function M.clean(t)
  local state = M.new()
  if type(t) ~= "table" then return state end
  for _, name in ipairs(M.NAMES) do
    local P, raw = M.PARAMS[name], t[name]
    if type(raw) == "table" and raw.v == P.v and type(raw.keys) == "table" then
      local names = {}
      for key in pairs(raw.keys) do
        if type(key) == "string" and key ~= "" and #key <= M.MAX_KEY_LEN then names[#names + 1] = key end
      end
      table.sort(names)
      local keys = {}
      for _, key in ipairs(names) do
        if countKeys({keys = keys}) < M.MAX_KEYS then
          local e = cleanEntry(P, raw.keys[key])
          if e then keys[key] = e end
        end
      end
      if next(keys) then state[name] = {v = P.v, keys = keys} end
    end
  end
  return state
end

-- The state as a plain table for JSON; clean(dump(s)) equals s.
function M.dump(state)
  return M.clean(state)
end

return M
