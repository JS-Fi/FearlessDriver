-- The pass value model (docs/briefs/q96_pass_model.md): a small trained model that judges a pass decision's
-- OUTCOMES in seconds from the features of a `dec` row. Pure: no globals, no game API. The car logs
-- its verdict; it acts on it only when the table says drive = true (docs/briefs/q97_model_drives.md).
--
-- Heads, per decision: crash P(crash | go), near P(return with an oncoming gap < 1.0 s | go), done P(completed | go),
-- wait = the expected REMAINING seconds behind the lead if we wait. Decision, in seconds: W = 0.5 * wait;
-- goCost = 30 crash + 5 near + (1 - done) (3 + W); go iff goCost < W.
--
-- A model table (what fearless/passnet_weights returns):
--   {format = 1, mfv = 1|2, id = "<short id>", mean = {nf}, sd = {nf}, lo = {nf}, hi = {nf},
--    heads = {crash = H, near = H, done = H, wait = H}, check = {{x = {...}, crash =, near =, done =, wait =, go =}, ...},
--    drive = true (optional)}
-- H is {kind = "const", b =}, {kind = "lin", b =, w = {nf}} or {kind = "mlp", b =, v = {h}, c = {h}, w = {{nf} x h}}
-- with raw = b + sum v[j] tanh(c[j] + sum w[j][i] z[i]) (h <= 16).
local M = {}

local exp, huge = math.exp, math.huge
local tanh = math.tanh or function(a)
  if a > 20 then return 1 elseif a < -20 then return -1 end
  local e = exp(2 * a)
  return (e - 1) / (e + 1)
end

M.FORMAT = 1
M.MFV = 1 -- the default feature version for callers of features(x)
M.NF = 10 -- the number of v1 features
M.MAX_HIDDEN = 16
M.MAX_Z = 4 -- the standardised value's bound
M.W_SHARE = 0.5 -- W = this x the expected remaining wait
M.CRASH_COST, M.NEAR_COST, M.NOT_DONE_COST = 30, 5, 3 -- seconds
M.CHECK_TOL = 1e-6 -- a check vector: relative + absolute
M.MIN_CHECKS = 3

local HEADS = {"crash", "near", "done", "wait"}
local FEATURES = {"v", "vL", "dv", "tPass", "ids", "hw", "sightT", "rSpawn", "rNeed", "gapMode"}
local ABILITIES = {"aAcc", "aBrk", "aLat"} -- appended in feature version 2 (q109)
local INPUTS = {[M.MFV] = M.NF, [2] = M.NF + #ABILITIES}

local function fin(a) return type(a) == "number" and a == a and a ~= huge and a ~= -huge end
local function val(x, k) local a = x[k] if fin(a) then return a end return nil end

-- The ten derived features (feature version 1) of a raw `dec` x, in order; a missing one is nil in the list, and
-- the result is nil when a required raw value (v, vL, tPass, sight, needSpawn) is missing.
function M.features(x, mfv)
  if type(x) ~= "table" then return nil end
  local v, vL, tPass, sight, needSpawn = val(x, "v"), val(x, "vL"), val(x, "tPass"), val(x, "sight"), val(x, "needSpawn")
  if not (v and vL and tPass and sight and needSpawn) then return nil end
  local ids, hw, need, gapMode = val(x, "ids"), val(x, "hw"), val(x, "need"), val(x, "gapMode")
  local f = {
    [1] = v, [2] = vL, [3] = v - vL, [4] = math.min(tPass, 20),
    [5] = ids and math.min(ids, 6), [6] = hw and math.min(hw, 10),
    [7] = math.min(sight / math.max(v, 5), 20), [8] = math.min(sight / math.max(needSpawn, 1), 3),
    [9] = need and math.min(sight / math.max(need, 1), 3), [10] = gapMode,
  }
  if mfv == 2 then
    for i, name in ipairs(ABILITIES) do f[M.NF + i] = val(x, name) end
  end
  return f
end

-- One head's raw value from the standardised features z.
local function raw(h, z)
  if h.kind == "const" then return h.b end
  if h.kind == "lin" then
    local s = h.b
    for i = 1, #z do s = s + h.w[i] * z[i] end
    return s
  end
  local s = h.b
  for j = 1, #h.v do
    local a, wj = h.c[j], h.w[j]
    for i = 1, #z do a = a + wj[i] * z[i] end
    s = s + h.v[j] * tanh(a)
  end
  return s
end

local function clamp(a, lo, hi) return a < lo and lo or a > hi and hi or a end
local function sigmoid(r) return 1 / (1 + exp(-clamp(r, -30, 30))) end

-- A head set's outputs from the standardised features z.
local function outputs(model, z)
  local hs = model.heads
  local crash, near, done = sigmoid(raw(hs.crash, z)), sigmoid(raw(hs.near, z)), sigmoid(raw(hs.done, z))
  local wait = math.max(0, exp(clamp(raw(hs.wait, z), 0, 5)) - 1)
  local W = M.W_SHARE * wait
  local goCost = M.CRASH_COST * crash + M.NEAR_COST * near + (1 - done) * (M.NOT_DONE_COST + W)
  return {crash = crash, near = near, done = done, wait = wait, goCost = goCost, W = W, go = goCost < W}
end

-- The verdict for a raw `dec` x: {crash, near, done, wait, goCost, W, go}, or nil when a required value is missing.
function M.eval(model, x)
  if type(model) ~= "table" then return nil end
  local nf = INPUTS[model.mfv]
  local f = M.features(x, model.mfv)
  if not (nf and f) then return nil end
  local z = {}
  for i = 1, nf do
    if f[i] == nil then
      z[i] = 0
    else
      z[i] = clamp(clamp((f[i] - model.mean[i]) / model.sd[i], model.lo[i], model.hi[i]), -M.MAX_Z, M.MAX_Z)
    end
  end
  return outputs(model, z)
end

-- Validation -----------------------------------------------------------------------------------------

local function nums(t, n, what)
  if type(t) ~= "table" then return nil, what .. " is not a table" end
  for i = 1, n do
    if not fin(t[i]) then return nil, what .. "[" .. i .. "] is not a finite number" end
  end
  if t[n + 1] ~= nil then return nil, what .. " has more than " .. n .. " entries" end
  return true
end

local function head(h, name, nf)
  if type(h) ~= "table" then return nil, name .. " head missing" end
  if not fin(h.b) then return nil, name .. ".b is not a finite number" end
  if h.kind == "const" then return true end
  if h.kind == "lin" then return nums(h.w, nf, name .. ".w") end
  if h.kind == "mlp" then
    if type(h.v) ~= "table" then return nil, name .. ".v is not a table" end
    local n = #h.v
    if n < 1 or n > M.MAX_HIDDEN then return nil, name .. " hidden size " .. n .. " outside 1.." .. M.MAX_HIDDEN end
    local ok, why = nums(h.v, n, name .. ".v")
    if not ok then return nil, why end
    ok, why = nums(h.c, n, name .. ".c")
    if not ok then return nil, why end
    if type(h.w) ~= "table" or h.w[n + 1] ~= nil then return nil, name .. ".w has the wrong size" end
    for j = 1, n do
      ok, why = nums(h.w[j], nf, name .. ".w[" .. j .. "]")
      if not ok then return nil, why end
    end
    return true
  end
  return nil, name .. " kind '" .. tostring(h.kind) .. "' unknown"
end

local function close(a, b) return math.abs(a - b) <= M.CHECK_TOL * (1 + math.abs(b)) end

-- Validates a model table; returns it, or nil and the reason. Every check vector must be reproduced.
function M.load(tbl)
  if type(tbl) ~= "table" then return nil, "not a table" end
  if tbl.format ~= M.FORMAT then return nil, "format " .. tostring(tbl.format) .. " not supported" end
  local nf = INPUTS[tbl.mfv]
  if not nf then return nil, "feature version " .. tostring(tbl.mfv) .. " not supported" end
  if type(tbl.id) ~= "string" or tbl.id == "" then return nil, "id missing" end
  if tbl.drive ~= nil and type(tbl.drive) ~= "boolean" then return nil, "drive is not a boolean" end
  for _, k in ipairs({"mean", "sd", "lo", "hi"}) do
    local ok, why = nums(tbl[k], nf, k)
    if not ok then return nil, why end
  end
  for i = 1, nf do
    if tbl.sd[i] <= 0 then return nil, "sd[" .. i .. "] is not positive" end
    if tbl.lo[i] > tbl.hi[i] then return nil, "lo[" .. i .. "] above hi" end
  end
  if type(tbl.heads) ~= "table" then return nil, "heads missing" end
  for _, name in ipairs(HEADS) do
    local ok, why = head(tbl.heads[name], name, nf)
    if not ok then return nil, why end
  end
  local check = tbl.check
  if type(check) ~= "table" or #check < M.MIN_CHECKS then return nil, "fewer than " .. M.MIN_CHECKS .. " check vectors" end
  for n, c in ipairs(check) do
    local out = type(c) == "table" and type(c.x) == "table" and M.eval(tbl, c.x)
    if not out then return nil, "check " .. n .. " has no verdict" end
    for _, k in ipairs(HEADS) do
      if not fin(c[k]) or not close(out[k], c[k]) then return nil, "check " .. n .. " differs in " .. k end
    end
    if type(c.go) ~= "boolean" or c.go ~= out.go then return nil, "check " .. n .. " differs in go" end
  end
  return tbl
end

M.FEATURE_NAMES = FEATURES
return M
