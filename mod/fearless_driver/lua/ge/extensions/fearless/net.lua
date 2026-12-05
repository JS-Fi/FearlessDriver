-- fearless_net: non-blocking UDP client for the Fearless Driver brain (protocol v0).
-- Connected UDP so replies come from the brain only; never blocks a frame.
-- M.newClient() returns an independent client (own socket, session, seq and
-- counters), used by fearless_link. The module-level functions are thin
-- wrappers over one default client, kept for simple callers; their
-- behaviour and return values are those of the original single client.
-- loadSocket and setClock are module-wide (shared by every client).
local M = {}
M.dependencies = {"fearless_util"}

local PROTOCOL_VERSION = 0
local SOCKET_CANDIDATES = {"socket", "libs/luasocket/socket.socket", "socket.core"}
local BIND_HOST = "*"
local BIND_PORT = 0            -- ephemeral: the brain replies to the source port
local MAX_RECV_PER_FRAME = 256 -- drain bound so a flood cannot stall a frame
local MAX_DATAGRAM = 16384     -- protocol hard limit
local MAX_ERRORS = 20

local socketMod, socketInfo
local clock = os.clock

local function newState()
  return {
    sock = nil, session = nil, seq = 0,
    sent = 0, received = 0, decodeErrors = 0,
    sendErrors = {}, recvErrors = {}, recvErrorCount = 0, sendErrorCount = 0,
    firstSend = nil, open = nil,
  }
end

local function errText(e) return fearless_util.errText(e) end

local function pushError(list, item)
  fearless_util.push(list, item, MAX_ERRORS)
end

function M.setClock(fn) clock = fn end

-- Tries every require candidate once and remembers the first with udp().
function M.loadSocket()
  if socketInfo then return socketMod, socketInfo end
  socketInfo = {candidates = {}}
  for _, name in ipairs(SOCKET_CANDIDATES) do
    local ok, mod = pcall(require, name)
    local entry = {name = name, ok = ok and type(mod) == "table"}
    if not ok then
      entry.error = errText(mod)
    elseif type(mod) ~= "table" then
      entry.error = "returned " .. type(mod)
    else
      entry.has_udp = type(mod.udp) == "function"
    end
    socketInfo.candidates[#socketInfo.candidates + 1] = entry
    if entry.has_udp and not socketMod then
      socketMod = mod
      socketInfo.chosen = "require('" .. name .. "')"
    end
  end
  socketInfo.has_gettime = socketMod ~= nil and type(socketMod.gettime) == "function"
  return socketMod, socketInfo
end

-- Records one socket method call: LuaSocket returns 1 or nil, "error".
local function callStep(sock, method, ...)
  local ok, r, e = pcall(sock[method], sock, ...)
  if not ok then return false, {ok = false, error = errText(r)} end
  if r == nil then return false, {ok = false, error = errText(e)} end
  return true, {ok = true, ret = errText(r)}
end

local function openSteps(sock, ip, port, info)
  local ok
  ok, info.setsockname = callStep(sock, "setsockname", BIND_HOST, BIND_PORT)
  if not ok then return false end
  ok, info.setpeername = callStep(sock, "setpeername", ip, port)
  if not ok then return false end
  ok, info.settimeout = callStep(sock, "settimeout", 0)
  return ok
end

local function encode(msg)
  local enc = rawget(_G, "jsonEncode")
  if type(enc) ~= "function" then return nil, "jsonEncode missing" end
  local ok, data = pcall(enc, msg)
  if not ok or type(data) ~= "string" then return nil, "jsonEncode failed: " .. errText(data) end
  return data
end

local function decode(data)
  local dec = rawget(_G, "jsonDecode")
  if type(dec) ~= "function" then return nil end
  local ok, msg = pcall(dec, data)
  if ok and type(msg) == "table" and type(msg.type) == "string" then return msg end
  return nil
end

-- A client object: a table of functions (called with a dot, no self) over
-- its own private state.
function M.newClient()
  local C = {}
  local state = newState()

  function C.open(ip, port)
    C.close()
    state = newState()
    local info = {ip = ip, port = port}
    state.open = info
    local mod = M.loadSocket()
    if not mod then info.error = "no socket module" return false, info end
    local ok, sock = pcall(mod.udp)
    if not ok or not sock then
      info.error = "socket.udp() failed: " .. errText(sock)
      return false, info
    end
    info.udp = {ok = true, ret = errText(sock)}
    state.sock = sock
    if not openSteps(sock, ip, port, info) then
      info.error = "socket setup failed"
      C.close()
      return false, info
    end
    return true, info
  end

  function C.isOpen() return state.sock ~= nil end

  function C.startSession(id)
    state.session = id
    state.seq = 0
  end

  function C.session() return state.session end

  local function recordFirstSend(ok, bytes, err)
    if state.firstSend then return end
    state.firstSend = {ok = ok, bytes = bytes, error = err}
  end

  local function sendData(data)
    local ok, sent, err = pcall(state.sock.send, state.sock, data)
    if ok and sent then
      recordFirstSend(true, sent)
      state.sent = state.sent + 1
      return true
    end
    local e = errText(ok and err or sent)
    recordFirstSend(false, nil, e)
    state.sendErrorCount = state.sendErrorCount + 1
    pushError(state.sendErrors, e)
    return false, e
  end

  -- Sends one protocol message. Returns ok, {seq, bytes, encode_ms, error}.
  function C.send(msgType, fields)
    if not state.sock then return false, {error = "socket not open"} end
    state.seq = state.seq + 1
    local msg = {type = msgType, v = PROTOCOL_VERSION, seq = state.seq, session = state.session}
    for k, v in pairs(fields or {}) do msg[k] = v end
    local t0 = clock()
    local data, encErr = encode(msg)
    local info = {seq = msg.seq, encode_ms = (clock() - t0) * 1000}
    if not data then
      info.error = encErr
      pushError(state.sendErrors, encErr)
      return false, info
    end
    info.bytes = #data
    if #data > MAX_DATAGRAM then
      info.error = "datagram too large: " .. #data
      pushError(state.sendErrors, info.error)
      return false, info
    end
    local ok, err = sendData(data)
    info.error = err
    return ok, info
  end

  local function recvError(e)
    state.recvErrorCount = state.recvErrorCount + 1
    pushError(state.recvErrors, errText(e))
  end

  -- Drains pending datagrams (bounded). Returns a list of decoded messages.
  function C.poll()
    local out = {}
    if not state.sock then return out end
    for _ = 1, MAX_RECV_PER_FRAME do
      local ok, data, err = pcall(state.sock.receive, state.sock)
      if not ok then recvError(data) break end
      if not data then
        if err ~= "timeout" then recvError(err) end
        break
      end
      state.received = state.received + 1
      local msg = decode(data)
      if msg then out[#out + 1] = msg else state.decodeErrors = state.decodeErrors + 1 end
    end
    return out
  end

  function C.close()
    if not state.sock then return end
    local ok, err = pcall(state.sock.close, state.sock)
    if not ok then pushError(state.sendErrors, "close: " .. errText(err)) end
    state.sock = nil
    state.closed = true
  end

  function C.stats()
    return {
      open = state.open, session = state.session,
      datagrams_sent = state.sent, datagrams_received = state.received,
      decode_errors = state.decodeErrors,
      send_error_count = state.sendErrorCount, send_errors = state.sendErrors,
      recv_error_count = state.recvErrorCount, recv_errors = state.recvErrors,
      first_send = state.firstSend, closed = state.closed == true,
    }
  end

  return C
end

-- Default client (module-level API) -------------------------------

local default = M.newClient()

function M.open(ip, port) return default.open(ip, port) end
function M.isOpen() return default.isOpen() end
function M.startSession(id) default.startSession(id) end
function M.session() return default.session() end
function M.send(msgType, fields) return default.send(msgType, fields) end
function M.poll() return default.poll() end
function M.close() default.close() end
function M.stats() return default.stats() end

function M.onExtensionUnloaded() M.close() end

return M
