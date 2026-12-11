-- SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
-- home.lua (Czech UI) - shared HOME logic for the telemetry scripts msgps and mscmp
-- (EdgeTX 2.12, Lua 5.3). Loaded with loadScript, state is kept in the global
-- table MSHOME (globals are shared by all scripts - EdgeTX Lua docs,
-- "Lua data sharing across scripts").
-- HOME = first position after a fix: at least MIN_SATS satellites for 3 s.
-- CRSF sensors (EdgeTX sensor_names.h): GPS (table lat/lon), Sats, GAlt,
-- GSpd [km/h], Hdg [deg]. The module sends a position only with a fix.
local MIN_SATS = 6
local STABLE = 300            -- 3 s in getTime ticks (10 ms)
local R = 6371000

if not MSHOME then
  MSHOME = { set = false, lat = 0, lon = 0, alt = 0, t_ok = nil, ok = false,
             dist = 0, brg = 0, maxd = 0, sats = 0, lat_now = 0, lon_now = 0, t_upd = 0 }
end

local ids = {}
local function id(n)
  if ids[n] == nil then
    local fi = getFieldInfo(n)
    ids[n] = fi and fi.id or false
  end
  return ids[n] or nil
end
local t_ids = 0

local function update()
  local H = MSHOME
  local now = getTime()
  if now - t_ids > 200 then ids = {}; t_ids = now end   -- sensor ids change after rediscovery
  local gi, si = id("GPS"), id("Sats")
  local g = gi and getValue(gi) or 0
  local sats = si and getValue(si) or 0
  H.sats = sats
  H.ok = type(g) == "table" and g.lat ~= 0 and g.lon ~= 0
  if not H.ok then H.t_ok = nil; return end
  H.lat_now, H.lon_now, H.t_upd = g.lat, g.lon, now
  if not H.set then
    if sats >= MIN_SATS then
      H.t_ok = H.t_ok or now
      if now - H.t_ok >= STABLE then
        local ai = id("GAlt")
        H.lat, H.lon, H.alt = g.lat, g.lon, ai and getValue(ai) or 0
        H.set = true; H.maxd = 0
        playTone(1500, 300, 0)
      end
    else
      H.t_ok = nil
    end
    return
  end
  local k = math.pi / 180
  local dy = (g.lat - H.lat) * k * R
  local dx = (g.lon - H.lon) * k * R * math.cos(H.lat * k)
  H.dist = math.sqrt(dx * dx + dy * dy)
  H.brg = (math.deg(math.atan(dx, dy)) + 360) % 360     -- bearing HOME -> model
  if H.dist > H.maxd then H.maxd = H.dist end
end

-- new HOME at the current position (needs a fix)
local function reset()
  local H = MSHOME
  if not H.ok then return false end
  local ai = id("GAlt")
  H.lat, H.lon, H.alt = H.lat_now, H.lon_now, ai and getValue(ai) or 0
  H.set = true; H.maxd = 0; H.dist = 0
  playTone(1500, 300, 0)
  return true
end

local function fmtDist(m)
  if m < 1000 then return string.format("%dm", math.floor(m + 0.5)) end
  return string.format("%.2fkm", m / 1000)
end

local DIRS = { "S", "SV", "V", "JV", "J", "JZ", "Z", "SZ" }   -- Czech: sever, vychod, jih, zapad
local function dirName(deg) return DIRS[math.floor((deg + 22.5) / 45) % 8 + 1] end

return { update = update, reset = reset, fmtDist = fmtDist, dirName = dirName, id = id, MIN_SATS = MIN_SATS }
