-- SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
-- mstel.lua (Czech UI) - CRSF-PWM Stabilizer: status and artificial horizon on the radio screen
-- Telemetry script for B&W 128x64 radios (RadioMaster Pocket, EdgeTX 2.12).
-- SD card: /SCRIPTS/TELEMETRY/mstel.lua; in the model: Telemetry -> Screens
-- -> type Script -> mstel.
--
-- Layout:
--   top: mode in a black bar across the full width, bold (OFF / LEVELING / STABILIZATION ...)
--   left: ARM / DARM, altitude, LQ;  middle: horizon;  right: battery (cell count,
--   low voltage inverted and blinking); below it current and capacity when the module
--   measures current (Battery -> Current sensor On), otherwise model timers 1 and 2
--   (they run in the radio, the script only shows them)
--
-- Sources (the sensors must be discovered: Telemetry -> Discover new sensors):
--   FM   - text from the module: ARM/DIS + OFF/LEVEL/STAB/RESCUE/FAILSAFE;
--          otherwise CAL, SENS ERR, WAIT
--   Ptch, Roll [rad], Alt [m], RxBt [V], RQly [%], Curr [A], Capa [mAh],
--   Yaw [rad] = compass heading (without calibration -3.277 -> "---"),
--   shown at the bottom of the horizon ("245 SW")
--   (names: EdgeTX radio/src/telemetry/sensor_names.h). A module without a
--   current sensor sends Curr = -0.1 A -> timers are shown.
-- No table library (B&W radio).

local MODES = { OFF = "OFF", LEVEL = "LEVELING", STAB = "STABILIZATION",
  RESCUE = "RESCUE", FAILSAFE = "FAILSAFE" }
local NAMES = { "FM", "Ptch", "Roll", "Alt", "RxBt", "RQly", "Curr", "Capa", "Yaw" }
local I_FM, I_PTCH, I_ROLL, I_ALT, I_BAT, I_LQ, I_CUR, I_CAP, I_YAW = 1, 2, 3, 4, 5, 6, 7, 8, 9
local DIRS = { "S", "SV", "V", "JV", "J", "JZ", "Z", "SZ" }   -- Czech: sever, vychod, jih, zapad
local tmr = { {}, {} }        -- model timers: {name, value}, refreshed twice per second
local tmrT = 0
local ids = {}
local nextLookup = 0
local DEG = 180 / math.pi
-- horizon window in the middle
local HW, HH = 42, 42
local HX, HY = 43, 18          -- horizon position
local CY = 15                 -- first row of the left and right columns
local PX_PER_DEG = 0.7        -- pitch: +-30 deg over the window height
local CW = 6                  -- character width of the default font (5x7 + space)
local CWM = 9                 -- estimated MIDSIZE character width (8x10 font), measured exactly later
local BAR_H = 14              -- top mode bar: text from y=1 (12 px), 1 px margin below
-- LiPo: cell count from the voltage at connection, low voltage per cell
local CELL_MAX = 4.35         -- divisor for detection (HV LiPo too); charged battery from ~3.3 V/cell
local CELL_LOW = 3.5          -- warning [V/cell]
local cells, batT = nil, nil  -- detected cell count, time of the first valid voltage
local XR = 127                -- right edge (values right-aligned)

local function lookup()
  local now = getTime()
  if now < nextLookup then return end
  nextLookup = now + 200
  -- all of them again: after deleting / rediscovering sensors the ids change
  for i = 1, #NAMES do
    local fi = getFieldInfo(NAMES[i])
    ids[i] = fi and fi.id or nil
  end
end

local function val(i)
  if ids[i] == nil then return nil end
  return getValue(ids[i])
end

-- text centered on the screen (CENTER works on color radios only);
-- the width is measured after the first draw (lcd.getLastRightPos, B&W radios)
-- and the text is then centered exactly; until then estimated from the char width
local widths = {}
local function center(y, s, f, cw)
  local key = s .. (cw or CW)
  local w = widths[key] or #s * (cw or CW)
  local x = math.floor((LCD_W - w) / 2)
  if x < 0 then x = 0 end
  lcd.drawText(x, y, s, f or 0)
  if not widths[key] and lcd.getLastRightPos then
    local r = lcd.getLastRightPos()
    if r and r > x then widths[key] = r - x end
  end
end

-- artificial horizon in the window HX,HY HWxHH
-- roll + = right wing down, pitch + = nose up (as the module)
local function horizon(pitch, roll, hdg)
  local x0, y0, w, h = HX, HY, HW, HH
  local cx, cy = x0 + w / 2, y0 + h / 2
  local top, bot = y0 + 1, y0 + h - 2
  lcd.drawRectangle(x0, y0, w, h)
  if pitch == nil then
    lcd.drawText(cx - 5, cy - 3, "--", SMLSIZE)
    return
  end
  local d = pitch * DEG * PX_PER_DEG          -- nose up -> horizon down
  local c = math.cos(roll)
  local t = math.sin(roll) / (math.abs(c) > 0.02 and c or 0.02)
  if t > 50 then t = 50 elseif t < -50 then t = -50 end
  local below = c >= 0                         -- inverted: ground is on top
  if not below then d = -d end
  local yl, yr
  for x = x0 + 1, x0 + w - 2 do
    local y = math.floor(cy + d - (x - cx) * t + 0.5)
    if x == x0 + 1 then yl = y end
    yr = y
    -- ground dotted (grey) so the aircraft symbol stays visible
    if below then
      if y < top then y = top end
      if y <= bot then lcd.drawLine(x, y, x, bot, DOTTED, FORCE) end
    else
      if y > bot then y = bot end
      if y >= top then lcd.drawLine(x, top, x, y, DOTTED, FORCE) end
    end
  end
  if yl and math.abs(t) < 49 and (yl >= top or yr >= top) and (yl <= bot or yr <= bot) then
    local function clip(v) return math.max(top, math.min(bot, v)) end
    lcd.drawLine(x0 + 1, clip(yl), x0 + w - 2, clip(yr), SOLID, FORCE)
  end
  -- aircraft symbol (fixed): wings + center, with a white outline
  local function bar(x, y, bw)
    lcd.drawFilledRectangle(x - 1, y - 1, bw + 2, 4, ERASE)
    lcd.drawFilledRectangle(x, y, bw, 2, FORCE)
  end
  bar(cx - 15, cy - 1, 10)
  bar(cx + 5, cy - 1, 10)
  bar(cx - 1, cy - 1, 2)
  lcd.drawLine(cx, top, cx, top + 2, SOLID, FORCE)   -- "up" mark
  -- heading at the bottom center in a white box: "245 SW"
  local t = "---"
  if hdg then
    local d = math.floor(hdg + 0.5) % 360
    t = d .. " " .. DIRS[math.floor((d + 22.5) / 45) % 8 + 1]
  end
  local tw = #t * 5 + 3
  local tx = math.floor(cx - tw / 2)
  lcd.drawFilledRectangle(tx, bot - 7, tw, 8, ERASE)
  lcd.drawRectangle(tx, bot - 7, tw, 8)
  lcd.drawText(tx + 2, bot - 6, t, SMLSIZE)
end

-- small label with the value below it (left or right aligned)
local function item(x, y, label, value, right, f)
  local a = right and RIGHT or 0
  lcd.drawText(x, y, label, SMLSIZE + a)
  lcd.drawText(x, y + 7, value, a + (f or 0))
end

-- cell count: locked after 2 s of valid voltage; reset when the battery is disconnected
local function cellCount(v, telem)
  if not telem then return cells end
  if not v or v < 1 then cells, batT = nil, nil; return nil end
  if cells then return cells end
  local now = getTime()
  if not batT then batT = now end
  if now - batT >= 200 then cells = math.max(1, math.ceil(v / CELL_MAX)) end
  return cells
end

-- time in seconds -> "m:ss" (up to 99:59), then "h:mm"
local function fmtTime(v)
  if not v then return "--" end
  if v < 0 then v = -v end
  if v >= 6000 then return string.format("%d:%02d", v // 3600, (v % 3600) // 60) end
  return string.format("%d:%02d", v // 60, v % 60)
end

local function readTimers()
  local now = getTime()
  if now < tmrT then return end
  tmrT = now + 50
  for k = 1, 2 do
    local t = model.getTimer(k - 1)
    if t then
      tmr[k].value = t.value
      tmr[k].name = (t.name and t.name ~= "") and t.name or ("Casovac " .. k)
    else
      tmr[k].value, tmr[k].name = nil, "Casovac " .. k
    end
  end
end

local function init()
  cells, batT = nil, nil
  tmrT = 0
  nextLookup = 0
  lookup()
end

local function run(event)
  lookup()
  lcd.clear()
  local lq = val(I_LQ) or 0
  local telem = lq > 0

  -- FM: "ARM LEVEL" -> arm state, mode
  local fm = val(I_FM)
  if type(fm) ~= "string" or not telem then fm = nil end
  local st, code = nil, nil
  if fm then
    local k = 0
    for s in string.gmatch(fm, "%S+") do
      k = k + 1
      if k == 1 and (s == "ARM" or s == "DIS") then st = s
      elseif code == nil then code = s end              -- further words are not shown
    end
  end

  -- 1) mode on top: black bar across the full width, white bold (MIDSIZE) text;
  --    emergency states blink
  lcd.drawFilledRectangle(0, 0, LCD_W, BAR_H)
  if not telem then
    center(1, "NO TELEMETRY", MIDSIZE + INVERS + BLINK, CWM)
  elseif ids[1] == nil then
    center(3, "DISCOVER SENSORS", SMLSIZE + INVERS + BLINK, 5)
  elseif code then
    local m = MODES[code]
    local emerg = code == "RESCUE" or code == "FAILSAFE" or not m
    center(1, m or code, MIDSIZE + INVERS + (emerg and BLINK or 0), CWM)
  else
    center(1, "--", MIDSIZE + INVERS, CWM)
  end

  -- 2) left: ARM / DARM, altitude, LQ
  if st == "ARM" then
    lcd.drawFilledRectangle(0, CY, 22, 9)
    lcd.drawText(2, CY + 1, "ARM", INVERS)
  elseif st == "DIS" then
    lcd.drawText(1, CY + 1, "DARM")
  else
    lcd.drawText(1, CY + 1, "--")
  end
  local alt = val(I_ALT)
  item(1, 31, "Vyska", (telem and ids[I_ALT]) and string.format("%.1fm", alt) or "--")
  item(1, 48, "LQ", telem and (lq .. "%") or "--", false, (telem and lq < 50) and BLINK or 0)

  -- 3) right: battery (cell count, low = inverted and blinking), current, capacity
  local bat = val(I_BAT)
  local n = cellCount(bat, telem)
  local bv, bf, bl = "--", 0, "Napeti"
  if telem and bat and bat > 0 then
    bv = string.format("%.1fV", bat)
    if n then
      bl = n .. "S " .. string.format("%.2f", bat / n)   -- voltage per cell
      if bat / n < CELL_LOW then bf = INVERS + BLINK end
    end
  end
  item(XR, CY, bl, bv, true, bf)
  local cur = val(I_CUR)
  if telem and ids[I_CUR] and cur and cur >= 0 then
    -- the module measures current
    local cap = val(I_CAP)
    item(XR, 31, "Proud", string.format("%.1fA", cur), true)
    item(XR, 48, "Kapacita", (ids[I_CAP] and cap) and (math.floor(cap) .. "mAh") or "---", true)
  else
    -- no current sensor: model timers
    readTimers()
    item(XR, 31, tmr[1].name, fmtTime(tmr[1].value), true)
    item(XR, 48, tmr[2].name, fmtTime(tmr[2].value), true)
  end

  -- 4) artificial horizon in the middle
  local p, r = val(I_PTCH), val(I_ROLL)
  if not (telem and ids[I_PTCH] and ids[I_ROLL]) then p, r = nil, nil end
  local y = val(I_YAW)
  local hdg = nil
  if telem and ids[I_YAW] and y and y > -3.2 then hdg = y * DEG end   -- -3.277 = compass not calibrated
  horizon(p, r, hdg)
end

return { init = init, run = run }
