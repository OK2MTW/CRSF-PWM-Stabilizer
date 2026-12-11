-- SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
-- msgps.lua (Czech UI) - GPS data and distance from HOME (telemetry script, B&W 128x64,
-- EdgeTX 2.12). Shows all GPS values of the CRSF telemetry (EdgeTX
-- crossfire.cpp: GPS lat/lon, GSpd km/h, Hdg deg, GAlt m, Sats) + HOME.
-- HOME is stored automatically after a fix (home.lua); ENTER twice within 2 s
-- = new HOME at the current position.
local L = loadScript("/SCRIPTS/MSTAB/home.lua")()
local t_enter = 0
local msg, t_msg = nil, 0

local function bg() L.update() end

local function val(n)
  local i = L.id(n)
  if not i then return nil end
  local v = getValue(i)
  return type(v) == "number" and v or nil
end

local function coord(v, pos, neg)
  return string.format("%s %.6f", v >= 0 and pos or neg, math.abs(v))
end

local function run(event)
  L.update()
  local H = MSHOME
  local now = getTime()
  if event == EVT_VIRTUAL_ENTER then
    if now - t_enter < 200 then
      msg = L.reset() and "Novy HOME zde" or "Bez fixu - nelze"; t_msg = now; t_enter = 0
    else
      t_enter = now; msg = "Znovu ENTER = HOME"; t_msg = now
    end
  end

  lcd.clear()
  local ok = H.ok
  local blink = ok and 0 or BLINK
  -- top bar: satellites and HOME status
  lcd.drawFilledRectangle(0, 0, LCD_W, 9)
  local top = string.format("GPS %d sat", H.sats) .. (ok and "" or " bez fixu")
  if msg and now - t_msg < 300 then top = msg end      -- message after ENTER instead of the status
  lcd.drawText(1, 1, top, SMLSIZE + INVERS)
  lcd.drawText(LCD_W - 1, 1, H.set and "HOME OK" or "HOME --", SMLSIZE + INVERS + RIGHT)

  -- GPS data: position and speed on the left, altitude and course on the right
  local alt, spd, hdg = val("GAlt"), val("GSpd"), val("Hdg")
  local x = LCD_W - 1
  if H.lat_now ~= 0 then
    lcd.drawText(1, 11, coord(H.lat_now, "N", "S"), SMLSIZE + blink)
    lcd.drawText(1, 19, coord(H.lon_now, "E", "W"), SMLSIZE + blink)
  else
    lcd.drawText(1, 11, "N --", SMLSIZE)
    lcd.drawText(1, 19, "E --", SMLSIZE)
  end
  lcd.drawText(1, 27, (ok and spd) and string.format("Rychl %.1fkm/h", spd) or "Rychl --", SMLSIZE)
  lcd.drawText(x, 11, (ok and alt) and string.format("Vyska %dm", math.floor(alt + 0.5)) or "Vyska --", SMLSIZE + RIGHT)
  lcd.drawText(x, 19, (ok and alt and H.set) and string.format("nad H %+dm", math.floor(alt - H.alt + 0.5)) or "nad H --", SMLSIZE + RIGHT)
  local h = (ok and hdg) and math.floor(hdg + 0.5) % 360
  lcd.drawText(x, 27, h and string.format("Kurz %d %s", h, L.dirName(h)) or "Kurz --", SMLSIZE + RIGHT)
  lcd.drawLine(0, 35, LCD_W - 1, 35, DOTTED, FORCE)

  -- HOME: distance, direction home, maximum
  if not H.set then
    lcd.drawText(1, 39, "HOME: cekam na fix", SMLSIZE + (H.t_ok and BLINK or 0))
    lcd.drawText(1, 47, string.format("(aspon %d sat po 3 s)", L.MIN_SATS), SMLSIZE)
  else
    lcd.drawText(1, 37, "Vzdal. od HOME", SMLSIZE)
    lcd.drawText(1, 45, L.fmtDist(H.dist), DBLSIZE + blink)
    local back = (H.brg + 180) % 360
    lcd.drawText(x, 46, string.format("Domu %d %s", math.floor(back + 0.5) % 360, L.dirName(back)), SMLSIZE + RIGHT)
    lcd.drawText(x, 54, "Max " .. L.fmtDist(H.maxd), SMLSIZE + RIGHT)
  end
  return 0
end

return { run = run, background = bg }
