-- SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
-- mscmp.lua (Czech UI) - compass with the direction to HOME (telemetry script, B&W
-- 128x64, EdgeTX 2.12). The rose rotates, the aircraft points up (heading up).
-- Heading: sensor Yaw from the module compass [rad, -3.277 = not calibrated];
-- fallback: GPS course (Hdg) above 5 km/h. HOME from home.lua.
-- drawCircle / drawFilledTriangle do not exist on B&W radios -> circle from lines.
local L = loadScript("/SCRIPTS/MSTAB/home.lua")()
local CX, CY, RR = 33, 37, 26
local SEG = 24
local cs, sn = {}, {}
for i = 0, SEG do
  local a = i * 2 * math.pi / SEG
  cs[i] = math.cos(a); sn[i] = math.sin(a)
end
local CARD = { { 0, "S" }, { 90, "V" }, { 180, "J" }, { 270, "Z" } }

local function bg() L.update() end

local function val(n)
  local i = L.id(n)
  if not i then return nil end
  local v = getValue(i)
  return type(v) == "number" and v or nil
end

-- point on the circle for bearing a (deg) at heading h, radius r
local function pt(a, h, r)
  local t = math.rad(a - h)
  return CX + r * math.sin(t), CY - r * math.cos(t)
end

local function line(x1, y1, x2, y2, pat)
  lcd.drawLine(math.floor(x1 + 0.5), math.floor(y1 + 0.5), math.floor(x2 + 0.5), math.floor(y2 + 0.5), pat or SOLID, FORCE)
end

local function run(event)
  L.update()
  local H = MSHOME
  -- heading
  local hdg, src = nil, "---"
  local yaw = val("Yaw")
  local lq = val("RQly") or 0
  if lq > 0 and yaw and yaw > -3.2 then
    hdg = (math.deg(yaw) + 360) % 360; src = "kompas"
  else
    local spd, gh = val("GSpd"), val("Hdg")
    if H.ok and spd and gh and spd > 5 then hdg = gh % 360; src = "GPS" end
  end
  local h = hdg or 0

  lcd.clear()
  -- compass rose
  for i = 0, SEG - 1 do
    line(CX + RR * cs[i], CY + RR * sn[i], CX + RR * cs[i + 1], CY + RR * sn[i + 1])
  end
  for a = 0, 330, 30 do
    local x1, y1 = pt(a, h, RR)
    local x2, y2 = pt(a, h, a % 90 == 0 and RR - 5 or RR - 3)
    line(x1, y1, x2, y2)
  end
  for k, c in ipairs(CARD) do
    local x, y = pt(c[1], h, RR - 10)
    lcd.drawText(math.floor(x - 2 + 0.5), math.floor(y - 3 + 0.5), c[2], SMLSIZE + (k == 1 and INVERS or 0))
  end
  -- aircraft in the middle (pointing up)
  line(CX, CY - 6, CX, CY + 5)
  line(CX - 6, CY - 1, CX + 6, CY - 1)
  line(CX - 3, CY + 5, CX + 3, CY + 5)
  lcd.drawLine(CX, CY - RR - 3, CX, CY - RR + 1, SOLID, FORCE)        -- heading mark on top

  -- direction to HOME: arrow from the center
  local back
  if H.set and H.dist > 5 then
    back = (H.brg + 180) % 360
    local x2, y2 = pt(back, h, RR - 2)
    local xa, ya = pt(back - 12, h, RR - 9)
    local xb, yb = pt(back + 12, h, RR - 9)
    local x1, y1 = pt(back, h, 8)
    line(x1, y1, x2, y2, DOTTED)
    line(x2, y2, xa, ya); line(x2, y2, xb, yb); line(xa, ya, xb, yb)
  end

  -- right side: heading, HOME
  local x = 70
  lcd.drawText(x, 1, "Kurz", SMLSIZE)
  if hdg then
    lcd.drawText(x, 8, string.format("%03d", math.floor(h + 0.5) % 360), MIDSIZE)
    lcd.drawText(lcd.getLastRightPos() + 3, 10, L.dirName(h), 0)
  else
    lcd.drawText(x, 8, "---", MIDSIZE)
  end
  lcd.drawText(x, 21, src, SMLSIZE + (src == "---" and BLINK or 0))
  lcd.drawText(x, 31, "HOME", SMLSIZE)
  if H.set then
    lcd.drawText(x, 38, L.fmtDist(H.dist), H.ok and 0 or BLINK)
    if back then
      lcd.drawText(x, 48, string.format("smer %03d %s", math.floor(back + 0.5) % 360, L.dirName(back)), SMLSIZE)
      -- how much to turn: + right, - left
      local turn = (back - h + 540) % 360 - 180
      if hdg then lcd.drawText(x, 56, string.format("%s %d", turn >= 0 and "vpravo" or "vlevo", math.floor(math.abs(turn) + 0.5)), SMLSIZE) end
    end
  else
    lcd.drawText(x, 38, H.ok and "cekam" or "bez fixu", SMLSIZE)
  end
  return 0
end

return { run = run, background = bg }
