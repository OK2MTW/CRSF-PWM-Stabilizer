-- TNS|CRSF-PWM Stab|TNE
-- SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
-- mstab.lua (Czech UI) - settings of the CRSF-PWM Stabilizer directly over ELRS.
-- CRSF parameters: ping 0x28 -> device info 0x29, read 0x2C -> entry 0x2B,
-- write 0x2D. The module answers as a flight controller (0xC8).
-- Compared with the ELRS Lua:
--  * LIVE editing: numbers (Min, Center, Max, gains...) and Reverse / Dir are
--    sent on every step, the servo moves at once. ENTER = keep,
--    EXIT = restore the original value. The module saves to flash after 1 s of rest.
--  * after a command (calibration, defaults) all values are read again.
--  * commands are polled at the interval sent by the module (calibration 0.3 s).
-- Target: B&W 128x64 radios (RadioMaster Pocket, EdgeTX 2.12). No table library.

local DEV, HS = 0xC8, 0xEA
local T_U8, T_FLOAT, T_SEL, T_FOLDER, T_INFO, T_CMD = 0, 8, 9, 11, 12, 13

local devName, fcount = nil, 0
local fields = {}
local q, qh, qt = {}, 1, 0                 -- queue of entries to load
local loadId, loadChunk, loadBuf, loadT, loadTries = 0, 0, nil, 0, 0
local out = nil                            -- frame waiting to be sent {cmd, data}
local folder, cur, top = 0, 1, 1
local edit = nil                           -- {f, orig}
local cmd = nil                            -- {f, st, t, polls}
local msg, msgT = nil, 0
local pingT = 0
local LINE = 8                             -- height of the default font (docs: fonts.md)
local ROWS = 7                             -- recomputed in init from LCD_H

-- ---------- translation to Czech (this is the Czech version) ----------
-- The module sends English names; TR maps whole strings, TRP are patterns
-- (string.gsub) for texts with numbers inside.
local TR = {
  ["Voltage"] = "Napeti",
  ["Sensors"] = "Senzory",
  ["ACC cal."] = "Kal. ACC",
  ["Compass cal."] = "Kal. kompasu",
  ["Declination"] = "Deklinace",
  ["Channels"] = "Kanaly",
  ["Mode"] = "Rezim",
  ["Rescue"] = "Zachrana",
  ["Gain"] = "Zisk",
  ["Stabilization"] = "Stabilizace",
  ["Wing type"] = "Typ kridla",
  ["Level AIL"] = "Vyrov AIL",
  ["Level ELE"] = "Vyrov ELE",
  ["Prio AIL"] = "Prior AIL",
  ["Prio ELE"] = "Prior ELE",
  ["Prio RUD"] = "Prior RUD",
  ["Limit roll"] = "Mez naklon",
  ["Limit pitch"] = "Mez sklon",
  ["Offset roll"] = "Posun naklon",
  ["Offset pitch"] = "Posun sklon",
  ["Dir AIL"] = "Smer AIL",
  ["Dir ELE"] = "Smer ELE",
  ["Dir RUD"] = "Smer RUD",
  ["Rescue pitch"] = "Zachrana sklon",
  ["Rescue thr"] = "Zachrana plyn",
  ["Sensor"] = "Senzor",
  ["Mounting"] = "Montaz",
  ["Frequency"] = "Frekvence",
  ["Servos"] = "Serva",
  ["Throttle"] = "Plyn",
  ["Reverse"] = "Reverz",
  ["Center"] = "Stred",
  ["Failsafe after"] = "Failsafe po",
  ["Battery"] = "Baterie",
  ["Vbat divider"] = "Delic Vbat",
  ["Current sensor"] = "Senzor proudu",
  ["Current scale"] = "Meritko proudu",
  ["Current offset"] = "Posun proudu",
  ["Current"] = "Proud",
  ["Capacity"] = "Kapacita",
  ["ACC calibration"] = "Kalibrace ACC",
  ["Defaults"] = "Vychozi nastav.",
  ["Bootloader"] = "Zavadec FW",
  ["Reset capacity"] = "Nulovat kapacitu",
  ["Off"] = "Vyp",
  ["On"] = "Zap",
  ["No"] = "Ne",
  ["Yes"] = "Ano",
  ["V-tail"] = "V-ocas",
  ["Up X fwd"] = "Nahoru X vpred",
  ["Up X back"] = "Nahoru X vzad",
  ["Down X fwd"] = "Dolu X vpred",
  ["Down X back"] = "Dolu X vzad",
  ["Motor off"] = "Motor vyp",
  ["Hold"] = "Drzet",
  ["No pulses"] = "Bez pulzu",
  ["deg"] = "st",
  ["yes"] = "ano",
  ["NO"] = "NE",
  ["missing"] = "chybi",
  ["off"] = "vyp",
  ["none (UART2 = PC)"] = "neni (UART2 = PC)",
  ["searching"] = "hleda",
  ["lost, searching"] = "ztracena, hleda",
  ["configuring"] = "nastavuje",
  ["Place, then OK (0/6)"] = "Poloz a OK (0/6)",
  ["Hold still..."] = "Merim, klid",
  ["Done, saved. OK"] = "Hotovo, ulozeno. OK",
  ["Tilted! Align, OK"] = "Sikmo! Srovnat, OK",
  ["Moving! Rest it, OK"] = "Pohyb! Oprit, OK",
  ["OK, then move sticks"] = "OK a kniply do kraju",
  ["Sticks to all ends"] = "Kniply do kraju",
  ["Timed out, OK"] = "Cas vyprsel, OK",
  ["No link, OK"] = "Bez signalu, OK",
  ["Release sticks"] = "Pustit kniply",
  ["OK, rotate the model"] = "OK a tocit modelem",
  ["No compass, OK"] = "Kompas chybi, OK",
  ["Rotate in all axes"] = "Tocit do vsech smeru",
  ["Unclear, retry OK"] = "Nejasne, znovu OK",
  ["Restart?"] = "Restartovat?",
  ["Reset all settings?"] = "Vse na vychozi?",
  ["Reset capacity?"] = "Nulovat kapacitu?",
  ["Enter bootloader?"] = "Prejit do zavadece?",
  ["Disarm, thr low! OK"] = "DISARM, plyn dolu OK",
  ["Done"] = "Hotovo",
  ["Reset done"] = "Vynulovano",
  ["Restarting"] = "Restartuji",
  ["Module restarting"] = "Modul se restartuje",
  ["Looking for Stab..."] = "Hledam stabilizator",
  ["Model powered?"] = "Model zapnuty?",
  ["ELRS link OK?"] = "Spojeni ELRS OK?",
  ["ENTER=yes EXIT=no"] = "ENTER=ano EXIT=ne",
  ["waiting..."] = "cekam...",
}
local TRP = {
  { "^Output ", "Vystup " },
  { " THR$", " plyn" },
  { " need", " chybi" },
  { "^Axis (%S+) error, retry", "Chyba osy %1, znovu" },
  { "^Ends", "Kraje" },
  { "^Rot ", "Toc " },
  { "yes, hdg", "ano, kurz" },
  { "no fix", "bez fixu" },
  { "MPU error", "MPU chyba" },
  { "MPU not found", "MPU nenalezen" },
}
local function tr(x)
  if x == nil or x == "" then return x end
  local t = TR[x]
  if t then return t end
  for i = 1, #TRP do x = string.gsub(x, TRP[i][1], TRP[i][2]) end
  return x
end

-- ---------- helpers ----------
local function str(d, i)
  local s = ""
  while d[i] and d[i] ~= 0 do
    s = s .. string.char(d[i])
    i = i + 1
  end
  return s, i + 1
end

local function i32(d, i)
  local v = ((d[i] * 256 + d[i + 1]) * 256 + d[i + 2]) * 256 + d[i + 3]
  if v >= 2147483648 then v = v - 4294967296 end
  return v
end

local function send(c, data)
  if out == nil and crossfireTelemetryPush(c, data) then return end
  out = { c, data }                        -- buffer full: send in the next cycle
end

local function enqueue(id)
  qt = qt + 1
  q[qt] = id
end

local function reloadAll()
  q, qh, qt = {}, 1, 0
  for i = 1, fcount do enqueue(i) end
  loadId = 0
end

local function rediscover()
  devName, fcount = nil, 0
  fields = {}
  q, qh, qt = {}, 1, 0
  loadId, edit, cmd = 0, nil, nil
  folder, cur, top = 0, 1, 1
  pingT = 0
end

-- ---------- entries ----------
local function parse(id, d)
  local f = { id = id, p = d[1], t = d[2] % 128 }
  local i
  f.n, i = str(d, 3)
  f.l = tr(f.n)                            -- label shown on screen
  local t = f.t
  if t == T_U8 then
    f.v, f.mn, f.mx, f.pr, f.st = d[i], d[i + 1], d[i + 2], 0, 1
    f.u = tr(str(d, i + 4))
  elseif t == T_FLOAT then
    f.v, f.mn, f.mx = i32(d, i), i32(d, i + 4), i32(d, i + 8)
    f.pr, f.st = d[i + 16], i32(d, i + 17)
    f.u = tr(str(d, i + 21))
  elseif t == T_SEL then
    local o
    o, i = str(d, i)
    f.o = {}
    for s in string.gmatch(o .. ";", "([^;]*);") do f.o[#f.o + 1] = tr(s) end
    f.v, f.mn, f.mx, f.st = d[i], 0, #f.o - 1, 1
  elseif t == T_INFO then
    f.v = tr(str(d, i))
  elseif t == T_CMD then
    f.s, f.to = d[i], d[i + 1]
    f.info = tr(str(d, i + 2))
  end
  return f
end

local function valText(f)
  local t = f.t
  if t == T_FLOAT then
    return string.format("%." .. f.pr .. "f", f.v / 10 ^ f.pr) .. f.u
  elseif t == T_U8 then
    return f.v .. f.u
  elseif t == T_SEL then
    return f.o[f.v + 1] or "?"
  elseif t == T_INFO then
    return f.v
  end
  return ""
end

local function sendValue(f)
  local fr = { DEV, HS, f.id }
  if f.t == T_FLOAT then
    local v = f.v
    if v < 0 then v = v + 4294967296 end
    fr[4] = math.floor(v / 16777216) % 256
    fr[5] = math.floor(v / 65536) % 256
    fr[6] = math.floor(v / 256) % 256
    fr[7] = math.floor(v) % 256
  else
    fr[4] = f.v
  end
  send(0x2D, fr)
end

-- live: all numbers; of the selections only Reverse and Dir (the others, e.g.
-- mounting, channels or frequency, only after ENTER)
local function live(f)
  if f.t == T_FLOAT or f.t == T_U8 then return true end
  return f.t == T_SEL and (f.n == "Reverse" or string.sub(f.n, 1, 4) == "Dir ")
end

-- ---------- commands (state: 0 ready, 1 start, 2 progress, 3 confirm needed, 4 confirmed, 5 cancel, 6 poll) ----------
local function cmdFrame(f, st)
  send(0x2D, { DEV, HS, f.id, st })
end

-- polling interval from the module (timeout byte in 10 ms = getTime ticks), 0.2-2 s
local function pollIv(f)
  local t = f.to or 100
  if t < 20 then t = 20 end
  if t > 200 then t = 200 end
  return t
end

local function cmdUpdate(f, now)
  if f.s == 3 then
    cmd.st = 3
  elseif f.s == 2 then
    cmd.st, cmd.t, cmd.polls = 2, now + pollIv(f), 0
  elseif f.s == 0 and cmd.conf then
    msg, msgT = (f.info ~= "" and f.info or tr("Done")), now + 150
    cmd = nil
    reloadAll()                            -- values may have changed
  end
end

-- ---------- receive ----------
local function receive(now)
  for _ = 1, 10 do
    local c, d = crossfireTelemetryPop()
    if c == nil then return end
    if c == 0x29 and d[2] == DEV then
      local n, i = str(d, 3)
      if devName == nil then
        devName, fcount = n, d[i + 12] or 0
        reloadAll()
      end
    elseif c == 0x2B and d[2] == DEV then
      local id, rem = d[3], d[4]
      if cmd and id == cmd.f.id and rem == 0 then
        local data = {}
        for k = 5, #d do data[#data + 1] = d[k] end
        local f = parse(id, data)
        fields[id] = f
        cmd.f = f
        cmdUpdate(f, now)
      elseif id == loadId then
        loadBuf = loadBuf or {}
        for k = 5, #d do loadBuf[#loadBuf + 1] = d[k] end
        if rem > 0 then
          loadChunk, loadT, loadTries = loadChunk + 1, 0, 0
        else
          if not (edit and edit.f.id == id) then fields[id] = parse(id, loadBuf) end
          loadId, loadBuf = 0, nil
        end
      end
    end
  end
end

-- ---------- send ----------
local function pump(now)
  if out then
    if crossfireTelemetryPush(out[1], out[2]) then out = nil else return end
  end
  if devName == nil then
    if now >= pingT then
      send(0x28, { 0x00, HS })
      pingT = now + 100
    end
    return
  end
  if cmd then
    if cmd.st == 1 and now >= cmd.t then
      cmdFrame(cmd.f, 1); cmd.t = now + 100
    elseif (cmd.st == 2 or cmd.st == 4) and now >= cmd.t then
      cmd.polls = (cmd.polls or 0) + 1
      if cmd.polls > 5 then                -- module silent (restart / bootloader)
        msg, msgT = tr("Module restarting"), now + 200
        rediscover()
        return
      end
      cmdFrame(cmd.f, 6); cmd.t = now + pollIv(cmd.f)
    end
    return
  end
  if loadId == 0 and qh <= qt then
    loadId, loadChunk, loadBuf, loadT, loadTries = q[qh], 0, nil, 0, 0
    qh = qh + 1
  end
  if loadId ~= 0 and now >= loadT then
    loadTries = loadTries + 1
    if loadTries > 5 then                  -- entry did not arrive, skip it
      loadId = 0
      return
    end
    send(0x2C, { DEV, HS, loadId, loadChunk })
    loadT = now + 100
  end
end

-- ---------- UI ----------
local function visible()
  local l = {}
  for i = 1, fcount do
    local f = fields[i]
    if f and f.p == folder then l[#l + 1] = f end
  end
  return l
end

local function draw(now, list)
  lcd.clear()
  local title = devName or "CRSF-PWM Stab"
  if folder ~= 0 and fields[folder] then title = fields[folder].l end
  lcd.drawFilledRectangle(0, 0, LCD_W, LINE)
  lcd.drawText(1, 0, title, INVERS)
  if devName and (loadId ~= 0 or qh <= qt) then
    lcd.drawText(LCD_W - 1, 0, (qh - 1) .. "/" .. fcount, INVERS + RIGHT)
  end

  if devName == nil then
    lcd.drawText(2, 20, tr("Looking for Stab..."))
    lcd.drawText(2, 32, tr("Model powered?"), SMLSIZE)
    lcd.drawText(2, 42, tr("ELRS link OK?"), SMLSIZE)
  else
    for r = 1, ROWS do
      local f = list[top + r - 1]
      if not f then break end
      local y = r * LINE                   -- the last row ends at LCD_H - 1
      local sel = (top + r - 1 == cur)
      local nf = sel and INVERS or 0
      if f.t == T_FOLDER then
        lcd.drawText(1, y, "> " .. f.l, nf)
      elseif f.t == T_CMD then
        lcd.drawText(1, y, "[" .. f.l .. "]", nf)
      else
        lcd.drawText(1, y, f.l, nf)
        local vf = RIGHT
        if edit and edit.f == f then vf = vf + INVERS + BLINK end
        lcd.drawText(LCD_W - 1, y, valText(f), vf)
      end
    end
  end

  local box = nil
  if cmd and cmd.st == 3 then
    box = { cmd.f.info ~= "" and cmd.f.info or cmd.f.l, tr("ENTER=yes EXIT=no") }
  elseif cmd then
    box = { cmd.f.info ~= "" and cmd.f.info or cmd.f.l, tr("waiting...") }
  elseif msg and now < msgT then
    box = { msg, "" }
  end
  if box then
    lcd.drawFilledRectangle(2, 18, LCD_W - 4, 28, ERASE)
    lcd.drawRectangle(2, 18, LCD_W - 4, 28)
    lcd.drawText(5, 22, box[1], SMLSIZE)  -- module texts up to 20 characters
    lcd.drawText(5, 34, box[2], SMLSIZE)
  end
end

local function step(f, dir)
  local v = f.v + dir * (f.st or 1)
  if v < f.mn then v = f.mn end
  if v > f.mx then v = f.mx end
  f.v = v
end

local function init()
  ROWS = math.floor((LCD_H - LINE) / LINE)
  rediscover()
end

local function run(event)
  local now = getTime()
  receive(now)
  pump(now)
  local list = visible()
  if cur > #list then cur = math.max(1, #list) end

  if cmd then
    if cmd.st == 3 then
      if event == EVT_VIRTUAL_ENTER then
        cmdFrame(cmd.f, 4); cmd.st, cmd.t, cmd.polls, cmd.conf = 4, now + pollIv(cmd.f), 0, true
      elseif event == EVT_VIRTUAL_EXIT then
        cmdFrame(cmd.f, 5); cmd = nil
      end
    elseif event == EVT_VIRTUAL_EXIT then
      cmdFrame(cmd.f, 5); cmd = nil
    end
  elseif edit then
    local f = edit.f
    local lv = live(f)
    if event == EVT_VIRTUAL_NEXT or event == EVT_VIRTUAL_NEXT_REPT then
      step(f, 1)
      if lv then sendValue(f) end          -- live: the servo moves at once
    elseif event == EVT_VIRTUAL_PREV or event == EVT_VIRTUAL_PREV_REPT then
      step(f, -1)
      if lv then sendValue(f) end
    elseif event == EVT_VIRTUAL_ENTER then
      sendValue(f)                         -- live too: make sure the last value arrives
      edit = nil
      enqueue(f.id)                        -- verify the stored value
    elseif event == EVT_VIRTUAL_EXIT then
      f.v = edit.orig
      if lv then sendValue(f) end          -- restore the original value in the module too
      edit = nil
      enqueue(f.id)
    end
  else
    if event == EVT_VIRTUAL_NEXT or event == EVT_VIRTUAL_NEXT_REPT then
      if cur < #list then cur = cur + 1 end
    elseif event == EVT_VIRTUAL_PREV or event == EVT_VIRTUAL_PREV_REPT then
      if cur > 1 then cur = cur - 1 end
    elseif event == EVT_VIRTUAL_ENTER then
      local f = list[cur]
      if f then
        if f.t == T_FOLDER then
          folder, cur, top = f.id, 1, 1
        elseif f.t == T_U8 or f.t == T_FLOAT or f.t == T_SEL then
          if f.mx > f.mn then edit = { f = f, orig = f.v } end
        elseif f.t == T_INFO then
          enqueue(f.id)                    -- refresh (e.g. voltage)
        elseif f.t == T_CMD then
          cmd = { f = f, st = 1, t = now + 100, polls = 0 }
          cmdFrame(f, 1)
        end
      end
    elseif event == EVT_VIRTUAL_EXIT then
      if folder ~= 0 then
        local back = folder
        folder = (fields[folder] and fields[folder].p) or 0
        list = visible()
        cur, top = 1, 1
        for k = 1, #list do if list[k].id == back then cur = k end end
      else
        return 1                           -- quit the script
      end
    end
  end

  list = visible()
  if cur > #list then cur = math.max(1, #list) end
  if cur < top then top = cur end
  if cur > top + ROWS - 1 then top = cur - ROWS + 1 end
  draw(now, list)
  return 0
end

return { init = init, run = run }
