-- TNS|Stab nahrani FW|TNE
-- SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
-- msfw.lua (Czech UI) - firmware update of the CRSF-PWM Stabilizer over ELRS (Tools script,
-- B&W 128x64 radios such as the RadioMaster Pocket, EdgeTX 2.12, Lua 5.3).
-- A .bin file from /FIRMWARE on the SD card -> module with the FCBL v2 bootloader.
-- CRSF 0x32 frames (Command, ID 0xA5); EdgeTX appends the 0xBA CRC itself
-- (api_general.cpp, crossfireTelemetryPush). The module replies 0x32 EA<-C8.
--   0x10 PING  -> 0x90 state (0 application: FW version, FCBL version; 1 bootloader)
--   0x03 enter the radio bootloader -> 0x83 (0 ok, 1 ARM/throttle, 2 FCBL v1)
--   0x11 START size crc -> 0x91 st next;  0x12 DATA offset data -> 0x92 st next
--   0x13 END -> 0x93 st (0 ok -> starts the new firmware)
-- Numbers big endian. Data in 48 B pieces, window of 4 pieces, rewind on loss.

local DIR = "/FIRMWARE"
local CHUNK = 48
local WIN = 4 * CHUNK
local APP_MAX = 51200

local files, sel = {}, 1
local st = "list"           -- list, prep, confirm, ping, enter, waitbl, start, data, done_wait, done, err
local msg, msg2 = "", ""
local fname, f
local size, raw, crc, pos = 0, 0, 0, 0
local acked, sent, t_act, t_prog, t_rew, rew_off, t0 = 0, 0, 0, 0, 0, -1, 0
local blver, appver = 0, ""
local pkt = {}

local function u32(t, v)
  t[#t + 1] = (v >> 24) & 0xFF; t[#t + 1] = (v >> 16) & 0xFF
  t[#t + 1] = (v >> 8) & 0xFF;  t[#t + 1] = v & 0xFF
end
local function g32(d, i) return (d[i] << 24) | (d[i + 1] << 16) | (d[i + 2] << 8) | d[i + 3] end

local function send(sub, extra)
  for k = #pkt, 1, -1 do pkt[k] = nil end
  pkt[1] = 0xC8; pkt[2] = 0xEA; pkt[3] = 0xA5; pkt[4] = sub
  if extra then extra(pkt) end
  return crossfireTelemetryPush(0x32, pkt)
end

local function fail(a, b) st = "err"; msg = a; msg2 = b or ""; if f then io.close(f); f = nil end end

local function scan()
  files = {}
  for n in dir(DIR) do
    local l = string.lower(n)
    if string.sub(l, 1, 5) == "mstab" and string.sub(l, -4) == ".bin" then files[#files + 1] = n end
  end
  sel = 1
end

-- ---- preparation: size, header check, CRC32 (256 B per cycle) ----
local function prep_start()
  f = io.open(DIR .. "/" .. fname, "r")
  if not f then return fail("Nelze otevrit", fname) end
  local h = io.read(f, 8)
  if not h or #h < 8 then return fail("Soubor je kratky") end
  local sp = string.byte(h, 1) | (string.byte(h, 2) << 8) | (string.byte(h, 3) << 16) | (string.byte(h, 4) << 24)
  local pc = string.byte(h, 5) | (string.byte(h, 6) << 8) | (string.byte(h, 7) << 16) | (string.byte(h, 8) << 24)
  sp = sp & 0xFFFFFFFF; pc = pc & 0xFFFFFFFF
  if sp < 0x20000000 or sp > 0x20002000 or pc <= 0x08003000 or pc >= 0x0800F800 or (pc & 1) == 0 then
    return fail("Neni FW stabilizatoru", "(spatna hlavicka)")
  end
  io.seek(f, 0)
  crc, raw, st = 0xFFFFFFFF, 0, "prep"
end

local function crc_bytes(s, n)
  local c = crc
  for i = 1, n do
    c = c ~ (s and string.byte(s, i) or 0xFF)
    for _ = 1, 8 do
      if (c & 1) ~= 0 then c = (c >> 1) ~ 0xEDB88320 else c = c >> 1 end
    end
  end
  crc = c
end

local function prep_step()
  local s = io.read(f, 256)
  if s and #s > 0 then
    crc_bytes(s, #s); raw = raw + #s
    if raw > APP_MAX then return fail("FW je moc velky") end
    return
  end
  size = (raw + 7) // 8 * 8
  crc_bytes(nil, size - raw)                   -- pad with 0xFF to a multiple of 8
  crc = (crc ~ 0xFFFFFFFF) & 0xFFFFFFFF
  st = "confirm"
end

-- ---- module replies ----
local function rx(now)
  while true do
    local cmd, d = crossfireTelemetryPop()
    if not cmd then return end
    if cmd == 0x32 and d and #d >= 5 and d[1] == 0xEA and d[3] == 0xA5 then
      local sub = d[4]
      if sub == 0x90 then
        if d[5] == 0 then                       -- application running
          appver = d[6] .. "." .. d[7] .. "." .. d[8]
          blver = d[9] or 0
          if st == "ping" then
            if blver < 2 then fail("Zavadec FCBL v1", "nahrat v2 ST-Linkem")
            else st = "enter"; t_act = 0 end
          elseif st == "done_wait" then st = "done"
          end
        elseif d[5] == 1 then                   -- bootloader running
          blver = d[6]
          if st == "ping" or st == "waitbl" or st == "enter" then st = "start"; t_act = 0 end
        end
      elseif sub == 0x83 and st == "enter" then
        if d[5] == 0 then st = "waitbl"; t_act = now; t0 = now
        elseif d[5] == 1 then fail("Odmitnuto:", "vypni ARM, plyn dolu")
        else fail("Zavadec FCBL v1", "nahrat v2 ST-Linkem") end
      elseif sub == 0x91 and st == "start" then
        if d[5] == 0 then st = "data"; acked, sent, rew_off = 0, 0, -1; t_prog = now; t0 = now
        else fail("Start: chyba " .. d[5]) end
      elseif sub == 0x92 and st == "data" then
        local nx = g32(d, 6)
        if d[5] == 0 or d[5] == 5 then
          if nx > acked then acked = nx; t_prog = now end
          if d[5] == 5 and (nx ~= rew_off or now - t_rew > 150) then
            sent = nx; rew_off = nx; t_rew = now           -- lost piece: resend from nx
          end
        else fail("Zapis: chyba " .. d[5]) end
      elseif sub == 0x93 and st == "end" then
        if d[5] == 0 then st = "done_wait"; t_act = now; t0 = now; if f then io.close(f); f = nil end
        else fail(d[5] == 4 and "Kontrolni soucet" or ("Konec: chyba " .. d[5]), "zkus znovu") end
      end
    end
  end
end

-- ---- sending ----
local function tx(now)
  if st == "ping" or st == "waitbl" or st == "done_wait" then
    if now - t_act > 50 then t_act = now; send(0x10) end
    if st == "waitbl" and now - t0 > 2000 then fail("Zavadec neodpovida") end
    if st == "done_wait" and now - t0 > 1500 then st = "done"; appver = "?" end
  elseif st == "enter" then
    if now - t_act > 100 then t_act = now; send(0x03) end
  elseif st == "start" then
    if now - t_act > 300 then
      t_act = now
      send(0x11, function(p) u32(p, size); u32(p, crc) end)
    end
  elseif st == "data" then
    if acked >= size then st = "end"; t_act = 0; t0 = now; return end
    if now - t_prog > 300 then sent = acked; t_prog = now; rew_off = acked; t_rew = now end   -- no progress for 3 s
    if sent < size and sent - acked < WIN and crossfireTelemetryPush() then
      io.seek(f, sent)
      local s = io.read(f, CHUNK) or ""
      local n = #s
      local pn = math.min(CHUNK, size - sent)
      send(0x12, function(p)
        u32(p, sent)
        for i = 1, pn do p[#p + 1] = i <= n and string.byte(s, i) or 0xFF end
      end)
      sent = sent + pn
    end
  elseif st == "end" then
    if now - t_act > 300 then t_act = now; send(0x13) end
    if now - t0 > 3000 then st = "done_wait"; t_act = 0; t0 = now end   -- reply lost? ask the application
  end
end

-- ---- screen ----
local NAMES = { prep = "Priprava...", confirm = "", ping = "Hledam modul...", enter = "Prepinam do zavadece",
                waitbl = "Cekam na zavadec", start = "Mazu pamet...", data = "Nahravam", ["end"] = "Kontrola...",
                done_wait = "Spoustim FW..." }

local function draw(now)
  lcd.clear()
  lcd.drawFilledRectangle(0, 0, LCD_W, 9)
  lcd.drawText(2, 1, "Stabilizator - nahrani FW", SMLSIZE + INVERS)
  if st == "list" then
    if #files == 0 then
      lcd.drawText(2, 14, "Zadny .bin v " .. DIR, SMLSIZE)
      lcd.drawText(2, 24, "Nakopiruj mstab-x.y.z.bin", SMLSIZE)
      return
    end
    local top = math.max(1, math.min(sel - 2, #files - 4))
    for i = top, math.min(#files, top + 4) do
      local y = 12 + (i - top) * 9
      lcd.drawText(2, y, files[i], SMLSIZE + (i == sel and INVERS or 0))
    end
    lcd.drawText(2, 57, "ENTER vybrat  EXIT konec", SMLSIZE)
    return
  end
  lcd.drawText(2, 12, fname or "", SMLSIZE)
  if st == "confirm" then
    lcd.drawText(2, 21, string.format("%.1f kB  CRC %08X", size / 1024, crc), SMLSIZE)
    lcd.drawText(2, 30, "Model na zemi, ARM vyp,", SMLSIZE)
    lcd.drawText(2, 38, "plyn dolu. Motor bude vyp.", SMLSIZE)
    lcd.drawText(2, 50, "ENTER nahrat  EXIT zpet", SMLSIZE + INVERS)
  elseif st == "err" then
    lcd.drawText(2, 24, msg, 0)
    lcd.drawText(2, 34, msg2, SMLSIZE)
    lcd.drawText(2, 50, "EXIT zpet", SMLSIZE)
  elseif st == "done" then
    lcd.drawText(2, 24, "Hotovo", MIDSIZE)
    lcd.drawText(2, 40, "Bezi FW " .. appver, SMLSIZE)
    lcd.drawText(2, 50, "EXIT zpet", SMLSIZE)
  else
    lcd.drawText(2, 22, NAMES[st] or st, 0)
    local p = size > 0 and acked * 100 // size or 0
    if st == "prep" then p = math.min(100, raw * 100 // APP_MAX) end
    lcd.drawRectangle(2, 33, LCD_W - 4, 8)
    lcd.drawFilledRectangle(3, 34, (LCD_W - 6) * p // 100, 6)
    if st == "data" then
      local s = (now - t0) // 100
      local bps = s > 0 and acked // s or 0
      lcd.drawText(2, 44, string.format("%d %%  %.1f/%.1f kB  %d B/s", p, acked / 1024, size / 1024, bps), SMLSIZE)
      lcd.drawText(2, 53, string.format("%d:%02d  EXIT = prerusit", s // 60, s % 60), SMLSIZE)
    elseif appver ~= "" then
      lcd.drawText(2, 44, "FW v modulu " .. appver, SMLSIZE)
    end
  end
end

local function init()
  scan()
end

local function run(event)
  local now = getTime()
  if event == EVT_VIRTUAL_EXIT then
    if st == "list" then return 1 end
    if f then io.close(f); f = nil end
    st = "list"
    return 0
  end
  if st == "list" then
    if event == EVT_VIRTUAL_NEXT and sel < #files then sel = sel + 1 end
    if event == EVT_VIRTUAL_PREV and sel > 1 then sel = sel - 1 end
    if event == EVT_VIRTUAL_ENTER and #files > 0 then fname = files[sel]; prep_start() end
  elseif st == "prep" then
    prep_step()
  elseif st == "confirm" then
    if event == EVT_VIRTUAL_ENTER then st = "ping"; t_act = 0; t0 = now; appver = ""; acked = 0 end
  elseif st ~= "err" and st ~= "done" then
    rx(now)
    tx(now)
    if st == "ping" and now - t0 > 1000 then fail("Modul neodpovida", "spojeni? FW 1.0+?") end
  end
  draw(now)
  return 0
end

return { init = init, run = run }
