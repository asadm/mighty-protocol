-- Bidirectional FC link. Mounting calibration is saved by /calib-airframe.
-- UART remains owned by this script. Change the profile for PX4/Betaflight.
-- Board button: short press (< 1.2 s) toggles VIO; long press (>= 1.2 s) toggles SD recording.
local fc = MAVLink.new { profile = "ardupilot", mount = "saved",
                        system_id = 1, component_id = 197 }
local next_pose, last_request = 0, -1000
local last_start_check, retry_after = -1000, 0
local start_request, startup_done = nil, false
local button_request, long_press_handled = nil, false
local error_flash_until = 0
local interval = math.floor(1000 / fc:profile().rate_hz)
local function update_startup(now)
  if start_request then
    local ok, result = Mighty.command_result(start_request)
    if ok ~= nil then
      start_request = nil
      startup_done = ok
      retry_after = now + 5000
      if not ok then print("VIO startup: " .. (result.error or result.message or "failed")) end
    end
    -- Never retry an unresolved command: it may still start VIO.
    return
  end
  if startup_done or now - last_start_check < 1000 then return end
  last_start_check = now
  local state = Mighty.app_state()
  if not state.valid then return end
  if state.vio_state ~= "off" then
    startup_done = true -- Adopt existing VIO without resetting its local frame.
  elseif now >= retry_after and not state.recording and fc:mount_ready() then
    start_request = Mighty.command_async("start_vio")
    retry_after = now + 5000
  end
end
-- Nonblocking board button: short press toggles VIO, long press (>= 1.2 s) toggles recording.
local function update_button(now)
  if button_request then
    local ok = Mighty.command_result(button_request)
    if ok ~= nil then
      button_request = nil
      if not ok then error_flash_until = now + 480 end
    end
    return
  end
  if Button.held(1200) then
    long_press_handled = true
    local cmd = Mighty.recording() and "stop_recording" or "start_recording"
    local req = Mighty.command_async(cmd)
    if req then button_request = req else error_flash_until = now + 480 end
    return
  end
  if not Button.released() then return end
  if long_press_handled then
    long_press_handled = false
    return
  end
  if Button.held_ms() < 1200 then
    local cmd = Mighty.preview_mode() and "start_vio" or "stop_vio"
    local req = Mighty.command_async(cmd)
    if req then
      button_request = req
      if cmd == "stop_vio" then startup_done = true end
    else
      error_flash_until = now + 480
    end
  end
end
-- Nonblocking status indication; these patterns describe Mighty, not FC readiness.
local led_patterns = {
  idle         = { {true, 100}, {false, 900} },
  recording    = { {true, 120}, {false, 120}, {true, 120}, {false, 120}, {true, 120}, {false, 400} },
  starting     = { {true, 100}, {false, 100} },
  starting_rec = { {true, 100}, {false, 100}, {true, 100}, {false, 100}, {true, 100}, {false, 400} },
  tracking     = { {true, 1000} },
  tracking_rec = { {true, 1200}, {false, 100}, {true, 100}, {false, 100} },
  degraded     = { {true, 50}, {false, 150}, {true, 50}, {false, 750} },
  degraded_rec = { {true, 50}, {false, 150}, {true, 50}, {false, 150}, {true, 250}, {false, 450} },
  lost         = { {true, 200}, {false, 200} },
  error_flash  = { {true, 60}, {false, 60} },
}
local led_states = { off = "idle", tracking = "tracking", degraded = "degraded",
                     low_light = "degraded", lost = "lost", recovering = "starting" }
local led_mode, led_step, led_since = nil, 1, 0
local last_led_poll = -1000
local function update_led(now)
  -- LED patterns need at most 50 Hz; UART and odometry keep their own cadence.
  if now - last_led_poll < 20 then return end
  last_led_poll = now
  local mode = "starting"
  if now < error_flash_until then
    mode = "error_flash"
  else
    local state = Mighty.app_state()
    if state.valid then
      local rec = state.recording
      if state.preview_mode then
        mode = rec and "recording" or "idle"
      elseif state.initializing then
        mode = rec and "starting_rec" or "starting"
      else
        local base = led_states[state.vio_state] or "starting"
        if base == "lost" then mode = "lost"
        elseif rec and base == "tracking" then mode = "tracking_rec"
        elseif rec and base == "degraded" then mode = "degraded_rec"
        elseif rec then mode = "starting_rec"
        else mode = base end
      end
    end
  end
  if mode ~= led_mode then
    led_mode, led_step, led_since = mode, 1, now
    LED.write(led_patterns[mode][1][1])
  elseif now - led_since >= led_patterns[mode][led_step][2] then
    led_step = led_step % #led_patterns[mode] + 1
    led_since = now
    LED.write(led_patterns[mode][led_step][1])
  end
end
function setup()
  Mighty.set_loop_interval(math.min(20, interval))
  LED.begin()
  Button.begin()
  LED.off()
  Serial.begin(230400)
  Mighty.configure_odometry { rate_hz = fc:profile().rate_hz }
  -- Start once when ready, even while disarmed. Never stop on FC link/arm changes.
end
function loop()
  local available = math.min(Serial.available(), 256)
  if available > 0 then fc:ingest(Serial.readBytes(available)) end
  local now = millis()
  if now - last_request >= 1000 then
    last_request = now
    Serial.tryWriteRaw(fc:request_telemetry())
  end
  update_button(now)
  update_led(now)
  update_startup(now) -- Asynchronous: UART reception continues during startup.
  if now >= next_pose then
    local packet = fc:odometry()
    if packet then
      Serial.tryWriteRaw(packet)
      -- Keep phase through small callback delays. A duplicate/temporarily
      -- unavailable sample does not consume a whole publication interval.
      -- Skip missed slots; never burst or retry an encoded stale packet.
      next_pose = next_pose + (math.floor((now - next_pose) / interval) + 1) * interval
    end
  end
end
