--High beam assistant. Armed whenever the headlights are switched on. While armed it puts the high
--beams on at night from ON_SPEED and dips them for traffic ahead or below OFF_SPEED.
--Traffic is a moving vehicle in sight: oncoming up to RANGE, same way up to RANGE_AHEAD, inside a
--CONE_DEG cone.
--Switching the lights by hand turns it off until the headlights are switched off and on. A flash
--is not a takeover: the lights must differ from what the assistant set for OVERRIDE_TIME, which
--also covers the delay before a light change shows in the vehicle's electrics.
--Exports electrics.values.highBeamAssist, 1 while active.

local M = {}

local ON_SPEED      = 50 / 3.6 --m/s
local OFF_SPEED     = 30 / 3.6 --m/s
local OVERRIDE_TIME = 1.5      --s
local RANGE         = 400      --m, oncoming vehicles
local RANGE_AHEAD   = 200      --m, vehicles driving the same way
local CONE_DEG      = 12       --half angle of the camera view
local MIN_LATERAL   = 6        --m, always looked at this far left/right (curves, close vehicles)
local MAX_DZ        = 20       --m, ignore vehicles far above or below (bridges)
local MIN_SPEED     = 1.5      --m/s, parked vehicles have no lights on
local HOLD          = 2.0      --s the high beams stay dipped after the last vehicle is gone
local RESEND        = 0.5      --s, electrics are sent again even without a change

local cone_tan = math.tan(math.rad(CONE_DEG))

local armed = true
local set_state = nil --lights_state the assistant set last, nil = none yet
local fast = false    --above the speed threshold (with hysteresis)
local override = 0    --s the lights have differed from what the assistant set
local hold_traffic = 0

local sent = nil
local sent_veh_id = nil
local resend_timer = 0

local function isNight()
  local ok, state = pcall(function() return core_environment and core_environment.getLightState() end)
  return ok and state and state.isNight or false
end

local function trafficAhead(veh)
  local pos = veh:getPosition()
  local dir = veh:getDirectionVector()
  local fx, fy = dir.x, dir.y
  local len = math.sqrt(fx * fx + fy * fy)
  if len < 1e-3 then return false end
  fx, fy = fx / len, fy / len
  local my_id = veh:getID()
  local eye = vec3(pos.x, pos.y, pos.z + 1)

  for _, other in ipairs(getAllVehicles()) do
    if other:getID() ~= my_id then
      local op = other:getPosition()
      local dx, dy, dz = op.x - pos.x, op.y - pos.y, op.z - pos.z
      local lon = dx * fx + dy * fy
      local lat = math.abs(dx * fy - dy * fx)
      if lon > 2 and lon < RANGE and math.abs(dz) < MAX_DZ
      and lat < math.max(MIN_LATERAL, lon * cone_tan) then
        local ov = other:getVelocity()
        if ov:length() >= MIN_SPEED then
          local same_way = (ov.x * fx + ov.y * fy) > 0
          if not same_way or lon < RANGE_AHEAD then
            local target = vec3(op.x, op.y, op.z + 1)
            local ray = target - eye
            local dist = ray:length()
            if castRayStatic(eye, ray * (1 / dist), dist) >= dist - 1 then
              return true
            end
          end
        end
      end
    end
  end
  return false
end

local function sendActive(dt, veh, active)
  local value = active and 1 or 0
  resend_timer = resend_timer - dt
  if value ~= sent or veh:getID() ~= sent_veh_id or resend_timer <= 0 then
    veh:queueLuaCommand("electrics.values.highBeamAssist = " .. value)
    sent, sent_veh_id, resend_timer = value, veh:getID(), RESEND
  end
end

--Returns whether the assistant is active
local function control(dt, veh)
  local light_state = electrics_values_angelo234["lights_state"] or 0
  if light_state == 0 then
    --Headlights off: armed for the next time they go on
    armed, set_state, override = true, nil, 0
    return false
  end

  if set_state ~= nil and light_state ~= set_state then
    override = override + dt
    if override >= OVERRIDE_TIME then
      --The driver took over
      armed, set_state, override = false, nil, 0
      return false
    end
    --A flash maybe: leave the lights alone, keep the "A"
    return armed
  end
  override = 0
  if not armed then return false end

  local speed = electrics_values_angelo234["wheelspeed"] or 0
  if speed >= ON_SPEED then fast = true elseif speed < OFF_SPEED then fast = false end

  local night = isNight()
  if night and trafficAhead(veh) then hold_traffic = HOLD end
  local want = (night and fast and hold_traffic <= 0) and 2 or 1
  if light_state ~= want then
    veh:queueLuaCommand("electrics.setLightsState(" .. want .. ")")
  end
  set_state = want
  return true
end

local function update(dt, veh)
  hold_traffic = math.max(0, hold_traffic - dt)
  sendActive(dt, veh, control(dt, veh))
end

--Called when the system is switched on or off with the key
local function onToggled(on, veh)
  armed, set_state, override, hold_traffic = true, nil, 0, 0
  if not on and veh then
    veh:queueLuaCommand("electrics.values.highBeamAssist = 0")
  end
  sent, sent_veh_id = nil, nil
end

M.update = update
M.onToggled = onToggled

return M
