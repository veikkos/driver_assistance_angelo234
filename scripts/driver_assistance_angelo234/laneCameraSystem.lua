--Lane camera: finds the painted lane lines next to the car.
--Painted lines are DecalRoads whose material has "line" in its name. Their middle edge polylines go
--in a grid, and the car's lateral axis is crossed with the nearby segments. A line LAT_MIN-LAT_MAX
--metres to a side counts as seen there. The AI road graph does not work for this: it has centre
--lines on unmarked roads (Italy).
--A side shows after its line has been seen for ON_DELAY and goes off OFF_DELAY after it is lost,
--from MIN_SPEED (off below OFF_SPEED).
--Bridges and tunnels have the lines in their mesh texture, not as decals: on a structure or under a
--roof the last state is kept.
--Exports electrics.values.laneCamera, 1 while the system is on, and laneLineLeft and laneLineRight,
--1 when a line is seen on that side.

local M = {}

local CELL      = 16    --m, grid cell size
local LAT_MIN   = 0.3   --m, closer than this the line is under the car
local LAT_MAX   = 3.0   --m, farther than this the line belongs to another lane
local MAX_DZ    = 3     --m, ignore lines on bridges above or roads below
local MIN_ALIGN = 0.7   --cos of the angle between car and line (0.7 = 45 degrees)
local HOLD      = 0.4   --s a side stays seen, bridges gaps between dashes and decals
local ON_DELAY  = 1.0   --s a line must be seen before its side shows
local OFF_DELAY = 1.0   --s a line must be lost before its side goes off
local MIN_SPEED = 70    --km/h, the system turns on from this speed (F01/F02: about 70)
local OFF_SPEED = 65    --km/h, and turns off below this one
local STRUCTURE_HEIGHT = 2.5 --m above the terrain: on a bridge
local ROOF_DISTANCE    = 20  --m, a static object above the car closer than this: in a tunnel
local RESEND    = 0.5   --s, electrics are sent again even without a change

--Line decals that are not lane lines
local SKIP = { "park", "chaulk", "chalk", "tram", "zebra", "triangle", "stop", "cross", "arrow", "yellowblack" }

local grid = nil
local hold_left, hold_right = 0, 0
local last_left, last_right = false, false
local sides = nil
local system_on = false
local sent, sent_veh_id = nil, nil
local resend_timer = 0

local function isLaneLine(material)
  material = string.lower(tostring(material or ""))
  if not material:find("line", 1, true) then return false end
  for _, word in ipairs(SKIP) do
    if material:find(word, 1, true) then return false end
  end
  return true
end

local function cellKey(cx, cy)
  return (cx + 20000) * 40000 + (cy + 20000)
end

local function addSegment(ax, ay, az, bx, by, bz)
  local seg = { ax, ay, az, bx, by, bz }
  for cx = math.floor(math.min(ax, bx) / CELL), math.floor(math.max(ax, bx) / CELL) do
    for cy = math.floor(math.min(ay, by) / CELL), math.floor(math.max(ay, by) / CELL) do
      local key = cellKey(cx, cy)
      local cell = grid[key]
      if not cell then cell = {}; grid[key] = cell end
      cell[#cell + 1] = seg
    end
  end
end

local function materialOf(road)
  local ok, material = pcall(function() return road:getField("material", 0) end)
  if ok and material and material ~= "" then return material end
  ok, material = pcall(function() return road.material end)
  return ok and material or ""
end

local function build()
  grid = {}
  local lines = 0
  for _, name in ipairs(scenetree.findClassObjects("DecalRoad") or {}) do
    local road = scenetree.findObject(name)
    if road and isLaneLine(materialOf(road)) then
      local px, py, pz
      for i = 0, road:getEdgeCount() - 1 do
        local p = road:getMiddleEdgePosition(i)
        if px then addSegment(px, py, pz, p.x, p.y, p.z) end
        px, py, pz = p.x, p.y, p.z
      end
      lines = lines + 1
    end
  end
  log("I", "laneCameraSystem", "painted lane lines found: " .. lines)
end

local function detect(veh)
  local pos = veh:getPosition()
  local dir = veh:getDirectionVector()
  local fx, fy = dir.x, dir.y
  local len = math.sqrt(fx * fx + fy * fy)
  if len < 1e-3 then return false, false end
  fx, fy = fx / len, fy / len
  local rx, ry = fy, -fx --right of the car
  local px, py, pz = pos.x, pos.y, pos.z

  local left, right = false, false
  local cx, cy = math.floor(px / CELL), math.floor(py / CELL)
  for dx = -1, 1 do
    for dy = -1, 1 do
      local cell = grid[cellKey(cx + dx, cy + dy)]
      if cell then
        for _, s in ipairs(cell) do
          --Where the segment crosses the lateral axis of the car (longitudinal 0)
          local la = (s[1] - px) * fx + (s[2] - py) * fy
          local lb = (s[4] - px) * fx + (s[5] - py) * fy
          if (la <= 0) ~= (lb <= 0) then
            local sx, sy = s[4] - s[1], s[5] - s[2]
            local slen = math.sqrt(sx * sx + sy * sy)
            if slen > 1e-3 and math.abs(la - lb) / slen >= MIN_ALIGN then
              local t = la / (la - lb)
              local x, y = s[1] + sx * t, s[2] + sy * t
              local z = s[3] + (s[6] - s[3]) * t
              if math.abs(z - pz) < MAX_DZ then
                local lat = (x - px) * rx + (y - py) * ry
                if lat <= -LAT_MIN and lat >= -LAT_MAX then
                  left = true
                elseif lat >= LAT_MIN and lat <= LAT_MAX then
                  right = true
                end
              end
            end
          end
        end
      end
    end
  end
  return left, right
end

--On a bridge or in a tunnel, where the lines are in the mesh texture
local up = vec3(0, 0, 1)
local function onStructure(pos)
  local height = core_terrain and core_terrain.getTerrainHeight(pos)
  if height and pos.z - height > STRUCTURE_HEIGHT then return true end
  local from = vec3(pos.x, pos.y, pos.z + 1.5)
  return castRayStatic(from, up, ROOF_DISTANCE) < ROOF_DISTANCE
end

--Delays a side like the camera: on after ON_DELAY seen, off after OFF_DELAY lost
local function delay(side, seen, dt)
  if seen == side.shown then
    side.t = 0
  else
    side.t = side.t + dt
    if side.t >= (seen and ON_DELAY or OFF_DELAY) then side.shown, side.t = seen, 0 end
  end
  return side.shown
end

local function clearState()
  hold_left, hold_right = 0, 0
  last_left, last_right = false, false
  sides = { { shown = false, t = 0 }, { shown = false, t = 0 } } --left, right
  system_on = false
  sent, sent_veh_id = nil, nil
end

local function reset()
  grid = nil
  clearState()
end

--Called when the system is switched on or off with the key
local function onToggled(on, veh)
  clearState()
  if not on and veh then
    veh:queueLuaCommand("electrics.values.laneCamera = 0; electrics.values.laneLineLeft = 0; electrics.values.laneLineRight = 0")
  end
end

local function update(dt, veh)
  if not grid then build() end

  hold_left = math.max(0, hold_left - dt)
  hold_right = math.max(0, hold_right - dt)

  local left, right = detect(veh)
  if not (left or right) and onStructure(veh:getPosition()) then
    --No decals here: keep what was seen before the bridge or tunnel
    left, right = last_left, last_right
  end
  last_left, last_right = left, right
  if left then hold_left = HOLD end
  if right then hold_right = HOLD end

  local kmh = veh:getVelocity():length() * 3.6
  if kmh >= MIN_SPEED then system_on = true elseif kmh < OFF_SPEED then system_on = false end

  local show_left = delay(sides[1], system_on and hold_left > 0, dt)
  local show_right = delay(sides[2], system_on and hold_right > 0, dt)
  local value = (show_left and 1 or 0) + (show_right and 2 or 0)

  resend_timer = resend_timer - dt
  if value ~= sent or veh:getID() ~= sent_veh_id or resend_timer <= 0 then
    veh:queueLuaCommand(string.format(
      "electrics.values.laneCamera = 1; electrics.values.laneLineLeft = %d; electrics.values.laneLineRight = %d",
      show_left and 1 or 0, show_right and 1 or 0))
    sent, sent_veh_id, resend_timer = value, veh:getID(), RESEND
  end
end

reset()

M.update = update
M.reset = reset
M.onToggled = onToggled

return M
