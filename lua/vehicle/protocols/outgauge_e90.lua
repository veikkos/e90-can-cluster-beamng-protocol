-- veikkos: This file used to be a copy-paste from the original Outgauge protocol implementation, but has been modified to suit the needs of
-- the e90 CAN bus cluster proxy.

-- Original license:
-- This Source Code Form is subject to the terms of the bCDDL, v. 1.1.
-- If a copy of the bCDDL was not distributed with this
-- file, You can obtain one at http://beamng.com/bCDDL-1.1.txt

-- ========================================================================================================================= --
-- For information on how to implement and distribute your custom UDP protocol, please check https://go.beamng.com/protocols --
-- ========================================================================================================================= --

local M = {}

local hasShiftLights = false
local function init()
  local shiftLightControllers = controller.getControllersByType("shiftLights")
  hasShiftLights = shiftLightControllers and #shiftLightControllers > 0
end

local function reset() end
local function getAddress()        return settings.getValue("protocols_outgauge_address") end        -- return "127.0.0.1"
local function getPort()           return 4568 end
local function getMaxUpdateRate()  return settings.getValue("protocols_outgauge_maxUpdateRate") end  -- return 60

local function isPhysicsStepUsed()
  return false -- use graphics step. performance cost is ok. the update rate could reach UP TO min(getMaxUpdateRate(), graphicsFramerate)
  --return true-- use physics step. performance cost is big. the update rate could reach UP TO min(getMaxUpdateRate(), 2000 Hz)
end

local function getStructDefinition()
  -- the original protocol documentation can be found at LFS/docs/InSim.txt
  return [[
    unsigned       time;            // time in milliseconds (to check order) // N/A, hardcoded to 0
    char           car[4];          // Car name // N/A, fixed value of "beam"
    unsigned short flags;           // Info (see OG_x below)
    char           gear;            // Reverse:0, Neutral:1, First:2...
    char           plid;            // Unique ID of viewed player (0 = none) // N/A, hardcoded to 0
    float          speed;           // M/S
    float          rpm;             // RPM
    float          turbo;           // BAR
    float          engTemp;         // C
    float          fuel;            // 0 to 1
    float          oilPressure;     // BAR // N/A, hardcoded to 0
    float          oilTemp;         // C
    unsigned       dashLights;      // Dash lights available (see DL_x below)
    unsigned       showLights;      // Dash lights currently switched on
    float          throttle;        // 0 to 1
    float          brake;           // 0 to 1
    float          clutch;          // 0 to 1
    char           display1[16];    // Usually Fuel // N/A, hardcoded to ""
    char           display2[16];    // Usually Settings // N/A, hardcoded to ""
    int            id;              // optional - only if OutGauge ID is specified
    char           gearExt;         // 'M' = semi-automatic, 'S' = sport mode, 'P' = park, 'A' = automatic, 'N' = none
    float          cruiseSpeed;     // M/S
    unsigned       statusFlags;     // Cruise control and coasting, see fillStruct
    float          fuelCapacity;    // L
    unsigned short ignitionState;   // Off:0, Accessory:1, On:2, Starter:3
    unsigned short engineState;     // Off:0, Running:1
    float          envTemp;         // C * 10
  ]]
end

-- OG_x - bits for flags
local OG_SHIFT =     1  -- key // N/A
local OG_CTRL  =     2  -- key // N/A
local OG_TURBO =  8192  -- show turbo gauge
local OG_KM    = 16384  -- if not set - user prefers MILES
local OG_BAR   = 32768  -- if not set - user prefers PSI
-- Bits 8-10: drive mode (0 unknown, 1 comfort, 2 sport, 3 sport+, 4 eco)

-- DL_x - bits for dashLights and showLights
local DL_SHIFT        = 2 ^ 0    -- shift light
local DL_FULLBEAM     = 2 ^ 1    -- full beam
local DL_HANDBRAKE    = 2 ^ 2    -- handbrake
local DL_PITSPEED     = 2 ^ 3    -- pit speed limiter // N/A
local DL_TC           = 2 ^ 4    -- tc active
local DL_SIGNAL_L     = 2 ^ 5    -- left turn signal
local DL_SIGNAL_R     = 2 ^ 6    -- right turn signal
local DL_SIGNAL_ANY   = 2 ^ 7    -- shared turn signal // N/A
local DL_OILWARN      = 2 ^ 8    -- oil pressure warning
local DL_BATTERY      = 2 ^ 9    -- battery warning
local DL_ABS          = 2 ^ 10   -- abs active or switched off
local DL_BEACON       = 2 ^ 11   -- beacon light
local DL_LOWBEAM      = 2 ^ 12   -- low beam
local DL_ESC          = 2 ^ 13   -- esc active
local DL_CHECKENGINE  = 2 ^ 14   -- check engine
local DL_CLUTCHTEMP   = 2 ^ 15   -- clutch temp
local DL_FOGLIGHTS    = 2 ^ 16   -- fog lights
local DL_BRAKETEMP    = 2 ^ 17   -- brake temp
local DL_TIREFLAT_FL  = 2 ^ 18   -- front left tire deflated
local DL_TIREFLAT_FR  = 2 ^ 19   -- front right tire deflated
local DL_TIREFLAT_RL  = 2 ^ 20   -- rear left tire deflated
local DL_TIREFLAT_RR  = 2 ^ 21   -- rear right tire deflated
local DL_RADIATOR     = 2 ^ 22   -- radiator warning
local DL_ENGINETEMP_Y = 2 ^ 23   -- engine temp yellow
local DL_ENGINETEMP_R = 2 ^ 24   -- engine temp red
local DL_DOOROPEN_FL  = 2 ^ 25   -- front left door open
local DL_DOOROPEN_FR  = 2 ^ 26   -- front right door open
local DL_DOOROPEN_RL  = 2 ^ 27   -- rear left door open
local DL_DOOROPEN_RR  = 2 ^ 28   -- rear right door open
local DL_TAILGATEOPEN = 2 ^ 29   -- tailgate open
local DL_TC_DISABLED  = 2 ^ 30   -- tc switched off
local DL_ESC_DISABLED = 2 ^ 31   -- esc switched off

-- Drive mode and stability off light of a drive mode key, nil for modes that are not about
-- driving dynamics (transfer case, diff locks)
local function driveModeOf(key)
  key = string.lower(key)
  if key == "off" or key == "2wd" then return 0, DL_ESC_DISABLED end
  if key == "drift" or key == "offroad" then return 0, DL_TC_DISABLED end
  if key == "track" or key == "race" or key == "topspeed" then return 3 end
  if string.find(key, "sport", 1, true) then return string.sub(key, -1) == "+" and 3 or 2 end
  if key == "comfort" or key == "street" then return 1 end
  if string.find(key, "eco", 1, true) then return 4 end
  return nil
end

local function currentDriveMode()
  for _, c in ipairs(controller.getControllersByType("driveModes")) do
    local key = c.getCurrentDriveModeKey()
    if key then
      local mode, stabilityOffFlag = driveModeOf(key)
      if mode then return mode, stabilityOffFlag end
    end
  end
  return 0, nil
end

-- Speed limit of the road under the car, in m/s, from the map's road graph. Roads without an
-- authored limit get one the game derives from road width and type (30-120 km/h). Off the road the
-- last limit stays, like a sign recognition camera keeps the last sign it saw.
local speedLimitTimer = 0
local speedLimit = 0

local function updateSpeedLimit(dt)
  speedLimitTimer = speedLimitTimer - dt
  if speedLimitTimer > 0 then return end
  speedLimitTimer = 0.25

  -- The vehicle only gets the road graph on request (normally the AI asks for it)
  local mapData = mapmgr and mapmgr.mapData
  if not (mapData and mapData.graph) then
    speedLimit = 0
    if mapmgr then mapmgr.requestMap() end
    speedLimitTimer = 2
    return
  end

  local n1, n2, dist = mapmgr.findBestRoad()
  if not (n1 and n2) then return end
  local radius = math.max(mapData.radius[n1] or 0, mapData.radius[n2] or 0)
  if dist > radius then return end

  local edge = (mapData.graph[n1] or {})[n2] or (mapData.graph[n2] or {})[n1]
  local limit = edge and edge.speedLimit
  if limit and limit > 0 and limit < math.huge then
    speedLimit = limit
  end
end

local function fillStruct(o, dtSim)
  if not electrics.values.watertemp then
    -- vehicle not completly initialized, skip sending package
    return
  end

  o.time = 0 -- not used atm
  o.car = "beam"
  o.flags = OG_KM + OG_BAR + (electrics.values.turboBoost and OG_TURBO or 0)
  o.gear = (electrics.values.gearIndex or 0) + 1 -- reverse = 0 here
  o.plid = 0
  o.speed = electrics.values.wheelspeed or electrics.values.airspeed or 0
  o.rpm = electrics.values.rpm or 0
  o.turbo = (electrics.values.turboBoost or 0) / 14.504
  o.engTemp = electrics.values.watertemp or 0
  o.fuel = (electrics.values.fuelCapacity and electrics.values.fuelVolume / electrics.values.fuelCapacity) or 0
  o.oilPressure = 0 -- TODO
  o.oilTemp = electrics.values.oiltemp or 0

  -- the lights
  o.dashLights = bit.bor(o.dashLights, DL_FULLBEAM ) if electrics.values.highbeam      ~= 0 then o.showLights = bit.bor(o.showLights, DL_FULLBEAM ) end
  o.dashLights = bit.bor(o.dashLights, DL_HANDBRAKE) if electrics.values.parkingbrake  ~= 0 then o.showLights = bit.bor(o.showLights, DL_HANDBRAKE) end
  o.dashLights = bit.bor(o.dashLights, DL_SIGNAL_L ) if electrics.values.signal_left_input  ~= 0 then o.showLights = bit.bor(o.showLights, DL_SIGNAL_L ) end
  o.dashLights = bit.bor(o.dashLights, DL_SIGNAL_R ) if electrics.values.signal_right_input ~= 0 then o.showLights = bit.bor(o.showLights, DL_SIGNAL_R ) end
  if electrics.values.hasABS then
    o.dashLights = bit.bor(o.dashLights, DL_ABS    ) if electrics.values.absActive     ~= 0 then o.showLights = bit.bor(o.showLights, DL_ABS      ) end
  end
  o.dashLights = bit.bor(o.dashLights, DL_OILWARN  )
  if (damageTracker.getDamage("engine", "starvedOfOil") == true) then
    o.showLights = bit.bor(o.showLights, DL_OILWARN)
  end

  if electrics.values.hasTCS then
    o.dashLights = bit.bor(o.dashLights, DL_TC ) if electrics.values.tcs ~= 0 and (electrics.values.tcsActive == true or electrics.values.tcsActive == 1) then o.showLights = bit.bor(o.showLights, DL_TC ) end
    o.dashLights = bit.bor(o.dashLights, DL_TC_DISABLED ) if electrics.values.tcs ~= 0 and (electrics.values.tcsActive == false or electrics.values.tcsActive == 0) then o.showLights = bit.bor(o.showLights, DL_TC_DISABLED ) end
  end

  if hasShiftLights then
    o.dashLights = bit.bor(o.dashLights, DL_SHIFT  ) if electrics.values.shouldShift        then o.showLights = bit.bor(o.showLights, DL_SHIFT    ) end
  end
  o.dashLights = bit.bor(o.dashLights, DL_LOWBEAM ) if electrics.values.lowbeam        ~= 0 then o.showLights = bit.bor(o.showLights, DL_LOWBEAM  ) end

  if electrics.values.hasESC then
    o.dashLights = bit.bor(o.dashLights, DL_ESC ) if electrics.values.esc ~= 0 and (electrics.values.escActive == true or electrics.values.escActive == 1) then o.showLights = bit.bor(o.showLights, DL_ESC ) end
    o.dashLights = bit.bor(o.dashLights, DL_ESC_DISABLED ) if electrics.values.esc ~= 0 and (electrics.values.escActive == false or electrics.values.escActive == 0) then o.showLights = bit.bor(o.showLights, DL_ESC_DISABLED ) end
  end

  o.dashLights = bit.bor(o.dashLights, DL_CHECKENGINE ) if electrics.values.checkengine == true then o.showLights = bit.bor(o.showLights, DL_CHECKENGINE ) end
  o.dashLights = bit.bor(o.dashLights, DL_FOGLIGHTS ) if electrics.values.fog ~= 0 then o.showLights = bit.bor(o.showLights, DL_FOGLIGHTS ) end

  if powertrain then
    local clutch = powertrain.getDevice("clutch")
    if clutch and clutch.clutchTemperature and clutch.clutchWarningTemp then
      o.dashLights = bit.bor(o.dashLights, DL_CLUTCHTEMP)
      if clutch.clutchTemperature >= clutch.clutchWarningTemp then
        o.showLights = bit.bor(o.showLights, DL_CLUTCHTEMP)
      end
    end
  end

  o.throttle = electrics.values.throttle or 0
  o.brake = electrics.values.brake or 0
  o.clutch = electrics.values.clutch or 0
  o.display1 = "" -- TODO
  o.display2 = "" -- TODO
  o.id = 0 -- TODO

  local gearString = electrics.values.gear or ""
  local firstChar = string.sub(gearString, 1, 1)

  if firstChar == "M" then
    o.gearExt = string.byte("M") -- Semi automatic "Mn" mode
  elseif firstChar == "P" then
    o.gearExt = string.byte("P") -- Parking gear
  elseif firstChar == "S" then
    o.gearExt = string.byte("S") -- Automatic "Sn" sport mode
  elseif tonumber(firstChar) ~= nil then
    o.gearExt = string.byte("N") -- None
  else
    o.gearExt = string.byte("A") -- Automatic
  end

  -- statusFlags:
  -- Bit 0: Cruise control active
  -- Bit 1: ACC has vehicle ahead
  -- Bit 2: Collision warning
  -- Bits 3-5: ACC following time (0.5s->1, 1.0-1.5s->2, 2.0-2.5s->3, 3.0s->4)
  -- Bit 6: Coasting
  -- Bit 7: Bonnet open
  -- Bits 8-15: Traffic sign speed limit, km/h / 5, 0 = none
  -- Bit 16: High beam assistant active
  -- Bit 17: Lane line seen on the left of the car
  -- Bit 18: Lane line seen on the right of the car
  -- Bit 19: Lane camera available
  o.cruiseSpeed = electrics.values.cruiseControlTarget or 0
  o.statusFlags = electrics.values.cruiseControlActive == nil and 0
    or electrics.values.cruiseControlActive == 0 and 0
    or 1

  -- Check if ACC values are present with custom version of "driver_assistance_angelo234" mod
  -- See https://github.com/veikkos/driver_assistance_angelo234
  local accTargetSpeed = electrics.values.accTargetSpeed

  if accTargetSpeed then
    local accFollowingTime = electrics.values.accFollowingTime
    local accHasVehicleAhead = electrics.values.accHasVehicleAhead

    -- Override cruise control values with ACC data
    o.cruiseSpeed = accTargetSpeed

    local followingTimeCode
    if accFollowingTime <= 0.5 then
      followingTimeCode = 1
    elseif accFollowingTime <= 1.5 then
      followingTimeCode = 2
    elseif accFollowingTime <= 2.5 then
      followingTimeCode = 3
    else
      followingTimeCode = 4
    end

    o.statusFlags = 1 + (accHasVehicleAhead * 2) + (followingTimeCode * 8)
  end

  local collisionWarning = electrics.values.collisionWarning
  if collisionWarning and collisionWarning ~= 0 then
    o.statusFlags = o.statusFlags + 4
  end

  o.fuelCapacity = electrics.values.fuelCapacity or 0

  local brakeOverheat = false
  local wheelNames = {}
  local tireFlatBits = {
    FL = DL_TIREFLAT_FL,
    FR = DL_TIREFLAT_FR,
    RL = DL_TIREFLAT_RL,
    RR = DL_TIREFLAT_RR
  }

  for i, wheel in pairs(wheels.wheels) do
    if wheel and wheel.name then
      table.insert(wheelNames, wheel.name)

      local bitFlag = tireFlatBits[wheel.name]
      if bitFlag then
        o.dashLights = bit.bor(o.dashLights, bitFlag)
        if wheel.isTireDeflated then
          o.showLights = bit.bor(o.showLights, bitFlag)
        end
      end
    end
  end

  for _, name in ipairs(wheelNames) do
    local damage = damageTracker.getDamage("wheels", "brakeOverHeat" .. name)
    if (type(damage) == "number" and damage > 0) or (type(damage) == "boolean" and damage) then
      brakeOverheat = true
      break
    end
  end

  o.dashLights = bit.bor(o.dashLights, DL_BRAKETEMP ) if brakeOverheat == true then o.showLights = bit.bor(o.showLights, DL_BRAKETEMP ) end

  o.dashLights = bit.bor(o.dashLights, DL_RADIATOR)
  if (damageTracker.getDamage("engine", "radiatorLeak") == true) then
    o.showLights = bit.bor(o.showLights, DL_RADIATOR)
  end

  o.dashLights = bit.bor(o.dashLights, DL_ENGINETEMP_Y )
  if (damageTracker.getDamage("engine", "coolantOverheating") == true) then
    o.showLights = bit.bor(o.showLights, DL_ENGINETEMP_Y)
  end

  o.dashLights = bit.bor(o.dashLights, DL_ENGINETEMP_R )
  if (damageTracker.getDamage("engine", "oilOverheating") == true) then
    o.showLights = bit.bor(o.showLights, DL_ENGINETEMP_R)
  end

  if electrics.values.lightbar then
    o.dashLights = bit.bor(o.dashLights, DL_BEACON) if electrics.values.lightbar ~= 0 then o.showLights = bit.bor(o.showLights, DL_BEACON) end
  end

  o.ignitionState = electrics.values.ignitionLevel or 0
  o.engineState = electrics.values.engineRunning or 0

  if obj and obj.getEnvTemperature then
    o.envTemp = (obj:getEnvTemperature() - 273.15)
  else
    o.envTemp = 20
  end

  -- Coasting, same rule as the efficiency bar of the ETK cars
  if (electrics.values.engineRunning or 0) ~= 0 and (electrics.values.engineLoad or 1) <= 0
    and (electrics.values.wheelspeed or 0) >= 1 then
    o.statusFlags = o.statusFlags + 64
  end

  local driveMode, stabilityOffFlag = currentDriveMode()
  o.flags = o.flags + driveMode * 256
  if stabilityOffFlag then
    o.dashLights = bit.bor(o.dashLights, stabilityOffFlag)
    o.showLights = bit.bor(o.showLights, stabilityOffFlag)
  end

  local doorLights = {
    -- 4-5 door models
    { name = "door_FL_coupler_notAttached", flag = DL_DOOROPEN_FL },
    { name = "door_FR_coupler_notAttached", flag = DL_DOOROPEN_FR },
    { name = "door_RL_coupler_notAttached", flag = DL_DOOROPEN_RL },
    { name = "door_RR_coupler_notAttached", flag = DL_DOOROPEN_RR },
    -- 2 door models
    { name = "door_L_coupler_notAttached", flag = DL_DOOROPEN_FL },
    { name = "door_R_coupler_notAttached", flag = DL_DOOROPEN_FR },
    -- tailgates and trunks
    { name = "tailgateCoupler_notAttached", flag = DL_TAILGATEOPEN },
    { name = "trunkCoupler_notAttached", flag = DL_TAILGATEOPEN },
  }

  for _, door in ipairs(doorLights) do
    local val = electrics.values[door.name]
    if val ~= nil then
      o.dashLights = bit.bor(o.dashLights, door.flag)
        if val ~= 0 then
          o.showLights = bit.bor(o.showLights, door.flag)
        end
      end
  end

  -- Bonnet open when either the latch or the safety catch is released
  for _, name in ipairs({ "hoodLatchCoupler_notAttached", "hoodCatchCoupler_notAttached" }) do
    local val = electrics.values[name]
    if val ~= nil and val ~= 0 then
      o.statusFlags = o.statusFlags + 128
      break
    end
  end

  updateSpeedLimit(dtSim or 0)
  local speedLimitSteps = math.min(math.floor(speedLimit * 3.6 / 5 + 0.5), 255)
  o.statusFlags = o.statusFlags + speedLimitSteps * 256

  -- High beam assistant and lane camera, from the same "driver_assistance_angelo234" fork
  if (electrics.values.highBeamAssist or 0) ~= 0 then
    o.statusFlags = o.statusFlags + 65536
  end
  if (electrics.values.laneLineLeft or 0) ~= 0 then
    o.statusFlags = o.statusFlags + 131072
  end
  if (electrics.values.laneLineRight or 0) ~= 0 then
    o.statusFlags = o.statusFlags + 262144
  end
  if (electrics.values.laneCamera or 0) ~= 0 then
    o.statusFlags = o.statusFlags + 524288
  end
end

M.init = init
M.reset = reset
M.getAddress = getAddress
M.getPort = getPort
M.getMaxUpdateRate = getMaxUpdateRate
M.getStructDefinition = getStructDefinition
M.fillStruct = fillStruct
M.isPhysicsStepUsed = isPhysicsStepUsed

return M
