-- ===================================================================================
-- CoppeliaSim Child Script: Bio-Inspired Climbing Lizard Robot (27-DOF Controller)
-- Attach this script to the imported 'climbing_lizard_robot' base object in CoppeliaSim
-- and press Play (▶) to watch the diagonal climbing gait & active tail balancing!
-- ===================================================================================

local jointNames = {
    -- Front-Left Leg (5 DOFs)
    "J_Hip_FL_yaw", "J_Hip_FL_pitch", "J_Knee_FL", "J_Ankle_FL", "J_Claw_FL",
    -- Front-Right Leg (5 DOFs)
    "J_Hip_FR_yaw", "J_Hip_FR_pitch", "J_Knee_FR", "J_Ankle_FR", "J_Claw_FR",
    -- Rear-Left Leg (5 DOFs)
    "J_Hip_RL_yaw", "J_Hip_RL_pitch", "J_Knee_RL", "J_Ankle_RL", "J_Claw_RL",
    -- Rear-Right Leg (5 DOFs)
    "J_Hip_RR_yaw", "J_Hip_RR_pitch", "J_Knee_RR", "J_Ankle_RR", "J_Claw_RR",
    -- 6-DOF Active Compensating Tail (2-DOF Universal Root + 4 Curling Pitch DOFs)
    "J_Tail_01", "J_Tail_02", "J_Tail_03", "J_Tail_04", "J_Tail_05", "J_Tail_06",
    -- 1-DOF Sensor Head Pan
    "J_Head_Pan"
}

local jointEffortLimits = {
    J_Hip_FL_yaw = 1.08, J_Hip_FL_pitch = 1.08, J_Knee_FL = 0.52, J_Ankle_FL = 0.52, J_Claw_FL = 0.22,
    J_Hip_FR_yaw = 1.08, J_Hip_FR_pitch = 1.08, J_Knee_FR = 0.52, J_Ankle_FR = 0.52, J_Claw_FR = 0.22,
    J_Hip_RL_yaw = 1.08, J_Hip_RL_pitch = 1.08, J_Knee_RL = 0.52, J_Ankle_RL = 0.52, J_Claw_RL = 0.22,
    J_Hip_RR_yaw = 1.08, J_Hip_RR_pitch = 1.08, J_Knee_RR = 0.52, J_Ankle_RR = 0.52, J_Claw_RR = 0.22,
    J_Tail_01 = 1.08, J_Tail_02 = 1.08, J_Tail_03 = 0.52, J_Tail_04 = 0.52, J_Tail_05 = 0.52, J_Tail_06 = 0.52,
    J_Head_Pan = 0.22
}

local joints = {}
local deg2rad = math.pi / 180.0

local function findJointByName(jName)
    -- 1. Try relative path from current hierarchy
    local ok, h = pcall(sim.getObject, "::/" .. jName, {noError = true})
    if ok and h and h ~= -1 then return h end
    ok, h = pcall(sim.getObject, "./" .. jName, {noError = true})
    if ok and h and h ~= -1 then return h end
    ok, h = pcall(sim.getObject, "/" .. jName, {noError = true})
    if ok and h and h ~= -1 then return h end

    -- 2. Fallback: scan all scene joints by alias / object name
    local allJoints = sim.getObjectsInTree(sim.handle_scene, sim.object_joint_type, 0)
    for i = 1, #allJoints do
        local jh = allJoints[i]
        local alias = sim.getObjectAlias(jh, 0)
        if alias == jName or string.find(alias, jName, 1, true) then
            return jh
        end
    end
    return -1
end

local function configureJointForPositionControl(jh, maxTorque)
    if jh == -1 then return end
    -- Compatible with CoppeliaSim v4.2 - v4.8+
    pcall(function()
        sim.setJointMode(jh, sim.jointmode_dynamic, 0)
    end)
    pcall(function()
        if sim.jointdynctrl_position then
            sim.setObjectInt32Param(jh, sim.jointintparam_dynctrlmode, sim.jointdynctrl_position)
        else
            sim.setObjectInt32Param(jh, sim.jointintparam_motor_enabled, 1)
            sim.setObjectInt32Param(jh, sim.jointintparam_ctrl_enabled, 1)
        end
    end)
    pcall(function()
        sim.setJointTargetForce(jh, maxTorque or 1.08, true)
    end)
    pcall(function()
        sim.setJointTargetVelocity(jh, 5.82)
    end)
end

function sysCall_init()
    local foundCount = 0
    for _, name in ipairs(jointNames) do
        local h = findJointByName(name)
        joints[name] = h
        if h ~= -1 then
            foundCount = foundCount + 1
            configureJointForPositionControl(h, jointEffortLimits[name])
            sim.setJointTargetPosition(h, 0.0)
        else
            sim.addLog(sim.verbosity_warnings, "[ClimbingLizard] Joint not found: " .. name)
        end
    end
    sim.addLog(sim.verbosity_scriptinfos,
        string.format("[ClimbingLizard] Initialized %d / %d joints for dynamic gait & tail-balancing simulation.", foundCount, #jointNames))
end

local function setLegTargets(id, isRightSide, phase)
    local s = math.sin(phase)
    local lift = math.max(0.0, math.cos(phase))
    local stance = 1.0 - lift

    -- Right-side legs (FR, RR) have base RPY = (0, 0, pi), so negate yaw sign for forward swing
    local yawSign = isRightSide and -1.0 or 1.0

    local qYaw   = yawSign * (22.0 * deg2rad * s)
    local qPitch = (24.0 * lift - 6.0 * stance) * deg2rad
    local qKnee  = (-34.0 * lift + 4.0 * stance) * deg2rad
    local qAnkle = (12.0 * lift - 4.0 * stance) * deg2rad
    local qClaw  = (20.0 * lift - 22.0 * stance) * deg2rad

    if joints["J_Hip_" .. id .. "_yaw"]   ~= -1 then sim.setJointTargetPosition(joints["J_Hip_" .. id .. "_yaw"],   qYaw)   end
    if joints["J_Hip_" .. id .. "_pitch"] ~= -1 then sim.setJointTargetPosition(joints["J_Hip_" .. id .. "_pitch"], qPitch) end
    if joints["J_Knee_" .. id]            ~= -1 then sim.setJointTargetPosition(joints["J_Knee_" .. id],            qKnee)  end
    if joints["J_Ankle_" .. id]           ~= -1 then sim.setJointTargetPosition(joints["J_Ankle_" .. id],           qAnkle) end
    if joints["J_Claw_" .. id]            ~= -1 then sim.setJointTargetPosition(joints["J_Claw_" .. id],            qClaw)  end
end

function sysCall_actuation()
    local t = sim.getSimulationTime()
    local freqHz = 0.85 -- Gait cycle frequency (Hz)
    local phaseA = 2.0 * math.pi * freqHz * t          -- Diagonal Pair A: FL + RR
    local phaseB = phaseA + math.pi                    -- Diagonal Pair B: FR + RL

    -- 1. Drive 4 Climbing Legs (20 DOFs)
    setLegTargets("FL", false, phaseA)
    setLegTargets("RR", true,  phaseA)
    setLegTargets("FR", true,  phaseB)
    setLegTargets("RL", false, phaseB)

    -- 2. Drive 6-DOF Active Segmented Tail (Root Yaw + 5 Curling Pitch Segments)
    local qTailYaw = -26.0 * deg2rad * math.sin(phaseA)
    if joints["J_Tail_01"] ~= -1 then
        sim.setJointTargetPosition(joints["J_Tail_01"], qTailYaw)
    end

    for s = 1, 5 do
        local jName = string.format("J_Tail_0%d", s + 1)
        if joints[jName] ~= -1 then
            -- Progressive dorsal-ventral balancing curl wave + wall-contact preload bias
            local qPitch = (8.0 * math.sin(phaseA - (s - 1) * 0.45) - 5.0) * deg2rad
            sim.setJointTargetPosition(joints[jName], qPitch)
        end
    end

    -- 3. Drive 1-DOF Sensor Head Camera Pan
    if joints["J_Head_Pan"] ~= -1 then
        local qHead = 28.0 * deg2rad * math.sin(0.5 * phaseA)
        sim.setJointTargetPosition(joints["J_Head_Pan"], qHead)
    end
end
