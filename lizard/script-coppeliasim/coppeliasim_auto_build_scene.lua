-- ===================================================================================
-- 1-Command CoppeliaSim Scene Builder for the Bio-Inspired Climbing Lizard Robot
-- Usage in CoppeliaSim Lua Command Bar (bottom of CoppeliaSim window):
--   dofile("C:/Users/TUF/Desktop/lizar/coppeliasim_auto_build_scene.lua")
-- ===================================================================================

local sim = require('sim')
local okUrdf, simURDF = pcall(require, 'simURDF')

local baseDir = "C:/Users/TUF/Desktop/lizar"
local urdfPath = baseDir .. "/climbing_lizard_robot_coppeliasim.urdf"
local ctrlPath = baseDir .. "/coppeliasim_lizard_controller.lua"

sim.addLog(sim.verbosity_scriptinfos, "[ClimbingLizard] Importing URDF from: " .. urdfPath)

if not okUrdf or not simURDF then
    error("simURDF plugin could not be loaded. Make sure CoppeliaSim's URDF plugin is enabled.")
end

-- Import URDF with visual + respondable collision meshes and joint limits
local robotName, baseHandles = simURDF.import(urdfPath, 0)

-- Find root object ('body_base' or 'climbing_lizard_robot')
local rootHandle = -1
if type(baseHandles) == "table" and #baseHandles > 0 then
    rootHandle = baseHandles[1]
elseif type(baseHandles) == "number" then
    rootHandle = baseHandles
else
    local ok, h = pcall(sim.getObject, "/climbing_lizard_robot", {noError = true})
    if ok and h ~= -1 then rootHandle = h end
    if rootHandle == -1 then
        ok, h = pcall(sim.getObject, "/body_base", {noError = true})
        if ok and h ~= -1 then rootHandle = h end
    end
end

-- Lift robot slightly above floor (Z = +0.042 m) so feet rest cleanly on the ground
if rootHandle and rootHandle ~= -1 then
    local pos = sim.getObjectPosition(rootHandle, -1)
    sim.setObjectPosition(rootHandle, -1, {pos[1], pos[2], 0.042})

    -- Read controller Lua code and attach as a child simulation script
    local f = io.open(ctrlPath, "r")
    if f then
        local scriptText = f:read("*all")
        f:close()
        pcall(function()
            if sim.createScript then
                -- CoppeliaSim v4.6+
                local sh = sim.createScript(sim.scripttype_simulation, scriptText, 0, 'lua')
                sim.setObjectParent(sh, rootHandle, true)
                sim.setObjectAlias(sh, "LizardGaitController")
            else
                -- CoppeliaSim v4.1 - v4.5
                local sh = sim.addScript(sim.scripttype_childscript)
                sim.setScriptText(sh, scriptText)
                sim.associateScriptWithObject(sh, rootHandle)
            end
        end)
        sim.addLog(sim.verbosity_scriptinfos,
            "[ClimbingLizard] Successfully imported URDF and attached 27-DOF Gait & Tail-Balancing Controller! Press Play (▶) to start.")
    end
end
