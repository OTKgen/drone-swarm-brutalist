--!nonstrict
-- Sim.client.lua - LocalScript (StarterPlayer > StarterPlayerScripts). Carrega o nucleo e a parte visual e liga tudo.
local RS = game:GetService("ReplicatedStorage")
local core = RS:WaitForChild("SwarmCore")
local view = RS:WaitForChild("SwarmView")

local Core = {
	Swarm = require(core:WaitForChild("Swarm")),
	SceneData = require(core:WaitForChild("SceneData")),
}
local View = {
	Config = require(view:WaitForChild("Config")),
	World = require(view:WaitForChild("World")),
	Hud = require(view:WaitForChild("Hud")),
	CameraRig = require(view:WaitForChild("CameraRig")),
}
require(view:WaitForChild("App")).start(Core, View)
