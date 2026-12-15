--!nonstrict
-- Setup.server.lua - Script (ServerScriptService). Sem personagem (a camera e nossa) e iluminacao clara.
local Players = game:GetService("Players")
local Lighting = game:GetService("Lighting")
Players.CharacterAutoLoads = false
Lighting.ClockTime = 14
Lighting.Brightness = 2.5
Lighting.Ambient = Color3.fromRGB(120, 124, 132)
Lighting.OutdoorAmbient = Color3.fromRGB(130, 134, 142)
