--!nonstrict
-- CameraRig.lua - camera orbital: botao direito + arrastar gira, roda do mouse da zoom.
local CameraRig = {}
CameraRig.__index = CameraRig

function CameraRig.new(camera, target)
	local self = setmetatable({}, CameraRig)
	self.camera = camera
	self.target = target -- Vector3 (centro do mapa)
	self.focus = target -- ponto para onde olha (suavizado)
	self.yaw, self.pitch, self.dist = math.rad(-30), math.rad(38), 120
	self.dragging = false
	return self
end

function CameraRig:rotate(dx, dy)
	self.yaw -= dx * 0.005
	self.pitch = math.clamp(self.pitch + dy * 0.005, math.rad(5), math.rad(88))
end

function CameraRig:zoom(steps)
	self.dist = math.clamp(self.dist * (0.9 ^ steps), 15, 400)
end

-- anda o ponto de foco no plano horizontal (forward/right em -1..1) e na vertical (up em -1..1), em studs/s
function CameraRig:pan(dt, forward, right, up, fast)
	local speed = self.dist * (fast and 1.6 or 0.6)
	local s, c = math.sin(self.yaw), math.cos(self.yaw)
	local f = Vector3.new(-s, 0, -c)
	local r = Vector3.new(c, 0, -s)
	local move = (f * forward + r * right) * speed * dt + Vector3.new(0, up * speed * dt, 0)
	self.target = self.target + move
	self.focus = self.focus + move
end

-- follow: Vector3 do drone a seguir (ou nil para olhar o centro do mapa)
function CameraRig:update(dt, follow)
	local goal = follow or self.target
	local a = math.min(1, dt * 6)
	self.focus = self.focus:Lerp(goal, a)
	local cp = math.cos(self.pitch)
	local pos = self.focus + Vector3.new(cp * math.sin(self.yaw), math.sin(self.pitch), cp * math.cos(self.yaw)) * self.dist
	self.camera.CameraType = Enum.CameraType.Scriptable
	self.camera.CFrame = CFrame.lookAt(pos, self.focus)
end

-- Camera presa ao drone mestre. pos = {x,y,z} ja em studs (Vector3), yaw/pitch em graus da SIMULACAO.
-- chase = true: 3a pessoa (atras e acima); false: visao FPV (dentro do drone).
function CameraRig:mount(pos, yawDeg, pitchDeg, chase, studsPerM)
	local yaw, pitch = math.rad(yawDeg), math.rad(pitchDeg)
	-- direcao na simulacao (x, y, z) -> Roblox (x, z, -y)
	local look = Vector3.new(math.cos(yaw) * math.cos(pitch), math.sin(pitch), -math.sin(yaw) * math.cos(pitch))
	local from = pos
	if chase then
		from = pos - look * (1.6 * studsPerM) + Vector3.new(0, 0.7 * studsPerM, 0)
	end
	self.camera.CameraType = Enum.CameraType.Scriptable
	self.camera.CFrame = CFrame.lookAt(from, pos + look * 10)
	self.focus = pos -- ao sair do modo mestre a camera livre continua daqui
	self.target = pos
end

return CameraRig
