--!nonstrict
-- Dynamics.lua - drone de massa pontual (porta de drone_dynamics.py).
--   v_des = clamp(v, max_speed); a_cmd = clamp((v_des - vel)/tau, max_accel); vel += a dt; pos += vel dt
-- A FISICA fica AQUI, trocavel: quem desenha o drone (Roblox) so le pos/vel/atitude. Para testar outro
-- modelo (motores, arrasto, vento) basta trocar `step_velocity` por outra implementacao com a mesma
-- interface (pos, vel, acc, yaw_deg, speed()).
local Dynamics = {}
Dynamics.__index = Dynamics

Dynamics.G = 9.81

function Dynamics.default_params()
	return {
		max_speed = 3.0, -- m/s
		max_accel = 4.0, -- m/s^2
		kp = 1.5, -- 1/s
		tau = 0.35, -- s
		max_yaw_rate = 120.0, -- graus/s
		max_tilt_deg = 35.0,
	}
end

local function clamp_norm3(x, y, z, limit)
	local n = math.sqrt(x * x + y * y + z * z)
	if n <= limit or n == 0 then
		return x, y, z
	end
	local s = limit / n
	return x * s, y * s, z * s
end

function Dynamics.new(pos, params)
	local self = setmetatable({}, Dynamics)
	self.params = params or Dynamics.default_params()
	self.pos = { pos[1], pos[2], pos[3] }
	self.vel = { 0.0, 0.0, 0.0 }
	self.acc = { 0.0, 0.0, 0.0 }
	self.yaw_deg = 0.0
	return self
end

function Dynamics:speed()
	local v = self.vel
	return math.sqrt(v[1] * v[1] + v[2] * v[2] + v[3] * v[3])
end

function Dynamics:desired_velocity(target)
	local p, pos = self.params, self.pos
	local x, y, z = clamp_norm3(p.kp * (target[1] - pos[1]), p.kp * (target[2] - pos[2]), p.kp * (target[3] - pos[3]), p.max_speed)
	return { x, y, z }
end

function Dynamics:step(target, dt)
	self:step_velocity(self:desired_velocity(target), dt)
end

function Dynamics:step_velocity(v_des, dt)
	local p, vel, pos = self.params, self.vel, self.pos
	local dx, dy, dz = clamp_norm3(v_des[1], v_des[2], v_des[3], p.max_speed)
	local ax, ay, az = clamp_norm3((dx - vel[1]) / p.tau, (dy - vel[2]) / p.tau, (dz - vel[3]) / p.tau, p.max_accel)
	self.acc = { ax, ay, az }
	vel[1] += ax * dt
	vel[2] += ay * dt
	vel[3] += az * dt
	pos[1] += vel[1] * dt
	pos[2] += vel[2] * dt
	pos[3] += vel[3] * dt
	self:_update_yaw(dt)
end

function Dynamics:_update_yaw(dt)
	local vx, vy = self.vel[1], self.vel[2]
	if math.sqrt(vx * vx + vy * vy) < 0.3 then
		return -- quase parado: mantem o yaw
	end
	local desired = math.deg(math.atan2(vy, vx))
	local diff = (desired - self.yaw_deg + 180.0) % 360.0 - 180.0
	local step = self.params.max_yaw_rate * dt
	self.yaw_deg += math.max(-step, math.min(step, diff))
end

-- (roll, pitch, yaw) em graus. Visual apenas: o empuxo inclina para o lado da aceleracao.
function Dynamics:attitude_deg()
	local yaw = math.rad(self.yaw_deg)
	local fx, fy = math.cos(yaw), math.sin(yaw)
	local lx, ly = -math.sin(yaw), math.cos(yaw)
	local a = self.acc
	local a_f = a[1] * fx + a[2] * fy
	local a_l = a[1] * lx + a[2] * ly
	local denom = math.max(Dynamics.G + a[3], 1.0)
	local lim = self.params.max_tilt_deg
	local pitch = math.max(-lim, math.min(lim, math.deg(math.atan2(a_f, denom))))
	local roll = math.max(-lim, math.min(lim, -math.deg(math.atan2(a_l, denom))))
	return roll, pitch, self.yaw_deg
end

return Dynamics
