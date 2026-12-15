--!nonstrict
-- Threats.lua - bolas lancadas contra os drones (porta de threats.py).
local Vec = if script then require(script.Parent.Vec) else require("./Vec")
local Planner = if script then require(script.Parent.Planner) else require("./Planner")
local Rng = if script then require(script.Parent.Rng) else require("./Rng")

local Threats = {}

-- ---------------------------------------------------------------- Ball
local Ball = {}
Ball.__index = Ball
Threats.Ball = Ball

function Ball.new(ident, p0, v0, t0, radius, gravity)
	return setmetatable({ ident = ident, p0 = p0, v0 = v0, t0 = t0, radius = radius, hit = false, gravity = gravity or 9.81 }, Ball)
end

function Ball:pos(t)
	local s = t - self.t0
	local p0, v0 = self.p0, self.v0
	return { p0[1] + v0[1] * s, p0[2] + v0[2] * s, p0[3] + v0[3] * s - 0.5 * self.gravity * s * s }
end

-- ---------------------------------------------------------------- Thrower
local Thrower = {}
Thrower.__index = Thrower
Threats.Thrower = Thrower

-- opts: drone_radius, radius, speed_range, dist_range, lead, gravity, seed, max_age
function Thrower.new(bounds_min, bounds_max, obstacles, opts)
	opts = opts or {}
	local self = setmetatable({}, Thrower)
	self.bounds_min, self.bounds_max, self.obstacles = bounds_min, bounds_max, obstacles
	self.drone_radius = opts.drone_radius or 0.35
	self.radius = opts.radius or 0.15
	self.speed_range = opts.speed_range or { 6.0, 9.0 }
	self.dist_range = opts.dist_range or { 9.0, 14.0 }
	if opts.lead == nil then
		self.lead = true
	else
		self.lead = opts.lead
	end
	self.gravity = opts.gravity or 9.81
	self.max_age = opts.max_age or 8.0
	self.rng = Rng.new(opts.seed or 1)
	self.balls, self.throws, self.hits, self._next_id = {}, 0, 0, 0
	return self
end

function Thrower:_inside(p, margin)
	margin = margin or 0.2
	for k = 1, 3 do
		if p[k] < self.bounds_min[k] + margin or p[k] > self.bounds_max[k] - margin then
			return false
		end
	end
	return true
end

function Thrower:_trajectory_free(ball, dur)
	local n = math.max(8, math.floor(dur / 0.05))
	for i = 0, n do
		local p = ball:pos(ball.t0 + dur * i / n)
		for _, o in ipairs(self.obstacles) do
			if Planner.obstacle_distance(o, p[1], p[2], p[3]) <= ball.radius then
				return false
			end
		end
	end
	return true
end

-- Tenta criar um lancamento mirado no drone. Devolve a Ball ou nil.
function Thrower:throw(t, drone_pos, drone_vel)
	local rng = self.rng
	for _ = 1, 60 do
		local speed = rng:uniform(self.speed_range[1], self.speed_range[2])
		local dist = rng:uniform(self.dist_range[1], self.dist_range[2])
		local az = rng:uniform(0.0, 2.0 * math.pi)
		local el = math.rad(rng:uniform(-10.0, 35.0))
		local launch = {
			drone_pos[1] + dist * math.cos(el) * math.cos(az),
			drone_pos[2] + dist * math.cos(el) * math.sin(az),
			drone_pos[3] + dist * math.sin(el),
		}
		if self:_inside(launch) then
			local tf = dist / speed
			local aim = {}
			for k = 1, 3 do
				aim[k] = drone_pos[k] + (self.lead and drone_vel[k] * tf or 0.0)
			end
			tf = Vec.dist(launch, aim) / speed
			local v0 = {
				(aim[1] - launch[1]) / tf,
				(aim[2] - launch[2]) / tf,
				(aim[3] - launch[3]) / tf + 0.5 * self.gravity * tf, -- -0.5 * gz * tf, com gz = -gravity
			}
			local ball = Ball.new(self._next_id, launch, v0, t, self.radius, self.gravity)
			if self:_trajectory_free(ball, tf) then
				self._next_id += 1
				self.throws += 1
				table.insert(self.balls, ball)
				return ball
			end
		end
	end
	return nil
end

-- Remove bolas fora do jogo e conta acertos (varre o segmento t_prev -> t).
function Thrower:step(t, t_prev, drone_pos)
	local alive = {}
	for _, b in ipairs(self.balls) do
		local p_now = b:pos(t)
		if not b.hit and Vec.seg_point_dist(b:pos(math.max(t_prev, b.t0)), p_now, drone_pos) <= b.radius + self.drone_radius then
			b.hit = true
			self.hits += 1
		end
		local gone = (t - b.t0 > self.max_age) or (self.gravity > 0 and p_now[3] < 0.0)
		if not gone then
			for k = 1, 3 do
				if p_now[k] < self.bounds_min[k] - 3.0 or p_now[k] > self.bounds_max[k] + 3.0 then
					gone = true
				end
			end
		end
		if not gone then
			table.insert(alive, b)
		end
	end
	self.balls = alive
end

-- ---------------------------------------------------------------- ThrowGate
-- Decide QUANDO lancar a proxima bola: so com lancador ligado, nenhuma bola em voo e todos em CRUISE
-- ha `rest_time` segundos. O primeiro lancamento espera `start_delay`.
local ThrowGate = {}
ThrowGate.__index = ThrowGate
Threats.ThrowGate = ThrowGate

function ThrowGate.new(rest_time, start_delay, wait_for_return, interval)
	local self = setmetatable({}, ThrowGate)
	self.rest_time = rest_time or 1.0
	self.start_delay = start_delay or 3.0
	if wait_for_return == nil then
		self.wait_for_return = true
	else
		self.wait_for_return = wait_for_return
	end
	self.interval = interval or 3.0
	self.ready_since, self.first_done, self.last_throw = nil, false, -1e9
	return self
end

function ThrowGate:reset()
	self.ready_since = nil
end

function ThrowGate:update(t, enabled, dodge_state, n_active)
	if not enabled then
		self.ready_since = nil
		return false
	end
	if not self.wait_for_return then
		if t - self.last_throw >= self.interval then
			self.last_throw = t
			return true
		end
		return false
	end
	if dodge_state ~= "CRUISE" or n_active > 0 then
		self.ready_since = nil
		return false
	end
	if self.ready_since == nil then
		self.ready_since = t
	end
	local wait = self.first_done and self.rest_time or math.max(self.start_delay, self.rest_time)
	if t - self.ready_since >= wait then
		self.ready_since = nil
		self.first_done = true
		self.last_throw = t
		return true
	end
	return false
end

return Threats
