--!nonstrict
-- Swarm.lua - enxame de N drones INDEPENDENTES (porta de swarm.py, sem a formacao em grade).
-- Cada drone: planeja a PROPRIA rota (A*), desvia de BOLAS (DodgeController), se separa dos outros
-- drones com ORCA e nunca e empurrado contra uma parede (restricoes de freada). Falha simulada
-- (fail): o drone paira ou cai e vira obstaculo parado; os outros replanejam.
-- NAO PORTADO (adiado, como no Python): formacao em grade (TrailFollower / set_formation).
--
-- Convencao: `idx` do drone e 0-based (D0, D1...) como no Python; `self.agents` e 1-based.
-- A dinamica de cada drone e `agent.drone` (Dynamics): para testar outra fisica, troque esse objeto por
-- outro com a mesma interface (pos, vel, acc, yaw_deg, params, speed(), step_velocity(v, dt)).
local Vec = if script then require(script.Parent.Vec) else require("./Vec")
local Dynamics = if script then require(script.Parent.Dynamics) else require("./Dynamics")
local Planner = if script then require(script.Parent.Planner) else require("./Planner")
local Orca = if script then require(script.Parent.Orca) else require("./Orca")
local Threats = if script then require(script.Parent.Threats) else require("./Threats")
local Dodge = if script then require(script.Parent.Dodge) else require("./Dodge")
local Rng = if script then require(script.Parent.Rng) else require("./Rng")
local Scene = if script then require(script.Parent.SceneData) else require("./SceneData")

local CRUISE = Dodge.CRUISE

local Swarm = {}
Swarm.__index = Swarm

-- deslocamentos (x, y, z) da partida / chegada
Swarm.START_OFFS = { { 0, 0, 0 }, { 2, 0, 0.8 }, { 0, 2, 1.6 }, { 2, 2, 2.4 }, { 4, 0, 0.4 }, { 0, 4, 1.2 } }
Swarm.GOAL_OFFS = { { 0, 0, 0 }, { -2, 0, 0.8 }, { 0, -2, 1.6 }, { -2, -2, 2.4 }, { -4, 0, 0.4 }, { 0, -4, 1.2 } }

-- constantes (iguais as de swarm.py)
local IDLE_DODGE_MAX = 1.5 -- s em DODGE/RETURN sem ameaca ate soltar o drone
local ORCA_TAU = 2.0
local ORCA_GAP = 0.25
local ORCA_RANGE = 6.0
local PARKED_SPEED = 0.3
local WALL_ACC = 2.5
local WALL_NEAR = 2.6
local STANDOFF_DIST = 5.0
local YIELD_TIME, YIELD_SPEED = 2.0, 0.9
local BRAKE_VIOL = 0.15
local STALL_SPEED, STALL_TIME = 0.25, 1.0
local STATIC_MARGIN = 0.12

local function free_spot(planner, p, taken, min_sep)
	min_sep = min_sep or 1.6
	local radii = { 0.0 }
	for k = 1, 12 do
		table.insert(radii, 0.5 * k)
	end
	for _, r in ipairs(radii) do
		for k = 0, (r > 0 and 15 or 0) do
			local a = 2 * math.pi * k / 16
			local q = { p[1] + r * math.cos(a), p[2] + r * math.sin(a), p[3] }
			if planner:is_free(q) then
				local ok = true
				for _, t in ipairs(taken) do
					if Vec.dist(q, t) < min_sep then
						ok = false
						break
					end
				end
				if ok then
					return q
				end
			end
		end
	end
	return nil
end
Swarm.free_spot = free_spot

-- ---------------------------------------------------------------- Agent
local function new_agent(idx, start, goal, planner, params, hold)
	local a = { idx = idx, goal = { goal[1], goal[2], goal[3] } }
	if hold then -- parado no ponto de partida, espera set_goal
		a.path, a.follower = { { start[1], start[2], start[3] } }, nil
	else
		local path = planner:plan(start, goal)
		if path == nil then
			error(string.format("drone %d: sem caminho", idx))
		end
		a.path = path
		a.follower = Planner.WaypointFollower.new(path, 2.0, 0.25)
	end
	a.mode = "path"
	a.idle_dodge = 0.0
	a.drone = Dynamics.new(start, params)
	a.ctrl = Dodge.DodgeController.new(planner, params, { gravity = 0.0 })
	a.target = { start[1], start[2], start[3] }
	a.arrived = hold and true or false
	a.crashed = false
	a.stall_t = 0.0
	a.yield_until, a.yield_dir = 0.0, { 0.0, 0.0, 0.0 }
	a.failed, a.fall = false, false
	a.min_clear = math.huge
	a.dist_travelled = 0.0
	a.t_arrived = nil
	return a
end

-- ---------------------------------------------------------------- Swarm
Swarm.OBS_DT = 1.0 / 30.0
Swarm.TIMEOUT = 150.0

-- opts: n, seed, throw, rest_time, start_delay, noise, live, hold, map ("brutalista"|"padrao"),
--       obstacles (lista de obstaculos, substitui map), config (substitui SceneData.config), on_event(kind, text)
function Swarm.new(opts)
	opts = opts or {}
	local self = setmetatable({}, Swarm)
	local n = opts.n or 3
	if n < 1 or n > #Swarm.START_OFFS then
		error(string.format("n entre 1 e %d", #Swarm.START_OFFS))
	end
	local cfg = opts.config or Scene.config
	self.cfg = cfg
	local obs_list = opts.obstacles or Scene.maps[opts.map or "brutalista"]
	self.planner = Planner.new(cfg.bounds_min, cfg.bounds_max, cfg.resolution, cfg.drone_radius, cfg.safety)
	local raw = {}
	for _, o in ipairs(obs_list) do
		local obj
		if o.kind == "box" then
			obj = Planner.Box(o.lo, o.hi)
		else
			obj = Planner.Sphere(o.center, o.radius)
		end
		self.planner:add_obstacle(obj)
		table.insert(raw, obj)
	end
	local params = Dynamics.default_params()
	self.params = params
	self.agents = {}
	local starts, goals = {}, {}
	local hold = opts.hold and true or false
	for i = 0, n - 1 do
		local so, go = Swarm.START_OFFS[i + 1], Swarm.GOAL_OFFS[i + 1]
		local s = free_spot(self.planner, { cfg.start[1] + so[1], cfg.start[2] + so[2], cfg.start[3] + so[3] }, starts)
		local g = free_spot(self.planner, { cfg.goal[1] + go[1], cfg.goal[2] + go[2], cfg.goal[3] + go[3] }, goals)
		if s == nil or g == nil then
			error(string.format("drone %d: nao achei ponto livre de partida/chegada", i))
		end
		table.insert(starts, s)
		table.insert(goals, g)
		table.insert(self.agents, new_agent(i, s, hold and s or g, self.planner, params, hold))
	end
	-- Drone MESTRE (opcional, opts.master = true): pilotado por set_master_cmd; os outros drones o evitam (ORCA).
	self.master = nil
	if opts.master then
		local mp = free_spot(self.planner, { cfg.start[1] + 1.0, cfg.start[2] + 1.0, cfg.start[3] + 3.0 }, starts, 2.0) or
			{ cfg.start[1], cfg.start[2], cfg.start[3] }
		local mparams = Dynamics.default_params()
		mparams.max_speed, mparams.max_accel = 4.0, 6.0
		self.master = {
			drone = Dynamics.new(mp, mparams),
			cmd = { 0.0, 0.0, 0.0, 0.0 }, -- frente, direita, sobe (-1..1) e giro (-1..1)
			yaw = 0.0,
			min_clear = math.huge,
			crashed = false,
			touches = 0,
		}
	end
	self.thrower = Threats.Thrower.new(cfg.bounds_min, cfg.bounds_max, raw,
		{ drone_radius = cfg.drone_radius, gravity = 0.0, seed = opts.seed or 1 })
	self.gate = Threats.ThrowGate.new(opts.rest_time or 1.0, opts.start_delay or 3.0)
	self.rng = Rng.new((opts.seed or 1) + 1000)
	if opts.throw == nil then
		self.enabled = true
	else
		self.enabled = opts.throw
	end
	self.noise = opts.noise or 0.02
	self.live = opts.live and true or false
	self.t, self._t_obs = 0.0, 0.0
	self.finished, self.success, self.reason = false, false, ""
	self.collisions, self._touching, self.min_pair = 0, {}, math.huge
	self.on_event = opts.on_event
	self.events = {} -- { {t, tipo, texto} }
	self._dodge_seen = {} -- idx -> ultimo estado, para registrar transicoes
	return self
end

function Swarm:agent(i)
	return self.agents[i + 1]
end

function Swarm:balls()
	return self.thrower.balls
end

function Swarm:_emit(kind, text)
	local e = { self.t, kind, text }
	table.insert(self.events, e)
	if #self.events > 400 then
		table.remove(self.events, 1)
	end
	if self.on_event then
		self.on_event(kind, text, self.t)
	end
end

function Swarm:_noise(p)
	return { p[1] + self.rng:gauss(0.0, self.noise), p[2] + self.rng:gauss(0.0, self.noise), p[3] + self.rng:gauss(0.0, self.noise) }
end

-- So as bolas vao para o DodgeController. Os outros drones ficam com o ORCA (_separate).
function Swarm:_observe()
	local balls = {}
	for _, b in ipairs(self.thrower.balls) do
		table.insert(balls, { b.ident, self:_noise(b:pos(self.t)), b.radius })
	end
	for _, a in ipairs(self.agents) do
		a.ctrl:observe(self.t, balls)
	end
end

-- Ultima palavra: projeta v para dentro das restricoes das paredes (desliza ao longo delas).
local function enforce_walls(v, walls, vmax)
	v = { v[1], v[2], v[3] }
	for _ = 1, 4 do
		local bad = false
		for _, w in ipairs(walls) do
			local n, c = w[1], w[2]
			local s = v[1] * n[1] + v[2] * n[2] + v[3] * n[3] - c
			if s < -0.02 then
				v = { v[1] - s * n[1], v[2] - s * n[2], v[3] - s * n[3] }
				bad = true
			end
		end
		if not bad then
			break
		end
	end
	local sp = math.sqrt(v[1] * v[1] + v[2] * v[2] + v[3] * v[3])
	if sp <= vmax or sp < 1e-12 then
		return v
	end
	return { v[1] * vmax / sp, v[2] * vmax / sp, v[3] * vmax / sp }
end
Swarm.enforce_walls = enforce_walls

-- Restricoes v.n >= c dos obstaculos fixos proximos. A velocidade que pode entrar na parede e a da
-- distancia de freada; se ja esta mais rapido que isso, manda frear (c > 0).
function Swarm:_walls(pos, vel)
	local lim = self.cfg.drone_radius + STATIC_MARGIN
	local out = {}
	for _, o in ipairs(self.planner.obstacles) do
		local q
		local is_box = o.kind == "box"
		if is_box then
			q = {
				math.min(math.max(pos[1], o.lo[1]), o.hi[1]),
				math.min(math.max(pos[2], o.lo[2]), o.hi[2]),
				math.min(math.max(pos[3], o.lo[3]), o.hi[3]),
			}
		else
			q = o.center
		end
		local nv = { pos[1] - q[1], pos[2] - q[2], pos[3] - q[3] }
		local d = math.sqrt(nv[1] * nv[1] + nv[2] * nv[2] + nv[3] * nv[3])
		if not is_box then
			d -= o.radius
		end
		if not (d > lim + WALL_NEAR or (d < 1e-9 and is_box)) then
			local n = math.sqrt(nv[1] * nv[1] + nv[2] * nv[2] + nv[3] * nv[3])
			if n >= 1e-9 then
				nv = { nv[1] / n, nv[2] / n, nv[3] / n }
				local c
				if d >= lim then
					local v_in = -(vel[1] * nv[1] + vel[2] * nv[2] + vel[3] * nv[3])
					local allowed = math.sqrt(2.0 * WALL_ACC * math.max(d - lim - 0.3 * math.max(v_in, 0.0), 0.0)) -- 0,3 s de atraso do drone
					c = v_in > allowed and (v_in - allowed) or -allowed
				else
					c = math.min(1.0, (lim - d) * 3.0)
				end
				table.insert(out, { nv, c })
			end
		end
	end
	return out
end

-- Ajusta a velocidade v do drone `a` para nao colidir com os outros drones (ORCA) nem com as bolas,
-- sem empurra-lo contra uma parede. `threats` = bolas estimadas { id, pos, vel, raio }.
function Swarm:_separate(a, v, threats)
	local d = a.drone
	local pos = d.pos
	local r_drone = self.cfg.drone_radius
	local nbs = {}
	for _, o in ipairs(self.agents) do
		if o ~= a then
			local rel = { o.drone.pos[1] - pos[1], o.drone.pos[2] - pos[2], o.drone.pos[3] - pos[3] }
			local r2 = rel[1] * rel[1] + rel[2] * rel[2] + rel[3] * rel[3]
			if r2 <= ORCA_RANGE * ORCA_RANGE then
				local parked = o.failed or (o.arrived and o.drone:speed() < PARKED_SPEED)
				local alpha = parked and 1.0 or 0.5
				if not parked and a.stall_t > STALL_TIME and o.stall_t > STALL_TIME and r2 < STANDOFF_DIST * STANDOFF_DIST then
					-- impasse (porta estreita): o de maior indice cede mais
					alpha = a.idx > o.idx and 1.0 or 0.5
					if a.idx > o.idx then
						local h = math.sqrt(rel[1] * rel[1] + rel[2] * rel[2])
						if h > 1e-6 then
							a.yield_until, a.yield_dir = self.t + YIELD_TIME, { -rel[1] / h, -rel[2] / h, 0.0 }
						end
					end
				end
				table.insert(nbs, { p = rel, v = { o.drone.vel[1], o.drone.vel[2], o.drone.vel[3] }, radius = 2 * r_drone + ORCA_GAP, alpha = alpha })
			end
		end
	end
	if self.master then
		local md = self.master.drone
		local rel = { md.pos[1] - pos[1], md.pos[2] - pos[2], md.pos[3] - pos[3] }
		if rel[1] * rel[1] + rel[2] * rel[2] + rel[3] * rel[3] <= ORCA_RANGE * ORCA_RANGE then
			table.insert(nbs, { p = rel, v = { md.vel[1], md.vel[2], md.vel[3] }, radius = 2 * r_drone + ORCA_GAP, alpha = 1.0 }) -- nao reage: quem passa contorna
		end
	end
	local n_drones = #nbs
	for _, th in ipairs(threats) do
		local bp, bv, br = th[2], th[3], th[4]
		local rel = { bp[1] - pos[1], bp[2] - pos[2], bp[3] - pos[3] }
		if rel[1] * rel[1] + rel[2] * rel[2] + rel[3] * rel[3] < 12.0 * 12.0 then
			table.insert(nbs, { p = rel, v = { bv[1], bv[2], bv[3] }, radius = r_drone + br + a.ctrl.margin, alpha = 1.0 })
		end
	end
	local walls = self:_walls(pos, d.vel)
	if self.t < a.yield_until then -- recua para o outro passar
		v = { YIELD_SPEED * a.yield_dir[1], YIELD_SPEED * a.yield_dir[2], YIELD_SPEED * a.yield_dir[3] }
	end
	local v2
	if #nbs > 0 then
		local diag = { n = n_drones } -- freia so por drone; bola nao da para "esperar"
		v2 = Orca.orca_velocity({ d.vel[1], d.vel[2], d.vel[3] }, v, d.params.max_speed, nbs, ORCA_TAU, 40, 0.4, walls, diag)
		if (diag.viol_nb or 0.0) > BRAKE_VIOL then -- sem velocidade livre (porta apertada): freia, nao espreme
			v2 = { v2[1] * 0.2, v2[2] * 0.2, v2[3] * 0.2 }
		end
	else
		v2 = { v[1], v[2], v[3] }
	end
	if #walls > 0 then
		return enforce_walls(v2, walls, d.params.max_speed) -- parede pesa mais que o colega
	end
	return v2
end

function Swarm:_step_failed(a, dt)
	local d = a.drone
	if a.fall then
		local floor = self.cfg.drone_radius
		if d.pos[3] > floor + 1e-3 then
			d.vel[3] = math.max(d.vel[3] - 9.81 * dt, -12.0)
			d.vel[1] *= 0.98
			d.vel[2] *= 0.98
			for k = 1, 3 do
				d.pos[k] += d.vel[k] * dt
			end
			if d.pos[3] <= floor then
				d.pos[3], d.vel[1], d.vel[2], d.vel[3] = floor, 0.0, 0.0, 0.0
			end
		else
			d.vel[1], d.vel[2], d.vel[3] = 0.0, 0.0, 0.0
		end
	else
		d:step_velocity({ 0.0, 0.0, 0.0 }, dt) -- paira onde esta
	end
end

-- Comando do mestre em eixos do CORPO, cada um de -1 a 1: frente, direita, sobe, giro (+ = anti-horario).
function Swarm:set_master_cmd(fwd, right, up, turn)
	if self.master then
		local function c(x)
			return math.max(-1.0, math.min(1.0, x or 0.0))
		end
		self.master.cmd = { c(fwd), c(right), c(up), c(turn) }
	end
end

local MASTER_YAW_RATE = 100.0 -- graus/s com o manche no fim

function Swarm:_step_master(dt)
	local m, cfg = self.master, self.cfg
	local d = m.drone
	local c = m.cmd
	m.yaw = (m.yaw + c[4] * MASTER_YAW_RATE * dt) % 360.0
	local yaw = math.rad(m.yaw)
	local sp = d.params.max_speed
	local cs, sn = math.cos(yaw), math.sin(yaw)
	local v = { (cs * c[1] + sn * c[2]) * sp, (sn * c[1] - cs * c[2]) * sp, c[3] * sp * 0.6 }
	local walls = self:_walls(d.pos, d.vel) -- nao deixa o piloto bater em parede
	if #walls > 0 then
		v = enforce_walls(v, walls, sp)
	end
	d:step_velocity(v, dt)
	d.yaw_deg = m.yaw
	for k = 1, 3 do
		local lo, hi = cfg.bounds_min[k] + cfg.drone_radius, cfg.bounds_max[k] - cfg.drone_radius
		if d.pos[k] < lo or d.pos[k] > hi then
			d.pos[k], d.vel[k] = math.min(math.max(d.pos[k], lo), hi), 0.0
		end
	end
	m.min_clear = math.min(m.min_clear, self.planner:clearance(d.pos))
	if m.min_clear <= cfg.drone_radius and not m.crashed then
		m.crashed = true
		self:_emit("batida", "MESTRE bateu em obstaculo fixo")
	end
	local hits0 = self.thrower.hits
	self.thrower:step(self.t, self.t - dt, d.pos)
	if self.thrower.hits > hits0 then
		self:_emit("acerto", "bola ACERTOU o MESTRE")
	end
	for _, a in ipairs(self.agents) do
		local dist = Vec.dist(d.pos, a.drone.pos)
		local key = "M," .. a.idx
		if dist < 2 * cfg.drone_radius then
			if not self._touching[key] then
				self._touching[key] = true
				m.touches += 1
				self:_emit("toque", string.format("MESTRE e D%d se tocaram (%.2f m)", a.idx, dist))
			end
		else
			self._touching[key] = nil
		end
	end
end

function Swarm:master_telemetry()
	local m = self.master
	if not m then
		return nil
	end
	local d = m.drone
	local roll, pitch = d:attitude_deg()
	return {
		pos = { d.pos[1], d.pos[2], d.pos[3] },
		vel = { d.vel[1], d.vel[2], d.vel[3] },
		speed = d:speed(),
		yaw = m.yaw,
		roll = roll,
		pitch = pitch,
		min_clear = m.min_clear,
		touches = m.touches,
		crashed = m.crashed,
	}
end

function Swarm:step(dt)
	if self.finished then
		return
	end
	local cfg = self.cfg
	local t_prev = self.t
	self.t += dt
	local live_agents = {}
	for _, a in ipairs(self.agents) do
		if not a.failed then
			table.insert(live_agents, a)
		end
	end
	local all_cruise = true
	for _, a in ipairs(live_agents) do
		if a.ctrl.state ~= CRUISE then
			all_cruise = false
		end
	end
	if #live_agents > 0 and self.gate:update(self.t, self.enabled, all_cruise and CRUISE or "DODGE", #self.thrower.balls) then
		local tgt = live_agents[self.rng:randrange(#live_agents) + 1]
		local b = self.thrower:throw(self.t, tgt.drone.pos, tgt.drone.vel)
		if b then
			self:_emit("bola", string.format("bola #%d lancada contra D%d", b.ident, tgt.idx))
		end
	end
	for _, a in ipairs(live_agents) do
		local hits0 = self.thrower.hits
		self.thrower:step(self.t, t_prev, a.drone.pos)
		if self.thrower.hits > hits0 then
			self:_emit("acerto", string.format("bola ACERTOU D%d", a.idx))
		end
	end
	if self.t >= self._t_obs then
		self._t_obs = self.t + Swarm.OBS_DT
		self:_observe()
	end

	for _, a in ipairs(self.agents) do
		local d = a.drone
		local pos = { d.pos[1], d.pos[2], d.pos[3] }
		local p = d.params
		if a.failed then
			self:_step_failed(a, dt)
		else
			if a.ctrl.state == CRUISE and not a.arrived then
				a.target = a.follower:target(pos)
			end
			local v_nom
			if a.arrived then
				v_nom = { 0.0, 0.0, 0.0 }
			else
				v_nom = { p.kp * (a.target[1] - pos[1]), p.kp * (a.target[2] - pos[2]), p.kp * (a.target[3] - pos[3]) }
			end
			local n = math.sqrt(v_nom[1] ^ 2 + v_nom[2] ^ 2 + v_nom[3] ^ 2)
			if n > p.max_speed then
				v_nom = { v_nom[1] * p.max_speed / n, v_nom[2] * p.max_speed / n, v_nom[3] * p.max_speed / n }
			end
			local v, st = a.ctrl:update(self.t, pos, d.vel, v_nom)
			local thr = {}
			if st ~= CRUISE then
				thr = a.ctrl.tracker:active(self.t)
			end
			local moving = false
			for _, tv in ipairs(thr) do
				if Vec.norm(tv[3]) > 1.0 then
					moving = true
				end
			end
			if st ~= CRUISE and (#thr == 0 or (d:speed() < 0.1 and not moving)) then -- vigia: desvio preso
				a.idle_dodge += dt
				if a.idle_dodge > IDLE_DODGE_MAX then -- (retorno bloqueado) -> volta a rota
					a.ctrl:reset()
					v, st, a.idle_dodge = { v_nom[1], v_nom[2], v_nom[3] }, CRUISE, 0.0
				end
			else
				a.idle_dodge = 0.0
			end
			if st ~= self._dodge_seen[a.idx] then
				if st ~= CRUISE then
					self:_emit("desvio", string.format("D%d: %s", a.idx, st))
				elseif self._dodge_seen[a.idx] ~= nil then
					self:_emit("desvio", string.format("D%d: voltou a rota", a.idx))
				end
				self._dodge_seen[a.idx] = st
			end
			v = self:_separate(a, v, a.ctrl.tracker:active(self.t))
			local px, py, pz = d.pos[1], d.pos[2], d.pos[3]
			d:step_velocity(v, dt)
			a.dist_travelled += math.sqrt((d.pos[1] - px) ^ 2 + (d.pos[2] - py) ^ 2 + (d.pos[3] - pz) ^ 2)
			a.stall_t = (not a.arrived and d:speed() < STALL_SPEED) and (a.stall_t + dt) or 0.0
			for k = 1, 3 do
				local lo, hi = cfg.bounds_min[k], cfg.bounds_max[k]
				if d.pos[k] < lo or d.pos[k] > hi then
					d.pos[k], d.vel[k] = math.min(math.max(d.pos[k], lo), hi), 0.0
				end
			end
			a.min_clear = math.min(a.min_clear, self.planner:clearance(d.pos))
			if a.min_clear <= cfg.drone_radius and not a.crashed then
				a.crashed = true
				self:_emit("batida", string.format("D%d bateu em obstaculo fixo", a.idx))
			end
			if not a.arrived and st == CRUISE and Vec.dist(d.pos, a.goal) < 0.25 and d:speed() < 0.3 then
				a.arrived = true
				a.t_arrived = self.t
				self:_emit("chegada", string.format("D%d chegou (%.1f s)", a.idx, self.t))
			end
		end
	end

	if self.master then
		self:_step_master(dt)
	end

	for i, a in ipairs(self.agents) do
		for j = i + 1, #self.agents do
			local b = self.agents[j]
			local dist = Vec.dist(a.drone.pos, b.drone.pos)
			if dist < self.min_pair then
				self.min_pair = dist
			end
			local key = a.idx .. "," .. b.idx
			if dist < 2 * cfg.drone_radius then
				if not self._touching[key] then
					self._touching[key] = true
					self.collisions += 1
					self:_emit("toque", string.format("D%d e D%d se tocaram (%.2f m)", a.idx, b.idx, dist))
				end
			else
				self._touching[key] = nil
			end
		end
	end

	if self.live then
		return
	end
	local all_done, any_ok, all_failed, any_crash, any_failed = true, false, true, false, false
	for _, a in ipairs(self.agents) do
		if not (a.arrived or a.failed) then
			all_done = false
		end
		if not a.failed then
			any_ok = true
			all_failed = false
			if a.crashed then
				any_crash = true
			end
		else
			any_failed = true
		end
	end
	if all_done and any_ok then
		self:_finish(true, not any_failed and "todos chegaram" or "todos os drones sem falha chegaram")
	elseif all_failed then
		self:_finish(false, "todos os drones falharam")
	elseif any_crash then
		self:_finish(false, "um drone bateu em obstaculo fixo")
	elseif self.t >= Swarm.TIMEOUT then
		self:_finish(false, "tempo esgotado")
	end
end

-- A* que trata o PONTO FINAL dos outros drones como obstaculo, para a rota contornar em vez de
-- atravessar. Se assim nao houver caminho, planeja sem eles (o desvio resolve na hora).
function Swarm:_plan_around_parked(a, start, goal)
	local pl = self.planner
	local parked = {}
	for _, o in ipairs(self.agents) do
		if o ~= a then
			table.insert(parked, Planner.Sphere({ o.goal[1], o.goal[2], o.goal[3] }, self.cfg.drone_radius + 0.4))
		end
	end
	local variants = #parked > 0 and { parked, {} } or { {} }
	for _, extra in ipairs(variants) do
		local n0 = #pl.obstacles
		for _, e in ipairs(extra) do
			table.insert(pl.obstacles, e)
		end
		pl:clear_cache()
		local path = pl:plan(start, goal) -- nil se ponto invalido ou sem caminho
		for _ = 1, #extra do
			table.remove(pl.obstacles)
		end
		assert(#pl.obstacles == n0)
		pl:clear_cache()
		if path then
			return path
		end
	end
	return nil
end

-- others: lista de { j, ponto_final } dos outros drones. Devolve (goal) ou (nil, motivo).
function Swarm:_check_goal(goal, others)
	local g = { goal[1] + 0.0, goal[2] + 0.0, goal[3] + 0.0 }
	local m = self.planner.margin
	local cfg = self.cfg
	for k = 1, 3 do
		if not (cfg.bounds_min[k] + m <= g[k] and g[k] <= cfg.bounds_max[k] - m) then
			return nil, "objetivo fora do mapa ou colado na borda"
		end
	end
	if not self.planner:is_free(g) then
		return nil, "objetivo dentro de obstaculo (ou perto demais)"
	end
	for _, o in ipairs(others) do
		if Vec.dist(g, o[2]) < 2 * cfg.drone_radius + 0.3 then
			return nil, string.format("objetivo perto demais do objetivo do drone %d", o[1])
		end
	end
	return g
end

-- items = { {i, {x,y,z}}, ... } (i 0-based). Valida, grava TODOS os pontos novos e so depois planeja
-- (assim uma rota contorna o ponto final dos outros). Devolve { [i] = motivo } dos recusados.
function Swarm:set_goals(items)
	local errors, good, batch = {}, {}, {}
	for _, it in ipairs(items) do
		batch[it[1]] = true
	end
	for _, it in ipairs(items) do
		local i, g = it[1], it[2]
		local others = {}
		for _, o in ipairs(self.agents) do
			if o.idx ~= i and not batch[o.idx] then
				table.insert(others, { o.idx, o.goal })
			end
		end
		for _, it2 in ipairs(items) do
			if it2[1] ~= i then
				table.insert(others, { it2[1], it2[2] })
			end
		end
		local gg, err = self:_check_goal(g, others)
		if gg then
			table.insert(good, { i, gg })
		else
			errors[i] = err
		end
	end
	local old = {}
	for _, it in ipairs(good) do
		old[it[1]] = self:agent(it[1]).goal
	end
	for _, it in ipairs(good) do
		self:agent(it[1]).goal = it[2]
	end
	for _, it in ipairs(good) do
		local i, g = it[1], it[2]
		local a = self:agent(i)
		local path = self:_plan_around_parked(a, { a.drone.pos[1], a.drone.pos[2], a.drone.pos[3] }, g)
		if not path then
			a.goal = old[i]
			errors[i] = "sem caminho ate o objetivo"
		else
			if a.ctrl.state ~= CRUISE then
				a.ctrl:reset()
			end
			a.path = path
			a.mode = "path"
			a.follower = Planner.WaypointFollower.new(path, 2.0, 0.25)
			a.target = { a.drone.pos[1], a.drone.pos[2], a.drone.pos[3] }
			a.arrived, a.t_arrived = false, nil
			self:_emit("objetivo", string.format("D%d -> (%.1f, %.1f, %.1f)", i, g[1], g[2], g[3]))
		end
	end
	return errors
end

-- Um drone so. Devolve true ou (false, motivo).
function Swarm:set_goal(i, goal)
	local err = self:set_goals({ { i, goal } })
	if err[i] then
		return false, err[i]
	end
	return true
end

-- Simula a FALHA do drone i: paira (ou cai ate o chao) e vira obstaculo parado; os outros replanejam.
-- Devolve { [j] = motivo } dos drones que nao conseguiram novo caminho.
function Swarm:fail(i, fall)
	local a = self:agent(i)
	if a.failed then
		return {}
	end
	a.failed, a.fall = true, fall and true or false
	a.mode, a.arrived = "path", true
	if a.fall then
		a.goal = { a.drone.pos[1], a.drone.pos[2], self.cfg.drone_radius }
	else
		a.goal = { a.drone.pos[1], a.drone.pos[2], a.drone.pos[3] }
	end
	if a.ctrl.state ~= CRUISE then
		a.ctrl:reset()
	end
	self:_emit("falha", string.format("D%d FALHOU (%s)", i, a.fall and "queda" or "pairando"))
	local items = {}
	for _, o in ipairs(self.agents) do
		if not o.failed and o.mode == "path" and not o.arrived then
			table.insert(items, { o.idx, o.goal })
		end
	end
	if #items > 0 then
		return self:set_goals(items)
	end
	return {}
end

-- Para todo mundo onde esta.
function Swarm:stop()
	for _, a in ipairs(self.agents) do
		if a.ctrl.state ~= CRUISE then
			a.ctrl:reset()
		end
		a.mode, a.arrived = "path", true
		a.goal = { a.drone.pos[1], a.drone.pos[2], a.drone.pos[3] }
	end
	self:_emit("parar", "todos parados")
end

function Swarm:_finish(ok, why)
	self.finished, self.success, self.reason = true, ok, why
	self:_emit("fim", (ok and "SUCESSO: " or "FALHA: ") .. why)
end

-- ---------------------------------------------------------------- telemetria
local function round(x, n)
	local m = 10 ^ (n or 2)
	return math.floor(x * m + 0.5) / m
end

function Swarm:stats()
	local arrived, failed, dodges, clear = 0, {}, {}, {}
	for _, a in ipairs(self.agents) do
		if a.arrived and not a.failed then
			arrived += 1
		end
		if a.failed then
			table.insert(failed, a.idx)
		end
		table.insert(dodges, a.ctrl.dodges)
		table.insert(clear, round(a.min_clear))
	end
	return {
		success = self.success,
		reason = self.reason,
		time_s = round(self.t),
		drones = #self.agents,
		arrived = arrived,
		failed = failed,
		balls_thrown = self.thrower.throws,
		balls_hit_drone = self.thrower.hits,
		drone_collisions = self.collisions,
		min_pair_dist_m = round(self.min_pair),
		dodges = dodges,
		min_clearance_m = clear,
	}
end

-- Telemetria por drone (para HUD / CSV): posicao, velocidade, atitude, estado...
function Swarm:telemetry()
	local out = {}
	for _, a in ipairs(self.agents) do
		local d = a.drone
		local roll, pitch, yaw = d:attitude_deg()
		table.insert(out, {
			idx = a.idx,
			pos = { d.pos[1], d.pos[2], d.pos[3] },
			vel = { d.vel[1], d.vel[2], d.vel[3] },
			speed = d:speed(),
			acc = { d.acc[1], d.acc[2], d.acc[3] },
			roll = roll,
			pitch = pitch,
			yaw = yaw,
			state = a.failed and "FALHOU" or (a.arrived and "CHEGOU" or a.ctrl.state),
			goal = { a.goal[1], a.goal[2], a.goal[3] },
			dist_to_goal = Vec.dist(d.pos, a.goal),
			min_clear = a.min_clear,
			dodges = a.ctrl.dodges,
			dist_travelled = a.dist_travelled,
			failed = a.failed,
			arrived = a.arrived,
		})
	end
	return out
end

function Swarm.run(opts, dt)
	dt = dt or 1.0 / 60.0
	local m = Swarm.new(opts)
	while not m.finished do
		m:step(dt)
	end
	return m
end

return Swarm
