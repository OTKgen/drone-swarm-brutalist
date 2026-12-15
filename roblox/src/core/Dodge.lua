--!nonstrict
-- Dodge.lua - desvio de bolas + retorno a ancora (porta de dodge.py).
-- ThreatTracker estima posicao/velocidade das bolas (regressao linear com a gravidade removida);
-- DodgeController: CRUISE -> DODGE -> RETURN testando ~80 velocidades candidatas.
local Vec = if script then require(script.Parent.Vec) else require("./Vec")
local Planner = if script then require(script.Parent.Planner) else require("./Planner")
local Dynamics = if script then require(script.Parent.Dynamics) else require("./Dynamics")

local Dodge = {}
Dodge.CRUISE, Dodge.DODGE, Dodge.RETURN = "CRUISE", "DODGE", "RETURN"
local CRUISE, DODGE, RETURN = Dodge.CRUISE, Dodge.DODGE, Dodge.RETURN

-- menor distancia da origem ao segmento a-b
local function seg_origin_dist(a, b)
	local abx, aby, abz = b[1] - a[1], b[2] - a[2], b[3] - a[3]
	local n2 = abx * abx + aby * aby + abz * abz
	local t = 0
	if n2 ~= 0 then
		t = math.max(0, math.min(1, -(a[1] * abx + a[2] * aby + a[3] * abz) / n2))
	end
	local x, y, z = a[1] + abx * t, a[2] + aby * t, a[3] + abz * t
	return math.sqrt(x * x + y * y + z * z)
end

-- ---------------------------------------------------------------- rastreador
local ThreatTracker = {}
ThreatTracker.__index = ThreatTracker
Dodge.ThreatTracker = ThreatTracker

function ThreatTracker.new(stale_s, min_obs, max_span, gravity)
	local self = setmetatable({}, ThreatTracker)
	self.gz = -(gravity or 9.81)
	self.stale_s, self.min_obs, self.max_span = stale_s or 0.5, min_obs or 3, max_span or 0.4
	self.tracks, self.order = {}, {} -- order: ids na ordem de chegada (determinismo)
	return self
end

-- items: lista de { id, {x,y,z}, raio } medidos no instante t
function ThreatTracker:observe(t, items)
	for _, it in ipairs(items) do
		local id, pos, radius = it[1], it[2], it[3]
		local tr = self.tracks[id]
		if tr == nil then
			tr = { radius = radius, obs = {} }
			self.tracks[id] = tr
			table.insert(self.order, id)
		end
		tr.radius = radius
		table.insert(tr.obs, { t, { pos[1], pos[2], pos[3] } })
		if #tr.obs > 8 then
			table.remove(tr.obs, 1)
		end
	end
end

function ThreatTracker:drop(id)
	self.tracks[id] = nil
	for i, v in ipairs(self.order) do
		if v == id then
			table.remove(self.order, i)
			break
		end
	end
end

-- Lista de { id, pos_agora, vel_agora, raio } dos objetos com estimativa valida.
function ThreatTracker:active(t)
	local out = {}
	local ids = table.clone(self.order)
	for _, id in ipairs(ids) do
		local tr = self.tracks[id]
		local t_last = tr.obs[#tr.obs][1]
		if t - t_last > self.stale_s then
			self:drop(id)
		else
			local obs = {}
			for _, o in ipairs(tr.obs) do
				if t_last - o[1] <= self.max_span then
					table.insert(obs, o)
				end
			end
			if #obs >= self.min_obs then
				-- q = p - g (t - t_last)^2 / 2  e linear em t:  q = a + v (t - t_last)
				local n, ts, tbar = #obs, {}, 0.0
				for i, o in ipairs(obs) do
					ts[i] = o[1] - t_last
					tbar += ts[i]
				end
				tbar /= n
				local sxx = 0.0
				for i = 1, n do
					sxx += (ts[i] - tbar) ^ 2
				end
				if sxx >= 1e-9 then
					local p_est, v_est = {}, {}
					for k = 1, 3 do
						local qs, qbar = {}, 0.0
						for i, o in ipairs(obs) do
							local gk = (k == 3) and self.gz or 0.0
							qs[i] = o[2][k] - 0.5 * gk * ts[i] * ts[i]
							qbar += qs[i]
						end
						qbar /= n
						local sxy = 0.0
						for i = 1, n do
							sxy += (ts[i] - tbar) * (qs[i] - qbar)
						end
						local v = sxy / sxx
						p_est[k] = qbar - v * tbar
						v_est[k] = v
					end
					local s0 = t - t_last
					local pos = { p_est[1] + v_est[1] * s0, p_est[2] + v_est[2] * s0, p_est[3] + v_est[3] * s0 + 0.5 * self.gz * s0 * s0 }
					local vel = { v_est[1], v_est[2], v_est[3] + self.gz * s0 }
					table.insert(out, { id, pos, vel, tr.radius })
				end
			end
		end
	end
	return out
end

-- ---------------------------------------------------------------- controlador
local DIRS = {}
for x = -1, 1 do
	for y = -1, 1 do
		for z = -1, 1 do
			if not (x == 0 and y == 0 and z == 0) then
				local n = math.sqrt(x * x + y * y + z * z)
				table.insert(DIRS, { x / n, y / n, z / n })
			end
		end
	end
end

local DodgeController = {}
DodgeController.__index = DodgeController
Dodge.DodgeController = DodgeController

-- opts: margin, horizon, dt, decide_period, hold_time, return_tol, static_margin, drone_radius, gravity
function DodgeController.new(planner, params, opts)
	opts = opts or {}
	local self = setmetatable({}, DodgeController)
	self.planner = planner
	self.params = params or Dynamics.default_params()
	self.gz = -(opts.gravity or 9.81)
	self.margin = opts.margin or 0.25
	self.horizon, self.dt = opts.horizon or 2.0, opts.dt or 0.1
	self.decide_period = opts.decide_period or 0.05
	self.hold_time = opts.hold_time or 0.3
	self.return_tol = opts.return_tol or 0.3
	self.static_margin = opts.static_margin or 0.15
	self.drone_radius = opts.drone_radius or planner.drone_radius
	self.tracker = ThreatTracker.new(nil, nil, nil, opts.gravity or 9.81)
	self.state, self.anchor, self.dodges, self.max_detour = CRUISE, nil, 0, 0.0
	self.log = {}
	self._v_dodge, self._t_decide, self._t_safe_since = { 0.0, 0.0, 0.0 }, -1e9, nil
	self._ret_path, self._ret_i = nil, 1
	return self
end

function DodgeController:observe(t, items)
	self.tracker:observe(t, items)
end

-- Simula o drone por `horizon` s com o comando v_cmd. Devolve (folga_minima, trajetoria); folga < 0 = colisao prevista.
function DodgeController:_rollout(pos, vel, v_cmd, threats)
	local p = self.params
	local dt, n = self.dt, math.floor(self.horizon / self.dt + 0.5)
	local c = Vec.clamp_norm(v_cmd, p.max_speed)
	local x, y, z = pos[1], pos[2], pos[3]
	local vx, vy, vz = vel[1], vel[2], vel[3]
	local traj = { { x, y, z } }
	local nt = #threats
	local prev, need = {}, {}
	for j = 1, nt do
		local th = threats[j]
		prev[j] = { th[2][1] - x, th[2][2] - y, th[2][3] - z }
		need[j] = th[4] + self.drone_radius + self.margin
	end
	local worst = math.huge
	local inv_tau, amax, gz = 1.0 / p.tau, p.max_accel, self.gz
	for i = 1, n do
		local ax, ay, az = (c[1] - vx) * inv_tau, (c[2] - vy) * inv_tau, (c[3] - vz) * inv_tau
		local an = math.sqrt(ax * ax + ay * ay + az * az)
		if an > amax then
			local s = amax / an
			ax, ay, az = ax * s, ay * s, az * s
		end
		vx += ax * dt
		vy += ay * dt
		vz += az * dt
		x += vx * dt
		y += vy * dt
		z += vz * dt
		traj[i + 1] = { x, y, z }
		local s = i * dt
		for j = 1, nt do
			local th = threats[j]
			local tp, tv = th[2], th[3]
			local cur = { tp[1] + tv[1] * s - x, tp[2] + tv[2] * s - y, tp[3] + tv[3] * s + 0.5 * gz * s * s - z }
			local gap = seg_origin_dist(prev[j], cur) - need[j]
			if gap < worst then
				worst = gap
			end
			prev[j] = cur
		end
	end
	return worst, traj
end

function DodgeController:_static_ok(traj)
	local lo, hi = self.planner.lo, self.planner.hi
	local m = self.drone_radius + self.static_margin
	local obs = self.planner.obstacles
	local od = Planner.obstacle_distance
	for i = 2, #traj do
		local pt = traj[i]
		for k = 1, 3 do
			if pt[k] < lo[k] + m or pt[k] > hi[k] - m then
				return false
			end
		end
		for _, o in ipairs(obs) do
			if od(o, pt[1], pt[2], pt[3]) <= m then
				return false
			end
		end
	end
	return true
end

function DodgeController:_return_cmd(pos)
	local kp, vmax = self.params.kp, self.params.max_speed
	local a = self.anchor
	local tgt
	if self.planner:segment_free(pos, a) then
		self._ret_path = nil
		tgt = a
	else
		if self._ret_path == nil then
			local path = self.planner:plan(pos, a) -- nil se ponto invalido ou sem caminho
			self._ret_path = path
			self._ret_i = 1
		end
		if self._ret_path and #self._ret_path > 0 then
			local rp = self._ret_path
			while self._ret_i < #rp and Vec.dist(pos, rp[self._ret_i]) < 0.5 do
				self._ret_i += 1
			end
			tgt = rp[self._ret_i]
		else
			tgt = a
		end
	end
	return Vec.clamp_norm({ kp * (tgt[1] - pos[1]), kp * (tgt[2] - pos[2]), kp * (tgt[3] - pos[3]) }, vmax)
end

-- ordena por chave crescente, estavel (desempate pelo indice original, como o sorted() do Python)
local function stable_sorted(list, key)
	local idx = {}
	for i, e in ipairs(list) do
		idx[i] = { key(e), i, e }
	end
	table.sort(idx, function(a, b)
		if a[1] ~= b[1] then
			return a[1] < b[1]
		end
		return a[2] < b[2]
	end)
	local out = {}
	for i, e in ipairs(idx) do
		out[i] = e[3]
	end
	return out
end

function DodgeController:_pick(pos, vel, v_base, threats)
	local vmax = self.params.max_speed
	local cands = { { v_base[1], v_base[2], v_base[3] }, { 0.0, 0.0, 0.0 } }
	for _, sp in ipairs({ vmax, 0.6 * vmax, 0.3 * vmax }) do
		for _, d in ipairs(DIRS) do
			table.insert(cands, { d[1] * sp, d[2] * sp, d[3] * sp })
		end
	end
	local scored, vd = {}, self._v_dodge
	for _, v in ipairs(cands) do
		local gap, traj = self:_rollout(pos, vel, v, threats)
		local dev = Vec.dist(v, v_base)
		local keep = Vec.dist(v, vd)
		local cost = dev + 0.5 * keep - math.min(math.max(gap, 0.0), 0.6)
		table.insert(scored, { gap = gap, cost = cost, v = v, traj = traj })
	end
	local safe = {}
	for _, s in ipairs(scored) do
		if s.gap >= 0.0 then
			table.insert(safe, s)
		end
	end
	for _, s in ipairs(stable_sorted(safe, function(s) return s.cost end)) do
		if self:_static_ok(s.traj) then
			return s.v
		end
	end
	-- nada seguro: a de maior folga que ao menos nao bate em parede
	for _, s in ipairs(stable_sorted(scored, function(s) return -s.gap end)) do
		if self:_static_ok(s.traj) then
			return s.v
		end
	end
	return { 0.0, 0.0, 0.0 }
end

-- Ancora dentro dos limites (com folga de parede) e numa celula livre.
function DodgeController:_valid_anchor(pos)
	local lo, hi = self.planner.lo, self.planner.hi
	local m = self.drone_radius + self.static_margin
	local a = {}
	for k = 1, 3 do
		a[k] = math.min(math.max(pos[k], lo[k] + m), hi[k] - m)
	end
	if not self.planner:is_free(a) then
		local idx = self.planner:nearest_free_idx(a, 4)
		if idx ~= nil then
			a = self.planner:pos_of(idx[1], idx[2], idx[3])
		end
	end
	return a
end

-- Volta a CRUISE e esquece a ancora (ex.: chegou um novo objetivo).
function DodgeController:reset()
	self.state, self.anchor = CRUISE, nil
	self._v_dodge, self._t_decide, self._t_safe_since = { 0.0, 0.0, 0.0 }, -1e9, nil
	self._ret_path, self._ret_i = nil, 1
end

function DodgeController:_set(t, state, why)
	table.insert(self.log, { math.floor(t * 1000 + 0.5) / 1000, self.state .. "->" .. state .. " " .. why })
	self.state = state
end

-- pos/vel do drone, v_nom = comando da rota (ou zero). Devolve (v_cmd, estado).
function DodgeController:update(t, pos, vel, v_nom)
	local threats = self.tracker:active(t)

	if self.state == CRUISE then
		if #threats == 0 then
			return { v_nom[1], v_nom[2], v_nom[3] }, CRUISE
		end
		local gap = self:_rollout(pos, vel, v_nom, threats)
		if gap >= 0.0 then
			return { v_nom[1], v_nom[2], v_nom[3] }, CRUISE
		end
		self.anchor = self:_valid_anchor(pos)
		self.dodges += 1
		self._v_dodge = { vel[1], vel[2], vel[3] }
		self._t_decide, self._t_safe_since, self._ret_path = -1e9, nil, nil
		self:_set(t, DODGE, string.format("ancora=(%.2f,%.2f,%.2f) folga=%.2f", pos[1], pos[2], pos[3], gap))
	end

	local v_base = self:_return_cmd(pos)
	self.max_detour = math.max(self.max_detour, Vec.dist(pos, self.anchor))

	if self.state == RETURN and Vec.dist(pos, self.anchor) < self.return_tol then
		self:_set(t, CRUISE, "voltou a ancora")
		self.anchor = nil
		return { v_nom[1], v_nom[2], v_nom[3] }, CRUISE
	end

	if t - self._t_decide >= self.decide_period then
		self._t_decide = t
		local gap_base = 1.0
		if #threats > 0 then
			gap_base = self:_rollout(pos, vel, v_base, threats)
		end
		local safe_base = gap_base >= (self.state == RETURN and 0.0 or 0.1)
		local _, traj_base = self:_rollout(pos, vel, v_base, {})
		if safe_base and self:_static_ok(traj_base) then
			if self.state == DODGE then
				if self._t_safe_since == nil then
					self._t_safe_since = t
				end
				if t - self._t_safe_since >= self.hold_time then
					self:_set(t, RETURN, "caminho de volta seguro")
					self._t_safe_since = nil
				end
			end
			self._v_dodge = { v_base[1], v_base[2], v_base[3] }
		else
			self._t_safe_since = nil
			if self.state == RETURN then
				self:_set(t, DODGE, string.format("retorno perigoso folga=%.2f", gap_base))
			end
			self._v_dodge = self:_pick(pos, vel, v_base, threats)
		end
	end
	return self._v_dodge, self.state
end

return Dodge
