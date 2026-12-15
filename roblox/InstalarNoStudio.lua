-- InstalarNoStudio.lua - GERADO por roblox/tools/build_rbxlx.py. Cole TUDO na Barra de Comandos do Studio
-- (View > Command Bar) e tecle Enter. Cria os scripts nos lugares certos. Depois: Play (F5).
local RS = game:GetService('ReplicatedStorage')
local SSS = game:GetService('ServerScriptService')
local SP = game:GetService('StarterPlayer'):WaitForChild('StarterPlayerScripts')
for _, p in ipairs({RS, SSS, SP}) do
	for _, n in ipairs({'SwarmCore', 'SwarmView', 'Setup', 'Sim'}) do
		local old = p:FindFirstChild(n)
		if old then old:Destroy() end
	end
end
local function mk(parent, class, name, source)
	local o = Instance.new(class)
	o.Name = name
	if source then o.Source = source end
	o.Parent = parent
	return o
end
local core = mk(RS, 'Folder', 'SwarmCore')
local view = mk(RS, 'Folder', 'SwarmView')
mk(core, 'ModuleScript', 'Vec', [=====[
--!nonstrict
-- Vec.lua - ajudantes de vetor 3D. Ponto = tabela {x, y, z} (indices 1..3), SEM tipos do Roblox:
-- o nucleo roda igual no Studio e no Luau de linha de comando (testes).
local Vec = {}

function Vec.dist(a, b)
	local dx, dy, dz = a[1] - b[1], a[2] - b[2], a[3] - b[3]
	return math.sqrt(dx * dx + dy * dy + dz * dz)
end

function Vec.norm(a)
	return math.sqrt(a[1] * a[1] + a[2] * a[2] + a[3] * a[3])
end

function Vec.dot(a, b)
	return a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
end

function Vec.cross(a, b)
	return { a[2] * b[3] - a[3] * b[2], a[3] * b[1] - a[1] * b[3], a[1] * b[2] - a[2] * b[1] }
end

function Vec.sub(a, b)
	return { a[1] - b[1], a[2] - b[2], a[3] - b[3] }
end

function Vec.add(a, b)
	return { a[1] + b[1], a[2] + b[2], a[3] + b[3] }
end

function Vec.scale(a, s)
	return { a[1] * s, a[2] * s, a[3] * s }
end

-- a + b * s
function Vec.add_scaled(a, b, s)
	return { a[1] + b[1] * s, a[2] + b[2] * s, a[3] + b[3] * s }
end

function Vec.copy(a)
	return { a[1], a[2], a[3] }
end

-- limita a norma a `limit` (devolve copia)
function Vec.clamp_norm(v, limit)
	local n = math.sqrt(v[1] * v[1] + v[2] * v[2] + v[3] * v[3])
	if n <= limit or n == 0 then
		return { v[1], v[2], v[3] }
	end
	local s = limit / n
	return { v[1] * s, v[2] * s, v[3] * s }
end

-- menor distancia do segmento a-b ao ponto p
function Vec.seg_point_dist(a, b, p)
	local abx, aby, abz = b[1] - a[1], b[2] - a[2], b[3] - a[3]
	local n2 = abx * abx + aby * aby + abz * abz
	local t = 0
	if n2 ~= 0 then
		t = math.max(0, math.min(1, ((p[1] - a[1]) * abx + (p[2] - a[2]) * aby + (p[3] - a[3]) * abz) / n2))
	end
	local dx, dy, dz = a[1] + abx * t - p[1], a[2] + aby * t - p[2], a[3] + abz * t - p[3]
	return math.sqrt(dx * dx + dy * dy + dz * dz)
end

return Vec
]=====])
mk(core, 'ModuleScript', 'Dynamics', [=====[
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
]=====])
mk(core, 'ModuleScript', 'Planner', [=====[
--!nonstrict
-- Planner.lua - A* 3D em grade (porta de planner3d.py). Sem tipos do Roblox: pontos sao {x, y, z}.
-- Obstaculos: Planner.Box(lo, hi) e Planner.Sphere(centro, raio).
-- plan() devolve (caminho) ou (nil, motivo). Motivo "valor: ..." = ponto inicial/final invalido
-- (em Python era ValueError); "sem caminho" = nenhum caminho (em Python, None).
local Vec = if script then require(script.Parent.Vec) else require("./Vec")

local Planner = {}
Planner.__index = Planner

function Planner.Box(lo, hi)
	return { kind = "box", lo = lo, hi = hi }
end

function Planner.Sphere(center, radius)
	return { kind = "sphere", center = center, radius = radius }
end

-- distancia do ponto (x, y, z) ao obstaculo (0 se dentro)
local function obstacle_distance(o, x, y, z)
	if o.kind == "box" then
		local lo, hi = o.lo, o.hi
		local dx = math.max(lo[1] - x, 0, x - hi[1])
		local dy = math.max(lo[2] - y, 0, y - hi[2])
		local dz = math.max(lo[3] - z, 0, z - hi[3])
		return math.sqrt(dx * dx + dy * dy + dz * dz)
	end
	local c = o.center
	local dx, dy, dz = x - c[1], y - c[2], z - c[3]
	return math.max(math.sqrt(dx * dx + dy * dy + dz * dz) - o.radius, 0)
end
Planner.obstacle_distance = obstacle_distance

-- ---------------------------------------------------------------- heap binario (f, contador)
local function heap_push(h, f, c, key)
	local n = #h + 1
	h[n] = { f, c, key }
	while n > 1 do
		local p = n // 2
		local a, b = h[n], h[p]
		if a[1] < b[1] or (a[1] == b[1] and a[2] < b[2]) then
			h[n], h[p] = b, a
			n = p
		else
			break
		end
	end
end

local function heap_pop(h)
	local top = h[1]
	local last = table.remove(h)
	local n = #h
	if n > 0 then
		h[1] = last
		local i = 1
		while true do
			local l, r, m = 2 * i, 2 * i + 1, i
			if l <= n and (h[l][1] < h[m][1] or (h[l][1] == h[m][1] and h[l][2] < h[m][2])) then
				m = l
			end
			if r <= n and (h[r][1] < h[m][1] or (h[r][1] == h[m][1] and h[r][2] < h[m][2])) then
				m = r
			end
			if m == i then
				break
			end
			h[i], h[m] = h[m], h[i]
			i = m
		end
	end
	return top
end

-- ---------------------------------------------------------------- planejador
local OFFSETS = {}
for dx = -1, 1 do
	for dy = -1, 1 do
		for dz = -1, 1 do
			if not (dx == 0 and dy == 0 and dz == 0) then
				table.insert(OFFSETS, { dx, dy, dz, math.sqrt(dx * dx + dy * dy + dz * dz) })
			end
		end
	end
end

function Planner.new(bounds_min, bounds_max, resolution, drone_radius, safety)
	local self = setmetatable({}, Planner)
	self.lo = { bounds_min[1], bounds_min[2], bounds_min[3] }
	self.hi = { bounds_max[1], bounds_max[2], bounds_max[3] }
	self.res = resolution or 0.5
	self.drone_radius = drone_radius or 0.3
	self.margin = self.drone_radius + (safety or 0.2)
	self.obstacles = {}
	self.shape = {}
	for k = 1, 3 do
		self.shape[k] = math.floor((self.hi[k] - self.lo[k]) / self.res) + 1
	end
	self._free_cache = {}
	return self
end

function Planner:add_obstacle(o)
	table.insert(self.obstacles, o)
	self._free_cache = {}
end

function Planner:clear_cache()
	self._free_cache = {}
end

function Planner:in_bounds(p)
	local lo, hi = self.lo, self.hi
	return lo[1] <= p[1] and p[1] <= hi[1] and lo[2] <= p[2] and p[2] <= hi[2] and lo[3] <= p[3] and p[3] <= hi[3]
end

function Planner:_free_xyz(x, y, z)
	local lo, hi = self.lo, self.hi
	if x < lo[1] or x > hi[1] or y < lo[2] or y > hi[2] or z < lo[3] or z > hi[3] then
		return false
	end
	local m = self.margin
	for _, o in ipairs(self.obstacles) do
		if obstacle_distance(o, x, y, z) <= m then
			return false
		end
	end
	return true
end

function Planner:is_free(p)
	return self:_free_xyz(p[1], p[2], p[3])
end

-- distancia ao obstaculo mais proximo (math.huge se nao ha)
function Planner:clearance(p)
	local best = math.huge
	for _, o in ipairs(self.obstacles) do
		local d = obstacle_distance(o, p[1], p[2], p[3])
		if d < best then
			best = d
		end
	end
	return best
end

function Planner:segment_free(a, b)
	local n = math.max(1, math.ceil(Vec.dist(a, b) / (self.res / 2)))
	for i = 0, n do
		local t = i / n
		if not self:_free_xyz(a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t, a[3] + (b[3] - a[3]) * t) then
			return false
		end
	end
	return true
end

-- ---- grade: indice {i, j, k} 0-based <-> ponto; chave inteira para tabelas
function Planner:pos_of(i, j, k)
	return { self.lo[1] + i * self.res, self.lo[2] + j * self.res, self.lo[3] + k * self.res }
end

-- round() do Python: meio vai para o par (igual ao original, para os caminhos baterem)
local function py_round(x)
	local f = math.floor(x)
	local d = x - f
	if d < 0.5 then
		return f
	elseif d > 0.5 then
		return f + 1
	end
	return if f % 2 == 0 then f else f + 1
end

function Planner:idx_of(p)
	local out = {}
	for k = 1, 3 do
		local v = py_round((p[k] - self.lo[k]) / self.res)
		out[k] = math.min(math.max(v, 0), self.shape[k] - 1)
	end
	return out
end

function Planner:_key(i, j, k)
	return (k * self.shape[2] + j) * self.shape[1] + i
end

function Planner:_node_free(i, j, k)
	local key = self:_key(i, j, k)
	local v = self._free_cache[key]
	if v == nil then
		v = self:_free_xyz(self.lo[1] + i * self.res, self.lo[2] + j * self.res, self.lo[3] + k * self.res)
		self._free_cache[key] = v
	end
	return v
end

-- celula livre mais proxima de p (busca num cubo de `radius` celulas). Devolve {i, j, k} ou nil.
function Planner:nearest_free_idx(p, radius)
	radius = radius or 2
	local c = self:idx_of(p)
	local shape, best, best_d = self.shape, nil, math.huge
	for dx = -radius, radius do
		for dy = -radius, radius do
			for dz = -radius, radius do
				local i, j, k = c[1] + dx, c[2] + dy, c[3] + dz
				if i >= 0 and i < shape[1] and j >= 0 and j < shape[2] and k >= 0 and k < shape[3] and self:_node_free(i, j, k) then
					local q = self:pos_of(i, j, k)
					local d = Vec.dist(q, p)
					if d < best_d then
						best, best_d = { i, j, k }, d
					end
				end
			end
		end
	end
	return best
end

function Planner:plan(start, goal, smooth, max_expansions)
	if smooth == nil then
		smooth = true
	end
	max_expansions = max_expansions or 500000
	if not self:is_free(start) then
		local idx = self:nearest_free_idx(start, 4) -- ex.: drone encostado na borda depois de um desvio
		if idx == nil then
			return nil, "valor: ponto inicial fora dos limites ou perto demais de um obstaculo"
		end
		start = self:pos_of(idx[1], idx[2], idx[3])
	end
	if not self:is_free(goal) then
		return nil, "valor: ponto final fora dos limites ou perto demais de um obstaculo"
	end
	local s_idx, g_idx = self:nearest_free_idx(start), self:nearest_free_idx(goal)
	if s_idx == nil or g_idx == nil then
		return nil, "sem caminho"
	end

	local shape = self.shape
	local nx, ny, nz = shape[1], shape[2], shape[3]
	local s_key, g_key = self:_key(s_idx[1], s_idx[2], s_idx[3]), self:_key(g_idx[1], g_idx[2], g_idx[3])
	local goal_pos = self:pos_of(g_idx[1], g_idx[2], g_idx[3])
	local gx, gy, gz = goal_pos[1], goal_pos[2], goal_pos[3]
	local lo, res = self.lo, self.res

	local heap, counter = {}, 0
	heap_push(heap, 0.0, counter, s_key)
	local g_cost, parent, closed = { [s_key] = 0.0 }, { [s_key] = false }, {}
	local found, expansions = false, 0
	while #heap > 0 do
		local cur = heap_pop(heap)[3]
		if not closed[cur] then
			if cur == g_key then
				found = true
				break
			end
			closed[cur] = true
			expansions += 1
			if expansions > max_expansions then
				return nil, "sem caminho"
			end
			local ci = cur % nx
			local cj = (cur // nx) % ny
			local ck = cur // (nx * ny)
			local cx, cy, cz = lo[1] + ci * res, lo[2] + cj * res, lo[3] + ck * res
			for _, d in ipairs(OFFSETS) do
				local i, j, k = ci + d[1], cj + d[2], ck + d[3]
				if i >= 0 and i < nx and j >= 0 and j < ny and k >= 0 and k < nz then
					local nb = (k * ny + j) * nx + i
					if not closed[nb] and self:_node_free(i, j, k) then
						local px, py, pz = lo[1] + i * res, lo[2] + j * res, lo[3] + k * res
						-- ponto medio basta: extremos e meio livres com margem >= raio + 0.22 m => aresta (<= 0.87 m) livre
						if self:_free_xyz((cx + px) / 2, (cy + py) / 2, (cz + pz) / 2) then
							local new_g = g_cost[cur] + d[4] * res
							local old = g_cost[nb]
							if old == nil or new_g < old then
								g_cost[nb] = new_g
								parent[nb] = cur
								local hx, hy, hz = px - gx, py - gy, pz - gz
								counter += 1
								heap_push(heap, new_g + math.sqrt(hx * hx + hy * hy + hz * hz), counter, nb)
							end
						end
					end
				end
			end
		end
	end
	if not found then
		return nil, "sem caminho"
	end

	local nodes, cur = {}, g_key
	while cur do
		local ci = cur % nx
		local cj = (cur // nx) % ny
		local ck = cur // (nx * ny)
		table.insert(nodes, self:pos_of(ci, cj, ck))
		cur = parent[cur]
	end
	local path = { { start[1], start[2], start[3] } }
	for i = #nodes, 1, -1 do
		table.insert(path, nodes[i])
	end
	table.insert(path, { goal[1], goal[2], goal[3] })
	path = Planner.dedupe(path)
	if smooth then
		path = self:_smooth(path)
	end
	return path
end

-- liga direto quando a linha esta livre
function Planner:_smooth(path)
	local out, i = { path[1] }, 1
	while i < #path do
		local j = #path
		while j > i + 1 and not self:segment_free(path[i], path[j]) do
			j -= 1
		end
		table.insert(out, path[j])
		i = j
	end
	return out
end

function Planner.dedupe(path, eps)
	eps = eps or 1e-6
	local out = { path[1] }
	for i = 2, #path do
		if Vec.dist(path[i], out[#out]) > eps then
			table.insert(out, path[i])
		end
	end
	return out
end

function Planner.path_length(path)
	local s = 0
	for i = 1, #path - 1 do
		s += Vec.dist(path[i], path[i + 1])
	end
	return s
end

-- ---------------------------------------------------------------- seguidor de waypoints
local function project_t(a, b, p)
	local abx, aby, abz = b[1] - a[1], b[2] - a[2], b[3] - a[3]
	local denom = abx * abx + aby * aby + abz * abz
	if denom == 0 then
		return 1.0
	end
	return ((p[1] - a[1]) * abx + (p[2] - a[2]) * aby + (p[3] - a[3]) * abz) / denom
end

local WaypointFollower = {}
WaypointFollower.__index = WaypointFollower
Planner.WaypointFollower = WaypointFollower

function WaypointFollower.new(path, lookahead, arrive_tol)
	local self = setmetatable({}, WaypointFollower)
	if #path > 1 then
		self.path = path
	else
		self.path = { path[1], path[1] }
	end
	self.lookahead = lookahead or 1.0
	self.arrive_tol = arrive_tol or 0.3
	self.i = 1 -- indice (1-based) do segmento atual: path[i] -> path[i+1]
	return self
end

function WaypointFollower:done(pos)
	return Vec.dist(pos, self.path[#self.path]) < self.arrive_tol
end

function WaypointFollower:target(pos)
	local path = self.path
	while self.i < #path - 1 and project_t(path[self.i], path[self.i + 1], pos) >= 1.0 do
		self.i += 1
	end
	local a, b = path[self.i], path[self.i + 1]
	local t = math.min(math.max(project_t(a, b, pos), 0.0), 1.0)
	local point = { a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t, a[3] + (b[3] - a[3]) * t }
	local remaining, seg = self.lookahead, self.i
	while true do
		local e = path[seg + 1]
		local d = Vec.dist(point, e)
		if d >= remaining and d > 0 then
			local f = remaining / d
			return { point[1] + (e[1] - point[1]) * f, point[2] + (e[2] - point[2]) * f, point[3] + (e[3] - point[3]) * f }
		end
		remaining -= d
		point = e
		seg += 1
		if seg >= #path then
			return { path[#path][1], path[#path][2], path[#path][3] }
		end
	end
end

return Planner
]=====])
mk(core, 'ModuleScript', 'Orca', [=====[
--!nonstrict
-- Orca.lua - separacao reciproca 3D (ORCA, RVO2-3D), porta de orca.py.
-- Vizinho = { p = posicao RELATIVA (vizinho - eu), v = velocidade dele, radius = raio somado,
--             alpha = parte do esforco que EU assumo (0.5 reciproco, 1.0 se o vizinho nao reage) }
-- walls = lista de { n, c }: restricao DURA v . n >= c (n unitario, aponta para fora do obstaculo).
local Vec = if script then require(script.Parent.Vec) else require("./Vec")

local Orca = {}

Orca.WALL_WEIGHT = 5.0 -- violar uma parede e pior que violar um vizinho

local dot, cross, sub, add_scaled, norm = Vec.dot, Vec.cross, Vec.sub, Vec.add_scaled, Vec.norm

-- Direcao lateral unitaria a p, IMPAR em p (side(-p) = -side(p)): num frente a frente exato os dois
-- desviam para lados opostos em vez de travar.
local function side(p)
	local s = cross(p, { 0.0, 0.0, 1.0 })
	local n = norm(s)
	if n < 1e-6 * math.max(norm(p), 1e-9) then
		s = cross(p, { 1.0, 0.0, 0.0 })
		n = norm(s)
	end
	return { s[1] / n, s[2] / n, s[3] / n }
end

-- Menor mudanca u na velocidade relativa que evita a colisao. Devolve u, n (n unitario).
function Orca.orca_plane(p, v_rel, radius, tau, dt_overlap)
	dt_overlap = dt_overlap or 0.4
	local dist2 = dot(p, p)
	local r2 = radius * radius
	local u, n
	if dist2 > r2 then
		local w = sub(v_rel, { p[1] / tau, p[2] / tau, p[3] / tau })
		local wl2 = dot(w, w)
		local d1 = dot(w, p)
		if d1 < 0.0 and d1 * d1 > r2 * wl2 then -- projeta na calota (corte do cone)
			local wl = math.sqrt(wl2)
			n = { w[1] / wl, w[2] / wl, w[3] / wl }
			local k = radius / tau - wl
			u = { n[1] * k, n[2] * k, n[3] * k }
		else -- projeta na superficie do cone
			local a = dist2
			local b = dot(p, v_rel)
			local cr = cross(p, v_rel)
			local c = dot(v_rel, v_rel) - dot(cr, cr) / (dist2 - r2)
			local t = (b + math.sqrt(math.max(b * b - a * c, 0.0))) / a
			local w2 = sub(v_rel, { t * p[1], t * p[2], t * p[3] })
			local wl = norm(w2)
			if wl < 1e-6 then -- v_rel no eixo: qualquer lado serve, escolhe um
				local d = math.sqrt(dist2)
				local sin_t = radius / d
				local cos_t = math.sqrt(math.max(1.0 - sin_t * sin_t, 0.0))
				local sd = side(p)
				n = {
					cos_t * sd[1] - sin_t * p[1] / d,
					cos_t * sd[2] - sin_t * p[2] / d,
					cos_t * sd[3] - sin_t * p[3] / d,
				}
				wl = 0.0
			else
				n = { w2[1] / wl, w2[2] / wl, w2[3] / wl }
			end
			local k = radius * t - wl
			u = { n[1] * k, n[2] * k, n[3] * k }
		end
	else -- ja encostados: afasta rapido
		local w = sub(v_rel, { p[1] / dt_overlap, p[2] / dt_overlap, p[3] / dt_overlap })
		local wl = norm(w)
		if wl < 1e-6 then
			local d = math.sqrt(dist2)
			if d > 1e-9 then
				n = { -p[1] / d, -p[2] / d, -p[3] / d }
			else
				n = { 1.0, 0.0, 0.0 }
			end
			wl = 0.0
		else
			n = { w[1] / wl, w[2] / wl, w[3] / wl }
		end
		local k = radius / dt_overlap - wl
		u = { n[1] * k, n[2] * k, n[3] * k }
	end
	return u, n
end
Orca._side = side

local function clip(v, vmax)
	local n = norm(v)
	if n <= vmax or n < 1e-12 then
		return v
	end
	return { v[1] * vmax / n, v[2] * vmax / n, v[3] * vmax / n }
end

-- Desempate: vizinho mais proximo NA FRENTE da velocidade desejada e eu me aproximo dele -> inclina
-- a velocidade desejada para o lado (lado impar em p: um par se separa em lados opostos).
function Orca.unstick(v_pref, neighbors, near, cos_min, close_min, gain)
	near, cos_min, close_min, gain = near or 3.8, cos_min or 0.9, close_min or 0.3, gain or 0.3
	local vp_n = norm(v_pref)
	if vp_n < 1e-6 then
		return v_pref
	end
	local best_d, best_p = nil, nil
	for _, nb in ipairs(neighbors) do
		local d = norm(nb.p)
		if d >= 1e-9 and d <= near then
			local cs = dot(v_pref, nb.p) / (vp_n * d)
			local closing = dot(sub(v_pref, nb.v), nb.p) / d
			if cs > cos_min and closing > close_min and (best_d == nil or d < best_d) then
				best_d, best_p = d, nb.p
			end
		end
	end
	if best_p == nil then
		return v_pref
	end
	return add_scaled(v_pref, side(best_p), gain * vp_n)
end

-- Velocidade mais perto de v_pref que respeita todos os planos ORCA (e |v| <= vmax).
-- diag (tabela opcional): recebe diag.viol_nb = quanto a resposta ainda invade os planos dos PRIMEIROS
-- diag.n vizinhos (> 0 = nao ha velocidade livre: quem chama pode preferir frear a espremer).
function Orca.orca_velocity(v_own, v_pref, vmax, neighbors, tau, iters, dt_overlap, walls, diag)
	tau, iters, dt_overlap, walls = tau or 2.0, iters or 40, dt_overlap or 0.4, walls or {}
	local planes = {}
	for _, nb in ipairs(neighbors) do
		local v_rel = sub(v_own, nb.v)
		local u, n = Orca.orca_plane(nb.p, v_rel, nb.radius, tau, dt_overlap)
		planes[#planes + 1] = { add_scaled(v_own, u, nb.alpha), n, 1.0 }
	end
	for _, w in ipairs(walls) do
		local n, c = w[1], w[2]
		planes[#planes + 1] = { { c * n[1], c * n[2], c * n[3] }, n, Orca.WALL_WEIGHT }
	end
	v_pref = Orca.unstick(v_pref, neighbors)
	local v = clip({ v_pref[1], v_pref[2], v_pref[3] }, vmax)
	if #planes == 0 then
		return v
	end
	local n_nb = #neighbors
	if diag and diag.n then
		n_nb = diag.n
	end
	local best, best_viol = v, math.huge
	for _ = 1, iters do
		for _, pl in ipairs(planes) do
			local pt, n = pl[1], pl[2]
			local s = (v[1] - pt[1]) * n[1] + (v[2] - pt[2]) * n[2] + (v[3] - pt[3]) * n[3]
			if s < 0.0 then
				v = { v[1] - n[1] * s, v[2] - n[2] * s, v[3] - n[3] * s }
			end
		end
		v = clip(v, vmax)
		local viol = 0.0
		for _, pl in ipairs(planes) do
			local pt, n = pl[1], pl[2]
			local s = (v[1] - pt[1]) * n[1] + (v[2] - pt[2]) * n[2] + (v[3] - pt[3]) * n[3]
			local x = pl[3] * math.max(0.0, -s)
			if x > viol then
				viol = x
			end
		end
		if viol < best_viol then
			best, best_viol = v, viol
		end
		if viol < 1e-4 then
			if diag then
				diag.viol_nb = 0.0
			end
			return v
		end
	end
	if diag then
		local m = 0.0
		for i = 1, math.min(n_nb, #planes) do
			local pt, n = planes[i][1], planes[i][2]
			local s = (best[1] - pt[1]) * n[1] + (best[2] - pt[2]) * n[2] + (best[3] - pt[3]) * n[3]
			m = math.max(m, math.max(0.0, -s))
		end
		diag.viol_nb = m
	end
	return best
end

return Orca
]=====])
mk(core, 'ModuleScript', 'Rng', [=====[
--!nonstrict
-- Rng.lua - gerador pseudo-aleatorio puro e deterministico (Park-Miller, exato em double).
-- Nao e o Mersenne Twister do Python: as sequencias de bolas/ruido NAO sao iguais as do Python, so
-- o comportamento estatistico (os testes comparam resultados, nao a mesma sequencia de lancamentos).
local Rng = {}
Rng.__index = Rng

local M, A = 2147483647, 16807

function Rng.new(seed)
	local self = setmetatable({}, Rng)
	local s = math.floor(math.abs(seed)) % M
	if s == 0 then
		s = 1
	end
	self.s = s
	for _ = 1, 5 do -- descarta as primeiras saidas (sementes pequenas)
		self:random()
	end
	return self
end

-- uniforme em (0, 1)
function Rng:random()
	self.s = (self.s * A) % M
	return self.s / M
end

function Rng:uniform(a, b)
	return a + (b - a) * self:random()
end

-- inteiro em [0, n)
function Rng:randrange(n)
	return math.floor(self:random() * n) % n
end

function Rng:choice(list)
	return list[self:randrange(#list) + 1]
end

function Rng:gauss(mu, sigma)
	local u1, u2 = self:random(), self:random()
	return mu + sigma * math.sqrt(-2.0 * math.log(u1)) * math.cos(2.0 * math.pi * u2)
end

return Rng
]=====])
mk(core, 'ModuleScript', 'Threats', [=====[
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
]=====])
mk(core, 'ModuleScript', 'Dodge', [=====[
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
]=====])
mk(core, 'ModuleScript', 'SceneData', [=====[
--!nonstrict
-- SceneData.lua - GERADO por roblox/tools/gen_scene.py (nao edite a mao).
-- Mapas e parametros iguais aos de scene_config.py / scene_brutalist.py. Unidades: metros, Z para cima.
return {
	config = {
		bounds_min = {0.0, 0.0, 0.0},
		bounds_max = {20.0, 20.0, 8.0},
		start = {1.0, 1.0, 1.5},
		goal = {18.0, 18.0, 3.0},
		resolution = 0.5,
		drone_radius = 0.35,
		safety = 0.45,
	},
	maps = {
		padrao = {
			{ name = "parede_1", kind = "box", lo = {7.0, 0.0, 0.0}, hi = {8.0, 12.0, 8.0} },
			{ name = "muro_baixo", kind = "box", lo = {12.0, 8.0, 0.0}, hi = {13.0, 20.0, 3.0} },
			{ name = "pilar_1", kind = "box", lo = {3.0, 4.0, 0.0}, hi = {4.0, 5.0, 7.0} },
			{ name = "pilar_2", kind = "box", lo = {4.5, 9.0, 0.0}, hi = {5.5, 10.0, 7.0} },
			{ name = "pilar_3", kind = "box", lo = {15.0, 3.0, 0.0}, hi = {16.0, 4.0, 6.0} },
			{ name = "esfera_1", kind = "sphere", center = {10.0, 14.0, 4.0}, radius = 1.5 },
			{ name = "esfera_2", kind = "sphere", center = {16.0, 12.0, 3.0}, radius = 1.2 },
			{ name = "esfera_3", kind = "sphere", center = {10.0, 5.0, 2.5}, radius = 1.3 },
		},
		brutalista = {
			{ name = "muro_porta_a", kind = "box", lo = {0.0, 9.5, 0.0}, hi = {8.0, 10.5, 8.0} },
			{ name = "muro_porta_b", kind = "box", lo = {11.5, 9.5, 0.0}, hi = {20.0, 10.5, 8.0} },
			{ name = "coluna_fixa_a", kind = "box", lo = {3.8999999999999995, 3.8999999999999995, 0.0}, hi = {5.3, 5.3, 8.0} },
			{ name = "espinho_chao_fixo_b_d0", kind = "box", lo = {6.0, 6.0, 0.0}, hi = {7.6, 7.6, 2.5} },
			{ name = "espinho_chao_fixo_b_d1", kind = "box", lo = {6.304, 6.304, 2.5}, hi = {7.295999999999999, 7.295999999999999, 5.0} },
			{ name = "espinho_chao_fixo_b_d2", kind = "box", lo = {6.56, 6.56, 5.0}, hi = {7.04, 7.04, 7.5} },
			{ name = "espinho_teto_fixo_c_d0", kind = "box", lo = {12.959999999999999, 12.959999999999999, 1.5}, hi = {13.44, 13.44, 3.6666666666666665} },
			{ name = "espinho_teto_fixo_c_d1", kind = "box", lo = {12.703999999999999, 12.703999999999999, 3.6666666666666665}, hi = {13.696, 13.696, 5.833333333333333} },
			{ name = "espinho_teto_fixo_c_d2", kind = "box", lo = {12.399999999999999, 12.399999999999999, 5.833333333333333}, hi = {14.0, 14.0, 8.0} },
			{ name = "coluna_fixa_d", kind = "box", lo = {14.8, 14.8, 0.0}, hi = {16.0, 16.0, 8.0} },
			{ name = "espinho_chao_0_d0", kind = "box", lo = {0.8522244446335988, 4.908419802627463, 0.0}, hi = {1.6522244446335987, 5.708419802627463, 2.5} },
			{ name = "espinho_chao_0_d1", kind = "box", lo = {1.0042244446335988, 5.060419802627463, 2.5}, hi = {1.5002244446335988, 5.556419802627463, 5.0} },
			{ name = "espinho_chao_0_d2", kind = "box", lo = {1.1322244446335987, 5.188419802627463, 5.0}, hi = {1.372224444633599, 5.428419802627463, 7.5} },
			{ name = "espinho_teto_1_d0", kind = "box", lo = {8.716554044753375, 12.834199176969436, 1.5}, hi = {9.226554044753376, 13.344199176969438, 3.6666666666666665} },
			{ name = "espinho_teto_1_d1", kind = "box", lo = {8.444554044753376, 12.562199176969438, 3.6666666666666665}, hi = {9.498554044753375, 13.616199176969436, 5.833333333333333} },
			{ name = "espinho_teto_1_d2", kind = "box", lo = {8.121554044753376, 12.239199176969437, 5.833333333333333}, hi = {9.821554044753375, 13.939199176969437, 8.0} },
			{ name = "coluna_2", kind = "box", lo = {4.25491854489071, 0.37773305518543465, 0.0}, hi = {5.25491854489071, 1.3777330551854345, 8.0} },
			{ name = "espinho_chao_3_d0", kind = "box", lo = {9.962289162208906, 6.25498175586604, 0.0}, hi = {10.962289162208906, 7.25498175586604, 1.5} },
			{ name = "espinho_chao_3_d1", kind = "box", lo = {10.152289162208906, 6.44498175586604, 1.5}, hi = {10.772289162208907, 7.0649817558660395, 3.0} },
			{ name = "espinho_chao_3_d2", kind = "box", lo = {10.312289162208906, 6.6049817558660395, 3.0}, hi = {10.612289162208906, 6.90498175586604, 4.5} },
			{ name = "espinho_teto_4_d0", kind = "box", lo = {18.578070087663264, 4.555329248440603, 2.5}, hi = {18.87807008766326, 4.855329248440603, 4.333333333333333} },
			{ name = "espinho_teto_4_d1", kind = "box", lo = {18.418070087663263, 4.3953292484406035, 4.333333333333333}, hi = {19.03807008766326, 5.015329248440603, 6.166666666666666} },
			{ name = "espinho_teto_4_d2", kind = "box", lo = {18.228070087663262, 4.205329248440603, 6.166666666666666}, hi = {19.228070087663262, 5.205329248440603, 8.0} },
			{ name = "espinho_chao_5_d0", kind = "box", lo = {13.099497717993122, 18.55818498342435, 0.0}, hi = {13.899497717993123, 19.358184983424348, 2.0} },
			{ name = "espinho_chao_5_d1", kind = "box", lo = {13.251497717993123, 18.710184983424348, 2.0}, hi = {13.747497717993122, 19.20618498342435, 4.0} },
			{ name = "espinho_chao_5_d2", kind = "box", lo = {13.379497717993123, 18.838184983424348, 4.0}, hi = {13.619497717993122, 19.07818498342435, 6.0} },
			{ name = "espinho_chao_6_d0", kind = "box", lo = {0.8807518728209941, 16.760508107619117, 0.0}, hi = {2.180751872820994, 18.060508107619114, 2.5} },
			{ name = "espinho_chao_6_d1", kind = "box", lo = {1.127751872820994, 17.007508107619117, 2.5}, hi = {1.9337518728209941, 17.813508107619114, 5.0} },
			{ name = "espinho_chao_6_d2", kind = "box", lo = {1.335751872820994, 17.215508107619115, 5.0}, hi = {1.7257518728209942, 17.605508107619116, 7.5} },
			{ name = "espinho_teto_7_d0", kind = "box", lo = {5.6920789888890715, 16.820542340290405, 1.5}, hi = {5.992078988889072, 17.120542340290402, 3.6666666666666665} },
			{ name = "espinho_teto_7_d1", kind = "box", lo = {5.532078988889072, 16.660542340290405, 3.6666666666666665}, hi = {6.1520789888890715, 17.280542340290403, 5.833333333333333} },
			{ name = "espinho_teto_7_d2", kind = "box", lo = {5.342078988889072, 16.470542340290404, 5.833333333333333}, hi = {6.342078988889072, 17.470542340290404, 8.0} },
			{ name = "coluna_8", kind = "box", lo = {12.697404502368856, 2.9673492226482074, 0.0}, hi = {14.397404502368856, 4.667349222648207, 8.0} },
			{ name = "espinho_chao_9_d0", kind = "box", lo = {4.817265515099293, 11.567172921537495, 0.0}, hi = {5.617265515099294, 12.367172921537495, 1.5} },
			{ name = "espinho_chao_9_d1", kind = "box", lo = {4.969265515099293, 11.719172921537496, 1.5}, hi = {5.4652655150992935, 12.215172921537494, 3.0} },
			{ name = "espinho_chao_9_d2", kind = "box", lo = {5.097265515099293, 11.847172921537496, 3.0}, hi = {5.337265515099293, 12.087172921537494, 4.5} },
			{ name = "espinho_teto_10_d0", kind = "box", lo = {13.701639418563621, 7.730752168922888, 1.5}, hi = {14.211639418563623, 8.240752168922889, 3.6666666666666665} },
			{ name = "espinho_teto_10_d1", kind = "box", lo = {13.429639418563623, 7.458752168922888, 3.6666666666666665}, hi = {14.483639418563621, 8.512752168922887, 5.833333333333333} },
			{ name = "espinho_teto_10_d2", kind = "box", lo = {13.106639418563622, 7.135752168922888, 5.833333333333333}, hi = {14.806639418563622, 8.835752168922888, 8.0} },
			{ name = "espinho_chao_11_d0", kind = "box", lo = {2.743504383619889, 7.385540087710278, 0.0}, hi = {3.5435043836198887, 8.185540087710278, 2.5} },
			{ name = "espinho_chao_11_d1", kind = "box", lo = {2.8955043836198886, 7.537540087710278, 2.5}, hi = {3.391504383619889, 8.033540087710278, 5.0} },
			{ name = "espinho_chao_11_d2", kind = "box", lo = {3.0235043836198887, 7.665540087710278, 5.0}, hi = {3.263504383619889, 7.905540087710278, 7.5} },
			{ name = "espinho_chao_12_d0", kind = "box", lo = {9.955893618553297, 16.58724964742147, 0.0}, hi = {11.255893618553298, 17.887249647421466, 2.0} },
			{ name = "espinho_chao_12_d1", kind = "box", lo = {10.202893618553297, 16.83424964742147, 2.0}, hi = {11.008893618553298, 17.640249647421467, 4.0} },
			{ name = "espinho_chao_12_d2", kind = "box", lo = {10.410893618553297, 17.042249647421468, 4.0}, hi = {10.800893618553298, 17.432249647421468, 6.0} },
			{ name = "espinho_teto_13_d0", kind = "box", lo = {17.790965289253844, 11.92834250712656, 1.5}, hi = {18.030965289253846, 12.168342507126559, 3.6666666666666665} },
			{ name = "espinho_teto_13_d1", kind = "box", lo = {17.662965289253844, 11.80034250712656, 3.6666666666666665}, hi = {18.158965289253846, 12.296342507126559, 5.833333333333333} },
			{ name = "espinho_teto_13_d2", kind = "box", lo = {17.510965289253846, 11.648342507126559, 5.833333333333333}, hi = {18.310965289253843, 12.44834250712656, 8.0} },
			{ name = "coluna_14", kind = "box", lo = {15.716423167365944, 0.2760299898772268, 0.0}, hi = {17.416423167365945, 1.9760299898772269, 8.0} },
			{ name = "espinho_chao_15_d0", kind = "box", lo = {9.183526047570165, 2.3063979154310568, 0.0}, hi = {10.183526047570165, 3.3063979154310568, 2.5} },
			{ name = "espinho_chao_15_d1", kind = "box", lo = {9.373526047570165, 2.4963979154310567, 2.5}, hi = {9.993526047570166, 3.116397915431057, 5.0} },
			{ name = "espinho_chao_15_d2", kind = "box", lo = {9.533526047570165, 2.656397915431057, 5.0}, hi = {9.833526047570166, 2.9563979154310567, 7.5} },
			{ name = "espinho_teto_16_d0", kind = "box", lo = {1.5648453411980687, 12.312643362070231, 2.5}, hi = {1.8648453411980686, 12.612643362070232, 4.333333333333333} },
			{ name = "espinho_teto_16_d1", kind = "box", lo = {1.4048453411980686, 12.152643362070231, 4.333333333333333}, hi = {2.0248453411980685, 12.772643362070232, 6.166666666666666} },
			{ name = "espinho_teto_16_d2", kind = "box", lo = {1.2148453411980686, 11.962643362070231, 6.166666666666666}, hi = {2.2148453411980684, 12.962643362070231, 8.0} },
			{ name = "espinho_chao_17_d0", kind = "box", lo = {17.211277764679327, 7.492245420979625, 0.0}, hi = {18.511277764679324, 8.792245420979626, 2.0} },
			{ name = "espinho_chao_17_d1", kind = "box", lo = {17.458277764679327, 7.739245420979625, 2.0}, hi = {18.264277764679324, 8.545245420979626, 4.0} },
			{ name = "espinho_chao_17_d2", kind = "box", lo = {17.666277764679325, 7.947245420979625, 4.0}, hi = {18.056277764679326, 8.337245420979626, 6.0} },
		},
	},
}
]=====])
mk(core, 'ModuleScript', 'Swarm', [=====[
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
]=====])
mk(view, 'ModuleScript', 'Config', [=====[
--!nonstrict
-- Config.lua - ajustes da parte visual (Roblox). A simulacao em si usa metros; aqui so a escala e a cara.
return {
	STUDS_PER_M = 4, -- 1 m da simulacao = 4 studs (mapa 20x20x8 m = 80x80x32 studs)
	ORIGIN = { 0, 0, 0 }, -- studs: onde fica o ponto (0, 0, 0) da simulacao
	DT = 1 / 60, -- passo fixo da simulacao (igual ao Python)
	MAX_STEPS_PER_FRAME = 12, -- limite para nao travar se o PC for lento (a simulacao "atrasa" em vez de congelar)
	START = { map = "brutalista", n = 4, throw = true, speed = 1.0, alt = 3.0, hold = false },
	SPEEDS = { 0.5, 1.0, 2.0, 4.0 },
	DRONE_COLORS = {
		{ 255, 90, 90 }, { 90, 200, 255 }, { 255, 215, 80 }, { 120, 235, 130 }, { 220, 140, 255 }, { 255, 160, 70 },
	},
	CSV_EVERY_S = 0.5, -- telemetria gravada a cada 0,5 s de simulacao
	CSV_MAX_ROWS = 30000,
}
]=====])
mk(view, 'ModuleScript', 'World', [=====[
--!nonstrict
-- World.lua - desenha a simulacao no Roblox (mapa, drones, bolas, rotas). So VISUAL: nao decide nada.
-- Convencao de eixos: simulacao (x, y, z) com z para cima  ->  Roblox (x, z, -y) com Y para cima.
-- (rotacao propria, sem espelhar: a esquerda/direita do mapa e a mesma do Python.)
-- Sem `require`: recebe tudo que precisa por parametro. Usa so a API basica do Roblox (Part, Folder, Billboard).
local World = {}
World.__index = World

local function rgb(c)
	return Color3.fromRGB(c[1], c[2], c[3])
end

function World.new(cfg, parent)
	local self = setmetatable({}, World)
	self.cfg = cfg
	self.S = cfg.STUDS_PER_M
	self.origin = Vector3.new(cfg.ORIGIN[1], cfg.ORIGIN[2], cfg.ORIGIN[3])
	self.root = Instance.new("Folder")
	self.root.Name = "DroneSwarmWorld"
	self.root.Parent = parent
	self.static = Instance.new("Folder")
	self.static.Name = "Mapa"
	self.static.Parent = self.root
	self.dyn = Instance.new("Folder")
	self.dyn.Name = "Dinamico"
	self.dyn.Parent = self.root
	self.drones, self.balls, self.paths, self.pathRef = {}, {}, {}, {}
	self.spin = 0
	return self
end

-- ponto da simulacao {x, y, z} (m) -> Vector3 do Roblox (studs)
function World:toWorld(p)
	local S = self.S
	return self.origin + Vector3.new(p[1] * S, p[3] * S, -p[2] * S)
end

-- Vector3 (studs) -> ponto da simulacao {x, y, z} (m)
function World:toSim(v)
	local S, d = self.S, v - self.origin
	return { d.X / S, -d.Z / S, d.Y / S }
end

-- vetor da simulacao -> vetor do Roblox (so a rotacao, sem escala)
local function mapVec(v)
	return Vector3.new(v.X, v.Z, -v.Y)
end

-- CFrame de um drone a partir de (roll, pitch, yaw) em graus, na ordem XYZ do Python (R = Rz Ry Rx)
function World.attitudeCFrame(posWorld, rollDeg, pitchDeg, yawDeg)
	local R = CFrame.Angles(0, 0, math.rad(yawDeg)) * CFrame.Angles(0, math.rad(pitchDeg), 0) * CFrame.Angles(math.rad(rollDeg), 0, 0)
	local front = mapVec(R.RightVector) -- eixo x do corpo (frente)
	local up = mapVec(-R.LookVector) -- eixo z do corpo (cima)
	local right = front:Cross(up)
	return CFrame.fromMatrix(posWorld, right, up)
end

function World:_part(parent, size, cf, color, opts)
	opts = opts or {}
	local p = Instance.new("Part")
	p.Anchored = true
	p.CanCollide = false
	p.CanTouch = false
	p.CanQuery = false
	p.CastShadow = opts.shadow ~= false
	p.TopSurface = Enum.SurfaceType.Smooth
	p.BottomSurface = Enum.SurfaceType.Smooth
	p.Size = size
	p.CFrame = cf
	p.Color = color
	p.Material = opts.material or Enum.Material.SmoothPlastic
	p.Transparency = opts.transparency or 0
	if opts.shape then
		p.Shape = opts.shape
	end
	if opts.name then
		p.Name = opts.name
	end
	p.Parent = parent
	return p
end

-- segmento fino entre dois pontos do mundo (studs)
function World:_edge(parent, a, b, thick, color, material, transparency)
	local len = (b - a).Magnitude
	if len < 1e-3 then
		return nil
	end
	local mid = (a + b) / 2
	return self:_part(parent, Vector3.new(thick, thick, len), CFrame.lookAt(mid, b), color,
		{ material = material or Enum.Material.Neon, transparency = transparency or 0, shadow = false })
end

local function hash01(s)
	local h = 0
	for i = 1, #s do
		h = (h * 31 + string.byte(s, i)) % 1000
	end
	return h / 1000
end

function World:clear()
	self.static:ClearAllChildren()
	self.dyn:ClearAllChildren()
	self.drones, self.balls, self.paths, self.pathRef = {}, {}, {}, {}
end

-- chao, moldura do volume de voo e obstaculos (lista de { name, kind, lo/hi ou center/radius })
function World:buildMap(simCfg, obstacles)
	local S = self.S
	local lo, hi = simCfg.bounds_min, simCfg.bounds_max
	local c = self:toWorld({ (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2, 0 })
	self:_part(self.static, Vector3.new((hi[1] - lo[1] + 6) * S, 1, (hi[2] - lo[2] + 6) * S), CFrame.new(c - Vector3.new(0, 0.5, 0)),
		Color3.fromRGB(58, 60, 64), { material = Enum.Material.Concrete, name = "Chao" })
	-- moldura do volume de voo
	local function corner(ix, iy, iz)
		return self:toWorld({ ix == 0 and lo[1] or hi[1], iy == 0 and lo[2] or hi[2], iz == 0 and lo[3] or hi[3] })
	end
	local frameColor = Color3.fromRGB(80, 200, 255)
	for _, e in ipairs({ { 0, 0, 0, 1, 0, 0 }, { 1, 0, 0, 1, 1, 0 }, { 1, 1, 0, 0, 1, 0 }, { 0, 1, 0, 0, 0, 0 },
		{ 0, 0, 1, 1, 0, 1 }, { 1, 0, 1, 1, 1, 1 }, { 1, 1, 1, 0, 1, 1 }, { 0, 1, 1, 0, 0, 1 },
		{ 0, 0, 0, 0, 0, 1 }, { 1, 0, 0, 1, 0, 1 }, { 1, 1, 0, 1, 1, 1 }, { 0, 1, 0, 0, 1, 1 } }) do
		self:_edge(self.static, corner(e[1], e[2], e[3]), corner(e[4], e[5], e[6]), 0.12, frameColor, Enum.Material.Neon, 0.35)
	end
	-- obstaculos
	for _, o in ipairs(obstacles) do
		local shade = 120 + math.floor(hash01(o.name) * 50)
		if o.kind == "box" then
			local size = Vector3.new((o.hi[1] - o.lo[1]) * S, (o.hi[3] - o.lo[3]) * S, (o.hi[2] - o.lo[2]) * S)
			local center = self:toWorld({ (o.lo[1] + o.hi[1]) / 2, (o.lo[2] + o.hi[2]) / 2, (o.lo[3] + o.hi[3]) / 2 })
			self:_part(self.static, size, CFrame.new(center), Color3.fromRGB(shade, shade, shade + 4),
				{ material = Enum.Material.Concrete, name = o.name })
		else
			local d = 2 * o.radius * S
			self:_part(self.static, Vector3.new(d, d, d), CFrame.new(self:toWorld(o.center)), Color3.fromRGB(200, 130, 100),
				{ material = Enum.Material.SmoothPlastic, shape = Enum.PartType.Ball, name = o.name })
		end
	end
end

-- ---------------------------------------------------------------- drones
function World:buildDrones(n, droneRadius)
	local S = self.S
	self.drones = {}
	for i = 0, n - 1 do
		local col = rgb(self.cfg.DRONE_COLORS[i % #self.cfg.DRONE_COLORS + 1])
		local model = Instance.new("Folder")
		model.Name = "Drone" .. i
		model.Parent = self.dyn
		local d = { model = model, rotors = {} }
		d.body = self:_part(model, Vector3.new(0.30 * S, 0.08 * S, 0.30 * S), CFrame.new(), col, { name = "Corpo" })
		d.nose = self:_part(model, Vector3.new(0.10 * S, 0.06 * S, 0.12 * S), CFrame.new(), Color3.fromRGB(255, 255, 255), { name = "Frente", shadow = false })
		d.arm1 = self:_part(model, Vector3.new(0.64 * S, 0.03 * S, 0.04 * S), CFrame.new(), Color3.fromRGB(40, 40, 44), { name = "Braco1", shadow = false })
		d.arm2 = self:_part(model, Vector3.new(0.64 * S, 0.03 * S, 0.04 * S), CFrame.new(), Color3.fromRGB(40, 40, 44), { name = "Braco2", shadow = false })
		for k = 1, 4 do
			local r = self:_part(model, Vector3.new(0.012 * S, 0.22 * S, 0.22 * S), CFrame.new(), col,
				{ name = "Helice" .. k, shape = Enum.PartType.Cylinder, transparency = 0.25, shadow = false })
			d.rotors[k] = r
		end
		-- esfera de colisao (raio do drone), bem transparente
		d.shield = self:_part(model, Vector3.new(2 * droneRadius * S, 2 * droneRadius * S, 2 * droneRadius * S), CFrame.new(), col,
			{ name = "Raio", shape = Enum.PartType.Ball, transparency = 0.9, shadow = false })
		local bb = Instance.new("BillboardGui")
		bb.Size = UDim2.new(0, 46, 0, 20)
		bb.StudsOffset = Vector3.new(0, 2.2, 0)
		bb.AlwaysOnTop = true
		bb.Adornee = d.body
		bb.Parent = d.body
		local tl = Instance.new("TextLabel")
		tl.Size = UDim2.new(1, 0, 1, 0)
		tl.BackgroundTransparency = 1
		tl.Text = "D" .. i
		tl.TextColor3 = col
		tl.TextStrokeTransparency = 0.3
		tl.Font = Enum.Font.GothamBold
		tl.TextSize = 16
		tl.Parent = bb
		d.label = tl
		self.drones[i + 1] = d
	end
end

-- drone MESTRE: dourado, maior, com antena. Visivel na camera livre e na 3a pessoa; some na visao FPV.
function World:buildMaster(droneRadius)
	local S = self.S
	local col = Color3.fromRGB(255, 200, 40)
	local model = Instance.new("Folder")
	model.Name = "DroneMestre"
	model.Parent = self.dyn
	local d = { model = model, rotors = {} }
	d.body = self:_part(model, Vector3.new(0.36 * S, 0.10 * S, 0.36 * S), CFrame.new(), col, { name = "Corpo", material = Enum.Material.Metal })
	d.nose = self:_part(model, Vector3.new(0.12 * S, 0.08 * S, 0.14 * S), CFrame.new(), Color3.fromRGB(255, 255, 255), { name = "Frente", shadow = false })
	d.arm1 = self:_part(model, Vector3.new(0.78 * S, 0.03 * S, 0.05 * S), CFrame.new(), Color3.fromRGB(40, 40, 44), { name = "Braco1", shadow = false })
	d.arm2 = self:_part(model, Vector3.new(0.78 * S, 0.03 * S, 0.05 * S), CFrame.new(), Color3.fromRGB(40, 40, 44), { name = "Braco2", shadow = false })
	for k = 1, 4 do
		d.rotors[k] = self:_part(model, Vector3.new(0.012 * S, 0.26 * S, 0.26 * S), CFrame.new(), col,
			{ name = "Helice" .. k, shape = Enum.PartType.Cylinder, transparency = 0.25, shadow = false })
	end
	d.mast = self:_part(model, Vector3.new(0.03 * S, 0.30 * S, 0.03 * S), CFrame.new(), Color3.fromRGB(255, 80, 60),
		{ name = "Antena", material = Enum.Material.Neon, shadow = false })
	d.shield = self:_part(model, Vector3.new(2 * droneRadius * S, 2 * droneRadius * S, 2 * droneRadius * S), CFrame.new(), col,
		{ name = "Raio", shape = Enum.PartType.Ball, transparency = 0.9, shadow = false })
	self.master = d
end

local MASTER_OFFS = { { 1, 1 }, { 1, -1 }, { -1, 1 }, { -1, -1 } }

-- tel = Swarm:master_telemetry(); hide = true na visao FPV (a camera esta dentro do drone)
function World:updateMaster(tel, dt, hide)
	local d = self.master
	if not d or not tel then
		return
	end
	local S = self.S
	local cf = World.attitudeCFrame(self:toWorld(tel.pos), tel.roll, tel.pitch, tel.yaw)
	local tr = hide and 1 or 0
	d.body.CFrame = cf
	d.body.Transparency = tr
	d.shield.CFrame = CFrame.new(cf.Position)
	d.nose.CFrame = cf * CFrame.new(0, 0, -0.2 * S)
	d.nose.Transparency = tr
	d.mast.CFrame = cf * CFrame.new(0, 0.2 * S, 0.1 * S)
	d.mast.Transparency = tr
	d.arm1.CFrame = cf * CFrame.Angles(0, math.rad(45), 0)
	d.arm2.CFrame = cf * CFrame.Angles(0, math.rad(-45), 0)
	d.arm1.Transparency, d.arm2.Transparency = tr, tr
	self.spin = (self.spin + dt * 60) % (2 * math.pi * 100)
	for k, r in ipairs(d.rotors) do
		local o = MASTER_OFFS[k]
		local spin = self.spin * (k % 2 == 0 and 1 or -1)
		r.CFrame = cf * CFrame.new(o[1] * 0.26 * S, 0.06 * S, o[2] * 0.26 * S) * CFrame.Angles(0, 0, math.pi / 2) * CFrame.Angles(spin, 0, 0)
		r.Transparency = hide and 1 or 0.25
	end
end

local ROTOR_OFFS = { { 1, 1 }, { 1, -1 }, { -1, 1 }, { -1, -1 } } -- (x, z) locais, em unidades de 0.22 m

function World:updateDrones(tel, dt)
	local S = self.S
	self.spin = (self.spin + dt * 60) % (2 * math.pi * 100)
	for i, t in ipairs(tel) do
		local d = self.drones[i]
		if d then
			local cf = World.attitudeCFrame(self:toWorld(t.pos), t.roll, t.pitch, t.yaw)
			d.body.CFrame = cf
			d.shield.CFrame = CFrame.new(cf.Position)
			d.nose.CFrame = cf * CFrame.new(0, 0, -0.17 * S)
			d.arm1.CFrame = cf * CFrame.Angles(0, math.rad(45), 0)
			d.arm2.CFrame = cf * CFrame.Angles(0, math.rad(-45), 0)
			local spinning = not t.failed
			for k, r in ipairs(d.rotors) do
				local o = ROTOR_OFFS[k]
				local spin = spinning and (self.spin * (k % 2 == 0 and 1 or -1)) or 0
				r.CFrame = cf * CFrame.new(o[1] * 0.22 * S, 0.06 * S, o[2] * 0.22 * S) * CFrame.Angles(0, 0, math.pi / 2) * CFrame.Angles(spin, 0, 0)
			end
			d.label.Text = (t.failed and "D" .. t.idx .. " X") or ("D" .. t.idx)
		end
	end
end

-- ---------------------------------------------------------------- bolas
function World:syncBalls(balls, t)
	local S = self.S
	local alive = {}
	for _, b in ipairs(balls) do
		alive[b.ident] = true
		local part = self.balls[b.ident]
		if not part then
			local d = 2 * b.radius * S
			part = self:_part(self.dyn, Vector3.new(d, d, d), CFrame.new(), Color3.fromRGB(255, 60, 40),
				{ material = Enum.Material.Neon, shape = Enum.PartType.Ball, name = "Bola" .. b.ident, shadow = false })
			self.balls[b.ident] = part
		end
		part.CFrame = CFrame.new(self:toWorld(b:pos(t)))
	end
	for id, part in pairs(self.balls) do
		if not alive[id] then
			part:Destroy()
			self.balls[id] = nil
		end
	end
end

-- ---------------------------------------------------------------- rotas e objetivos
function World:drawPaths(agents)
	local S = self.S
	for i, a in ipairs(agents) do
		local ref = self.pathRef[i]
		if ref == nil or ref.path ~= a.path or ref.gx ~= a.goal[1] or ref.gy ~= a.goal[2] or ref.gz ~= a.goal[3] then
			if self.paths[i] then
				self.paths[i]:Destroy()
			end
			local folder = Instance.new("Folder")
			folder.Name = "Rota" .. (i - 1)
			folder.Parent = self.dyn
			self.paths[i] = folder
			self.pathRef[i] = { path = a.path, gx = a.goal[1], gy = a.goal[2], gz = a.goal[3] }
			local col = rgb(self.cfg.DRONE_COLORS[(i - 1) % #self.cfg.DRONE_COLORS + 1])
			local p = a.path
			for k = 1, #p - 1 do
				self:_edge(folder, self:toWorld(p[k]), self:toWorld(p[k + 1]), 0.18, col, Enum.Material.Neon, 0.55)
			end
			local g = 0.5 * S
			self:_part(folder, Vector3.new(g, g, g), CFrame.new(self:toWorld(a.goal)) * CFrame.Angles(math.rad(45), math.rad(45), 0), col,
				{ material = Enum.Material.Neon, transparency = 0.2, shadow = false, name = "Objetivo" })
		end
	end
end

return World
]=====])
mk(view, 'ModuleScript', 'Hud', [=====[
--!nonstrict
-- Hud.lua - painel de telemetria, registro de eventos e botoes (ScreenGui criado por codigo).
local Hud = {}
Hud.__index = Hud

local function panel(parent, pos, size, name)
	local f = Instance.new("Frame")
	f.Name = name
	f.Position = pos
	f.Size = size
	f.BackgroundColor3 = Color3.fromRGB(14, 16, 20)
	f.BackgroundTransparency = 0.25
	f.BorderSizePixel = 0
	f.Parent = parent
	return f
end

local function label(parent, pos, size, textSize)
	local t = Instance.new("TextLabel")
	t.Position = pos
	t.Size = size
	t.BackgroundTransparency = 1
	t.TextColor3 = Color3.fromRGB(225, 230, 235)
	t.Font = Enum.Font.Code
	t.TextSize = textSize
	t.TextXAlignment = Enum.TextXAlignment.Left
	t.TextYAlignment = Enum.TextYAlignment.Top
	t.TextWrapped = true
	t.Text = ""
	t.Parent = parent
	return t
end

function Hud.new(playerGui)
	local self = setmetatable({}, Hud)
	local gui = Instance.new("ScreenGui")
	gui.Name = "DroneSwarmHud"
	gui.ResetOnSpawn = false
	gui.IgnoreGuiInset = false
	gui.Parent = playerGui
	self.gui = gui

	local tp = panel(gui, UDim2.new(0, 10, 0, 10), UDim2.new(0, 560, 0, 270), "Telemetria")
	self.tel = label(tp, UDim2.new(0, 8, 0, 6), UDim2.new(1, -16, 1, -12), 14)

	local lp = panel(gui, UDim2.new(0, 10, 0, 288), UDim2.new(0, 560, 0, 170), "Eventos")
	self.log = label(lp, UDim2.new(0, 8, 0, 6), UDim2.new(1, -16, 1, -12), 14)

	local bp = panel(gui, UDim2.new(1, -250, 0, 10), UDim2.new(0, 240, 0, 10), "Comandos")
	bp.AutomaticSize = Enum.AutomaticSize.Y
	local lay = Instance.new("UIListLayout")
	lay.Padding = UDim.new(0, 4)
	lay.SortOrder = Enum.SortOrder.LayoutOrder
	lay.Parent = bp
	local pad = Instance.new("UIPadding")
	pad.PaddingTop, pad.PaddingBottom = UDim.new(0, 6), UDim.new(0, 6)
	pad.PaddingLeft, pad.PaddingRight = UDim.new(0, 6), UDim.new(0, 6)
	pad.Parent = bp
	self.buttons = bp
	self.order = 0

	local hp = panel(gui, UDim2.new(0.5, -430, 1, -44), UDim2.new(0, 860, 0, 34), "Ajuda")
	local help = label(hp, UDim2.new(0, 8, 0, 8), UDim2.new(1, -16, 1, -12), 14)
	help.Text = "Mestre: WASD anda | Q/E gira | R/F sobe/desce | manches na tela | Clique/toque no mapa: manda o drone | Camera livre: direito+arrastar, roda"
	return self
end

-- cria um botao; devolve o TextButton (use Hud.setText para trocar o texto)
function Hud:addButton(text, callback)
	local b = Instance.new("TextButton")
	self.order += 1
	b.LayoutOrder = self.order
	b.Size = UDim2.new(1, 0, 0, 26)
	b.BackgroundColor3 = Color3.fromRGB(44, 52, 66)
	b.BorderSizePixel = 0
	b.TextColor3 = Color3.fromRGB(235, 240, 245)
	b.Font = Enum.Font.Gotham
	b.TextSize = 14
	b.Text = text
	b.AutoButtonColor = true
	b.Parent = self.buttons
	b.Activated:Connect(callback)
	return b
end

function Hud.setText(button, text)
	button.Text = text
end

-- Manche virtual (mouse ou toque). pos = UDim2 do centro, onChange(x, y) com x direita e y CIMA, de -1 a 1.
-- "Flutuante": o centro e onde o dedo encostou, entao nao depende de margem/inset da tela.
function Hud:addJoystick(pos, name, onChange)
	local UIS = game:GetService("UserInputService")
	local R = 70 -- raio do curso em pixels
	local base = Instance.new("Frame")
	base.Name = name
	base.AnchorPoint = Vector2.new(0.5, 0.5)
	base.Position = pos
	base.Size = UDim2.new(0, 2 * R + 20, 0, 2 * R + 20)
	base.BackgroundColor3 = Color3.fromRGB(20, 24, 30)
	base.BackgroundTransparency = 0.45
	base.BorderSizePixel = 0
	base.Active = true -- consome o toque (nao vira clique no mapa)
	base.Parent = self.gui
	local corner = Instance.new("UICorner")
	corner.CornerRadius = UDim.new(1, 0)
	corner.Parent = base
	local knob = Instance.new("Frame")
	knob.AnchorPoint = Vector2.new(0.5, 0.5)
	knob.Position = UDim2.new(0.5, 0, 0.5, 0)
	knob.Size = UDim2.new(0, 56, 0, 56)
	knob.BackgroundColor3 = Color3.fromRGB(235, 240, 245)
	knob.BackgroundTransparency = 0.15
	knob.BorderSizePixel = 0
	knob.Parent = base
	local c2 = Instance.new("UICorner")
	c2.CornerRadius = UDim.new(1, 0)
	c2.Parent = knob
	local lab = Instance.new("TextLabel")
	lab.BackgroundTransparency = 1
	lab.Size = UDim2.new(1, 0, 0, 16)
	lab.Position = UDim2.new(0, 0, 1, 2)
	lab.Text = name
	lab.TextColor3 = Color3.fromRGB(225, 230, 235)
	lab.Font = Enum.Font.Gotham
	lab.TextSize = 12
	lab.Parent = base

	local active, ox, oy = nil, 0, 0
	local function isPress(i)
		return i.UserInputType == Enum.UserInputType.MouseButton1 or i.UserInputType == Enum.UserInputType.Touch
	end
	local function update(p)
		local dx, dy = p.X - ox, p.Y - oy
		local n = math.sqrt(dx * dx + dy * dy)
		if n > R then
			dx, dy = dx * R / n, dy * R / n
		end
		knob.Position = UDim2.new(0.5, dx, 0.5, dy)
		onChange(dx / R, -dy / R)
	end
	base.InputBegan:Connect(function(input)
		if isPress(input) and not active then
			active, ox, oy = input, input.Position.X, input.Position.Y
			update(input.Position)
		end
	end)
	UIS.InputChanged:Connect(function(input)
		if active and (input == active or input.UserInputType == Enum.UserInputType.MouseMovement) then
			update(input.Position)
		end
	end)
	UIS.InputEnded:Connect(function(input)
		if active and (input == active or (input.UserInputType == Enum.UserInputType.MouseButton1 and active.UserInputType == Enum.UserInputType.MouseButton1)) then
			active = nil
			knob.Position = UDim2.new(0.5, 0, 0.5, 0)
			onChange(0, 0)
		end
	end)
	return base
end

function Hud:setTelemetry(text)
	self.tel.Text = text
end

function Hud:setLog(text)
	self.log.Text = text
end

return Hud
]=====])
mk(view, 'ModuleScript', 'CameraRig', [=====[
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
]=====])
mk(view, 'ModuleScript', 'App', [=====[
--!nonstrict
-- App.lua - cola tudo: cria a simulacao (Core.Swarm), o mundo 3D (World), a camera, o HUD e os comandos.
-- Roda no CLIENTE (LocalScript): a simulacao e local, cada jogador tem a sua. Nao ha nada de rede.
-- A simulacao (Core) e pura e testada fora do Studio; esta camada so desenha e le o mouse.
local App = {}

-- Core = { Swarm = ..., SceneData = ... } (modulos de SwarmCore); View = { Config, World, Hud, CameraRig }
function App.start(Core, View)
	local Players = game:GetService("Players")
	local RunService = game:GetService("RunService")
	local UIS = game:GetService("UserInputService")
	local Config, World, Hud, CameraRig = View.Config, View.World, View.Hud, View.CameraRig
	local Swarm, SceneData = Core.Swarm, Core.SceneData

	local camera = workspace.CurrentCamera
	while camera == nil do
		task.wait()
		camera = workspace.CurrentCamera
	end

	local player = Players.LocalPlayer
	local hud = Hud.new(player:WaitForChild("PlayerGui"))
	local world = World.new(Config, workspace)

	local st = {
		map = Config.START.map,
		n = Config.START.n,
		throw = Config.START.throw,
		speed = Config.START.speed,
		alt = Config.START.alt,
		hold = Config.START.hold,
		sel = -1, -- -1 = todos
		follow = false,
		mode = "3p", -- camera: "fpv" (dentro do mestre), "3p" (atras do mestre), "livre"
		pitch = -15.0, -- inclinacao da camera do mestre (graus)
		joyL = { 0, 0 }, -- manche esquerdo (direita, frente)
		joyR = { 0, 0 }, -- manche direito (giro, sobe)
		seed = 1,
		acc = 0.0,
		telAcc = 0.0,
		csvAcc = 0.0,
		swarm = nil,
		log = {},
		csv = {},
		doneAt = nil,
	}
	local rig

	local function pushLog(text, t)
		table.insert(st.log, string.format("%6.1f  %s", t or 0, text))
		while #st.log > 10 do
			table.remove(st.log, 1)
		end
	end

	local function newSim()
		st.seed += 1
		world:clear()
		local simCfg = SceneData.config
		st.swarm = Swarm.new({
			n = st.n,
			seed = st.seed,
			throw = st.throw,
			live = true, -- nunca termina sozinho: da para mandar novos pontos a qualquer hora
			master = true, -- drone mestre pilotado (camera)
			hold = st.hold,
			map = st.map,
			on_event = function(kind, text, t)
				pushLog(text, t)
			end,
		})
		world:buildMap(simCfg, SceneData.maps[st.map])
		world:buildDrones(st.n, simCfg.drone_radius)
		world:buildMaster(simCfg.drone_radius)
		st.acc, st.telAcc, st.csvAcc, st.doneAt = 0.0, 0.0, 0.0, nil
		st.csv = { "t_s,drone,x_m,y_m,z_m,vx,vy,vz,vel_m_s,estado,dist_objetivo_m,folga_min_m,desvios" }
		if st.sel >= st.n then
			st.sel = -1
		end
		local c = world:toWorld({ (simCfg.bounds_min[1] + simCfg.bounds_max[1]) / 2, (simCfg.bounds_min[2] + simCfg.bounds_max[2]) / 2, 3 })
		if rig == nil then
			rig = CameraRig.new(camera, c)
		else
			rig.target = c
		end
		pushLog(string.format("nova simulacao: %d drones, mapa %s, bolas %s, %s", st.n, st.map, st.throw and "ligadas" or "desligadas",
			st.hold and "parados (clique)" or "missao A->B"), 0)
	end

	-- ------------------------------------------------------------ botoes
	local bSel, bBall, bSpeed, bN, bMap, bFollow
	local function selName()
		return st.sel < 0 and "Todos" or ("D" .. st.sel)
	end
	bSel = hud:addButton("Selecionado: Todos", function()
		st.sel += 1
		if st.sel >= st.n then
			st.sel = -1
		end
		Hud.setText(bSel, "Selecionado: " .. selName())
	end)
	hud:addButton("Altura do clique  -0,5 m", function()
		st.alt = math.max(1.0, st.alt - 0.5)
	end)
	hud:addButton("Altura do clique  +0,5 m", function()
		st.alt = math.min(7.0, st.alt + 0.5)
	end)
	bBall = hud:addButton("Bolas: " .. (st.throw and "LIGADAS" or "desligadas"), function()
		st.throw = not st.throw
		st.swarm.enabled = st.throw
		Hud.setText(bBall, "Bolas: " .. (st.throw and "LIGADAS" or "desligadas"))
	end)
	hud:addButton("Falhar selecionado (paira)", function()
		if st.sel < 0 then
			pushLog("escolha um drone em 'Selecionado' antes de falhar", st.swarm.t)
		else
			st.swarm:fail(st.sel, false)
		end
	end)
	hud:addButton("Falhar selecionado (cai)", function()
		if st.sel < 0 then
			pushLog("escolha um drone em 'Selecionado' antes de falhar", st.swarm.t)
		else
			st.swarm:fail(st.sel, true)
		end
	end)
	hud:addButton("Parar todos", function()
		st.swarm:stop()
	end)
	bSpeed = hud:addButton("Velocidade: x1", function()
		local sp = Config.SPEEDS
		local k = 1
		for i, v in ipairs(sp) do
			if v == st.speed then
				k = i
			end
		end
		st.speed = sp[k % #sp + 1]
		Hud.setText(bSpeed, "Velocidade: x" .. tostring(st.speed))
	end)
	bN = hud:addButton("Drones: " .. st.n .. " (reinicia)", function()
		st.n = st.n % #Swarm.START_OFFS + 1
		Hud.setText(bN, "Drones: " .. st.n .. " (reinicia)")
		newSim()
	end)
	bMap = hud:addButton("Mapa: " .. st.map .. " (reinicia)", function()
		st.map = st.map == "brutalista" and "padrao" or "brutalista"
		Hud.setText(bMap, "Mapa: " .. st.map .. " (reinicia)")
		newSim()
	end)
	hud:addButton("Reiniciar: missao A -> B", function()
		st.hold = false
		newSim()
	end)
	hud:addButton("Reiniciar: parados (clique)", function()
		st.hold = true
		newSim()
	end)
	bFollow = hud:addButton("Camera: mestre atras (3a pessoa)", function()
		local nxt = { ["3p"] = "fpv", fpv = "livre", livre = "3p" }
		st.mode = nxt[st.mode]
		local names = { ["3p"] = "mestre atras (3a pessoa)", fpv = "mestre FPV (dentro)", livre = "livre (WASD)" }
		Hud.setText(bFollow, "Camera: " .. names[st.mode])
	end)
	hud:addButton("Olhar mais para baixo", function()
		st.pitch = math.max(-80.0, st.pitch - 10.0)
	end)
	hud:addButton("Olhar mais para cima", function()
		st.pitch = math.min(30.0, st.pitch + 10.0)
	end)
	hud:addButton("Mestre: parar no lugar", function()
		st.joyL, st.joyR = { 0, 0 }, { 0, 0 }
	end)
	hud:addButton("Imprimir CSV no Output", function()
		local rows = st.csv
		print(string.format("---- CSV de telemetria (%d linhas) ----", #rows))
		local i = 1
		while i <= #rows do
			print(table.concat(rows, "\n", i, math.min(i + 79, #rows)))
			i += 80
		end
		print("---- fim do CSV ----")
	end)

	-- ------------------------------------------------------------ manches do mestre
	hud:addJoystick(UDim2.new(0, 130, 1, -150), "andar (frente / lado)", function(x, y)
		st.joyL = { x, y }
	end)
	hud:addJoystick(UDim2.new(1, -130, 1, -150), "girar / subir", function(x, y)
		st.joyR = { x, y }
	end)

	-- ------------------------------------------------------------ clique -> objetivo
	local function clickToGoal(pos)
		local mouse = pos or UIS:GetMouseLocation()
		local ray = camera:ViewportPointToRay(mouse.X, mouse.Y)
		local planeY = world.origin.Y + st.alt * world.S
		if math.abs(ray.Direction.Y) < 1e-4 then
			return
		end
		local t = (planeY - ray.Origin.Y) / ray.Direction.Y
		if t <= 0 then
			return
		end
		local p = world:toSim(ray.Origin + ray.Direction * t)
		p[3] = st.alt
		local sw = st.swarm
		local items = {}
		if st.sel >= 0 then
			if sw:agent(st.sel).failed then
				pushLog("D" .. st.sel .. " falhou: nao recebe objetivo", sw.t)
				return
			end
			items[1] = { st.sel, p }
		else
			local taken = {}
			for _, a in ipairs(sw.agents) do
				if not a.failed then
					local off = Swarm.GOAL_OFFS[a.idx + 1]
					local want = { p[1] + off[1] * 0.75, p[2] + off[2] * 0.75, math.min(7.0, math.max(1.0, p[3] + off[3] - 1.2)) }
					local q = Swarm.free_spot(sw.planner, want, taken)
					if q then
						table.insert(taken, q)
						table.insert(items, { a.idx, q })
					else
						pushLog("D" .. a.idx .. ": sem lugar livre perto do clique", sw.t)
					end
				end
			end
		end
		local t0 = os.clock()
		local errors = sw:set_goals(items)
		local took = os.clock() - t0
		for i, why in pairs(errors) do
			pushLog("D" .. i .. " recusado: " .. why, sw.t)
		end
		if took > 0.25 then
			pushLog(string.format("(planejamento demorou %.2f s: a simulacao parou nesse tempo)", took), sw.t)
		end
	end

	UIS.InputBegan:Connect(function(input, processed)
		if processed then
			return
		end
		if input.UserInputType == Enum.UserInputType.MouseButton1 then
			clickToGoal()
		elseif input.UserInputType == Enum.UserInputType.Touch then
			clickToGoal(input.Position) -- toque no mapa (os manches consomem o proprio toque)
		elseif input.UserInputType == Enum.UserInputType.MouseButton2 then
			rig.dragging = true
		end
	end)
	UIS.InputEnded:Connect(function(input)
		if input.UserInputType == Enum.UserInputType.MouseButton2 then
			rig.dragging = false
		end
	end)
	UIS.InputChanged:Connect(function(input, processed)
		if input.UserInputType == Enum.UserInputType.MouseMovement then
			if rig.dragging then
				rig:rotate(input.Delta.X, input.Delta.Y)
			end
		elseif input.UserInputType == Enum.UserInputType.MouseWheel then
			if not processed then
				rig:zoom(input.Position.Z)
			end
		end
	end)

	-- ------------------------------------------------------------ telemetria na tela / CSV
	local function drawTelemetry()
		local sw = st.swarm
		local s = sw:stats()
		local tel = sw:telemetry()
		local allDone = true
		for _, a in ipairs(sw.agents) do
			if not (a.arrived or a.failed) then
				allDone = false
			end
		end
		if allDone and not st.doneAt then
			st.doneAt = sw.t
		elseif not allDone then
			st.doneAt = nil
		end
		local lines = {
			string.format("t = %6.1f s   x%s   %s", sw.t, tostring(st.speed),
				allDone and string.format("TODOS PARADOS/CHEGARAM (%.1f s)", st.doneAt or sw.t) or "em voo"),
			string.format("bolas %d | acertos %d | toques %d | dist. min. entre drones %s m",
				s.balls_thrown, s.balls_hit_drone, s.drone_collisions, s.min_pair_dist_m == math.huge and "-" or string.format("%.2f", s.min_pair_dist_m)),
			string.format("selecionado: %s | altura do clique: %.1f m | mapa: %s", selName(), st.alt, st.map),
			"",
			"drone estado   x      y      z     vel  dist  folga desv",
		}
		for _, r in ipairs(tel) do
			table.insert(lines, string.format("D%-4d %-6s %5.1f %6.1f %5.1f %5.1f %5.1f %5.2f %3d",
				r.idx, r.state, r.pos[1], r.pos[2], r.pos[3], r.speed, r.dist_to_goal,
				r.min_clear == math.huge and 9.99 or r.min_clear, r.dodges))
		end
		local mt = sw:master_telemetry()
		if mt then
			table.insert(lines, string.format("MESTRE %-6s %5.1f %6.1f %5.1f %5.1f  yaw %3.0f  folga %4.2f  toques %d",
				mt.crashed and "BATEU" or "voando", mt.pos[1], mt.pos[2], mt.pos[3], mt.speed, mt.yaw,
				mt.min_clear == math.huge and 9.99 or mt.min_clear, mt.touches))
		end
		hud:setTelemetry(table.concat(lines, "\n"))
		hud:setLog(table.concat(st.log, "\n"))
	end

	local function recordCsv()
		if #st.csv >= Config.CSV_MAX_ROWS then
			return
		end
		local sw = st.swarm
		for _, r in ipairs(sw:telemetry()) do
			table.insert(st.csv, string.format("%.2f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%s,%.3f,%.3f,%d",
				sw.t, r.idx, r.pos[1], r.pos[2], r.pos[3], r.vel[1], r.vel[2], r.vel[3], r.speed, r.state,
				r.dist_to_goal, r.min_clear == math.huge and -1 or r.min_clear, r.dodges))
		end
	end

	-- ------------------------------------------------------------ laco principal
	newSim()
	RunService.Heartbeat:Connect(function(dt)
		local sw = st.swarm
		do -- manches + teclado -> comando do mestre (so fora da camera livre)
			local function k(code)
				return UIS:IsKeyDown(code) and 1 or 0
			end
			local fwd, right, up, turn = st.joyL[2], st.joyL[1], st.joyR[2], -st.joyR[1]
			if st.mode ~= "livre" then
				fwd += k(Enum.KeyCode.W) - k(Enum.KeyCode.S)
				right += k(Enum.KeyCode.D) - k(Enum.KeyCode.A)
				turn += k(Enum.KeyCode.Q) - k(Enum.KeyCode.E) + k(Enum.KeyCode.Left) - k(Enum.KeyCode.Right)
				up += k(Enum.KeyCode.R) - k(Enum.KeyCode.F)
			end
			sw:set_master_cmd(fwd, right, up, turn)
		end
		st.acc += math.min(dt, 0.1) * st.speed
		local steps = 0
		while st.acc >= Config.DT and steps < Config.MAX_STEPS_PER_FRAME do
			sw:step(Config.DT)
			st.acc -= Config.DT
			steps += 1
			st.csvAcc += Config.DT
			if st.csvAcc >= Config.CSV_EVERY_S then
				st.csvAcc = 0.0
				recordCsv()
			end
		end
		if steps == Config.MAX_STEPS_PER_FRAME then
			st.acc = 0.0 -- PC nao acompanha: descarta o atraso em vez de acumular
		end
		world:updateDrones(sw:telemetry(), dt)
		world:updateMaster(sw:master_telemetry(), dt, st.mode == "fpv")
		world:syncBalls(sw.thrower.balls, sw.t)
		world:drawPaths(sw.agents)
		st.telAcc += dt
		if st.telAcc >= 0.1 then
			st.telAcc = 0.0
			drawTelemetry()
		end
	end)
	RunService:BindToRenderStep("DroneSwarmCamera", Enum.RenderPriority.Camera.Value + 1, function(dt)
		local mt = st.swarm and st.swarm:master_telemetry()
		if mt and st.mode ~= "livre" then
			rig:mount(world:toWorld(mt.pos), mt.yaw, st.pitch, st.mode == "3p", world.S)
			return
		end
		local follow = nil
		if follow == nil then -- WASD anda, Q/E sobe/desce, Shift acelera (ignora se digitando)
			local function k(code)
				return UIS:IsKeyDown(code) and 1 or 0
			end
			local fw, rt, up = k(Enum.KeyCode.W) - k(Enum.KeyCode.S), k(Enum.KeyCode.D) - k(Enum.KeyCode.A), k(Enum.KeyCode.E) - k(Enum.KeyCode.Q)
			if fw ~= 0 or rt ~= 0 or up ~= 0 then
				rig:pan(dt, fw, rt, up, UIS:IsKeyDown(Enum.KeyCode.LeftShift))
			end
		end
		rig:update(dt, follow)
	end)
	return st
end

return App
]=====])
mk(SSS, 'Script', 'Setup', [=====[
--!nonstrict
-- Setup.server.lua - Script (ServerScriptService). Sem personagem (a camera e nossa) e iluminacao clara.
local Players = game:GetService("Players")
local Lighting = game:GetService("Lighting")
Players.CharacterAutoLoads = false
Lighting.ClockTime = 14
Lighting.Brightness = 2.5
Lighting.Ambient = Color3.fromRGB(120, 124, 132)
Lighting.OutdoorAmbient = Color3.fromRGB(130, 134, 142)
]=====])
mk(SP, 'LocalScript', 'Sim', [=====[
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
]=====])
print('Drone Swarm instalado. Aperte Play (F5).')
