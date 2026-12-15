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
