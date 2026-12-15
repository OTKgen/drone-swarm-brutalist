--!nonstrict
-- Compara o Luau com o Python validado (golden.lua gerado por tools/gen_golden.py).
-- Rodar (da pasta roblox/):  luau tests/test_golden.lua
local T = require("./lib")
local G = require("./golden")
local Dynamics = require("../src/core/Dynamics")
local Planner = require("../src/core/Planner")
local Orca = require("../src/core/Orca")
local Scene = require("../src/core/SceneData")
local Dodge = require("../src/core/Dodge")

-- ------------------------------------------------------------ dinamica
do
	local c = G.dynamics[1]
	local d = Dynamics.new({ 1.0, 1.0, 1.5 })
	local n, ci = 0, 1
	for _, ph in ipairs(c.plan) do
		for _ = 1, ph.k do
			d:step_velocity(ph.v, c.dt)
			n += 1
			if n % 30 == 0 then
				local chk = c.checks[ci]
				ci += 1
				local roll, pitch = d:attitude_deg()
				T.near_vec("dyn pos n=" .. n, d.pos, chk.pos, 1e-9)
				T.near_vec("dyn vel n=" .. n, d.vel, chk.vel, 1e-9)
				T.near("dyn yaw n=" .. n, d.yaw_deg, chk.yaw, 1e-7)
				T.near("dyn roll n=" .. n, roll, chk.roll, 1e-7)
				T.near("dyn pitch n=" .. n, pitch, chk.pitch, 1e-7)
			end
		end
	end
end

-- ------------------------------------------------------------ ORCA
for i, c in ipairs(G.orca_plane) do
	local u, n = Orca.orca_plane(c.p, c.v_rel, 0.95, 2.0)
	T.near_vec("orca_plane u #" .. i, u, c.u, 1e-7)
	T.near_vec("orca_plane n #" .. i, n, c.n, 1e-7)
end
for i, c in ipairs(G.orca) do
	local nbs = {}
	for _, b in ipairs(c.nbs) do
		table.insert(nbs, { p = b.p, v = b.v, radius = b.radius, alpha = b.alpha })
	end
	local walls = {}
	for _, w in ipairs(c.walls) do
		table.insert(walls, { w.n, w.c })
	end
	local diag = { n = #nbs }
	local v = Orca.orca_velocity(c.v_own, c.v_pref, 3.0, nbs, 2.0, 40, 0.4, walls, diag)
	T.near_vec("orca_velocity #" .. i, v, c.out, 1e-6)
	T.near("orca viol_nb #" .. i, diag.viol_nb, c.viol_nb, 1e-6)
end

-- ------------------------------------------------------------ planejador
local function mk(obs)
	local cfg = Scene.config
	local pl = Planner.new(cfg.bounds_min, cfg.bounds_max, cfg.resolution, cfg.drone_radius, cfg.safety)
	for _, o in ipairs(obs) do
		if o.kind == "box" then
			pl:add_obstacle(Planner.Box(o.lo, o.hi))
		else
			pl:add_obstacle(Planner.Sphere(o.center, o.radius))
		end
	end
	return pl
end

for name, gm in pairs(G.planner) do
	local pl = mk(Scene.maps[name])
	for i, s in ipairs(gm.samples) do
		T.check(name .. " is_free #" .. i, pl:is_free(s.p) == s.free)
		T.near(name .. " clearance #" .. i, pl:clearance(s.p), s.clear, 1e-9)
	end
	for i, s in ipairs(gm.segs) do
		T.check(name .. " segment_free #" .. i, pl:segment_free(s.a, s.b) == s.free)
	end
	local t0 = os.clock()
	for i, c in ipairs(gm.plans) do
		local path = pl:plan(c.start, c.goal)
		T.check(name .. " plan #" .. i .. " achou", (path ~= nil) == c.found)
		if path and c.found then
			-- empates do A* podem sair por outro lado por 1 ulp: compara o comprimento, nao os pontos
			T.near(name .. " plan #" .. i .. " comprimento", Planner.path_length(path), c.length, 0.05)
			T.check(name .. " plan #" .. i .. " n pontos", math.abs(#path - c.n) <= 1, #path .. " vs " .. c.n)
			T.near_vec(name .. " plan #" .. i .. " ini", path[1], c.start, 1e-9)
			T.near_vec(name .. " plan #" .. i .. " fim", path[#path], c.goal, 1e-9)
		end
	end
	print(string.format("  [%s] %d planos em %.2f s", name, #gm.plans, os.clock() - t0))
	-- seguidor (sobre o caminho do Python)
	local f = Planner.WaypointFollower.new(gm.plans[1].path, 2.0, 0.25)
	for i, c in ipairs(gm.follower) do
		T.near_vec(name .. " follower target #" .. i, f:target(c.pos), c.target, 1e-9)
		T.check(name .. " follower done #" .. i, f:done(c.pos) == c.done)
	end
end

-- ------------------------------------------------------------ rastreador de ameacas
for gi, c in ipairs(G.tracker) do
	local tr = Dodge.ThreatTracker.new(nil, nil, nil, c.g)
	local ci = 1
	for _, o in ipairs(c.obs) do
		tr:observe(o.t, { { 7, o.pos, 0.15 } })
		for _ = 1, 2 do
			local chk = c.checks[ci]
			ci += 1
			local a = tr:active(chk.t)
			T.check("tracker g" .. gi .. " n @" .. chk.t, #a == chk.n)
			if #a == 1 and chk.n == 1 then
				T.near_vec("tracker g" .. gi .. " pos @" .. chk.t, a[1][2], chk.pos, 1e-6)
				T.near_vec("tracker g" .. gi .. " vel @" .. chk.t, a[1][3], chk.vel, 1e-6)
			end
		end
	end
	T.check("tracker g" .. gi .. " obsoleto", #tr:active(c.obs[#c.obs].t + 0.7) == c.late_n)
end

-- ------------------------------------------------------------ DodgeController em malha fechada
for si, c in ipairs(G.dodge) do
	local pl = mk(Scene.maps[c.map])
	local params = Dynamics.default_params()
	local ctrl = Dodge.DodgeController.new(pl, params, { gravity = 0.0 })
	local d = Dynamics.new(c.start, params)
	local t, t_obs, oi, n, si2 = 0.0, 0.0, 1, 0, 1
	local diverged = nil
	local tt = os.clock()
	for _ = 1, math.floor(7.0 / c.dt) do
		t += c.dt
		if t >= t_obs then
			t_obs = t + c.obs_dt
			if t >= c.t0 then
				local o = c.obs[oi]
				oi += 1
				ctrl:observe(t, { { 0, o.pos, 0.15 } })
			end
		end
		local v_nom = { params.kp * (c.goal[1] - d.pos[1]), params.kp * (c.goal[2] - d.pos[2]), params.kp * (c.goal[3] - d.pos[3]) }
		local nn = math.sqrt(v_nom[1] ^ 2 + v_nom[2] ^ 2 + v_nom[3] ^ 2)
		if nn > params.max_speed then
			v_nom = { v_nom[1] * params.max_speed / nn, v_nom[2] * params.max_speed / nn, v_nom[3] * params.max_speed / nn }
		end
		local v, st = ctrl:update(t, d.pos, d.vel, v_nom)
		d:step_velocity(v, c.dt)
		n += 1
		if n % 30 == 0 then
			local sm = c.samples[si2]
			si2 += 1
			local err = math.sqrt((d.pos[1] - sm.pos[1]) ^ 2 + (d.pos[2] - sm.pos[2]) ^ 2 + (d.pos[3] - sm.pos[3]) ^ 2)
			if err > 1e-4 and diverged == nil then
				diverged = string.format("n=%d erro=%.4g luau=%s python=%s", n, err, st, sm.state)
			end
			T.check(string.format("dodge #%d estado n=%d", si, n), st == sm.state, st .. " vs " .. sm.state)
		end
	end
	T.check(string.format("dodge #%d (%s) trajetoria igual ao Python", si, c.map), diverged == nil, diverged)
	T.check(string.format("dodge #%d numero de desvios", si), ctrl.dodges == c.dodges, ctrl.dodges .. " vs " .. c.dodges)
	local seq = {}
	for _, e in ipairs(ctrl.log) do
		table.insert(seq, (string.match(e[2], "^(%S+)")))
	end
	T.check(string.format("dodge #%d transicoes", si), table.concat(seq, ",") == table.concat(c.log, ","),
		table.concat(seq, ",") .. " vs " .. table.concat(c.log, ","))
	print(string.format("  [dodge #%d %s] %d desvios, %.2f s", si, c.map, ctrl.dodges, os.clock() - tt))
end

if not T.report("golden") then
	error("testes falharam", 0)
end
