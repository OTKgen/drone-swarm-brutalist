--!nonstrict
-- Testes de COMPORTAMENTO do enxame em Luau (porta dos cenarios de tools/bench_robust.py).
-- Rodar (da pasta roblox/):  luau tests/test_swarm.lua
local T = require("./lib")
local G = require("./golden")
local Swarm = require("../src/core/Swarm")
local Planner = require("../src/core/Planner")
local Vec = require("../src/core/Vec")

local DT = 1 / 60

local function run_until(m, tmax, hook)
	while m.t < tmax do
		m:step(DT)
		if hook then
			hook(m)
		end
		local done = true
		for _, a in ipairs(m.agents) do
			if not (a.arrived or a.failed) then
				done = false
			end
		end
		if done then
			return true
		end
	end
	return false
end

local function crashed(m)
	for _, a in ipairs(m.agents) do
		if a.crashed and not a.failed then
			return true
		end
	end
	return false
end

-- ------------------------------------------------------------ 0) ponta a ponta contra o Python (sem bolas)
for _, c in ipairs(G.swarm) do
	local m = Swarm.run({ n = c.n, seed = 1, throw = false, map = c.map })
	local s = m:stats()
	local tag = string.format("ponta-a-ponta %s n=%d", c.map, c.n)
	T.check(tag .. " sucesso", s.success == c.success)
	T.near(tag .. " tempo", s.time_s, c.time_s, 0.1)
	T.check(tag .. " toques", s.drone_collisions == c.collisions)
	T.near(tag .. " menor distancia entre drones", s.min_pair_dist_m, c.min_pair, 0.02)
	for i, mc in ipairs(c.min_clear) do
		T.near(tag .. " folga D" .. (i - 1), s.min_clearance_m[i], mc, 0.02)
	end
end

-- ------------------------------------------------------------ 1) porta estreita (4 drones, hold + set_goals)
local WALL_X = { 9.5, 10.5 }
local function door_mission(width, two_way)
	local m = Swarm.new({ n = 4, seed = 1, throw = false, live = true, hold = true, map = "padrao" })
	m.planner.obstacles = {}
	m.planner:clear_cache()
	local hi_z = m.cfg.bounds_max[3]
	m.planner:add_obstacle(Planner.Box({ WALL_X[1], 0.0, 0.0 }, { WALL_X[2], 10.0 - width / 2, hi_z }))
	m.planner:add_obstacle(Planner.Box({ WALL_X[1], 10.0 + width / 2, 0.0 }, { WALL_X[2], 20.0, hi_z }))
	local ys = { 7.2, 8.8, 11.2, 12.8 }
	local items = {}
	for i = 0, 3 do
		local right_to_left = two_way and i % 2 == 1
		local x0, x1 = 3.0, 17.0
		if right_to_left then
			x0, x1 = 17.0, 3.0
		end
		local a = m:agent(i)
		a.drone.pos[1], a.drone.pos[2], a.drone.pos[3] = x0, ys[i + 1], 3.0
		a.drone.vel[1], a.drone.vel[2], a.drone.vel[3] = 0.0, 0.0, 0.0
		table.insert(items, { i, { x1, ys[i + 1], 3.0 } })
	end
	local errors = m:set_goals(items)
	return m, errors
end

for _, width in ipairs({ 3.0, 2.4, 1.8 }) do
	for _, two_way in ipairs({ false, true }) do
		local m, errors = door_mission(width, two_way)
		local tag = string.format("porta %.1f m %s", width, two_way and "dois sentidos" or "um sentido")
		T.check(tag .. " rotas aceitas", next(errors) == nil)
		local ok = run_until(m, 90.0)
		T.check(tag .. " todos chegaram", ok, string.format("t=%.1f", m.t))
		T.check(tag .. " 0 toques", m.collisions == 0, "toques=" .. m.collisions)
		T.check(tag .. " 0 batidas", not crashed(m))
		print(string.format("  [%s] chegaram=%s t=%.1f s toques=%d minpar=%.2f", tag, tostring(ok), m.t, m.collisions, m.min_pair))
	end
end

-- ------------------------------------------------------------ 2) falha de um drone (paira / cai)
for _, map in ipairs({ "padrao", "brutalista" }) do
	for _, fall in ipairs({ false, true }) do
		for _, t_fail in ipairs({ 2.0, 5.0, 8.0 }) do
			local m = Swarm.new({ n = 4, seed = 1, throw = false, map = map })
			local done = false
			local ok = run_until(m, 90.0, function(mm)
				if not done and mm.t >= t_fail then
					done = true
					mm:fail(1, fall)
				end
			end)
			local tag = string.format("falha %s D1 %s t=%.0f", map, fall and "queda" or "pairando", t_fail)
			T.check(tag .. " os outros chegaram", ok, string.format("t=%.1f", m.t))
			T.check(tag .. " sem batida em obstaculo fixo", not crashed(m))
			if not fall then
				T.check(tag .. " 0 toques", m.collisions == 0, "toques=" .. m.collisions)
			end
			print(string.format("  [%s] chegaram=%s t=%.1f s toques=%d minpar=%.2f", tag, tostring(ok), m.t, m.collisions, m.min_pair))
		end
	end
end

-- ------------------------------------------------------------ 3) clique para enviar (live + hold)
do
	local m = Swarm.new({ n = 3, seed = 1, throw = false, live = true, hold = true, map = "brutalista" })
	T.check("hold: todos parados no inicio", m:agent(0).arrived and m:agent(1).arrived)
	local ok, why = m:set_goal(0, { 99.0, 5.0, 3.0 })
	T.check("objetivo fora do mapa recusado", ok == false and why ~= nil, tostring(why))
	ok, why = m:set_goal(0, { 4.6, 4.6, 3.0 }) -- dentro da coluna fixa A do mapa brutalista
	T.check("objetivo dentro de obstaculo recusado", ok == false, tostring(why))
	ok = m:set_goal(0, { 17.0, 17.0, 3.0 })
	T.check("objetivo valido aceito", ok == true)
	ok, why = m:set_goal(1, { 17.2, 17.2, 3.0 })
	T.check("objetivo perto demais do de outro drone recusado", ok == false, tostring(why))
	T.check("D0 saiu do hold", not m:agent(0).arrived)
	local items = { { 1, { 17.0, 3.0, 4.0 } }, { 2, { 3.0, 17.0, 4.0 } } }
	local errs = m:set_goals(items)
	T.check("lote de objetivos aceito", next(errs) == nil)
	local done = run_until(m, 60.0)
	T.check("todos chegaram aos pontos clicados", done, string.format("t=%.1f", m.t))
	T.check("clique: 0 toques", m.collisions == 0)
	-- stop() para todos onde estao
	m:set_goals({ { 0, { 3.0, 3.0, 2.0 } } })
	for _ = 1, 60 do
		m:step(DT)
	end
	m:stop()
	T.check("stop marca todos como parados", m:agent(0).arrived and m:agent(1).arrived and m:agent(2).arrived)
end

-- ------------------------------------------------------------ 4) bolas (mapa brutalista, n=4)
for seed = 1, 3 do
	local m = Swarm.run({ n = 4, seed = seed, throw = true, map = "brutalista" })
	local s = m:stats()
	local tag = "bolas n=4 seed=" .. seed
	T.check(tag .. " chegaram", s.success, s.reason)
	T.check(tag .. " 0 toques", s.drone_collisions == 0)
	T.check(tag .. " 0 acertos", s.balls_hit_drone == 0, "acertos=" .. s.balls_hit_drone)
	T.check(tag .. " houve bola lancada", s.balls_thrown > 0)
end

-- ------------------------------------------------------------ 5) telemetria
do
	local m = Swarm.run({ n = 3, seed = 1, throw = false, map = "brutalista" })
	local tel = m:telemetry()
	T.check("telemetria: 3 drones", #tel == 3)
	T.check("telemetria: estado CHEGOU", tel[1].state == "CHEGOU")
	T.check("telemetria: distancia percorrida > 20 m", tel[1].dist_travelled > 20.0, tostring(tel[1].dist_travelled))
	T.check("telemetria: eventos registrados", #m.events > 0)
end

-- ------------------------------------------------------------ 6) drone mestre pilotado
for _, map in ipairs({ "padrao", "brutalista" }) do
	-- (a) piloto acelera cegamente para a frente por 40 s: nao pode bater em obstaculo fixo
	local m = Swarm.new({ n = 3, seed = 1, throw = false, live = true, map = map, master = true })
	T.check("mestre criado (" .. map .. ")", m.master ~= nil)
	local z0 = m.master.drone.pos[3]
	m:set_master_cmd(1, 0, 0, 0)
	local t_turn = 0
	for i = 1, 60 * 40 do
		if i % 300 == 0 then -- de vez em quando gira, para varrer o mapa
			m:set_master_cmd(1, 0.3, (i % 600 == 0) and 0.5 or -0.2, 0.6)
		end
		m:step(DT)
	end
	T.check("mestre nao bateu em obstaculo (" .. map .. ")", not m.master.crashed, string.format("folga=%.2f", m.master.min_clear))
	local mt = m:master_telemetry()
	T.check("mestre dentro dos limites (" .. map .. ")", mt.pos[1] >= 0 and mt.pos[1] <= 20 and mt.pos[2] >= 0 and mt.pos[2] <= 20 and mt.pos[3] >= 0 and mt.pos[3] <= 8)
	T.check("mestre andou", Vec.dist(mt.pos, { 0, 0, z0 }) > 1)
	-- (b) manche proporcional e giro
	local m2 = Swarm.new({ n = 1, seed = 1, throw = false, live = true, hold = true, map = "padrao", master = true })
	local y0 = m2.master.yaw
	m2:set_master_cmd(0, 0, 0, 1)
	for _ = 1, 60 do
		m2:step(DT)
	end
	T.near("giro 1 s a fundo = ~100 graus", (m2.master.yaw - y0) % 360, 100.0, 5.0)
	m2:set_master_cmd(0, 0, 0, 0)
	local p0 = Vec.copy(m2.master.drone.pos)
	m2:set_master_cmd(1, 0, 0, 0)
	for _ = 1, 120 do
		m2:step(DT)
	end
	local moved = { m2.master.drone.pos[1] - p0[1], m2.master.drone.pos[2] - p0[2] }
	local ang = math.deg(math.atan2(moved[2], moved[1])) % 360
	T.near("frente anda na direcao do yaw", ang, m2.master.yaw, 6.0)
end
do -- (c) missao dos drones com o mestre parado no caminho: chegam, sem toque entre drones
	local m = Swarm.new({ n = 4, seed = 1, throw = false, map = "padrao", master = true })
	local ok = run_until(m, 90.0)
	T.check("drones chegam com o mestre no mapa", ok, string.format("t=%.1f", m.t))
	T.check("0 toques entre drones com o mestre", m.collisions == 0)
	T.check("mestre parado: sem toque nele", m.master.touches == 0, tostring(m.master.touches))
end

if not T.report("swarm") then
	error("testes falharam", 0)
end
