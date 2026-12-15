--!nonstrict
-- Bench de comportamento do enxame em Luau (equivalente ao `tools/bench_swarm.py --only indep`).
-- Rodar:  luau tests/bench_swarm.lua        (os dois mapas, ~1 min)
local Swarm = require("../src/core/Swarm")
local bad = 0
local t0 = os.clock()
for _, map in ipairs({ "padrao", "brutalista" }) do
for _, n in ipairs({ 3, 4, 5, 6 }) do
	for _, throw in ipairs({ false, true }) do
		for seed = 1, 3 do
			local m = Swarm.run({ n = n, seed = seed, throw = throw, map = map })
			local s = m.stats(m)
			local nd = 0
			for _, d in ipairs(s.dodges) do
				nd += d
			end
			local ok = s.success and s.drone_collisions == 0 and s.balls_hit_drone == 0
			if not ok then
				bad += 1
			end
			print(string.format("%s n=%d bolas=%-5s seed=%d  %s t=%5.1fs toques=%d acertos=%d desvios=%d minpar=%.2f  %s",
				map, n, tostring(throw), seed, s.success and "OK " or "FALHOU", s.time_s, s.drone_collisions,
				s.balls_hit_drone, nd, s.min_pair_dist_m, s.reason))
		end
	end
end
end
print(string.format("--- %d casos com problema | %.1f s de CPU", bad, os.clock() - t0))
