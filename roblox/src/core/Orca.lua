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
