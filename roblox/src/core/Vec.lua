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
