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
