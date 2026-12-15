--!nonstrict
-- roblox_stub.lua - "Roblox falso": so o suficiente da API (Instance, Vector3, CFrame, servicos, eventos)
-- para rodar src/view/* no Luau de linha de comando e pegar erros de codigo (nil, typo, argumento errado).
-- NAO e o Roblox: nao prova que a imagem, a camera ou o mouse funcionam no Studio.
local Stub = {}

-- ------------------------------------------------------------ Vector3
local V3 = {}
local function v3(x, y, z)
	return setmetatable({ X = x, Y = y, Z = z }, V3)
end
V3.__index = function(t, k)
	if k == "Magnitude" then
		return math.sqrt(t.X * t.X + t.Y * t.Y + t.Z * t.Z)
	elseif k == "Unit" then
		local m = math.sqrt(t.X * t.X + t.Y * t.Y + t.Z * t.Z)
		return v3(t.X / m, t.Y / m, t.Z / m)
	end
	return V3[k]
end
V3.__add = function(a, b) return v3(a.X + b.X, a.Y + b.Y, a.Z + b.Z) end
V3.__sub = function(a, b) return v3(a.X - b.X, a.Y - b.Y, a.Z - b.Z) end
V3.__unm = function(a) return v3(-a.X, -a.Y, -a.Z) end
V3.__mul = function(a, b)
	if type(a) == "number" then return v3(a * b.X, a * b.Y, a * b.Z) end
	if type(b) == "number" then return v3(a.X * b, a.Y * b, a.Z * b) end
	return v3(a.X * b.X, a.Y * b.Y, a.Z * b.Z)
end
V3.__div = function(a, b) return v3(a.X / b, a.Y / b, a.Z / b) end
V3.__eq = function(a, b) return a.X == b.X and a.Y == b.Y and a.Z == b.Z end
function V3.Cross(a, b) return v3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X) end
function V3.Dot(a, b) return a.X * b.X + a.Y * b.Y + a.Z * b.Z end
function V3.Lerp(a, b, t) return v3(a.X + (b.X - a.X) * t, a.Y + (b.Y - a.Y) * t, a.Z + (b.Z - a.Z) * t) end
Vector3 = { new = function(x, y, z) return v3(x or 0, y or 0, z or 0) end, zero = v3(0, 0, 0) }
Vector2 = { new = function(x, y) return { X = x, Y = y } end }

-- ------------------------------------------------------------ CFrame (posicao + base: right, up, back)
local CF = {}
local function cf(p, r, u, b)
	return setmetatable({ p = p, r = r, u = u, b = b }, CF)
end
CF.__index = function(t, k)
	if k == "Position" then return t.p
	elseif k == "RightVector" then return t.r
	elseif k == "UpVector" then return t.u
	elseif k == "LookVector" then return -t.b end
	return CF[k]
end
CF.__mul = function(a, b)
	if getmetatable(b) == V3 then
		return a.p + a.r * b.X + a.u * b.Y + a.b * b.Z
	end
	-- (a*b): base de b expressa na base de a
	local function rot(v) return a.r * v.X + a.u * v.Y + a.b * v.Z end
	return cf(a.p + rot(b.p), rot(b.r), rot(b.u), rot(b.b))
end
local X, Y, Z = v3(1, 0, 0), v3(0, 1, 0), v3(0, 0, 1)
local function ident(p) return cf(p, X, Y, Z) end
CFrame = {}
function CFrame.new(x, y, z)
	if x == nil then return ident(v3(0, 0, 0)) end
	if type(x) == "table" then return ident(x) end
	return ident(v3(x, y, z))
end
function CFrame.Angles(rx, ry, rz)
	local function rotx(a) local c, s = math.cos(a), math.sin(a) return cf(v3(0, 0, 0), X, v3(0, c, s), v3(0, -s, c)) end
	local function roty(a) local c, s = math.cos(a), math.sin(a) return cf(v3(0, 0, 0), v3(c, 0, -s), Y, v3(s, 0, c)) end
	local function rotz(a) local c, s = math.cos(a), math.sin(a) return cf(v3(0, 0, 0), v3(c, s, 0), v3(-s, c, 0), Z) end
	return rotx(rx) * roty(ry) * rotz(rz)
end
function CFrame.lookAt(from, to)
	local back = (from - to).Unit
	local right = Y:Cross(back)
	if right.Magnitude < 1e-6 then right = X end
	right = right.Unit
	return cf(from, right, back:Cross(right), back)
end
function CFrame.fromMatrix(p, vx, vy, vz)
	return cf(p, vx, vy, vz or vx:Cross(vy))
end
Color3 = { fromRGB = function(r, g, b) return { R = r, G = g, B = b } end, new = function(r, g, b) return { R = r, G = g, B = b } end }
UDim2 = { new = function(a, b, c, d) return { a, b, c, d } end }
UDim = { new = function(a, b) return { a, b } end }
local enum_cache = {}
Enum = setmetatable({}, { __index = function(_, k1)
	return setmetatable({}, { __index = function(_, k2)
		local key = k1 .. "." .. k2
		local item = enum_cache[key]
		if item == nil then
			item = setmetatable({ Name = k2, Value = 200 }, { __tostring = function() return "Enum." .. key end })
			enum_cache[key] = item
		end
		return item
	end })
end })

-- ------------------------------------------------------------ eventos e Instance
local function signal()
	local s = { handlers = {} }
	function s:Connect(fn) table.insert(self.handlers, fn) return { Disconnect = function() end } end
	function s:Fire(...) for _, h in ipairs(self.handlers) do h(...) end end
	return s
end
Stub.signal = signal

local SIGNALS = { Activated = true, Heartbeat = true, RenderStepped = true, InputBegan = true, InputEnded = true, InputChanged = true }
Stub.instances = {} -- todas as instancias criadas (para os testes procurarem)
local M = {}
local function new_instance(class)
	local inst = { ClassName = class, _children = {}, _props = { Name = class } }
	setmetatable(inst, {
		__index = function(t, k)
			if M[k] then return M[k] end
			local v = t._props[k]
			if v ~= nil then return v end
			if SIGNALS[k] then local s = signal() t._props[k] = s return s end
			return nil
		end,
		__newindex = function(t, k, v)
			if k == "Parent" then
				local old = t._props.Parent
				if old then
					for i, c in ipairs(old._children) do if c == t then table.remove(old._children, i) break end end
				end
				t._props.Parent = v
				if v then table.insert(v._children, t) end
			else
				t._props[k] = v
			end
		end,
	})
	table.insert(Stub.instances, inst)
	return inst
end
function M.Destroy(self) self.Parent = nil end
function M.ClearAllChildren(self) for i = #self._children, 1, -1 do self._children[i]:Destroy() end end
function M.GetChildren(self) return table.clone(self._children) end
function M.FindFirstChild(self, n) for _, c in ipairs(self._children) do if c.Name == n then return c end end return nil end
function M.WaitForChild(self, n) return M.FindFirstChild(self, n) or new_instance("Folder") end
Instance = { new = new_instance }

-- ------------------------------------------------------------ servicos
local playerGui = new_instance("PlayerGui")
local camera = new_instance("Camera")
camera.CFrame = CFrame.new()
function camera.ViewportPointToRay(self, px, py)
	-- raio vertical sobre o ponto (px/10, -py/10) em studs: da para escolher o ponto clicado nos testes
	return { Origin = v3(px / 10, 200, -py / 10), Direction = v3(0, -1, 0) }
end
workspace = new_instance("Workspace")
workspace.CurrentCamera = camera
Stub.camera, Stub.playerGui = camera, playerGui

local services = {
	Players = { LocalPlayer = { WaitForChild = function() return playerGui end }, CharacterAutoLoads = true },
	RunService = { Heartbeat = signal(), RenderStepped = signal(), renderSteps = {},
		BindToRenderStep = function(self, name, prio, fn) self.renderSteps[name] = fn end },
	UserInputService = { InputBegan = signal(), InputEnded = signal(), InputChanged = signal(), mouse = Vector2.new(0, 0),
		GetMouseLocation = function(self) return self.mouse end,
		keys = {}, IsKeyDown = function(self, k) return self.keys[tostring(k)] == true end },
	Lighting = {},
	ReplicatedStorage = new_instance("ReplicatedStorage"),
}
Stub.services = services
game = { GetService = function(_, n) return assert(services[n], "servico nao simulado: " .. n) end }
task = { wait = function() end, delay = function() end, defer = function(f) f() end, spawn = function(f) f() end }

-- procura TextButton pelo comeco do texto
function Stub.find_button(prefix)
	for _, i in ipairs(Stub.instances) do
		if i.ClassName == "TextButton" and string.sub(i.Text or "", 1, #prefix) == prefix and i.Parent then
			return i
		end
	end
	error("botao nao encontrado: " .. prefix)
end
function Stub.count(class)
	local n = 0
	for _, i in ipairs(Stub.instances) do
		if i.ClassName == class and i.Parent then n += 1 end
	end
	return n
end
return Stub
