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
