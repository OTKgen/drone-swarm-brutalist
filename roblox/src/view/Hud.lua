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
