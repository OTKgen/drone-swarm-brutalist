--!nonstrict
-- Roda a camada visual (src/view) contra um Roblox FALSO. Pega erro de codigo; NAO valida o visual no Studio.
-- Rodar (da raiz do repositorio):  python3 roblox/tools/run_view_stub.py
-- Este arquivo e o CORPO do teste: `Stub`, `View` e `App` vem do pacote montado por tools/run_view_stub.py
-- (as variaveis globais do Roblox falso precisam ficar no mesmo chunk dos modulos que as usam).
local T = require("./lib")
local Swarm = require("../src/core/Swarm")
local SceneData = require("../src/core/SceneData")

local S = Stub.services
local function frames(n, dt)
	for _ = 1, n do
		S.RunService.Heartbeat:Fire(dt or 1 / 60)
		S.RunService.renderSteps["DroneSwarmCamera"](dt or 1 / 60)
	end
end
local function press(prefix)
	Stub.find_button(prefix).Activated:Fire()
end
local function telemetryText()
	for _, i in ipairs(Stub.instances) do
		if i.ClassName == "TextLabel" and i.Parent and i.Parent.Name == "Telemetria" then
			return i.Text
		end
	end
end
local function click_at_sim(x, y)
	-- o raio falso aponta reto para baixo em (px/10, -py/10) studs; 4 studs por metro
	S.UserInputService.mouse = Vector2.new(x * 4 * 10, y * 4 * 10)
	S.UserInputService.InputBegan:Fire({ UserInputType = Enum.UserInputType.MouseButton1 }, false)
end

local st = App.start({ Swarm = Swarm, SceneData = SceneData }, View)

-- 1) mundo montado
T.check("mapa brutalista: partes criadas (chao + moldura + 58 obstaculos)", Stub.count("Part") >= 58 + 1 + 12)
T.check("HUD criado", Stub.count("TextButton") >= 12)
frames(10)
T.check("telemetria escrita", (telemetryText() or "") ~= "", tostring(telemetryText()))

-- 2) a posicao desenhada = posicao da simulacao (conversao de eixos)
do
	local sw = st.swarm
	local d0 = sw:agent(0).drone.pos
	local body
	for _, i in ipairs(Stub.instances) do
		if i.ClassName == "Part" and i.Name == "Corpo" and i.Parent and i.Parent.Name == "Drone0" then
			body = i
		end
	end
	T.check("corpo do drone D0 existe", body ~= nil)
	if body then
		local p = body.CFrame.Position
		T.near("conversao x", p.X, d0[1] * 4, 1e-6)
		T.near("conversao altura (z sim -> Y roblox)", p.Y, d0[3] * 4, 1e-6)
		T.near("conversao y (y sim -> -Z roblox)", p.Z, -d0[2] * 4, 1e-6)
	end
end

-- 3) orientacao: drone voando em +x deve ter a frente (Look) em +X do Roblox; cima = +Y
do
	local World = View.World
	local c = World.attitudeCFrame(Vector3.new(0, 0, 0), 0, 0, 0)
	T.near("yaw 0: frente em +X", c.LookVector.X, 1, 1e-9)
	T.near("yaw 0: cima em +Y", c.UpVector.Y, 1, 1e-9)
	local c2 = World.attitudeCFrame(Vector3.new(0, 0, 0), 0, 0, 90)
	T.near("yaw 90 (sim +y): frente em -Z do Roblox", c2.LookVector.Z, -1, 1e-9)
	local c3 = World.attitudeCFrame(Vector3.new(0, 0, 0), 0, 20, 0)
	T.check("pitch > 0: nariz para baixo", c3.LookVector.Y < -0.1, tostring(c3.LookVector.Y))
end

-- 4) missao A -> B completa (bolas ligadas), a 4x
press("Velocidade") -- x2
press("Velocidade") -- x4
frames(60 * 20, 1 / 30)
T.check("simulacao avancou", st.swarm.t > 30, tostring(st.swarm.t))
local txt = telemetryText() or ""
T.check("todos chegaram (HUD)", string.find(txt, "TODOS", 1, true) ~= nil, txt)
T.check("0 toques", st.swarm.collisions == 0)
T.check("rotas desenhadas", Stub.count("Folder") > 5)

-- 5) falhar um drone
press("Reiniciar: missao")
press("Selecionado") -- D0
press("Falhar selecionado (cai)")
frames(30)
T.check("drone D0 marcado como falhou", st.swarm:agent(0).failed)
T.check("HUD mostra FALHOU", string.find(telemetryText() or "", "FALHOU", 1, true) ~= nil)

-- 6) parados + clique no mapa
press("Reiniciar: parados")
press("Selecionado") -- D1 (D0 -> D1)
T.check("selecionado D1", st.sel == 1, tostring(st.sel))
click_at_sim(18, 18) -- ponto do GOAL: livre no mapa brutalista (altura 3 m)
frames(60 * 20, 1 / 30)
local a1 = st.swarm:agent(1)
T.check("D1 foi ao ponto clicado", a1.arrived and a1.goal[1] == 18.0 and a1.goal[2] == 18.0, string.format("goal=%s,%s arrived=%s", a1.goal[1], a1.goal[2], tostring(a1.arrived)))
T.near("D1 chegou perto do ponto", math.sqrt((a1.drone.pos[1] - 18) ^ 2 + (a1.drone.pos[2] - 18) ^ 2), 0, 0.5)
click_at_sim(900, 900) -- fora do mapa
T.check("clique fora do mapa gera recusa no registro", string.find(table.concat(st.log, "\n"), "recusado", 1, true) ~= nil, table.concat(st.log, "\n"))

-- 7) todos (-1): clique manda o grupo
press("Selecionado") -- D2
press("Selecionado") -- D3
press("Selecionado") -- Todos
T.check("selecionado Todos", st.sel == -1)
click_at_sim(16, 4)
frames(60 * 25, 1 / 30)
local n_arrived = 0
for _, a in ipairs(st.swarm.agents) do
	if a.arrived then n_arrived += 1 end
end
T.check("grupo chegou ao clique", n_arrived == #st.swarm.agents, n_arrived .. "/" .. #st.swarm.agents)
T.check("0 toques no clique em grupo", st.swarm.collisions == 0)

-- 7b) mestre: manche esquerdo (para frente) e camera presa nele
do
	local sw = st.swarm
	local m0 = sw:master_telemetry()
	local function find_joy(name)
		for _, i in ipairs(Stub.instances) do
			if i.ClassName == "Frame" and i.Parent and i.Name == name then return i end
		end
		error("manche nao encontrado: " .. name)
	end
	T.check("mestre existe e foi desenhado", m0 ~= nil and Stub.count("Folder") > 0)
	st.mode = "3p"
	local joy = find_joy("andar (frente / lado)")
	local touch = { UserInputType = Enum.UserInputType.Touch, Position = Vector3.new(100, 500, 0) }
	joy.InputBegan:Fire(touch)
	S.UserInputService.InputChanged:Fire({ UserInputType = Enum.UserInputType.MouseMovement, Position = Vector3.new(100, 440, 0) }, false)
	T.check("manche empurrado para cima = frente", st.joyL[2] > 0.5, tostring(st.joyL[2]))
	frames(60)
	local m1 = sw:master_telemetry()
	T.check("mestre andou com o manche", math.sqrt((m1.pos[1] - m0.pos[1]) ^ 2 + (m1.pos[2] - m0.pos[2]) ^ 2) > 0.5)
	-- camera 3a pessoa: atras do mestre; FPV: no mestre
	local mp = Vector3.new(m1.pos[1] * 4, m1.pos[3] * 4, -m1.pos[2] * 4)
	st.mode = "fpv"
	S.RunService.renderSteps["DroneSwarmCamera"](1 / 60)
	local cam = Stub.camera.CFrame.Position
	T.check("FPV: camera dentro do mestre (< 8 studs)", (cam - mp).Magnitude < 8, tostring((cam - mp).Magnitude))
	st.mode = "3p"
	S.RunService.renderSteps["DroneSwarmCamera"](1 / 60)
	local cam3 = Stub.camera.CFrame.Position
	T.check("3a pessoa: camera atras e acima do mestre", (cam3 - mp).Magnitude > 4)
	S.UserInputService.InputEnded:Fire(touch) -- soltar o manche (mesmo objeto de toque, como no Roblox)
	T.check("manche solto volta a zero", st.joyL[1] == 0 and st.joyL[2] == 0)
	-- teclado do mestre
	S.UserInputService.keys[tostring(Enum.KeyCode.Q)] = true
	local y0 = sw:master_telemetry().yaw
	frames(30)
	S.UserInputService.keys[tostring(Enum.KeyCode.Q)] = nil
	T.check("Q gira o mestre", (sw:master_telemetry().yaw - y0) % 360 > 10)
	st.mode = "3p"
end

-- 8) camera, entrada, botoes restantes
S.UserInputService.InputBegan:Fire({ UserInputType = Enum.UserInputType.MouseButton2 }, false)
S.UserInputService.InputChanged:Fire({ UserInputType = Enum.UserInputType.MouseMovement, Delta = Vector3.new(40, 10, 0), Position = Vector3.new(0, 0, 0) }, false)
S.UserInputService.InputEnded:Fire({ UserInputType = Enum.UserInputType.MouseButton2 }, false)
S.UserInputService.InputChanged:Fire({ UserInputType = Enum.UserInputType.MouseWheel, Position = Vector3.new(0, 0, 2) }, false)
frames(3)
T.check("camera Scriptable", Stub.camera.CameraType == Enum.CameraType.Scriptable)
do -- WASD move o foco
	local before = Stub.camera.CFrame.Position
	S.UserInputService.keys[tostring(Enum.KeyCode.W)] = true
	frames(30)
	S.UserInputService.keys[tostring(Enum.KeyCode.W)] = nil
	local after = Stub.camera.CFrame.Position
	T.check("W move a camera", (after - before).Magnitude > 1, tostring((after - before).Magnitude))
end
press("Camera:")
press("Selecionado") -- D0
frames(3)
press("Bolas")
press("Altura do clique  +")
press("Altura do clique  -")
press("Parar todos")
press("Drones")
press("Mapa")
frames(30)
T.check("mapa trocado para padrao", st.map == "padrao")
local lines = 0
local old_print = print
print = function(s) lines += 1 end
press("Imprimir CSV")
print = old_print
T.check("CSV impresso", lines >= 3, tostring(lines))
T.check("CSV tem cabecalho + linhas", #st.csv > 1)

if not T.report("view (Roblox falso)") then
	error("testes falharam", 0)
end
