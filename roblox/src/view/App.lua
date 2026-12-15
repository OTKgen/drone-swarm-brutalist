--!nonstrict
-- App.lua - cola tudo: cria a simulacao (Core.Swarm), o mundo 3D (World), a camera, o HUD e os comandos.
-- Roda no CLIENTE (LocalScript): a simulacao e local, cada jogador tem a sua. Nao ha nada de rede.
-- A simulacao (Core) e pura e testada fora do Studio; esta camada so desenha e le o mouse.
local App = {}

-- Core = { Swarm = ..., SceneData = ... } (modulos de SwarmCore); View = { Config, World, Hud, CameraRig }
function App.start(Core, View)
	local Players = game:GetService("Players")
	local RunService = game:GetService("RunService")
	local UIS = game:GetService("UserInputService")
	local Config, World, Hud, CameraRig = View.Config, View.World, View.Hud, View.CameraRig
	local Swarm, SceneData = Core.Swarm, Core.SceneData

	local camera = workspace.CurrentCamera
	while camera == nil do
		task.wait()
		camera = workspace.CurrentCamera
	end

	local player = Players.LocalPlayer
	local hud = Hud.new(player:WaitForChild("PlayerGui"))
	local world = World.new(Config, workspace)

	local st = {
		map = Config.START.map,
		n = Config.START.n,
		throw = Config.START.throw,
		speed = Config.START.speed,
		alt = Config.START.alt,
		hold = Config.START.hold,
		sel = -1, -- -1 = todos
		follow = false,
		mode = "3p", -- camera: "fpv" (dentro do mestre), "3p" (atras do mestre), "livre"
		pitch = -15.0, -- inclinacao da camera do mestre (graus)
		joyL = { 0, 0 }, -- manche esquerdo (direita, frente)
		joyR = { 0, 0 }, -- manche direito (giro, sobe)
		seed = 1,
		acc = 0.0,
		telAcc = 0.0,
		csvAcc = 0.0,
		swarm = nil,
		log = {},
		csv = {},
		doneAt = nil,
	}
	local rig

	local function pushLog(text, t)
		table.insert(st.log, string.format("%6.1f  %s", t or 0, text))
		while #st.log > 10 do
			table.remove(st.log, 1)
		end
	end

	local function newSim()
		st.seed += 1
		world:clear()
		local simCfg = SceneData.config
		st.swarm = Swarm.new({
			n = st.n,
			seed = st.seed,
			throw = st.throw,
			live = true, -- nunca termina sozinho: da para mandar novos pontos a qualquer hora
			master = true, -- drone mestre pilotado (camera)
			hold = st.hold,
			map = st.map,
			on_event = function(kind, text, t)
				pushLog(text, t)
			end,
		})
		world:buildMap(simCfg, SceneData.maps[st.map])
		world:buildDrones(st.n, simCfg.drone_radius)
		world:buildMaster(simCfg.drone_radius)
		st.acc, st.telAcc, st.csvAcc, st.doneAt = 0.0, 0.0, 0.0, nil
		st.csv = { "t_s,drone,x_m,y_m,z_m,vx,vy,vz,vel_m_s,estado,dist_objetivo_m,folga_min_m,desvios" }
		if st.sel >= st.n then
			st.sel = -1
		end
		local c = world:toWorld({ (simCfg.bounds_min[1] + simCfg.bounds_max[1]) / 2, (simCfg.bounds_min[2] + simCfg.bounds_max[2]) / 2, 3 })
		if rig == nil then
			rig = CameraRig.new(camera, c)
		else
			rig.target = c
		end
		pushLog(string.format("nova simulacao: %d drones, mapa %s, bolas %s, %s", st.n, st.map, st.throw and "ligadas" or "desligadas",
			st.hold and "parados (clique)" or "missao A->B"), 0)
	end

	-- ------------------------------------------------------------ botoes
	local bSel, bBall, bSpeed, bN, bMap, bFollow
	local function selName()
		return st.sel < 0 and "Todos" or ("D" .. st.sel)
	end
	bSel = hud:addButton("Selecionado: Todos", function()
		st.sel += 1
		if st.sel >= st.n then
			st.sel = -1
		end
		Hud.setText(bSel, "Selecionado: " .. selName())
	end)
	hud:addButton("Altura do clique  -0,5 m", function()
		st.alt = math.max(1.0, st.alt - 0.5)
	end)
	hud:addButton("Altura do clique  +0,5 m", function()
		st.alt = math.min(7.0, st.alt + 0.5)
	end)
	bBall = hud:addButton("Bolas: " .. (st.throw and "LIGADAS" or "desligadas"), function()
		st.throw = not st.throw
		st.swarm.enabled = st.throw
		Hud.setText(bBall, "Bolas: " .. (st.throw and "LIGADAS" or "desligadas"))
	end)
	hud:addButton("Falhar selecionado (paira)", function()
		if st.sel < 0 then
			pushLog("escolha um drone em 'Selecionado' antes de falhar", st.swarm.t)
		else
			st.swarm:fail(st.sel, false)
		end
	end)
	hud:addButton("Falhar selecionado (cai)", function()
		if st.sel < 0 then
			pushLog("escolha um drone em 'Selecionado' antes de falhar", st.swarm.t)
		else
			st.swarm:fail(st.sel, true)
		end
	end)
	hud:addButton("Parar todos", function()
		st.swarm:stop()
	end)
	bSpeed = hud:addButton("Velocidade: x1", function()
		local sp = Config.SPEEDS
		local k = 1
		for i, v in ipairs(sp) do
			if v == st.speed then
				k = i
			end
		end
		st.speed = sp[k % #sp + 1]
		Hud.setText(bSpeed, "Velocidade: x" .. tostring(st.speed))
	end)
	bN = hud:addButton("Drones: " .. st.n .. " (reinicia)", function()
		st.n = st.n % #Swarm.START_OFFS + 1
		Hud.setText(bN, "Drones: " .. st.n .. " (reinicia)")
		newSim()
	end)
	bMap = hud:addButton("Mapa: " .. st.map .. " (reinicia)", function()
		st.map = st.map == "brutalista" and "padrao" or "brutalista"
		Hud.setText(bMap, "Mapa: " .. st.map .. " (reinicia)")
		newSim()
	end)
	hud:addButton("Reiniciar: missao A -> B", function()
		st.hold = false
		newSim()
	end)
	hud:addButton("Reiniciar: parados (clique)", function()
		st.hold = true
		newSim()
	end)
	bFollow = hud:addButton("Camera: mestre atras (3a pessoa)", function()
		local nxt = { ["3p"] = "fpv", fpv = "livre", livre = "3p" }
		st.mode = nxt[st.mode]
		local names = { ["3p"] = "mestre atras (3a pessoa)", fpv = "mestre FPV (dentro)", livre = "livre (WASD)" }
		Hud.setText(bFollow, "Camera: " .. names[st.mode])
	end)
	hud:addButton("Olhar mais para baixo", function()
		st.pitch = math.max(-80.0, st.pitch - 10.0)
	end)
	hud:addButton("Olhar mais para cima", function()
		st.pitch = math.min(30.0, st.pitch + 10.0)
	end)
	hud:addButton("Mestre: parar no lugar", function()
		st.joyL, st.joyR = { 0, 0 }, { 0, 0 }
	end)
	hud:addButton("Imprimir CSV no Output", function()
		local rows = st.csv
		print(string.format("---- CSV de telemetria (%d linhas) ----", #rows))
		local i = 1
		while i <= #rows do
			print(table.concat(rows, "\n", i, math.min(i + 79, #rows)))
			i += 80
		end
		print("---- fim do CSV ----")
	end)

	-- ------------------------------------------------------------ manches do mestre
	hud:addJoystick(UDim2.new(0, 130, 1, -150), "andar (frente / lado)", function(x, y)
		st.joyL = { x, y }
	end)
	hud:addJoystick(UDim2.new(1, -130, 1, -150), "girar / subir", function(x, y)
		st.joyR = { x, y }
	end)

	-- ------------------------------------------------------------ clique -> objetivo
	local function clickToGoal(pos)
		local mouse = pos or UIS:GetMouseLocation()
		local ray = camera:ViewportPointToRay(mouse.X, mouse.Y)
		local planeY = world.origin.Y + st.alt * world.S
		if math.abs(ray.Direction.Y) < 1e-4 then
			return
		end
		local t = (planeY - ray.Origin.Y) / ray.Direction.Y
		if t <= 0 then
			return
		end
		local p = world:toSim(ray.Origin + ray.Direction * t)
		p[3] = st.alt
		local sw = st.swarm
		local items = {}
		if st.sel >= 0 then
			if sw:agent(st.sel).failed then
				pushLog("D" .. st.sel .. " falhou: nao recebe objetivo", sw.t)
				return
			end
			items[1] = { st.sel, p }
		else
			local taken = {}
			for _, a in ipairs(sw.agents) do
				if not a.failed then
					local off = Swarm.GOAL_OFFS[a.idx + 1]
					local want = { p[1] + off[1] * 0.75, p[2] + off[2] * 0.75, math.min(7.0, math.max(1.0, p[3] + off[3] - 1.2)) }
					local q = Swarm.free_spot(sw.planner, want, taken)
					if q then
						table.insert(taken, q)
						table.insert(items, { a.idx, q })
					else
						pushLog("D" .. a.idx .. ": sem lugar livre perto do clique", sw.t)
					end
				end
			end
		end
		local t0 = os.clock()
		local errors = sw:set_goals(items)
		local took = os.clock() - t0
		for i, why in pairs(errors) do
			pushLog("D" .. i .. " recusado: " .. why, sw.t)
		end
		if took > 0.25 then
			pushLog(string.format("(planejamento demorou %.2f s: a simulacao parou nesse tempo)", took), sw.t)
		end
	end

	UIS.InputBegan:Connect(function(input, processed)
		if processed then
			return
		end
		if input.UserInputType == Enum.UserInputType.MouseButton1 then
			clickToGoal()
		elseif input.UserInputType == Enum.UserInputType.Touch then
			clickToGoal(input.Position) -- toque no mapa (os manches consomem o proprio toque)
		elseif input.UserInputType == Enum.UserInputType.MouseButton2 then
			rig.dragging = true
		end
	end)
	UIS.InputEnded:Connect(function(input)
		if input.UserInputType == Enum.UserInputType.MouseButton2 then
			rig.dragging = false
		end
	end)
	UIS.InputChanged:Connect(function(input, processed)
		if input.UserInputType == Enum.UserInputType.MouseMovement then
			if rig.dragging then
				rig:rotate(input.Delta.X, input.Delta.Y)
			end
		elseif input.UserInputType == Enum.UserInputType.MouseWheel then
			if not processed then
				rig:zoom(input.Position.Z)
			end
		end
	end)

	-- ------------------------------------------------------------ telemetria na tela / CSV
	local function drawTelemetry()
		local sw = st.swarm
		local s = sw:stats()
		local tel = sw:telemetry()
		local allDone = true
		for _, a in ipairs(sw.agents) do
			if not (a.arrived or a.failed) then
				allDone = false
			end
		end
		if allDone and not st.doneAt then
			st.doneAt = sw.t
		elseif not allDone then
			st.doneAt = nil
		end
		local lines = {
			string.format("t = %6.1f s   x%s   %s", sw.t, tostring(st.speed),
				allDone and string.format("TODOS PARADOS/CHEGARAM (%.1f s)", st.doneAt or sw.t) or "em voo"),
			string.format("bolas %d | acertos %d | toques %d | dist. min. entre drones %s m",
				s.balls_thrown, s.balls_hit_drone, s.drone_collisions, s.min_pair_dist_m == math.huge and "-" or string.format("%.2f", s.min_pair_dist_m)),
			string.format("selecionado: %s | altura do clique: %.1f m | mapa: %s", selName(), st.alt, st.map),
			"",
			"drone estado   x      y      z     vel  dist  folga desv",
		}
		for _, r in ipairs(tel) do
			table.insert(lines, string.format("D%-4d %-6s %5.1f %6.1f %5.1f %5.1f %5.1f %5.2f %3d",
				r.idx, r.state, r.pos[1], r.pos[2], r.pos[3], r.speed, r.dist_to_goal,
				r.min_clear == math.huge and 9.99 or r.min_clear, r.dodges))
		end
		local mt = sw:master_telemetry()
		if mt then
			table.insert(lines, string.format("MESTRE %-6s %5.1f %6.1f %5.1f %5.1f  yaw %3.0f  folga %4.2f  toques %d",
				mt.crashed and "BATEU" or "voando", mt.pos[1], mt.pos[2], mt.pos[3], mt.speed, mt.yaw,
				mt.min_clear == math.huge and 9.99 or mt.min_clear, mt.touches))
		end
		hud:setTelemetry(table.concat(lines, "\n"))
		hud:setLog(table.concat(st.log, "\n"))
	end

	local function recordCsv()
		if #st.csv >= Config.CSV_MAX_ROWS then
			return
		end
		local sw = st.swarm
		for _, r in ipairs(sw:telemetry()) do
			table.insert(st.csv, string.format("%.2f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%s,%.3f,%.3f,%d",
				sw.t, r.idx, r.pos[1], r.pos[2], r.pos[3], r.vel[1], r.vel[2], r.vel[3], r.speed, r.state,
				r.dist_to_goal, r.min_clear == math.huge and -1 or r.min_clear, r.dodges))
		end
	end

	-- ------------------------------------------------------------ laco principal
	newSim()
	RunService.Heartbeat:Connect(function(dt)
		local sw = st.swarm
		do -- manches + teclado -> comando do mestre (so fora da camera livre)
			local function k(code)
				return UIS:IsKeyDown(code) and 1 or 0
			end
			local fwd, right, up, turn = st.joyL[2], st.joyL[1], st.joyR[2], -st.joyR[1]
			if st.mode ~= "livre" then
				fwd += k(Enum.KeyCode.W) - k(Enum.KeyCode.S)
				right += k(Enum.KeyCode.D) - k(Enum.KeyCode.A)
				turn += k(Enum.KeyCode.Q) - k(Enum.KeyCode.E) + k(Enum.KeyCode.Left) - k(Enum.KeyCode.Right)
				up += k(Enum.KeyCode.R) - k(Enum.KeyCode.F)
			end
			sw:set_master_cmd(fwd, right, up, turn)
		end
		st.acc += math.min(dt, 0.1) * st.speed
		local steps = 0
		while st.acc >= Config.DT and steps < Config.MAX_STEPS_PER_FRAME do
			sw:step(Config.DT)
			st.acc -= Config.DT
			steps += 1
			st.csvAcc += Config.DT
			if st.csvAcc >= Config.CSV_EVERY_S then
				st.csvAcc = 0.0
				recordCsv()
			end
		end
		if steps == Config.MAX_STEPS_PER_FRAME then
			st.acc = 0.0 -- PC nao acompanha: descarta o atraso em vez de acumular
		end
		world:updateDrones(sw:telemetry(), dt)
		world:updateMaster(sw:master_telemetry(), dt, st.mode == "fpv")
		world:syncBalls(sw.thrower.balls, sw.t)
		world:drawPaths(sw.agents)
		st.telAcc += dt
		if st.telAcc >= 0.1 then
			st.telAcc = 0.0
			drawTelemetry()
		end
	end)
	RunService:BindToRenderStep("DroneSwarmCamera", Enum.RenderPriority.Camera.Value + 1, function(dt)
		local mt = st.swarm and st.swarm:master_telemetry()
		if mt and st.mode ~= "livre" then
			rig:mount(world:toWorld(mt.pos), mt.yaw, st.pitch, st.mode == "3p", world.S)
			return
		end
		local follow = nil
		if follow == nil then -- WASD anda, Q/E sobe/desce, Shift acelera (ignora se digitando)
			local function k(code)
				return UIS:IsKeyDown(code) and 1 or 0
			end
			local fw, rt, up = k(Enum.KeyCode.W) - k(Enum.KeyCode.S), k(Enum.KeyCode.D) - k(Enum.KeyCode.A), k(Enum.KeyCode.E) - k(Enum.KeyCode.Q)
			if fw ~= 0 or rt ~= 0 or up ~= 0 then
				rig:pan(dt, fw, rt, up, UIS:IsKeyDown(Enum.KeyCode.LeftShift))
			end
		end
		rig:update(dt, follow)
	end)
	return st
end

return App
