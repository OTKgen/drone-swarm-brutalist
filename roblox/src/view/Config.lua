--!nonstrict
-- Config.lua - ajustes da parte visual (Roblox). A simulacao em si usa metros; aqui so a escala e a cara.
return {
	STUDS_PER_M = 4, -- 1 m da simulacao = 4 studs (mapa 20x20x8 m = 80x80x32 studs)
	ORIGIN = { 0, 0, 0 }, -- studs: onde fica o ponto (0, 0, 0) da simulacao
	DT = 1 / 60, -- passo fixo da simulacao (igual ao Python)
	MAX_STEPS_PER_FRAME = 12, -- limite para nao travar se o PC for lento (a simulacao "atrasa" em vez de congelar)
	START = { map = "brutalista", n = 4, throw = true, speed = 1.0, alt = 3.0, hold = false },
	SPEEDS = { 0.5, 1.0, 2.0, 4.0 },
	DRONE_COLORS = {
		{ 255, 90, 90 }, { 90, 200, 255 }, { 255, 215, 80 }, { 120, 235, 130 }, { 220, 140, 255 }, { 255, 160, 70 },
	},
	CSV_EVERY_S = 0.5, -- telemetria gravada a cada 0,5 s de simulacao
	CSV_MAX_ROWS = 30000,
}
