# Drone Swarm — Mapa brutalista + enxame de drones (ROS 2 / RViz / Gazebo / Isaac Sim)

![tests](https://github.com/OTKgen/drone-swarm-brutalist/actions/workflows/tests.yml/badge.svg)
![python](https://img.shields.io/badge/python-3.10%20|%203.12-blue)
![license](https://img.shields.io/badge/license-MIT-green)

**Versão 2** do projeto: evolui o [drone-obstacle-avoidance](https://github.com/OTKgen/drone-obstacle-avoidance)
(um drone, A\* 3D, desvio de objetos lançados) com um **mapa de arquitetura brutalista** cheio de espinhos e um
**enxame de drones** que planejam rotas próprias, desviam das bolas e uns dos outros.

<p align="center">
  <img src="assets/enxame_grade.gif" width="520" alt="4 drones em grade 2x2 cruzando o mapa brutalista">
</p>
<p align="center">
  <img src="assets/mapa_brutalista.png" width="330" alt="Mapa brutalista em 3D">
  <img src="assets/enxame_grade.png" width="330" alt="Trajetórias vistas de cima">
</p>

> Imagens geradas por `python3 tools/render_assets.py` (sem ROS e sem GPU).

## Novidades da versão 2

| | v1 | v2 (este repositório) |
|---|---|---|
| Drones | 1 | **1 a 6** (padrão 3) |
| Mapa | 8 obstáculos simples | **+ mapa brutalista**: muro com porta + 22 espinhos de 3 degraus (58 blocos) |
| Espinhos | — | de **chão** (afinam para cima), de **teto** (pendurados) e **colunas chão-teto** (0–8 m) |
| Evitar colisão entre drones | — | **ORCA 3D** (`orca.py`): cada par divide o desvio, sem prioridade por índice; drone parado no destino não reage (quem passa contorna) |
| Robustez | — | falha de drone (paira ou cai), porta estreita com tráfego nos dois sentidos, impasse resolvido por recuo |
| Isaac Sim | 1 drone (`isaac_drone.py`) | **enxame**: `isaac_swarm.py` (N drones, bolas, grade, falha). Escrito e testado só com Isaac de mentira |
| Animação | — | `export_anim.py` gera o voo em **USD/USDZ** sem GPU |
| Reprodução ROS/Gazebo | — | `playback/`: publica TF/markers no RViz2 e gera mundo `.sdf` do Gazebo |

## Roblox: ambiente de teste (Luau)

<p align="center"><img src="assets/roblox_demo.gif" width="560" alt="Enxame rodando no Roblox Studio"></p>

`roblox/` roda o mesmo enxame **dentro do Roblox Studio** (lógica portada para Luau, sem GPU e sem VM): mapa brutalista, 1–6 drones,
bolas, ORCA, falha de drone, clique para mandar o drone a um ponto, telemetria no painel e em CSV. **Não é validação real** (a física
continua de ponto-massa e é trocável); serve para testar sem as condições ideais. O núcleo Luau é conferido contra o Python
(`roblox/tests/`, 1090 + 148 checagens no Luau de linha de comando); a parte visual foi aberta e roda no Studio (drone mestre pilotável, câmeras e manches ainda sem teste em tablet/celular).
Passo a passo e lista do que foi/não foi testado: [`roblox/README.md`](roblox/README.md).

## Como rodar

**Testes e animação (sem ROS, sem GPU):**
```bash
pip install usd-core
python test_swarm.py                                  # ~1–2 min
DRONE_MAP=brutalista python export_anim.py --straight           # 1 drone no mapa brutalista
python export_anim.py --map brutalista --swarm 3                # 3 drones (bolas em linha reta)
python swarm.py --n 3 --seed 1                                  # só os números
python export_anim.py --swarm 4 --no-balls --fail 1@3 --fail 2@5:queda   # drone 1 paira aos 3 s, drone 2 cai aos 5 s
python export_anim.py --swarm 4 --no-balls --grid 17,3,4                 # voo em grade
python tools/bench_swarm.py      # mede enxame e grade;  python tools/bench_robust.py  # porta, falha, bolas difíceis
```

**No Isaac Sim (NÃO testado no Isaac real):** `./python.sh isaac_swarm.py --n 4 --map brutalista --gui` (veja [`docs/isaac_sim.md`](docs/isaac_sim.md)).
Abra `saida/voo_animado.usdz` no [visualizador USD](https://usd-viewer.needle.tools/) ou no Blender 4+.
Há um exemplo pronto em [`assets/`](assets/).

**Enxame ao vivo no RViz, com objetivo por clique:** [`docs/swarm_ros2.md`](docs/swarm_ros2.md) (`swarm_node`: **4 drones em grade 2x2** que andam juntos; clique move todos. Testado em mini-ROS; teste em ROS 2 real roda no GitHub Actions, workflow `ros2-humble`).
**ROS 2 + RViz/Gazebo (reprodução do voo):** veja [`playback/README.md`](playback/README.md).
**Pacote ROS 2 do planejador (um drone):** [`docs/ros2.md`](docs/ros2.md). **Isaac Sim:** [`docs/isaac_sim.md`](docs/isaac_sim.md).

## Resultados medidos (Python puro)

| Teste | Resultado |
|---|---|
| Rota A→B no mapa brutalista | 25,9 m (reta: 24,1 m), verificada sem colisão |
| 3 drones, 4 missões com bolas, em cada mapa | todos chegaram, **0 colisões entre drones**, **0 bolas acertaram** |
| Menor distância entre drones | 0,84–0,95 m (contato = < 0,70 m) |

## Limitações conhecidas

- **Medido em simulação (sem ROS real), `tools/bench_swarm.py`, 3 sementes por caso**: drones independentes (3 a 6, com e sem bolas, os dois mapas) chegam
  todos, **0 toques, 0 bolas acertaram**, até 5 desvios por drone, 10–13 s sem bolas e 13–18 s com bolas. Formação em grade (2 colunas, 3 a 6 drones):
  termina sempre, 0 toques, **0 bolas acertaram (15 de 15 rodadas com bolas terminaram)**, mas leva 26–43 s (mapa padrão) e 18–29 s (brutalista), e a distância
  entre vizinhos erra em média 0,4–0,9 m (padrão) e 0,7–1,5 m (brutalista) em relação ao alvo de 1,6 m.
- Antes do ORCA (mesmo teste): 53–129 desvios por drone com 4+ drones, 13 toques com 6 drones em grade.
- Formação ainda é heurística (líder + trilha); passagens estreitas fecham a grade em fila. Sem comunicação entre drones além de posição/velocidade.
- **Robustez, medida em simulação (`tools/bench_robust.py`):** porta de 3,0 a 1,8 m com 4 drones, num sentido e nos dois: todos passam, 0 toques, 0 batidas
  (nos dois sentidos o de maior índice recua e leva até 25 s na porta de 1,8 m). Falha de 1 drone (paira ou cai) em 3 tempos: os outros chegam em 18 de 18 rodadas por mapa;
  1 toque a 0,63 m no mapa padrão com queda. Falha na grade (líder ou seguidor) e falha parado na porta: os outros chegam, 0 toques.
- **Bolas difíceis:** a 12–16 m/s a 9–14 m, 2 acertos em 21 (mapa padrão) e 0 em 20 (brutalista); a 9–12 m/s lançadas de 5–8 m (menos de 1 s de aviso) 12 de 22 acertam (padrão) e 6 de 17 (brutalista), e isso é limite físico
  (o drone acelera no máximo 4 m/s²). Duas bolas ao mesmo tempo: 0 a 1 acerto em ~60.
- O enxame usa bolas em linha reta (gravidade 0). No ROS 2 ele roda como um nó só (`swarm_node`), sem namespace por drone.
- `isaac_swarm.py` foi testado apenas com um Isaac de mentira (`test_isaac_swarm.py`): a fiação, os arquivos de saída e a cena USD. Renderização e a API real do Isaac Sim 6.2 não foram testadas.
- `playback/` (RViz2/Gazebo) foi escrito e **não foi testado pelo autor da IA**; Isaac Sim real também não foi testado.

## Roadmap

- [ ] Enxame no ROS 2 (`/drone{i}/odom`, um `planner_node` por drone)
- [ ] Coordenação melhor (resolver o vai-e-vem, formação em movimento)
- [ ] Rodar `isaac_swarm.py` no Isaac Sim real (escrito, ainda não rodado)
- [ ] Percepção das bolas pela câmera simulada
- [ ] Reorganizar em `src/` e `tests/`

Documento de continuidade (estado, riscos e próximos passos): [`docs/CONTEXTO_HANDOFF.md`](docs/CONTEXTO_HANDOFF.md).

## Licença e créditos

MIT (veja `LICENSE`). Desenvolvido com assistência de IA (Claude, Gemini e Codex) para escrever e revisar código;
testes e validação na VM feitos pelo autor.
