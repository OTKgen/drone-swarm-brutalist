# Drone Swarm — Mapa brutalista + enxame de drones (ROS 2 / RViz / Gazebo / Isaac Sim)

![tests](https://github.com/OTKgen/drone-swarm-brutalist/actions/workflows/tests.yml/badge.svg)
![python](https://img.shields.io/badge/python-3.10%20|%203.12-blue)
![license](https://img.shields.io/badge/license-MIT-green)

**Versão 2** do projeto: evolui o [drone-obstacle-avoidance](https://github.com/OTKgen/drone-obstacle-avoidance)
(um drone, A\* 3D, desvio de objetos lançados) com um **mapa de arquitetura brutalista** cheio de espinhos e um
**enxame de drones** que planejam rotas próprias, desviam das bolas e uns dos outros.

## Novidades da versão 2

| | v1 | v2 (este repositório) |
|---|---|---|
| Drones | 1 | **1 a 6** (padrão 3) |
| Mapa | 8 obstáculos simples | **+ mapa brutalista**: muro com porta + 22 espinhos de 3 degraus (58 blocos) |
| Espinhos | — | de **chão** (afinam para cima), de **teto** (pendurados) e **colunas chão-teto** (0–8 m) |
| Evitar colisão entre drones | — | **prioridade por índice**: o drone *i* cede aos drones *j < i*; drone parado vira obstáculo |
| Animação | — | `export_anim.py` gera o voo em **USD/USDZ** sem GPU |
| Reprodução ROS/Gazebo | — | `playback/`: publica TF/markers no RViz2 e gera mundo `.sdf` do Gazebo |

## Como rodar

**Testes e animação (sem ROS, sem GPU):**
```bash
pip install usd-core
python test_swarm.py                                  # ~1–2 min
DRONE_MAP=brutalista python export_anim.py --straight           # 1 drone no mapa brutalista
python export_anim.py --map brutalista --swarm 3                # 3 drones (bolas em linha reta)
python swarm.py --n 3 --seed 1                                  # só os números
```
Abra `saida/voo_animado.usdz` no [visualizador USD](https://usd-viewer.needle.tools/) ou no Blender 4+.
Há um exemplo pronto em [`assets/`](assets/).

**ROS 2 + RViz/Gazebo (reprodução do voo):** veja [`playback/README.md`](playback/README.md).
**Pacote ROS 2 do planejador (um drone):** [`docs/ros2.md`](docs/ros2.md). **Isaac Sim:** [`docs/isaac_sim.md`](docs/isaac_sim.md).

## Resultados medidos (Python puro)

| Teste | Resultado |
|---|---|
| Rota A→B no mapa brutalista | 25,9 m (reta: 24,1 m), verificada sem colisão |
| 3 drones, 4 missões com bolas, em cada mapa | todos chegaram, **0 colisões entre drones**, **0 bolas acertaram** |
| Menor distância entre drones | 0,84–0,95 m (contato = < 0,70 m) |

## Limitações conhecidas

- Com **4 drones** no mapa brutalista, um drone oscilou 47 vezes entre desviar e voltar (chegou, em 29 s).
- Sem comunicação nem formação de verdade: só evita colisão e chega ao destino.
- O enxame usa bolas em linha reta; **não** está integrado ao ROS 2 (falta namespace por drone) nem ao `isaac_drone.py`.
- `playback/` (RViz2/Gazebo) foi escrito e **não foi testado pelo autor da IA**; Isaac Sim real também não foi testado.

## Roadmap

- [ ] Enxame no ROS 2 (`/drone{i}/odom`, um `planner_node` por drone)
- [ ] Coordenação melhor (resolver o vai-e-vem, formação em movimento)
- [ ] Enxame no Isaac Sim real
- [ ] Percepção das bolas pela câmera simulada
- [ ] Reorganizar em `src/` e `tests/`

Documento de continuidade (estado, riscos e próximos passos): [`docs/CONTEXTO_HANDOFF.md`](docs/CONTEXTO_HANDOFF.md).

## Licença e créditos

MIT (veja `LICENSE`). Desenvolvido com assistência de IA (Claude, Gemini e Codex) para escrever e revisar código;
testes e validação na VM feitos pelo autor.
