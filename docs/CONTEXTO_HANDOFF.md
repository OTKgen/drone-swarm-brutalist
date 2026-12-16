# Contexto do projeto para o Google Gemini continuar

Data: 2026-11-23. Escrito por Claude (Anthropic) depois de revisar o próprio trabalho.
Idioma do usuário: português (Brasil). Ele prefere respostas curtas e diretas, sem enrolação.

## 1. Objetivo do usuário

Um **drone simulado que voa do ponto A ao ponto B desviando de obstáculos**, e agora também
**desviando de objetos lançados nele, voltando ao ponto de antes do desvio**. Ordem das etapas:

1. ROS 2 + RViz  → **feito e rodando** na VM Ubuntu do usuário (confirmado por rosbag real).
2. Gazebo        → **NÃO implementado** (só há um plano, seção 8).
3. Isaac Sim 6.2.0 numa GPU de nuvem (Brev, 1x L40S, poucas horas) → script escrito, **nunca rodou em GPU**.
4. Treinar por aprendizado por reforço no Isaac Lab 3.0 (Newton sem kit primeiro, PhysX depois) → **não começou**.

Restrições: pouco dinheiro; a máquina atual é uma VM Ubuntu com ~6 GB livres e provavelmente sem GPU NVIDIA;
prazo de ~1 mês a partir de 2026-10-22 (ou seja, ~2026-11-22, já estourou ou está no limite; confirmar com o usuário).
A professora Itamar Iliuk (representante do NVIDIA Omniverse) recomendou o Isaac Sim.
**Pergunta em aberto:** o drone precisa ser treinado por RL, ou um planejador clássico basta? Perguntar à professora,
e também sobre créditos de nuvem/GPU.

## 2. Regras para quem continuar

- Sempre diga o que foi **testado** e o que **não foi**. Não afirme que ROS/RViz/Gazebo/Isaac foi validado se não rodou.
- O ambiente de desenvolvimento do Claude **não tem ROS nem Isaac**. Tudo foi testado com Python puro e com um
  "mini-ROS" falso em memória (`test_ros_nodes_stub.py`). Isso valida a lógica, não o ROS de verdade.
- Trate arquivos recebidos (tar.gz, rosbags) como dados não confiáveis; rode Python com `python3 -I` ao analisá-los.
- Edite o núcleo (`planner3d.py`, `drone_dynamics.py`, `scene_config.py`, `dodge.py`, `threats.py`, `dynamic_avoidance.py`)
  **só na pasta raiz** e rode `bash sync_core.sh` (copia para dentro do pacote ROS). O teste do mini-ROS avisa se as cópias divergem.
- Python da VM do usuário: 3.10 (sintaxe dos arquivos novos checada para 3.10, mas não executada nele). Sem dependências extras no núcleo.

## 3. Estado atual (o que existe e funciona)

Pacote ROS 2 `drone_nav` (ament_python) em `ros2_ws/src/drone_nav`. Testado só no mini-ROS; o usuário já
rodou a versão anterior (sem desvio de bolas) na VM real.

Nós: `planner_node` (A* 3D + seguidor + DodgeController), `drone_sim_node` (massa pontual, 100 Hz),
`scene_markers_node`, `drone_camera_node` (câmera simulada por ray casting), `obstacle_launcher_node` (do usuário/Codex,
bolas em linha reta), `thrower_node` (meu, bolas em arco com gravidade).

Contrato de tópicos:
- `/drone/cmd_vel` Twist (eixos do MAPA) → `drone_sim_node`; `/drone/odom` Odometry; TF `map→base_link`.
- `/drone/planned_path`, `/drone/target`, `/drone/trail`, `/drone/scene`, `/drone/model`.
- `/drone/status`: `planning|flying|arrived|no_path|invalid_goal|waiting_for_odom|avoiding_obstacle`.
- `/goal_pose` (RViz "2D Goal Pose"; z=0 usa o parâmetro `goal_z`). Objetivo dentro de obstáculo é recusado e a missão anterior continua.
- `/drone/dynamic_obstacle_markers` MarkerArray (ns `dynamic_obstacles`, SPHERE, scale = diâmetro, id estável, DELETE quando some).
- `/drone/dodge_state` (CRUISE|DODGE|RETURN, latched), `/drone/dodge_viz` (âncora laranja).
- `/drone/throw_enable` Bool (liga/desliga lançamento); `/drone/threat_stats`; `/drone/dynamic_collision`.
- Câmera: `/drone/camera/image_raw` (rgb8), `/drone/camera/camera_info`; TF estático `base_link→camera_optical_frame`.

### Como o desvio funciona (`dodge.py`, Python puro)
1. `ThreatTracker`: estima a velocidade de cada bola por regressão linear nas últimas ≤8 medidas (janela 0.4 s, ≥3 medidas), com a gravidade removida (`threat_gravity`: 0 para linha reta, 9.81 para arco).
2. Prevê cada bola por 2 s e simula o drone (mesma dinâmica: aceleração limitada, tau 0.35) com o comando atual. Se a folga < raio do drone + raio da bola + 0.25 m → guarda a **âncora** (posição antes de desviar) e entra em **DODGE**.
3. DODGE: avalia ~80 velocidades candidatas (26 direções × 3 velocidades + parar + comando de volta); escolhe a mais próxima do comando de volta que seja segura para bolas, obstáculos fixos (folga 0.5 m) e limites do mapa. Se nenhuma for segura, usa a de maior folga que não bata em parede (pode ser atingido).
4. Caminho de volta seguro por 0.3 s → **RETURN** (reta até a âncora; A* se a reta não está livre). Se o retorno ficar perigoso volta a DODGE mantendo a âncora original. A menos de 0.3 m da âncora → **CRUISE** e a rota continua.
5. Funciona também com o drone parado no objetivo (o código antigo do usuário ignorava bolas depois de chegar).

### Ritmo do lançamento (`ThrowGate` em `threats.py`)
Uma bola por vez. A próxima só sai com nenhuma bola em voo, drone em CRUISE (voltou à âncora) e ≥ `rest_time` = 1.0 s desde o retorno; desviar de novo durante o descanso zera a contagem. Primeira bola após `start_delay` = 3 s. `wait_for_return:=false` volta ao modo antigo (intervalo fixo). Liga/desliga em tempo de execução:
`ros2 topic pub --once /drone/throw_enable std_msgs/msg/Bool "{data: false}"`; no launch: `throw:=false`; bolas em arco: `ballistic:=true`.

## 4. Resultados medidos (sem ROS real)

- Antes (código do usuário, mesma cena, 8 missões até chegar): 3 acertos + 1 batida em parede; com o drone parado no objetivo, 9 de 14 bolas acertaram em 40 s.
- Depois (meu desvio, lançador do usuário): 8 missões, 0 acertos, 0 batidas; chega em 13–18 s.
- `dodge_sim.py` (Python puro, 12 missões cada, 2 s entre bolas): bolas 6–9 m/s → 0 acertos; ruído de 5 cm → 0; 9–12 m/s → 0 em 350 bolas; **12–16 m/s → 41 acertos em 475 bolas e 3 de 12 missões não chegaram**. Limite honesto: acima de ~12 m/s o drone (3 m/s, 4 m/s²) não tem tempo.
- Sem desvio (controle), as bolas acertam: o teste é difícil de verdade.
- Custo de CPU: `DodgeController.update` ~0.65 ms em média, 4 ms no pior caso (Python, esta máquina; não medido na VM do usuário).
- 6 scripts de teste passam: `test_all.py`, `test_camera_geometry.py`, `test_dynamic_avoidance.py`, `test_ros_nodes_stub.py`, `test_dodge.py`, `test_dodge_stub.py`.

## 5. NÃO testado / riscos conhecidos

- ROS/RViz/DDS reais com o desvio e com o lançador (só o mini-ROS). O `launch` com `ballistic:=true` e `throw:=false` usa substituições de parâmetro que só o ROS valida.
- Gazebo: nada. Isaac Sim: `isaac_drone.py` e `scene_builder.py` nunca rodaram em GPU; o caminho `/isaac-sim/python.sh` no container não foi confirmado; como combinar o stream com um script próprio não está confirmado. A API do Isaac Sim 6.x mudou (Core API); o script usa só `SimulationApp` e `pxr`.
- Os tempos das medidas usam `get_clock()` no callback, não o `header.stamp`; jitter de DDS pode piorar a estimativa de velocidade. Melhorar usando o stamp.
- A "detecção" das bolas vem direto do lançador (posição com 2 cm de ruído). Não há percepção real: a câmera simulada existe mas não alimenta o desvio.
- Bolas esféricas, só gravidade, sem arrasto nem rotação; um objeto por vez no modo padrão (o código suporta vários).
- `planner_node` bloqueia ~1–2 s ao planejar (A* em Python puro).
- Se um novo objetivo chega durante DODGE/RETURN, a âncora antiga é mantida e a rota nova começa dela.
- Bug real achado no rosbag do usuário: havia **dois `drone_sim_node` rodando** (odom pulava entre dois drones). Solução: `pkill -f drone_sim_node`, conferir com `ros2 node list`. O código agora avisa em log ao detectar 2 publicadores em `/drone/odom` e se o drone sai do mapa.
- `README_DESVIO_CONTINUO.md` e `README_DESVIO_DINAMICO.md` (do Codex) descrevem o desvio antigo, que não é mais usado (têm nota no topo). `dynamic_avoidance.py` fica só para os testes antigos.

## 6. Mapa de arquivos

Raiz: `scene_config.py` (mapa 20×20×8 m, START (1,1,1.5), GOAL (18,18,3), 8 obstáculos), `planner3d.py` (A* 26 vizinhos, grade 0.5 m, suavização, `WaypointFollower`), `drone_dynamics.py`, `dodge.py`, `threats.py` (Ball, Thrower, ThrowGate), `dodge_sim.py` (missão completa sem ROS; `--trials N`), `mission.py`, `scene_builder.py` + `isaac_drone.py` (Isaac Sim), `sync_core.sh`, testes `test_*.py`, `README.md` (Isaac), `README_ros2.md` (ROS + desvio + liga/desliga).
Pacote: `ros2_ws/src/drone_nav/{drone_nav/*.py, launch/rviz_demo.launch.py, config/drone.rviz, setup.py}`.
Rodar na VM (Ubuntu 24.04 + Jazzy recomendado; o ambiente atual do usuário parece ser Python 3.10, confirmar a distro com `lsb_release -a`):
```
bash sync_core.sh
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch drone_nav rviz_demo.launch.py
```

## 7. Próximos passos sugeridos (por prioridade)

1. Pedir ao usuário para rodar na VM real e colar a saída: `colcon build`, o launch, `ros2 node list`, `ros2 topic echo /drone/dodge_state`, e um novo rosbag. Corrigir o que aparecer.
2. Usar `header.stamp` das mensagens no rastreador; medir CPU na VM; adicionar parâmetros ROS (margem, horizonte) em vez de constantes.
3. Fazer a percepção real: detectar as bolas na imagem da câmera simulada (ou depth) em vez de ler a posição do lançador.
4. Etapa Gazebo (plano): sistema `MulticopterVelocityControl` (aceita Twist em eixos do CORPO) + um `MulticopterMotorModel` por hélice (exemplo `quadcopter.sdf` do gz-sim); `ros-jazzy-ros-gz` pode não caber em 6 GB (medir com `apt-get -s install`); um nó converte `/drone/cmd_vel` (mapa) para o corpo usando a orientação do odom; o Gazebo publica `/drone/odom` e o `drone_sim_node` sai.
5. Isaac Sim 6.2.0 na Brev: confirmar `python.sh`, rodar `isaac_drone.py`, depois ligar a ponte ROS 2 do Isaac mantendo o mesmo contrato de tópicos. Orçamento de poucas horas: ensaiar tudo antes em CPU.
6. Isaac Lab 3.0 (alvo Isaac Sim 6.2, Python 3.12, PyTorch 2.11/CUDA 13, instalação com uv, quaternions xyzw): o ambiente Crazyflie "quadcopter" da doc é de ir até um alvo, **sem obstáculos**; é preciso adicionar obstáculos/bolas e recompensa de desvio. Newton (sem kit, não exige RTX) primeiro; PhysX exige Isaac Sim, ~32 GB de RAM e 16 GB de VRAM. Presets: `physics=newton_mjwarp` / `physics=isaacsim_physx`. Antes: resolver a pergunta do item 1 da seção 1.


## 9. Atualização 2026-11-26 (depois do usuário rodar na VM real)

Ambiente real validado pelo usuário: **Ubuntu 22.04.5, Python 3.10, ROS 2 Humble (não Jazzy)**, disco raiz 20 GB com ~2,2 GB livres,
RViz2 com `LIBGL_ALWAYS_SOFTWARE=1`. Rodou o ciclo CRUISE→DODGE→RETURN→CRUISE em tempo real com 40+ bolas em linha reta.
Bugs reais corrigidos por ele (o mini-ROS não pegava): floats estritos em `scene_markers_node`; A* lento na VM (vizinhos agora
checados pelo ponto médio, `segment_free` só na suavização; sem risco de cortar quina porque a margem do planejador é maior que
o raio do drone); clamp do drone nos limites; âncora do desvio presa dentro dos limites/célula livre; `DodgeController.reset()`;
novo `/goal_pose` durante desvio reinicia o desvio; objetivos perto da borda são recusados.
Pendente na VM: `/goal_pose` pelo RViz2 após o `reset()`, modo `ballistic:=true`, `header.stamp`, percepção pela câmera.

Etapa Isaac Sim (esta atualização, **nunca rodou no Isaac Sim real**): `mission_dodge.py` (DodgeMission, Python puro),
`BallsVisual` e drone mais detalhado em `scene_builder.py`, flags `--no-balls --straight --seed --rest` em `isaac_drone.py`,
`test_isaac_dodge.py` (roda o script real com módulos `isaacsim`/`omni.usd` falsos; precisa `usd-core`).
Próximo passo: o usuário sobe a instância Brev e roda `isaac_drone.py`; colar aqui a saída completa de qualquer erro.
Pontos mais prováveis de falha: caminho do `python.sh`, posicionamento da câmera, `ctx.new_stage()`, permissões da pasta (UID 1234).


## 10. Atualização 2026-11-30: mapa brutalista + enxame (Python puro; NÃO integrado ao ROS nem ao Isaac Sim real)

Pedido do usuário: mapa de arquitetura brutalista com espinhos de vários tamanhos (inclusive de cima a baixo do mapa) e,
depois, enxame de drones. Feito só na camada Python pura; falta levar ao ROS 2 e ao Isaac Sim.

Arquivos novos: `scene_brutalist.py` (mapa), `swarm.py` (enxame), `test_swarm.py`, e `export_anim.py` ganhou `--map brutalista` e `--swarm N`.
`scene_config.py` ganhou 6 linhas no fim: com `DRONE_MAP=brutalista` usa os obstáculos de `scene_brutalist.py`
(`sync_core.sh` agora também copia `scene_brutalist.py` para o pacote ROS; se o seu `scene_config.py`/`sync_core.sh` divergem, só acrescente isso).
- Mapa: muro com porta (x 8–11,5) + 22 espinhos escalonados de 3 degraus (58 blocos, só `Box`): de chão (topo 4,5/6/7,5 m, afinam para cima),
  de teto (ponta a 3,5/2,5/1,5 m do chão) e 4 colunas chão-teto (z 0–8). 4 espinhos fixos na diagonal START→GOAL; resto gerado com semente fixa
  (vão mínimo 2,3 m entre espinhos; o drone precisa de ~2,0). Rota START→GOAL: 25,9 m (reta = 24,1), verificada.
- Enxame (`swarm.py`): N drones (até 6, padrão 3), cada um com A* próprio (formação em volta de START/GOAL, pontos ajustados para a célula livre mais
  próxima), um `DodgeController` por drone (só para bolas). Entre drones: **ORCA 3D** (`orca.py`, reciproco 50/50, drone parado no objetivo não reage), mais uma
  checagem de folga estática depois do ORCA (`_static_fix`). Bolas em linha reta (gravidade 0), porque o controlador tem uma gravidade só.
  Uma bola por vez, só quando TODOS estão em CRUISE + 1 s de descanso; alvo sorteado entre os drones.
- Resultados (sem ROS): 3 drones, 4 missões com bolas em cada mapa: todos chegaram, 0 colisões entre drones, 0 bolas acertaram
  (menor distância entre drones 0,84–0,95 m; contato = < 0,70 m). Rodar: `python3 test_swarm.py` (~1 min).
- Limites conhecidos: o planejamento de 3 rotas leva ~2–6 s em Python (usar o A* mais rápido que o usuário já corrigiu no `planner3d.py` dele); formação é líder + trilha
  (heurística); o enxame foi para o ROS (`swarm_node`) mas nunca rodou no ROS 2 real; não foi para `isaac_drone.py`.
- Próximos passos: (1) rodar `python3 test_swarm.py` e `export_anim.py --map brutalista --swarm 3` na VM; (2) integrar o enxame no ROS (namespaces) e no `isaac_drone.py`
  (vários `DroneVisual` já funcionam no `export_anim.py`); (3) melhorar a coordenação (resolver o vai-e-vem do 4º drone, formação em movimento);
  (4) opcional: mais obstáculos/alturas no mapa para a rota ficar mais difícil.


## 11. Atualização 2026-12-01: correções da VM reaplicadas (por Claude, a partir da descrição, sem ver o código do Gemini)
Humble/RViz2: floats em `scene_markers_node`; A* com checagem do ponto médio (+ início projetado em célula livre); clamp do drone nos limites;
âncora válida e `DodgeController.reset()`; objetivo colado na parede recusado; novo objetivo reinicia o desvio. Testes em `test_dodge.py`/`test_dodge_stub.py`.
Se houver divergência com o código que o usuário tem na VM, o da VM (validado no ROS 2 real) vale mais. Repositório: github.com/OTKgen/drone-swarm-brutalist.

---
## 12. Enxame ao vivo no RViz + fila com distância fixa (2026-12-02)

**Pedido do usuário:** ver o enxame no RViz com modelo de drone, mandar os drones a um ponto clicando,
e fazer todos irem juntos na mesma direção/posição, a distâncias fixas, sem se bater.
(Antes só um drone andava e os outros ficavam parados: era o modo `hold` com seleção de 1 drone.)

**Feito (tudo testado só em Python puro e mini-ROS; ROS 2/RViz reais NÃO rodados por quem escreveu):**
- `swarm.py`: `SwarmMission(live, hold)`, `set_goals`/`set_goal` (objetivo por drone; planeja contornando o ponto
  final dos outros), `set_formation(goal)` (fila), `TrailFollower`, `_gathered` (fase "reunindo"),
  `_same_formation`. Constantes: `FORM_SPACING=1.6`, `MATE_NEAR=1.2`, `LAG_FREE/LAG_SLOPE`.
- Fila: o líder (D0) segue A* até o ponto; os outros seguem a TRILHA dele (migalhas de pão a cada 0,1 m),
  cada um `1,6 m * posição` atrás, com velocidade do líder somada (feedforward). O líder desacelera se
  um seguidor atrasar mais de 1 m. Seguidores ignoram colegas de fila como ameaça, exceto a < 1,2 m.
  Se os drones estiverem espalhados, o D0 para, os outros vão para perto dele (A*), e então a fila parte.
- `ros2_ws/src/drone_nav/drone_nav/swarm_node.py` (novo): TF `map->drone<i>`, `/swarm/models` (latched),
  `/swarm/balls`, `/swarm/paths`, `/swarm/labels`, `/swarm/status` (JSON). Entradas: `/goal_pose`,
  `/swarm/select` (Int32, -1 = fila; padrão), `/drone<i>/goal_pose`, `/swarm/throw_enable`.
- `launch/swarm_demo.launch.py` (args `n seed throw hold map rviz`; mapa brutalista por padrão; bolas
  DESLIGADAS por padrão), `config/swarm.rviz`, console script `swarm_node`, `docs/swarm_ros2.md`.
- Testes: `test_swarm_ros_stub.py` (mini-ROS), `test_swarm.py`; `test_ros_nodes_stub.py` ganhou Int32, LINE_STRIP,
  TEXT_VIEW_FACING, lifetime. Todos passam (rodar também com `DRONE_MAP=brutalista`).

**Medido (sim, sem ROS real):** 3 drones, fila, sem bolas: chegam juntos (~10–13 s), 0 desvios,
distância entre vizinhos ~1,0–3,2 m (alvo 1,6), menor distância entre pares 0,73–0,93 m (raio do drone 0,35).

**ATUALIZACAO (ORCA, medido em simulacao sem ROS real; `tools/bench_swarm.py`, `python3 test_orca.py`):**
- Independentes 3–6 drones, os dois mapas, com e sem bolas: chegam, 0 toques, 0 bolas acertaram, ate 5 desvios/drone (antes 53–129), 10–18 s (antes 30–50 s).
- Grade 3/4/6 drones: termina sempre, 0 toques, 26–43 s (padrao) e 18–29 s (brutalista); erro medio de distancia 0,4–0,9 m (padrao) e 0,7–1,5 m (brutalista).
- Grade com bolas (4 drones): 15/15 terminaram, 0 bolas acertaram.
- Robustez (`tools/bench_robust.py`): porta 3,0–1,8 m nos dois sentidos passa sem toque (impasse: o de maior indice recua); falha de drone (paira/cai), na porta e na grade:
  os outros chegam; 1 toque a 0,63 m com queda no mapa padrao. Bolas: so os casos de menos de 1 s de aviso acertam muito (limite fisico).
- Isaac Sim: `isaac_swarm.py` (+ `isaac_common.py`, `test_isaac_swarm.py`) leva o enxame ao Isaac; testado so com Isaac de mentira.
- Tentativas que PIORARAM (nao refazer): lider com alpha 0 / seguidor com alpha 1 no ORCA (deadlock); tratar drone perto do destino como parado;
  checar linha de visada a cada 0,1 s para escolher o lookahead da trilha.

**PROBLEMAS ABERTOS (proximo trabalho, em ordem):**
1. Grade: distancia entre vizinhos nao e fixa (erro 0,4–1,5 m) e leva 18–43 s; passagens estreitas fecham a grade em fila e o lider espera o mais atrasado.
   Ideia: formacao rigida (offsets no referencial do lider) com ORCA, fechando so onde o `planner.clearance` exigir.
2. Queda de um drone perto de outro ainda pode dar toque (0,63 m, 1 de 9 rodadas, padrao): o ORCA nao enxerga a queda vindo.
3. Bolas: o DodgeController nao enxerga o enxame (so o ORCA ve a bola como vizinho fixo); duas bolas ao mesmo tempo funcionaram (0–1 acerto em ~60).
4. Rodar `isaac_swarm.py` no Isaac Sim real (nunca rodado).
5. Planejar rota trava a simulacao ~1–2 s (A* em Python puro). Ideia: A* com numpy/heapq otimizado ou thread.
6. Nunca rodado: ROS 2 real com `swarm_node`, RViz, Gazebo, Isaac Sim (sem GPU), GitHub Actions real.

**Como retomar:** `python3 test_swarm.py; python3 test_swarm_ros_stub.py` (e com `DRONE_MAP=brutalista`).
Experimentos de medição: criar script que chama `SwarmMission(live=True, hold=True).set_formation(goal)`
e mede `math.dist` entre `agents[i].drone.pos`. Depois de mexer em `swarm.py`, rodar `bash sync_core.sh`
(copia para o pacote ROS).

---
## 13. Grade 2x2 (2026-12-02, depois da seção 12)
`set_formation` agora faz **grade** (`cols=2`, `FORM_COLS`) em vez de fila: `TrailFollower` com linha/coluna, abertura `w`
(`_update_openness`: fecha para fila em passagem estreita, reabre a 0,5/s), seguidor persegue a trilha (`progress`,
`TRAIL_LOOK`) em vez de ir em linha reta, líder a `FORM_SPEED=1.8`, vigia `IDLE_DODGE_MAX` solta drone preso em DODGE sem
ameaça, `MATE_NEAR=1.5` (removido depois, ver ATUALIZACAO acima). Medido (4 drones, sem bolas): mapa padrão 4/4 chegam, menor distância 0,72–0,95 m;
brutalista chega mas a menor distância cai a 0,5–0,66 m (< 0,7 = toque). Formação + bolas ainda falha.
Novos: `tools/render_assets.py` (imagens/GIF), `tools/smoke_swarm_ros2.py` + `.github/workflows/ros2.yml` (ROS 2 real no CI, ainda não executado).

---
## 14. Roblox como ambiente de teste (2026-12-08)
> **Atualização 2026-12-16:** o código Roblox/Luau foi movido para o repositório `OTKgen/drone-swarm-roblox`; os caminhos `roblox/...` abaixo agora são raiz daquele repo.
Sem acesso à VM, o enxame foi **portado para Luau** (`roblox/`, ver `roblox/README.md`): núcleo puro (Dynamics, Planner A*, ORCA, Threats, Dodge,
Swarm sem grade) + camada visual do Roblox (mapa, drones, câmera, HUD, clique para enviar, falha, CSV). A professora aprovou a ideia como meio de
testar sem as condições ideais (não vale como validação real); com a base principal rodando e conferida, telemetria e física dos drones ficam mais
fáceis de validar depois (Isaac Sim / ROS 2). A física é trocável (`Dynamics`).
Testado (Luau CLI, sem Roblox): `roblox/tests/test_golden.lua` (1090 checagens contra saídas do Python), `test_swarm.lua` (148: ponta a ponta × Python,
porta, falha, clique, bolas), `bench_swarm.lua` (48 execuções OK), `tools/run_view_stub.py` (camada visual contra Roblox falso, 28).
**NÃO testado:** abrir `DroneSwarm.rbxlx`/`InstalarNoStudio.lua` no Studio, visual, câmera, mouse, desempenho no PC real. Formação em grade não portada.
Não refazer: portar a grade antes de ela estar boa no Python (problema aberto 1 da seção 12).
Rodar tudo: `luau roblox/tests/test_golden.lua; luau roblox/tests/test_swarm.lua; python3 roblox/tools/run_view_stub.py` (precisa do Luau CLI; CI: `.github/workflows/luau.yml`).
