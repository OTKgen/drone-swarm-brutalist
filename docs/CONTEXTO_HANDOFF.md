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
  próxima), um `DodgeController` por drone. Evitam-se por prioridade de índice (drone i cede aos drones j < i; drone parado no objetivo vira obstáculo para todos),
  tratando os outros drones como "ameaças" do mesmo rastreador das bolas. Bolas em linha reta (gravidade 0), porque o controlador tem uma gravidade só.
  Uma bola por vez, só quando TODOS estão em CRUISE + 1 s de descanso; alvo sorteado entre os drones.
- Resultados (sem ROS): 3 drones, 4 missões com bolas em cada mapa: todos chegaram, 0 colisões entre drones, 0 bolas acertaram
  (menor distância entre drones 0,84–0,95 m; contato = < 0,70 m). Rodar: `python3 test_swarm.py` (~1 min).
- Limites conhecidos: com 4 drones no mapa brutalista (seed 1, sem bolas) um drone oscilou DODGE↔RETURN 47 vezes e demorou 28,8 s (chegou); a prioridade por índice
  pode deixar o último drone "preso" cedendo; o planejamento de 3 rotas leva ~2–6 s em Python (usar o A* mais rápido que o usuário já corrigiu no `planner3d.py` dele);
  não há comunicação, formação nem comportamento de enxame de verdade (só evitar colisão e chegar); o enxame não foi para o ROS (precisaria de namespace por drone: `/drone{i}/odom`, `cmd_vel`, um `planner_node` por drone) nem para `isaac_drone.py`.
- Próximos passos: (1) rodar `python3 test_swarm.py` e `export_anim.py --map brutalista --swarm 3` na VM; (2) integrar o enxame no ROS (namespaces) e no `isaac_drone.py`
  (vários `DroneVisual` já funcionam no `export_anim.py`); (3) melhorar a coordenação (resolver o vai-e-vem do 4º drone, formação em movimento);
  (4) opcional: mais obstáculos/alturas no mapa para a rota ficar mais difícil.


## 11. Atualização 2026-12-01: correções da VM reaplicadas (por Claude, a partir da descrição, sem ver o código do Gemini)
Humble/RViz2: floats em `scene_markers_node`; A* com checagem do ponto médio (+ início projetado em célula livre); clamp do drone nos limites;
âncora válida e `DodgeController.reset()`; objetivo colado na parede recusado; novo objetivo reinicia o desvio. Testes em `test_dodge.py`/`test_dodge_stub.py`.
Se houver divergência com o código que o usuário tem na VM, o da VM (validado no ROS 2 real) vale mais. Repositório: github.com/OTKgen/drone-swarm-brutalist.
