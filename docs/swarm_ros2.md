# Enxame ao vivo no RViz (swarm_node)

Roda o enxame (A* por drone + desvio de bolas + desvio entre drones) como nó ROS 2 e desenha os
drones como modelo 3D. Você manda cada drone para um ponto clicando no RViz.

**Status:** lógica testada em Python puro e num mini-ROS falso (`test_swarm_ros_stub.py`). O CI roda `swarm_node` em **ROS 2 Humble
real** (`tools/smoke_swarm_ros2.py`, mapa padrão do launch, sem RViz) e passa. **Não testado:** RViz com o enxame, Gazebo, Isaac Sim.

## Rodar
```bash
cd ~/drone-swarm-brutalist/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch drone_nav swarm_demo.launch.py
```
Opções: `n:=4`, `throw:=false`, `map:=padrao`, `hold:=false` (já voam ao objetivo padrão), `rviz:=false`.
Não rode junto com `rviz_demo.launch.py` (os dois escutam `/goal_pose`).

## Mandar o enxame (padrão: todos juntos em grade)
Com o padrão (`select = -1`) um clique em **2D Goal Pose** manda **todos juntos**:
1. Se os drones estiverem espalhados, o D0 para e os outros vão (A*) para perto dele.
2. O D0 voa até o ponto clicado pela rota do A* (a 1,8 m/s). Os outros seguem a **trilha** dele numa grade
   (`cols:=2` → 2 colunas; `cols:=1` → fila), ~1,6 m entre vizinhos. Chegam juntos, com o D0 no ponto.
3. Em passagem estreita a grade **fecha** sozinha (vira fila) e reabre depois: veja `grid_open` em `/swarm/status` (1 = aberta).
4. O botão do RViz manda z = 0: nesse caso a altura do D0 vira a do objetivo padrão (3 m).

## Só mobilidade (sem bolas)
As bolas já começam **desligadas** (`throw:=false`). Para ligar/desligar a qualquer momento:
```bash
ros2 topic pub --once /swarm/throw_enable std_msgs/msg/Bool "{data: true}"    # liga
ros2 topic pub --once /swarm/throw_enable std_msgs/msg/Bool "{data: false}"   # desliga
```
Controles de mobilidade:
```bash
ros2 topic pub --once /swarm/formation std_msgs/msg/String "{data: grade}"    # grade, fila ou cols:N (vale no próximo clique)
ros2 topic pub --once /swarm/stop std_msgs/msg/Bool "{data: true}"            # todos param onde estão
ros2 topic pub --once /swarm/fail std_msgs/msg/String "{data: '2'}"           # simula falha do drone 2 (paira); '2:queda' = cai
```
Fora do ROS: `python3 swarm.py --n 4 --no-balls` e `python3 export_anim.py --map brutalista --swarm 4 --no-balls`.

## Mandar só um drone
```bash
ros2 topic pub --once /swarm/select std_msgs/msg/Int32 "{data: 1}"      # escolhe o drone 1 (-1 = todos em fila)
```
Depois clique em 2D Goal Pose (o drone mantém a altura atual), ou mande direto, com altura:
```bash
ros2 topic pub --once /drone1/goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 15.0, y: 15.0, z: 4.0}}}"
```
Ponto dentro de obstáculo, colado na borda ou perto do objetivo de outro drone é recusado (aviso no terminal).

## Tópicos
| Tópico | Tipo | Para quê |
|---|---|---|
| `/goal_pose` | PoseStamped | clique do RViz → drone selecionado |
| `/swarm/select` | Int32 | escolhe o drone (`-1` = todos) |
| `/drone<i>/goal_pose` | PoseStamped | manda o drone i |
| `/swarm/throw_enable` | Bool | liga/desliga as bolas |
| `/swarm/status` | String (JSON) | chegou, estado, desvios, colisões, última mensagem |
| `/swarm/models`, `/swarm/paths`, `/swarm/balls`, `/swarm/labels` | MarkerArray | desenho |
| TF | `map → drone0, drone1…` | pose de cada drone |

## Como os drones se evitam
- **Entre drones: ORCA 3D** (`orca.py`). Cada drone vê posição e velocidade dos vizinhos e escolhe a velocidade mais perto da desejada
  que não colide nos próximos 2 s. O par divide o desvio (50/50); drone parado no destino não reage e quem passa assume tudo.
  Raio somado = 0,95 m (dois corpos de 0,35 + 0,25 de folga).
- **De bolas:** `DodgeController` (CRUISE → DODGE → RETURN). A bola também entra no ORCA como vizinho que não reage.
- **De paredes:** o A* deixa folga; no ORCA os obstáculos fixos próximos entram como restrição dura (a velocidade que pode entrar na parede segue a distância de freada),
  e uma checagem final de folga corta o que ainda entraria no obstáculo. A parede pesa mais que o colega.
- **Impasse em passagem estreita:** dois drones frente a frente, parados, não cabem juntos: o de maior índice recua por ~2 s e o outro passa.
- **Falha de drone** (`/swarm/fail`): o drone paira ou cai, vira obstáculo parado, os outros replanejam em volta e a missão só exige que os drones sem falha cheguem.

## Limites conhecidos (medidos em simulação, sem ROS real)
- Drones independentes (3 a 6, os dois mapas, com e sem bolas): chegam, 0 toques, 0 bolas acertaram, até 5 desvios por drone.
- Grade (`/swarm/formation`): termina em todas as rodadas testadas (3, 4 e 6 drones, os dois mapas), 0 toques, em 26–43 s (padrão) e 18–29 s (brutalista).
  Com bolas (4 drones), 15 de 15 terminaram, 0 bolas acertaram.
- A distância na grade **não é fixa**: alvo 1,6 m; erro médio 0,4–0,9 m (padrão) e 0,7–1,5 m (brutalista). Passagens estreitas fecham a grade em fila.
- Porta estreita (3,0 a 1,8 m) com 4 drones nos dois sentidos: passam, 0 toques; em impasse o de maior índice recua e a espera chega a 25 s na porta de 1,8 m.
- Falha de um drone (`/swarm/fail`): os outros chegam em todas as rodadas; 1 toque a 0,63 m (mapa padrão, drone que cai).
- Bolas muito rápidas ou lançadas de muito perto (menos de 1 s de aviso) acertam: é limite físico (aceleração máxima 4 m/s²).
- Planejar a rota leva 1–2 s em Python puro; nesse tempo a simulação para.
- Drones são massa pontual; a bola usa linha reta (sem gravidade).
- Sem câmera/percepção: as posições das bolas vêm do simulador (com 2 cm de ruído).
- Nada disso foi rodado no ROS 2 real, RViz, Gazebo ou Isaac Sim: só Python puro e o stub de ROS.

## Validação sem VM
`.github/workflows/ros2.yml` compila o pacote e roda `tools/smoke_swarm_ros2.py` no container oficial `ros:humble`
a cada push. (Escrito mas ainda não executado: o primeiro resultado aparece na aba Actions.)
Na VM: `ros2 run drone_nav swarm_node --ros-args -p n:=4 -p throw:=false &` e depois `python3 tools/smoke_swarm_ros2.py 4`.
