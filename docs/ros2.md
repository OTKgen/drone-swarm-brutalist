# Drone no ROS 2 + RViz (etapa 1) → Gazebo (etapa 2) → Isaac Sim (etapa 3)

O pacote `drone_nav` (em `ros2_ws/src/drone_nav`) roda o mesmo planejador A* 3D, agora como
nós ROS 2. Os nós conversam só por tópicos padrão, então trocar a simulação depois não mexe
no planejador:

```
  /goal_pose ──►┌──────────────┐  /drone/cmd_vel (Twist, eixos do MAPA)  ┌────────────────┐
  (RViz)        │ planner_node │ ───────────────────────────────────────►│ drone_sim_node │
                │  A* + follow │ ◄───────────────────────────────────────│  (massa pontual)│
                └──────────────┘            /drone/odom + TF              └────────────────┘
                     │ /drone/planned_path, /drone/target, /drone/status
                     ▼
                   RViz   ◄── /drone/scene, /drone/model (scene_markers_node), /drone/trail
```

O `drone_camera_node` acompanha `/drone/odom` e publica uma imagem RGB simulada em
`/drone/camera/image_raw` e a calibracao em `/drone/camera/camera_info`, no frame
`camera_optical_frame`. Esse frame e um **TF estatico** filho de `base_link` (posicao
`CAMERA_OFFSET` em `scene_config.py`, eixos opticos X direita / Y baixo / Z frente). O launch
abre um display Image no RViz. A imagem leva o carimbo de tempo do odom que foi renderizado.

- A imagem e renderizada por raios (Python puro) contra os obstaculos de `scene_config.py` e o
  chao. Serve para visualizar o entorno e desenvolver a integracao, mas nao substitui uma camera
  fisicamente simulada do Gazebo ou Isaac Sim (sem textura, ruido ou luz real).
- **So renderiza quando alguem assina o topico** (RViz, `ros2 topic hz`, ...). Sem assinante o
  no nao gasta CPU. `camera_info` e publicada quando ha assinante dela, mesmo sem imagem.
- Padrao 80x60 a 5 Hz; aumente por parametros (`width`, `height`, `rate_hz`,
  `horizontal_fov_deg`). Parametros invalidos fazem o no falhar logo na partida. O custo cresce
  com o numero de pixels (na maquina de teste: 80x60 ~0,05 s, 160x120 ~0,15 s, 320x240 ~0,6 s).
- Para conferir no Ubuntu: `ros2 topic hz /drone/camera/image_raw`,
  `ros2 topic echo /drone/camera/camera_info --once` e
  `ros2 run tf2_ros tf2_echo base_link camera_optical_frame`.

O `obstacle_launcher_node` lança esferas móveis em direção ao drone e publica
`/drone/dynamic_obstacle_markers`. O `planner_node` estima a velocidade de cada esfera, calcula
o tempo até uma possível colisão, executa um desvio local e retorna ao ponto salvo antes de
retomar o seguidor da rota original. Os estados são publicados em `/drone/status`: `avoiding_obstacle`,
`returning_to_resume_point` e `avoidance_blocked`. Se houver contato, o lançador registra
o evento em `/drone/dynamic_collision` e no log do terminal.

Parâmetros do lançador (valores padrão): `launch_interval=3.0` s, `launch_speed=4.0` m/s,
`launch_distance=5.0` m, `obstacle_radius=0.35` m e `max_obstacles=4`. O planejador usa
`dynamic_obstacle_safety=0.45` m, `dynamic_obstacle_timeout=1.0` s e
`avoidance_distance=1.6` m.

Etapa 1 (agora): `drone_sim_node` fecha o laço. Etapa 2 e 3: o Gazebo / Isaac Sim passa a
publicar `/drone/odom` e a ler `/drone/cmd_vel`; o `planner_node` não muda.

## 0) Antes de instalar: meça o espaço (você tem ~6 GB livres)

```
lsb_release -a        # precisa ser Ubuntu 24.04 (noble) para o ROS 2 Jazzy
df -h /               # espaço livre
```
Jazzy é a versão que a doc do Isaac Sim 6.2 recomenda. Em Ubuntu 22.04 o certo seria Humble
(o código deve funcionar igual, mas não testei).

Instale **só o mínimo** (nada de `ros-jazzy-desktop`, que é bem maior). Depois de adicionar o
repositório (passo 1), veja quanto vai ocupar ANTES de instalar:
```
apt-get -s install ros-jazzy-ros-base ros-jazzy-rviz2 | grep -E "newly installed|After this operation"
```
Se passar de ~4 GB, não instale: me diga o número.

## 1) Instalar ROS 2 Jazzy (mínimo)

Método clássico de chave + repositório (a página oficial: docs.ros.org → Jazzy → Installation →
Ubuntu (deb packages); eu não consegui abri-la, então se algum comando falhar, siga ela):
```
sudo apt update && sudo apt install -y curl gnupg lsb-release software-properties-common
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
     -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
     | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
# (meça o espaço aqui, comando da seção 0)
sudo apt install -y ros-jazzy-ros-base ros-jazzy-rviz2 ros-jazzy-tf2-ros python3-colcon-common-extensions
sudo apt clean
```

## 2) Compilar e rodar

```
source /opt/ros/jazzy/setup.bash
cd ~/drone/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch drone_nav rviz_demo.launch.py
```
O drone sai do ponto verde, planeja (~1–2 s) e voa até o ponto vermelho. Em amarelo a rota
planejada, em ciano o voo real, em magenta o alvo que ele persegue.

**Novo destino:** no RViz, botão **2D Goal Pose** e clique no mapa. O clique só dá x,y; a
altura vem do parâmetro `goal_z` (padrão 3 m):
```
ros2 launch drone_nav rviz_demo.launch.py   # e depois, para mudar a altura:
ros2 param set /planner_node goal_z 5.0
```

**Sem RViz** (só conferir que funciona, bom se a VM não tem GPU):
```
ros2 launch drone_nav rviz_demo.launch.py rviz:=false
ros2 topic echo /drone/status          # flying → arrived
```
**RViz não abre ou fica lento na VM** (sem GPU): tente `LIBGL_ALWAYS_SOFTWARE=1 ros2 launch ...`
(dica comum de renderização por software; não testei nesta VM).

## Testes que NÃO precisam de ROS (rode antes, no notebook ou na VM)

```
python3 test_all.py                # planejador, dinâmica, cena USD (precisa: pip install usd-core)
python3 test_ros_nodes_stub.py     # nós ROS num "mini-ROS" falso em memória (não precisa de nada)
python3 test_camera_geometry.py    # câmera: frente, esquerda/direita, cima, inclinação, TF (não precisa de nada)
python3 test_dynamic_avoidance.py  # detecção de colisão prevista e ponto de escape (não precisa de ROS)
```
O segundo valida a lógica dos nós (planejar → voar → chegar → replanejar). Ele **não** testa o
ROS de verdade, o RViz nem o DDS: isso só se verifica no Ubuntu com ROS instalado.

## Se você mudar o cenário

Edite só `scene_config.py` na pasta principal e rode `bash sync_core.sh` (copia para dentro do
pacote). O `test_ros_nodes_stub.py` avisa se as cópias ficaram diferentes.

## Etapa 2: Gazebo (ainda não implementada)

O que eu confirmei na doc do Gazebo: o sistema `MulticopterVelocityControl` aceita um comando
de velocidade (Twist) em **eixos do corpo** e precisa de um `MulticopterMotorModel` por hélice;
o exemplo vem no próprio gz-sim (mundo `quadcopter.sdf`, modelo X3). O plano:
1. `ros-jazzy-ros-gz` (Gazebo Harmonic + ponte ROS↔Gazebo). **Pode não caber em 6 GB**: meça com
   `apt-get -s` como acima. Dá para rodar o Gazebo só como servidor, sem janela (`gz sim -s`), e
   ver tudo no RViz.
2. Um nó pequeno converte `/drone/cmd_vel` (mapa) para eixos do corpo usando a orientação do odom.
3. O Gazebo publica a odometria em `/drone/odom`; o `drone_sim_node` sai de cena.
Não escrevi isso ainda porque não dá para testar sem o Gazebo instalado, e quero primeiro
confirmar que a etapa 1 roda aí e quanto espaço sobra.

## Etapa 3: Isaac Sim

Mesmo contrato de tópicos, usando a ponte ROS 2 do Isaac Sim (a doc recomenda Ubuntu 24.04 + Jazzy).

## Desvio de objetos lancados + retorno (dodge.py)

`planner_node` agora usa o `DodgeController` (`dodge.py`) no lugar do `continuous_avoidance_velocity`
(o `dynamic_avoidance.py` continua no projeto e nos testes antigos, mas nao e mais usado no voo).
Entrada: `/drone/dynamic_obstacle_markers` (o mesmo do `obstacle_launcher_node`). Saidas novas:
`/drone/dodge_state` (CRUISE | DODGE | RETURN) e `/drone/dodge_viz` (ancora laranja);
`/drone/status` = `avoiding_obstacle` durante DODGE/RETURN.

Por que o antigo "ignorava" as bolas (medido no laco fechado, mini-ROS):
1. So rodava enquanto o drone seguia a rota: **parado no objetivo ignorava tudo**.
2. Correcao fixa (1 direcao lateral, ~1 m/s) somada ao avanco, sem checar se o drone consegue
   mesmo sair a tempo (aceleracao, tau); trocava de lado a cada ciclo.
3. Nao guardava o ponto de antes do desvio (so voltava para a rota).
4. Nao havia teste de laco fechado (so unitarios).

Como funciona agora: estima a velocidade de cada bola (regressao nas ultimas medidas), simula o
drone por 2 s com a mesma dinamica, e se a folga ate a bola ficar < raios + 0.25 m guarda a ancora e
escolhe a melhor entre ~80 velocidades candidatas (seguras para bolas, obstaculos fixos e limites).
Quando o caminho de volta fica seguro, volta a ancora e continua a rota.

Gravidade: `obstacle_launcher_node` joga em linha reta (planner `threat_gravity` = 0, padrao).
`thrower_node` (novo) joga em arco; use `ros2 launch drone_nav rviz_demo.launch.py ballistic:=true`
(planner com threat_gravity 9.81). Precisam ser iguais.

Testes sem ROS: `python3 test_dodge.py`, `python3 test_dodge_stub.py` (nos reais no mini-ROS),
`python3 dodge_sim.py --trials 30`. Nao testado: ROS/RViz/DDS de verdade, o launch com `ballistic:=true`,
Gazebo, Isaac Sim.

## Liga/desliga e ritmo das bolas

**Ligar/desligar** (vale para `obstacle_launcher_node` e `thrower_node`; ao desligar, a bola em voo some):
```
ros2 topic pub --once /drone/throw_enable std_msgs/msg/Bool "{data: false}"
ros2 topic pub --once /drone/throw_enable std_msgs/msg/Bool "{data: true}"
ros2 launch drone_nav rviz_demo.launch.py throw:=false     # ja sobe desligado
```
**Ritmo** (`wait_for_return:=true`, padrao): uma bola por vez. A proxima so sai quando nao ha bola em
voo, o drone voltou ao ponto de antes do desvio (`/drone/dodge_state` = CRUISE, ou seja, a menos de
0.3 m da ancora) e passou `rest_time` = 1.0 s desde esse retorno. Se ele desviar de novo durante o
descanso, a contagem zera. Primeira bola: depois de `start_delay` (3 s). Parametros por launcher:
`ros2 run drone_nav obstacle_launcher_node --ros-args -p rest_time:=2.0 -p start_delay:=5.0`
`wait_for_return:=false` volta ao modo antigo (uma bola a cada `launch_interval` s).
