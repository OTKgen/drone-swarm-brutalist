> NOTA (2026-11-23): este texto descreve o desvio ANTIGO (dynamic_avoidance.py), que nao e mais usado no voo.
> O desvio atual e o dodge.py; veja CONTEXTO_PARA_GEMINI.md e o fim do README_ros2.md.

# Desvio dinamico de obstaculos — drone_nav

Esta atualizacao adiciona um teste de obstaculos moveis ao projeto ROS 2/RViz.

## Como funciona

- `obstacle_launcher_node` cria esferas moveis e as lanca em direcao a posicao atual do drone.
- As esferas sao publicadas em `/drone/dynamic_obstacle_markers` como `visualization_msgs/MarkerArray`.
- `planner_node` acompanha os IDs, estima a velocidade a partir das posicoes sucessivas e calcula o tempo ate uma possivel colisao (TTC) usando movimento relativo.
- Ao detectar risco, salva a posicao atual, escolhe uma manobra lateral/vertical que nao atravesse obstaculos estaticos nem a trajetoria prevista das esferas, e desvia.
- Quando a regiao e o caminho de volta estao livres, retorna exatamente ao ponto salvo e retoma o seguidor da rota original.
- Se nao houver ponto seguro, publica `avoidance_blocked` e comanda velocidade desejada zero. Se ocorrer contato real no simulador simplificado, publica `/drone/dynamic_collision` e registra erro no terminal.

Estados em `/drone/status`: `flying`, `avoiding_obstacle`, `returning_to_resume_point`, `avoidance_blocked` e `arrived`.

## Aplicar no Ubuntu da VM

Faça backup antes de substituir arquivos:

```bash
cp -a ~/drone ~/drone_backup_antes_desvio
```

Extraia o arquivo de patch na raiz do projeto (o arquivo tem a pasta `ros2_ws/...` relativa a `~/drone`):

```bash
cd ~/drone
tar -xzf ~/Downloads/drone_desvio_dinamico_patch.tar.gz
```

Compile e carregue o workspace:

```bash
source /opt/ros/humble/setup.bash
cd ~/drone/ros2_ws
colcon build --symlink-install --packages-select drone_nav
source install/setup.bash
```

Rode os testes sem ROS:

```bash
python3 ~/drone/test_dynamic_avoidance.py
python3 ~/drone/test_ros_nodes_stub.py
```

Inicie a demonstração completa:

```bash
ros2 launch drone_nav rviz_demo.launch.py
```

O lançador de obstáculos é iniciado automaticamente. No RViz, as esferas móveis aparecem em magenta. Para acompanhar os estados e colisões:

```bash
ros2 topic echo /drone/status
ros2 topic echo /drone/dynamic_collision
ros2 topic hz /drone/dynamic_obstacle_markers
```

O ciclo esperado durante o voo é `flying` → `avoiding_obstacle` → `returning_to_resume_point` → `flying` (e, ao final, `arrived`). O tópico de colisão deve permanecer sem mensagens.

## Limites desta versão

Os obstáculos móveis são esferas cinemáticas representadas por marcadores ROS, não corpos rígidos do Gazebo. A dinâmica do drone continua sendo o modelo de massa pontual existente no projeto. A detecção depende das posições publicadas pelo lançador; ainda não é uma percepção por câmera/LiDAR. A validação final precisa ser feita na VM com ROS 2 Humble, RViz e DDS reais.
