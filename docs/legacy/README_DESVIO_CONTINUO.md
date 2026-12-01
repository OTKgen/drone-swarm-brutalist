> NOTA (2026-11-23): este texto descreve o desvio ANTIGO (dynamic_avoidance.py), que nao e mais usado no voo.
> O desvio atual e o dodge.py; veja CONTEXTO_PARA_GEMINI.md e o fim do README_ros2.md.

# Desvio contínuo de obstáculos móveis

Esta versão combina a velocidade nominal do próximo waypoint da rota A* com uma
correção lateral ou vertical calculada a partir da posição e velocidade estimada
dos obstáculos móveis publicados em `/drone/dynamic_obstacle_markers`.

O drone continua recebendo comando de avanço enquanto realiza a evasão. Quando
não há ameaça prevista, o controlador volta automaticamente à velocidade nominal
da rota. O comando combinado respeita `DroneParams.max_speed`.

## Limites do recurso

- A detecção usa os `MarkerArray` publicados pelo `obstacle_launcher_node`, não a
  imagem da câmera. Portanto, é uma simulação de percepção por estado ROS, não
  visão computacional real.
- A escolha de direção de evasão considera os obstáculos estáticos do planejador.
- Se o ambiente não oferecer espaço livre suficiente, a correção pode não garantir
  ausência de colisão. Esta é uma demonstração de navegação, não um controlador
  certificado para voo físico.

## Executar

```bash
source /opt/ros/humble/setup.bash
cd ~/drone/ros2_ws
colcon build --symlink-install --packages-select drone_nav
source install/setup.bash
ros2 launch drone_nav rviz_demo.launch.py
```

O launch já inicia `obstacle_launcher_node`, que lança esferas móveis em direção
à região do drone para exercitar o desvio.

## Testes sem ROS 2

Na raiz do projeto:

```bash
python3 test_dynamic_avoidance.py
python3 test_ros_nodes_stub.py
python3 test_all.py
```
