# Simulação Enxame Brutalista — ROS 2, Gazebo e RViz2

Este pacote contém todos os scripts e arquivos de configuração prontos para rodar a simulação em outro computador Ubuntu (22.04 ou 24.04).

## Conteúdo do Pacote

- `instalar_ambiente.sh`: Instala automaticamente o ROS 2 (Humble ou Jazzy), Gazebo e RViz2 em uma máquina Ubuntu limpa.
- `executar_simulacao.sh`: Script principal que gera o mapa do Gazebo, inicia o nó de trajetória dos drones no ROS 2 e abre o RViz2 já configurado.
- `converter_para_gazebo.py`: Extrai os obstáculos estáticos do `.usda` ou `.usdz` e gera o arquivo `mundo_drones.sdf`.
- `reproduzir_voo.py`: Publica as transformações `TF` das entidades animadas (`drone0`, `drone1`, `ball0`...) e os obstáculos no tópico `/cenario_markers`.
- `visualizacao_drones.rviz`: Perfil pré-configurado do RViz2 (`Fixed Frame: map`, `TF` ativo e `MarkerArray` conectado em `/cenario_markers`).

---

## Como Executar no Outro Computador

1. **Descompacte este arquivo** em uma pasta (ex.: `~/simulacao_drones`) e coloque dentro dela o seu arquivo de cena (`exemplo_enxame_brutalista.usdz` ou `voo_animado.usda`).

2. **Dê permissão de execução aos scripts:**
   ```bash
   chmod +x instalar_ambiente.sh executar_simulacao.sh converter_para_gazebo.py reproduzir_voo.py
   ```

3. *(Apenas se o outro computador ainda não tiver ROS 2 instalado)* **Instale o ambiente:**
   ```bash
   ./instalar_ambiente.sh
   source ~/.bashrc
   ```

4. **Execute a simulação completa (RViz2 + Trajetória):**
   ```bash
   ./executar_simulacao.sh
   ```
   > **Nota:** O RViz2 já abrirá com o `Fixed Frame` em `map`, os eixos `TF` dos drones em movimento e os obstáculos carregados automaticamente, sem precisar configurar manualmente.

5. *(Opcional)* **Para abrir também o cenário 3D no Gazebo:**
   Em outro terminal, na mesma pasta, execute:
   ```bash
   export LIBGL_ALWAYS_SOFTWARE=1
   gz sim mundo_drones.sdf
   ```
