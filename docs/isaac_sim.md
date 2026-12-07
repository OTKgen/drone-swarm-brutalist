# Drone com desvio de obstáculos — Isaac Sim 6.2.0

Um drone simplificado voa de A até B desviando de obstáculos. O planejador (A* em grade 3D)
e a dinâmica do drone rodam em **Python puro**; o Isaac Sim desenha a cena, o drone, a rota
planejada (amarela) e o voo real (ciano).

## Arquivos

| Arquivo | O que faz | Precisa de Isaac Sim? |
|---|---|---|
| `scene_config.py` | Obstáculos, início, objetivo e parâmetros. **Edite aqui** para mudar o cenário. | não |
| `planner3d.py` | Planejador A* 3D + seguidor de waypoints | não |
| `drone_dynamics.py` | Drone simplificado (limites de velocidade/aceleração) | não |
| `mission.py` | Junta tudo e mede o resultado | não |
| `scene_builder.py` | Cria a cena e o drone em USD | só `pxr` |
| `isaac_drone.py` | **Script principal do Isaac Sim** | sim |
| `test_all.py` | Testes (16 verificações) | não |

## 1) No seu notebook (grátis)

```
pip install usd-core
python test_all.py
```
Deve terminar com `TUDO OK`. Python 3.10+ (o Isaac Sim 6.0 usa 3.12).

## 2) Na nuvem (Brev, 1x L40S, Isaac Sim 6.2.0)

1. Suba a instância e exponha as portas 49100, 47998 e 8210 **só para o seu IP**.
2. Envie a pasta `drone/` para a instância (pelo Jupyter: botão de upload) para `~/drone`.
3. Prepare as pastas (o container roda como usuário 1234):
   ```
   sudo apt install -y acl
   mkdir -p ~/drone/saida
   setfacl -R -m u:1234:rwx ~/drone
   setfacl -R -d -m u:1234:rwx ~/drone
   ```
4. Entre no container, montando a pasta (comando da doc oficial + 1 linha `-v` para o projeto):
   ```
   docker run --name isaac-sim --entrypoint bash -it --gpus all -e "ACCEPT_EULA=Y" --rm --network=host \
       -e "PRIVACY_CONSENT=Y" \
       -v ~/docker/isaac-sim/cache/main:/isaac-sim/.cache:rw \
       -v ~/docker/isaac-sim/cache/computecache:/isaac-sim/.nv/ComputeCache:rw \
       -v ~/docker/isaac-sim/cache/kit:/isaac-sim/kit/cache:rw \
       -v ~/docker/isaac-sim/logs:/isaac-sim/.nvidia-omniverse/logs:rw \
       -v ~/docker/isaac-sim/config:/isaac-sim/.nvidia-omniverse/config:rw \
       -v ~/docker/isaac-sim/data:/isaac-sim/.local/share/ov/data:rw \
       -v ~/docker/isaac-sim/pkg:/isaac-sim/.local/share/ov/pkg:rw \
       -v ~/.cache/ov/hub:/var/cache/hub:rw \
       -v ~/drone:/workspace/drone:rw \
       -u 1234:1234 \
       nvcr.io/nvidia/isaac-sim:6.2.0
   ```
   (as pastas `~/docker/isaac-sim/...` são criadas pelos comandos da página de instalação da doc)
5. Dentro do container:
   ```
   ls /isaac-sim/python.sh            # confirme que existe (caminho esperado, não confirmado na doc)
   cd /workspace/drone
   /isaac-sim/python.sh isaac_drone.py --out /workspace/drone/saida
   ```
6. Resultado em `~/drone/saida/`: `drone_scene.usda` (a cena), `trajectory.csv`, `summary.json`.

## Para assistir ao voo (stream)

O container em modo headless só mostra a janela se o stream estiver ativo. A página da Brev usa
o Docker Compose (`tools/docker/docker-compose.yml`) e abre `http://<IP>:8210`. Se você subir o
stream por esse caminho, rode o script com `--realtime --hold 60` para o drone voar em tempo real
e a tela ficar aberta 60 s depois do fim. *Esta parte eu não consegui verificar: o jeito de
combinar o stream com um script próprio não está descrito na doc.*

## Se algo der erro

Cole aqui a saída completa do terminal. Pontos mais prováveis de ajuste, por ordem:
1. `python.sh` em outro caminho dentro do container.
2. Posicionamento da câmera (`set_camera` em `isaac_drone.py`) — só avisa, não quebra o script.
3. `ctx.new_stage()` — se falhar, o script imprime `[erro] nao foi possivel criar o stage`.

## 3) Bolas lançadas + desvio no Isaac Sim (novo)

`isaac_drone.py` agora, por padrão, lança bolas no drone, ele desvia e volta ao ponto de antes do desvio
(mesmo `dodge.py` do ROS, via `mission_dodge.py`; sem ROS). Bolas vermelhas, âncora laranja.
```
/isaac-sim/python.sh isaac_drone.py --out /workspace/drone/saida                  # bolas em arco
/isaac-sim/python.sh isaac_drone.py --straight --seed 4 --rest 1.0                # linha reta, outra sequencia
/isaac-sim/python.sh isaac_drone.py --no-balls                                    # so A -> B
```
Uma bola por vez, só depois de o drone voltar e `--rest` s de descanso. Saídas: `trajectory.csv`
(com `state` e `balls`), `summary.json` (bolas, acertos, desvios), `drone_scene.usda`.
Teste sem Isaac Sim: `pip install usd-core && python3 test_isaac_dodge.py` (script real com módulos falsos).
Não testado: Isaac Sim de verdade (GPU, renderização, API 6.2). O drone ganhou bateria, câmera, patins e LEDs (só visual).

## 4) Voo animado SEM Isaac Sim e SEM GPU (grátis)

```
pip install usd-core
python3 export_anim.py                      # saida/voo_animado.usda e .usdz (30 quadros/s)
python3 export_anim.py --straight --seed 4
```
Abra no Blender 4+ (File > Import > USD, tecla Espaço), no `usdview`, ou num visualizador online
(ex.: usd-viewer.needle.tools). Testado: o arquivo é gerado com 453 quadros e posições animadas.
NAO testado: abrir em Blender/visualizador online (animação pode não tocar online; teste com o .usdz).

## 5) Mapa brutalista e enxame (Python puro)

```
DRONE_MAP=brutalista python3 export_anim.py --straight           # 1 drone, mapa de espinhos
python3 export_anim.py --map brutalista --swarm 3                # 3 drones (bolas em linha reta)
python3 swarm.py --n 3 --seed 1                                  # so os numeros
python3 test_swarm.py
```
`DRONE_MAP=brutalista` vale para qualquer script (planejador, Isaac, ROS). Não testado no Isaac Sim real nem no ROS.

## 6) Enxame no Isaac Sim (novo; NÃO rodado no Isaac real)

`isaac_swarm.py` leva o `SwarmMission` (A* por drone + desvio de bolas + separação ORCA) para o Isaac, com um `DroneVisual` e uma trilha por drone.
O voo é calculado em Python puro (igual a `swarm.py`); o Isaac só desenha.
```
./python.sh isaac_swarm.py --n 4                                   # 4 drones, com bolas, headless
./python.sh isaac_swarm.py --n 4 --map brutalista --gui            # mapa de espinhos, com janela
./python.sh isaac_swarm.py --n 4 --no-balls --grid 17,3,4          # grade ate (17, 3, 4), sem bolas
./python.sh isaac_swarm.py --n 4 --fail 1@5 --fail 2@9:queda       # drone 1 paira aos 5 s; drone 2 cai aos 9 s
./python.sh isaac_swarm.py --n 4 --realtime --hold 60              # para assistir por stream
```
Saídas em `--out` (padrão `./saida`): `swarm_scene.usda`, `swarm_trajectory.csv` (uma coluna x/y/z/estado/chegou/falhou por drone), `swarm_summary.json`.
Código de saída: 0 = todos os drones sem falha chegaram; 1 = não chegaram; 2/3 = erro de argumento ou de cena.

**Testado:** `python3 test_isaac_swarm.py` roda o script de verdade com um Isaac de mentira (`isaacsim`/`omni.usd` falsos, stage USD em memória): 5 cenários
(sem bolas, com bolas, mapa brutalista, grade, falha) e 3 erros de argumento. **Não testado:** renderização, GPU e a API real do Isaac Sim 6.2
(a escolha da câmera tenta duas APIs e só avisa se nenhuma existir). Se algo quebrar na VM, mande a saída do terminal.

## Limitações conhecidas

- A física do drone é um modelo simples em Python (massa pontual com limites). O Isaac Sim só
  **desenha**; ele não calcula o voo. É suficiente para demonstrar planejamento + desvio, mas
  não é um quadricóptero com hélices simuladas (para isso: Pegasus + PX4).
- Os obstáculos são conhecidos de antemão (nada de sensores ainda).
