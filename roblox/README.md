# Roblox — ambiente de teste do enxame (Luau)

<p align="center"><img src="../assets/roblox_demo.gif" width="640" alt="Enxame no Roblox Studio com drone mestre pilotável"></p>

Roda o **mesmo enxame do Python** (A\* 3D, ORCA, desvio de bolas, falha de drone) dentro do Roblox Studio,
para testar sem GPU, sem VM e sem Isaac Sim. A lógica foi **portada para Luau** (não é só reprodução de um voo gravado):
o Roblox só desenha e lê o mouse; quem decide é o núcleo.

> **Isto NÃO é validação real do projeto.** O Roblox é um ambiente de teste. A telemetria e a física dos drones
> (massa pontual com limites de velocidade/aceleração) continuam simples e são o que deve ser validado depois
> (Isaac Sim / ROS 2). O valor aqui é ter a base principal rodando e conferida contra o Python.

## Como abrir no Studio (escolha UMA opção)

**A) Arquivo pronto — o mais simples.** Baixe `roblox/DroneSwarm.rbxlx` do GitHub (botão *Download raw file*),
dê dois cliques (abre no Roblox Studio) e aperte **Play (F5)** — o modo *Play*, não *Run*: precisa do cliente para
mostrar o painel e ler o mouse.

**B) Barra de comandos.** Abra um lugar vazio (*Baseplate* serve), menu **View > Command Bar**, cole o conteúdo
inteiro de `roblox/InstalarNoStudio.lua`, tecle Enter e aperte **Play (F5)**. Cria os scripts nos lugares certos.

**C) Rojo.** `rojo build roblox/default.project.json -o DroneSwarm.rbxlx` (ou `rojo serve`).

**D) À mão** (se A e B falharem): crie as pastas e scripts abaixo e cole o conteúdo do arquivo correspondente.

| Onde no Studio | Tipo | Nome | Arquivo |
|---|---|---|---|
| ReplicatedStorage | Folder | `SwarmCore` | — |
| └ SwarmCore | ModuleScript | `Vec`, `Dynamics`, `Planner`, `Orca`, `Rng`, `Threats`, `Dodge`, `SceneData`, `Swarm` | `src/core/<nome>.lua` |
| ReplicatedStorage | Folder | `SwarmView` | — |
| └ SwarmView | ModuleScript | `Config`, `World`, `Hud`, `CameraRig`, `App` | `src/view/<nome>.lua` |
| ServerScriptService | Script | `Setup` | `src/roblox/Setup.server.lua` |
| StarterPlayer > StarterPlayerScripts | LocalScript | `Sim` | `src/roblox/Sim.client.lua` |

Os nomes têm que ser exatamente esses (os módulos se acham pelo nome).

## Como usar

**Drone mestre (dourado)** é pilotado por você e é a câmera. Os outros drones o evitam (ORCA) e você manda neles com clique/toque no mapa.
Câmeras (botão *Camera*): mestre atrás (3ª pessoa), mestre FPV (dentro do drone) e livre. Controles do mestre: **W/S** frente/trás,
**A/D** de lado, **Q/E** gira, **R/F** sobe/desce; ou os dois **manches na tela** (esquerdo: andar; direito: girar e subir), que funcionam com
mouse e com toque (tablet/celular). Botões *Olhar mais para baixo/cima* inclinam a câmera do mestre. O mestre não bate em parede
(freio por distância, igual aos outros) e a telemetria dele aparece na última linha do painel.


- **Clique esquerdo (ou toque)** no mapa: manda o drone selecionado (ou todos) para aquele ponto, na altura escolhida (botões *Altura do clique*).
  O ponto é a interseção do raio do mouse com o plano horizontal naquela altura.
- **Câmera livre**: botão direito + arrastar gira, roda dá zoom, WASD anda, Q/E desce/sobe, Shift acelera.
- Painel da esquerda: tempo, bolas lançadas/acertos, toques entre drones, menor distância entre drones, e por drone
  estado (`CRUISE`/`DODGE`/`RETURN`/`CHEGOU`/`FALHOU`), posição, velocidade, distância ao objetivo, folga mínima e nº de desvios.
- Painel de eventos: bola lançada, desvio, chegada, toque, falha, recusa de objetivo.
- Botões: selecionar drone, bolas ligadas/desligadas, **falhar o selecionado (paira ou cai)**, parar todos, velocidade
  ×0,5/1/2/4, nº de drones (1–6), mapa (brutalista/padrão), reiniciar (missão A→B ou parados esperando clique).
- **Imprimir CSV no Output**: telemetria a cada 0,5 s de simulação (`t_s,drone,x,y,z,vx,vy,vz,vel,estado,dist_objetivo,folga_min,desvios`).
  Copie do painel *Output* para uma planilha e compare com o Python.

Escala: 1 m da simulação = 4 studs (`src/view/Config.lua`). Eixos: simulação (x, y, z) com z para cima → Roblox (x, z, −y).

## Como isso ajuda a validar telemetria e física depois

- **A física é trocável.** Cada drone é um `Dynamics` (`src/core/Dynamics.lua`): `pos`, `vel`, `acc`, `yaw_deg`, `params`, `speed()`,
  `step_velocity(v, dt)`, `attitude_deg()`. Para testar outro modelo (motores, arrasto, vento, atraso) troque `agent.drone` por outro
  objeto com essa interface — o planejador, o ORCA e o desvio não mudam.
- **Telemetria única.** `Swarm:telemetry()` e `Swarm:stats()` devolvem o que o painel mostra; o CSV tem as mesmas colunas
  que dá para exportar do Python. Rodando o mesmo cenário nos dois, as curvas devem coincidir (para runs **sem bolas**, o resultado
  ponta a ponta é igual ao Python — ver testes).

## O que foi testado, e como (fora do Studio)

Tudo abaixo roda no **Luau de linha de comando** (sem Roblox). Rodar da pasta `roblox/`: `luau tests/<arquivo>.lua`.

| Teste | O que confere | Resultado |
|---|---|---|
| `tests/test_golden.lua` | Luau × Python (saídas gravadas de `drone_dynamics`, `planner3d`, `orca`, `dodge`): trajetória do ponto-massa e atitude, `is_free`/`clearance`/`segment_free`, caminhos do A\* nos dois mapas, seguidor de waypoints, 80 casos de ORCA + 30 de plano ORCA, rastreador de bolas, `DodgeController` em malha fechada (4 cenários, mesma trajetória e mesmas transições) | 1090 checagens, 0 falhas |
| `tests/test_swarm.lua` | Drone mestre (não bate em parede nos 2 mapas, giro, direção, drones chegam com ele no mapa) e enxame completo: ponta a ponta × Python (8 configurações, sem bolas: tempo, toques, distância mínima, folga); porta 3,0/2,4/1,8 m nos dois sentidos (4 drones); falha de D1 (paira/cai, t = 2/5/8 s, 2 mapas); clique para enviar (objetivo recusado fora do mapa, dentro de obstáculo, perto demais; lote; `stop`); bolas (n = 4, 3 sementes); telemetria | 163 checagens, 0 falhas |
| `tests/bench_swarm.lua` | 3–6 drones, 2 mapas, com e sem bolas, 3 sementes (48 execuções) | todas chegaram, 0 toques, 0 acertos de bola |
| `python3 roblox/tools/run_view_stub.py` | A camada visual (`src/view`) contra um **Roblox falso** (`tests/roblox_stub.lua`): cria o mundo, os botões, converte eixos, orientação do drone, clique → objetivo, falha, câmera, CSV | 36 checagens, 0 falhas |
| `luau-analyze` | Sintaxe e tipos básicos de todos os arquivos | sem erros (só avisa que `script`/`game`/`Instance`… são globais do Roblox) |

Diferenças conhecidas em relação ao Python (por projeto): o gerador de números aleatórios é outro (`Rng.lua`, Park–Miller), então
**as bolas lançadas não são as mesmas** do Python — só o comportamento estatístico é comparável. A formação em grade **não foi portada**
(adiada, como no Python).

## O que NÃO foi testado (seja honesto ao apresentar)

- A **versão 1 foi aberta no Studio e funcionou** (mapa, drones, painel, missão A→B). O **drone mestre, os manches e as câmeras novas ainda não foram vistos no Studio**, nem em tablet/celular (toque).
- A **camada visual** só foi rodada contra o Roblox falso: aparência do mapa/drones, iluminação, câmera, leitura do mouse (inclusive
  `GetMouseLocation` + raio), layout do painel em telas pequenas e o desempenho num PC real **não foram vistos**.
- Parte visual usa APIs do Roblox escritas de memória (ex.: `Part.Shape = Cylinder`, `BindToRenderStep`, `AutomaticSize`); um erro
  aparece no painel *Output* do Studio — copie e me mande.
- O A\* roda em um único passo: ao clicar, a simulação **para ~0,2–0,6 s** (medido no Luau de linha de comando; o painel avisa
  quando passa de 0,25 s). Não há versão em *thread*/incremental.
- O modo *Run* (só servidor) não mostra o painel: use **Play**.
- Nada disto valida ROS 2, RViz, Gazebo, Isaac Sim ou os drones reais.

## Regenerar arquivos

```bash
python3 roblox/tools/gen_scene.py      # mapas -> src/core/SceneData.lua (a partir do Python)
python3 roblox/tools/gen_golden.py     # saídas do Python -> tests/golden.lua (demora ~1 min)
python3 roblox/tools/build_rbxlx.py    # DroneSwarm.rbxlx + InstalarNoStudio.lua a partir de src/
```

## Mapa Python ↔ Luau

| Python | Luau |
|---|---|
| `drone_dynamics.py` | `src/core/Dynamics.lua` |
| `planner3d.py` | `src/core/Planner.lua` |
| `orca.py` | `src/core/Orca.lua` |
| `threats.py` | `src/core/Threats.lua` (+ `Rng.lua`) |
| `dodge.py` | `src/core/Dodge.lua` |
| `scene_config.py`, `scene_brutalist.py` | `src/core/SceneData.lua` (gerado) |
| `swarm.py` (sem grade) | `src/core/Swarm.lua` |
| RViz / Isaac (desenho) | `src/view/*` + `src/roblox/*` |

Convenções: pontos são tabelas `{x, y, z}` (índices 1–3), sem tipos do Roblox no núcleo; o índice do drone (`idx`) é 0-based como no Python.
