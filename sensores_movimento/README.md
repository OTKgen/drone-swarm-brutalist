# Sensores e movimento do enxame

Os drones recebem só o ponto de destino, mapeiam o ambiente com sensores simulados, calculam a rota
e avisam os colegas da própria posição por rádio. **Somente simulação em Python. Não foi testado em drone real,
ROS, Gazebo nem Isaac Sim.**

Demonstração: baixe `demo.html` e abra no navegador.

## Resultado medido (4 drones, mapas e pontos sorteados)

| Missões | Drones que chegaram | Batidas em obstáculo | Missões com toque entre drones |
|---|---|---|---|
| 105 | 420 de 420 | 0 | 18 |

```bash
python demo.py 600        # roda missões novas por 600 s (continua de onde parou)
python resumo_demo.py     # resume
python fazer_demo.py      # gera demo.html
python test_sensores.py && python test_field_mission.py && python test_pontos.py
```

## O que falta

- Desvio de objetos móveis no modo com sensores (ainda não há).
- Toques entre drones.
- Falhas conhecidas: já houve mapa em que um drone travou sem achar conexão com a rota.
- Supõe que cada drone sabe a própria posição (no real: GPS ou âncoras UWB).
