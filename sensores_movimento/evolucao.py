"""Algoritmo genetico simples (1 + 4) pra achar parametros de voo que cheguem rapido sem bater.

Cada geracao: N mapas aleatorios novos (esparso/paredes/floresta; N = N_MAPAS_POR_GERACAO, default 2),
1 ponto de chegada aleatorio por mapa (varia em X, Y e Z - nao e so 2D), 4 drones com genomas
diferentes (max_speed, max_accel, kp, tau) correndo pro MESMO ponto ao mesmo tempo em cada mapa (com
ORCA entre eles). A nota de cada genoma e a MEDIA dos N mapas (um genoma que so foi bem por sorte num
mapa facil nao vence mais sozinho). Quem tem a melhor media, sem bater em obstaculo nem encostar em
outro drone, vence. O genoma do vencedor vira a base (elitismo + 3 mutacoes) da proxima geracao, com
mapas diferentes de novo - assim o que sobrevive tende a funcionar em mapas variados, nao decorar um
mapa so.

Dois modos, mesmo algoritmo genetico:
  - CONHECIDO (padrao): os drones enxergam o mapa inteiro de uma vez. Mais rapido de treinar, usado
    pra achar os parametros de voo/ORCA em si.
  - DESCOBRIR (--descobrir): os drones comecam sem saber nada do mapa e descobrem obstaculos com os
    sensores (UWB+camera+ToF+LiDAR), como no `bench_descoberta.py`. E o objetivo final do projeto, mas
    cada geracao e bem mais lenta (dezenas de segundos reais em vez de poucos segundos).
"""
import json
import math
import os
import random
import sys
import time

# FieldMission (modo descobrir) le ADVANCE_BUDGET do ambiente NA IMPORTACAO; se nao tiver nada
# setado ainda, usa um orcamento bem maior que o padrao de tempo real (0.003s), senao o treino em
# lote fica refem de quanta CPU sobra na maquina (mesmo bug que travava o bench_descoberta.py antes).
os.environ.setdefault("ADVANCE_BUDGET", "0.05")

import mapas
import scene_config as cfg
from drone_dynamics import DroneParams
from field_mission import FieldMission
from sensores import SuiteConfig
from sim_network import SensorConfig
from swarm import SwarmMission


class _RaceMission(SwarmMission):
    """SwarmMission simples so processa UM job de rota por tick (um agente por vez). Em mapas com
    rota longa (ex.: paredes), isso faz o calculo do A* de 4 drones levar DEZENAS de segundos
    SIMULADOS so pra terminar de planejar - 3 drones ficavam parados o treino inteiro esperando a
    vez deles. Aqui cada tick usa um orcamento de tempo REAL (igual ao FieldMission) pra avancar
    TODAS as rotas pendentes, nao so uma."""
    ADVANCE_BUDGET = float(os.environ.get("ADVANCE_BUDGET", "0.05"))

    def _advance_search(self):
        deadline = time.perf_counter() + self.ADVANCE_BUDGET
        while self.jobs:
            super()._advance_search()
            if time.perf_counter() >= deadline:
                break

GENES = {  # nome: (minimo, maximo)
    "max_speed": (1.5, 10.0),
    "max_accel": (2.0, 18.0),  # bateu no teto antigo (10.0) depois de alargar os outros; alarguei de novo
    "kp": (0.8, 5.0),
    # tau e a constante de tempo da resposta de velocidade, mas a aceleracao sempre fica limitada
    # por max_accel (clamp em drone_dynamics.py) - entao um tau bem baixo so faz o controlador
    # "apostar tudo" no max_accel mais cedo (vira efetivamente bang-bang), sem risco de instabilidade
    # numerica (quem governa o limite fisico de verdade e max_accel). Por isso o piso pode ser bem
    # baixo; o vencedor bateu no piso antigo (0.15, depois 0.10) duas vezes seguidas.
    "tau": (0.02, 0.6),
}
TIPOS = ("esparso", "paredes", "floresta")
TIMEOUT = 45.0             # s simulados, mapa conhecido
TIMEOUT_DESCOBRIR = 90.0   # s simulados, modo descobrir (precisa de mais tempo pra mapear)
N_MAPAS_POR_GERACAO = int(os.environ.get("N_MAPAS_POR_GERACAO", "2"))


def genoma_aleatorio(rng):
    return {k: rng.uniform(lo, hi) for k, (lo, hi) in GENES.items()}


def mutar(genoma, rng, forca=0.12):
    novo = {}
    for k, (lo, hi) in GENES.items():
        sigma = (hi - lo) * forca
        novo[k] = min(hi, max(lo, genoma[k] + rng.gauss(0, sigma)))
    return novo


def proxima_geracao(vencedor, rng, n=4):
    pop = [dict(vencedor)]  # elitismo: o campeao passa sem mudar
    while len(pop) < n:
        pop.append(mutar(vencedor, rng))
    return pop


def correr(tipo, map_seed, genomas, ponto_seed=None, descobrir=False):
    """Roda uma geracao: mapa `tipo`/`map_seed`, 4 drones com `genomas` ate o MESMO ponto aleatorio.
    Devolve lista de resultados por drone: dict(tempo, chegou, bateu, tocou)."""
    mapas.mapa_aleatorio(map_seed, tipo, drones=4)
    ponto = mapas.ponto_alvo(ponto_seed if ponto_seed is not None else map_seed, 4)
    if descobrir:
        m = FieldMission(4, seed=map_seed, sensor=SensorConfig(),
                          suite=SuiteConfig.parse("cam,tof,uwb,lidar", 4),
                          hold=True, throw=False, descobrir=True)
        timeout = TIMEOUT_DESCOBRIR
    else:
        m = _RaceMission(4, seed=map_seed, hold=True, throw=False)
        timeout = TIMEOUT
    for i, g in enumerate(genomas):
        m.agents[i].drone.params = DroneParams(**g)
    erros = m.set_goals([(i, ponto) for i in range(4)])
    chegou_em = {}
    tocou = set()
    # a.arrived comeca True (hold=True = "parado, chegado" no ponto de partida) e so fica
    # confiavel depois que o job da rota desse drone (m.jobs[i], criado na hora pelo set_goals)
    # termina de rodar; por isso exige "i not in m.jobs" tambem.
    while m.t < timeout and not m.finished:
        m.step(1 / 60)
        for i, a in enumerate(m.agents):
            if i not in chegou_em and not a.crashed and i not in m.jobs and a.arrived:
                chegou_em[i] = m.t
        for i, a in enumerate(m.agents):
            for j, b in enumerate(m.agents):
                if i < j and math.dist(a.drone.pos, b.drone.pos) < 2 * cfg.DRONE_RADIUS:
                    tocou.add(i); tocou.add(j)
        if all(i in chegou_em or m.agents[i].crashed for i in range(4)):
            break
        if m.plan_errors and not m.transient_errors():
            break
    resultados = []
    for i, a in enumerate(m.agents):
        resultados.append(dict(
            tempo=round(chegou_em.get(i, timeout), 2),
            chegou=i in chegou_em,
            bateu=bool(a.crashed),
            tocou=i in tocou,
            dist_final=round(math.dist(a.drone.pos, ponto), 2),
            erro=erros.get(i),
        ))
    return resultados, ponto


def fitness(r):
    """Menor e melhor. Bateu ou tocou = descartado (bem pior que so nao chegar)."""
    if r["bateu"] or r["tocou"]:
        return 1e6 + r["dist_final"]
    if not r["chegou"]:
        return 1e3 + r["dist_final"]
    return r["tempo"]


def avaliar_geracao(pop, gen, seed, rng, descobrir=False):
    """Roda N_MAPAS_POR_GERACAO mapas diferentes com a MESMA populacao. A nota de cada genoma e a
    MEDIA das notas nos varios mapas - um genoma que so foi bem num mapa facil por sorte nao vence
    mais sozinho. Devolve (indice do melhor, nota media de cada genoma, detalhe de cada mapa)."""
    soma = [0.0] * len(pop)
    detalhes = []
    for k in range(N_MAPAS_POR_GERACAO):
        tipo = TIPOS[(gen + k) % 3] if (gen + k) % 9 < 3 else rng.choice(TIPOS)
        map_seed = seed * 1000 + gen * 100 + k
        resultados, ponto = correr(tipo, map_seed, pop, ponto_seed=map_seed + 500000, descobrir=descobrir)
        notas = [fitness(r) for r in resultados]
        for i, n in enumerate(notas):
            soma[i] += n
        detalhes.append(dict(tipo=tipo, map_seed=map_seed, ponto=[round(v, 2) for v in ponto],
                              resultados=resultados))
    media = [s / N_MAPAS_POR_GERACAO for s in soma]
    melhor = min(range(len(pop)), key=lambda i: media[i])
    return melhor, media, detalhes


def treinar(n_gen, seed=1, saida="evolucao.jsonl", retomar=None, descobrir=False):
    rng = random.Random(seed)
    if retomar:
        pop = retomar["pop"]
        g0 = retomar["gen"] + 1
    else:
        pop = [genoma_aleatorio(rng) for _ in range(4)]
        g0 = 0
    with open(saida, "a", encoding="utf8") as log:
        for gen in range(g0, g0 + n_gen):
            melhor, media, detalhes = avaliar_geracao(pop, gen, seed, rng, descobrir=descobrir)
            linha = dict(gen=gen, descobrir=descobrir, pop=pop, mapas=detalhes,
                         nota_media=[round(m, 2) for m in media],
                         vencedor=melhor, genoma_vencedor=pop[melhor])
            print(json.dumps(linha), file=log, flush=True)
            pop = proxima_geracao(pop[melhor], rng)
    return pop, gen


def carregar(saida):
    """Le a ultima linha do jsonl e devolve {'pop':..., 'gen':...} pra continuar o treino de onde parou."""
    try:
        with open(saida, encoding="utf8") as f:
            ultima = None
            for linha in f:
                if linha.strip():
                    ultima = linha
        if ultima is None:
            return None
        x = json.loads(ultima)
        rng = random.Random()
        return {"pop": proxima_geracao(x["genoma_vencedor"], rng), "gen": x["gen"]}
    except FileNotFoundError:
        return None


if __name__ == "__main__":
    n_gen = int(sys.argv[1]) if len(sys.argv) > 1 else 20
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    saida = sys.argv[3] if len(sys.argv) > 3 else "evolucao.jsonl"
    resto = sys.argv[4:]
    continuar = "continuar" in resto
    descobrir = "descobrir" in resto
    retomar = carregar(saida) if continuar else None
    pop, gen = treinar(n_gen, seed, saida, retomar=retomar, descobrir=descobrir)
    print(f"geracao {gen}: populacao final = {json.dumps(pop)}")
