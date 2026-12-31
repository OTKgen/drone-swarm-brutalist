"""Demonstracao: mapas e pontos sorteados, drones comecam sem mapa e descobrem com os sensores."""
import json, math, os, sys, time, itertools
os.environ.setdefault("ADVANCE_BUDGET", "10"); os.environ.setdefault("DRONE_MAP", "padrao")
from multiprocessing import Pool
import colab
ev = colab.ev
BASE = 900000


def um(k):
    tipo, seed, n = ev.TIPOS[k % 3], BASE + k, 4
    try:
        ev.mapas.mapa_aleatorio(seed, tipo, drones=n)
        ponto = ev.mapas.ponto_alvo(colab.semente_ponto(n, "normal", tipo, seed), n)
    except RuntimeError:
        return dict(k=k, sem_mapa=True)                   # o gerador nao achou mapa com caminho
    m = ev.FieldMission(n, seed=seed, sensor=ev.SensorConfig(), suite=ev.SuiteConfig.parse("cam,tof,uwb,lidar", 4),
                        hold=True, throw=False, descobrir=True)
    for a in m.agents:
        a.drone.params = ev.DroneParams(**colab.CAMPEAO)
    m.set_goals([(i, ponto) for i in range(n)])
    quadros, visto, novos, toques, prox, ini = [], set(), [], set(), 0.0, time.time()
    while m.t < ev.TIMEOUT_DESCOBRIR and not m.finished and time.time() - ini < 300:
        m.step(1 / 60)
        if m.t >= prox:
            prox += 0.2
            quadros.append([[round(v, 2) for v in a.drone.pos] for a in m.agents])
            d = m.mapa.occ - visto
            visto |= d
            novos.append([list(c) for c in d])
        for i, j in itertools.combinations(range(n), 2):
            if math.dist(m.agents[i].drone.pos, m.agents[j].drone.pos) < 0.7:
                toques.add((i, j))
    chegou = sum(bool(a.arrived) and not a.crashed and a.idx not in m.jobs for a in m.agents)
    r = dict(k=k, tipo=tipo, seed=seed, n=n, chegou=chegou, bateu=sum(bool(a.crashed) for a in m.agents),
             toques=len(toques), t=round(m.t, 1), ponto=[round(v, 2) for v in ponto])
    if k < 15:                                            # as primeiras 15 viram demonstracao (sem escolher)
        r.update(quadros=quadros, novos=novos, res=m.mapa.res, obstaculos=colab._obstaculos(),
                 limites=list(ev.cfg.BOUNDS_MAX))
    return r


if __name__ == "__main__":
    fim = time.time() + float(sys.argv[1])
    feitos = set()
    if os.path.exists("demo.jsonl"):
        for l in open("demo.jsonl"):
            try: feitos.add(json.loads(l)["k"])
            except ValueError: pass
    fila = iter(k for k in range(300) if k not in feitos)
    with open("demo.jsonl", "a") as f, Pool(2) as p:
        andando = []
        while True:
            while len(andando) < 2 and time.time() < fim:
                k = next(fila, None)
                if k is None: break
                andando.append(p.apply_async(um, (k,)))
            if not andando: break
            time.sleep(0.2)
            for x in [x for x in andando if x.ready()]:
                andando.remove(x); f.write("\n" + json.dumps(x.get())); f.flush()
