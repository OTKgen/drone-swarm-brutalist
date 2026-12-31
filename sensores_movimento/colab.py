"""Bateria pesada para rodar no Colab: procura falhas em cenarios nunca testados e depois treina o
modo descobrir. Salva tudo a cada missao; rodar o mesmo comando de novo continua de onde parou.

  python colab.py --horas 8                 # alterna treino e bateria
  python colab.py --horas 4 --etapa bateria
  python colab.py --repetir 6 ruim paredes 70012     # repete uma falha
"""
import os
import sys

if os.environ.get("PYTHONHASHSEED") != "0":               # mesma semente = mesmo voo
    os.environ["PYTHONHASHSEED"] = "0"
    os.execv(sys.executable, [sys.executable] + sys.argv)
os.environ.setdefault("ADVANCE_BUDGET", "10")             # A* nao depende da velocidade da maquina
os.environ.setdefault("DRONE_MAP", "padrao")

import argparse
import itertools
import json
import math
import random
import threading
import time
import traceback
import zipfile
import zlib
from multiprocessing import Pool

import evolucao as ev

PASTA = "resultados"
CAMPEAO = {"max_speed": 5.26, "max_accel": 18.0, "kp": 2.35, "tau": 0.177}
DRONES = (4, 5, 6)
LIMITE_REAL = 600                                        # s de relogio por missao
RADIO = {"normal": {}, "ruim": dict(radio_sigma=0.30, loss=0.40, delay=0.50)}


def semente_ponto(n, radio, tipo, seed):
    """Cada rodada tem seu proprio ponto; a mesma rodada sempre repete o mesmo (da para refazer a falha)."""
    return zlib.crc32(f"{n}-{radio}-{tipo}-{seed}".encode())


def missao(n, radio, tipo, seed, genoma):
    """Uma missao no modo descobrir: n drones iguais ate o mesmo ponto."""
    ini = time.time()
    r = dict(n=n, radio=radio, tipo=tipo, seed=seed)
    try:
        ev.mapas.mapa_aleatorio(seed, tipo, drones=n)
        ponto = ev.mapas.ponto_alvo(semente_ponto(n, radio, tipo, seed), n)
        r["ponto"] = [round(v, 2) for v in ponto]
        m = ev.FieldMission(n, seed=seed, sensor=ev.SensorConfig(**RADIO[radio]),
                            suite=ev.SuiteConfig.parse("cam,tof,uwb,lidar", 4),
                            hold=True, throw=False, descobrir=True)
        for a in m.agents:
            a.drone.params = ev.DroneParams(**genoma)
        erros = m.set_goals([(i, ponto) for i in range(n)])
        vistos, toques = set(), []
        quadros, prox = [], 0.0
        while m.t < ev.TIMEOUT_DESCOBRIR and not m.finished:
            if time.time() - ini > LIMITE_REAL:
                r["estourou_tempo_real"] = True
                break
            m.step(1 / 60)
            if m.t >= prox:                                # trajetoria para o painel (5 por segundo simulado)
                prox += 0.2
                quadros.append([[round(v, 2) for v in a.drone.pos] for a in m.agents])
            for i, j in itertools.combinations(range(n), 2):
                d = math.dist(m.agents[i].drone.pos, m.agents[j].drone.pos)
                if d < 2 * ev.cfg.DRONE_RADIUS and (i, j) not in vistos:
                    vistos.add((i, j))
                    toques.append(dict(t=round(m.t, 2), par=(i, j), d=round(d, 2)))
        chegou = sum(bool(a.arrived) and not a.crashed and a.idx not in m.jobs for a in m.agents)
        r.update(chegou=chegou, bateu=sum(bool(a.crashed) for a in m.agents), toques=toques,
                 t=round(m.t, 1), erros={str(k): str(v) for k, v in {**erros, **m.plan_errors}.items()})
        gravar_replay(dict(r, ponto=ponto, quadros=quadros, id=f"{time.time():.3f}"))
    except Exception:
        r.update(excecao=traceback.format_exc()[-800:])
    r["seg_reais"] = round(time.time() - ini, 1)
    return r


def _obstaculos():
    out = []
    for _, o in ev.cfg.OBSTACLES:
        if hasattr(o, "lo"):
            out.append(["caixa", list(o.lo), list(o.hi)])
        else:
            out.append(["esfera", list(o.center), o.radius])
    return out


def _escrever(caminho, dados):
    tmp = f"{caminho}.{os.getpid()}.tmp"
    with open(tmp, "w", encoding="utf8") as f:
        json.dump(dados, f)
    os.replace(tmp, caminho)


def gravar_replay(dados):
    """Ultima missao terminada, com mapa e trajetorias, para o painel desenhar."""
    try:
        dados.update(obstaculos=_obstaculos(), limites=list(ev.cfg.BOUNDS_MAX))
        os.makedirs(PASTA, exist_ok=True)
        _escrever(os.path.join(PASTA, "replay.json"), dados)
    except OSError:
        pass


def publicar():
    """Junta tudo que o painel mostra em painel.json (um arquivo so, facil de baixar)."""
    try:
        with open(os.path.join(PASTA, "replay.json"), encoding="utf8") as f:
            replay = json.load(f)
    except (OSError, ValueError):
        replay = None
    gens = [{k: x.get(k) for k in ("gen", "notas", "vencedor", "genoma_vencedor", "toques", "chegaram", "tempos")}
            for x in ler(os.path.join(PASTA, "treino_descobrir.jsonl"))]
    bat = ler(os.path.join(PASTA, "bateria.jsonl"))
    ok = [x for x in bat if "excecao" not in x]
    falhas = [x for x in bat if "excecao" in x or x["chegou"] < x["n"] or x["bateu"] or x["toques"]]
    total = dict(missoes=len(bat), drones=sum(x["n"] for x in ok), chegaram=sum(x["chegou"] for x in ok),
                 toques=sum(len(x["toques"]) for x in ok), bateu=sum(x["bateu"] for x in ok), falhas=len(falhas),
                 ultimas=[{k: x.get(k) for k in ("n", "radio", "tipo", "seed", "chegou", "bateu")}
                          | {"toques": len(x.get("toques", []))} for x in falhas[-8:]])
    _escrever("painel.json", dict(hora=time.time(), replay=replay, geracoes=gens, bateria=total))


def _publicar_sempre():
    while True:
        try:
            publicar()
        except Exception:
            traceback.print_exc()
        time.sleep(3)


def _missao(args):
    return missao(*args)


def ler(caminho):
    linhas = []
    if os.path.exists(caminho):
        with open(caminho, encoding="utf8") as f:
            for linha in f:
                try:
                    linhas.append(json.loads(linha))
                except ValueError:
                    pass                                   # linha cortada por queda da VM
    return linhas


def bateria(pool, fim):
    caminho = os.path.join(PASTA, "bateria.jsonl")
    feitos = {(x["n"], x["radio"], x["tipo"], x["seed"]) for x in ler(caminho)}

    def fila():                                            # alterna os cenarios: cobertura equilibrada
        for seed in itertools.count(70000):
            for n, radio, tipo in itertools.product(DRONES, RADIO, ev.TIPOS):
                if (n, radio, tipo, seed) not in feitos:
                    yield n, radio, tipo, seed, CAMPEAO

    fontes = fila()
    total = len(feitos)
    andando = []
    with open(caminho, "a", encoding="utf8") as log:
        log.write("\n")
        while andando or time.time() < fim:
            while len(andando) < (os.cpu_count() or 2) and time.time() < fim:
                andando.append(pool.apply_async(missao, next(fontes)))
            time.sleep(0.2)
            for p in [p for p in andando if p.ready()]:     # uma missao lenta nao segura as outras
                andando.remove(p)
                r = p.get()
                print(json.dumps(r), file=log, flush=True)
                total += 1
                ruim = "excecao" in r or r["chegou"] < r["n"] or r["bateu"] or r["toques"]
                print(f"[bateria {total}] n={r['n']} radio={r['radio']} {r['tipo']} seed={r['seed']} "
                      f"{'FALHA' if ruim else 'ok'} ({r['seg_reais']}s)", flush=True)
                if total % 10 == 0:
                    resumo()
    resumo()


def nota(r):
    if "excecao" in r:
        return 1000.0
    return r["t"] + 30 * len(r["toques"]) + 60 * (r["n"] - r["chegou"]) + 200 * r["bateu"]


def treino(pool, fim, mapas_por_gen=6, populacao=4):
    caminho = os.path.join(PASTA, "treino_descobrir.jsonl")
    antes = ler(caminho)
    campeao = antes[-1]["genoma_vencedor"] if antes else CAMPEAO
    gen = antes[-1]["gen"] + 1 if antes else 0
    with open(caminho, "a", encoding="utf8") as log:
        log.write("\n")
        while time.time() < fim:
            rng = random.Random(1000 + gen)
            pop = [campeao] + [ev.mutar(campeao, rng) for _ in range(populacao - 1)]
            jobs = [(4, "normal", ev.TIPOS[k % 3], 500000 + gen * 100 + k, g)
                    for g in pop for k in range(mapas_por_gen)]
            res = pool.map(_missao, jobs, chunksize=1)
            blocos = [res[i * mapas_por_gen:(i + 1) * mapas_por_gen] for i in range(populacao)]
            notas = [round(sum(map(nota, b)) / mapas_por_gen, 2) for b in blocos]
            v = min(range(populacao), key=notas.__getitem__)
            campeao = pop[v]
            linha = dict(gen=gen, pop=pop, notas=notas, vencedor=v, genoma_vencedor=campeao,
                         tempos=[round(sum(r.get("t", 90) for r in b) / len(b), 1) for b in blocos],
                         toques=[sum(len(r.get("toques", [])) for r in b) for b in blocos],
                         chegaram=[sum(r.get("chegou", 0) for r in b) for b in blocos])
            print(json.dumps(linha), file=log, flush=True)
            print(f"[treino gen {gen}] notas={notas} venceu={v} "
                  f"toques={linha['toques'][v]} chegaram={linha['chegaram'][v]}/{4 * mapas_por_gen}", flush=True)
            gen += 1
            resumo()


def resumo():
    """Escreve resumo.txt e empacota resultados.zip (o que deve voltar)."""
    linhas = ler(os.path.join(PASTA, "bateria.jsonl"))
    out = ["n radio  tipo     missoes chegou% toques bateu excecoes"]
    for n, radio, tipo in itertools.product(DRONES, RADIO, ev.TIPOS):
        g = [x for x in linhas if (x["n"], x["radio"], x["tipo"]) == (n, radio, tipo)]
        if not g:
            continue
        ok = [x for x in g if "excecao" not in x]
        out.append(f"{n} {radio:6} {tipo:8} {len(g):7} {100 * sum(x['chegou'] for x in ok) / max(1, n * len(ok)):6.1f} "
                   f"{sum(len(x['toques']) for x in ok):6} {sum(x['bateu'] for x in ok):5} {len(g) - len(ok):8}")
    t = ler(os.path.join(PASTA, "treino_descobrir.jsonl"))
    if t:
        out.append(f"\ntreino: {len(t)} geracoes, campeao = {json.dumps(t[-1]['genoma_vencedor'])}")
    with open(os.path.join(PASTA, "resumo.txt"), "w", encoding="utf8") as f:
        f.write("\n".join(out) + "\n")
    with zipfile.ZipFile("resultados.zip.tmp", "w", zipfile.ZIP_DEFLATED) as z:
        for nome in os.listdir(PASTA):
            z.write(os.path.join(PASTA, nome))
    os.replace("resultados.zip.tmp", "resultados.zip")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--horas", type=float, default=8)
    ap.add_argument("--etapa", choices=("tudo", "bateria", "treino"), default="tudo")
    ap.add_argument("--repetir", nargs=4, metavar=("N", "RADIO", "TIPO", "SEED"))
    a = ap.parse_args()
    if a.repetir:
        n, radio, tipo, seed = a.repetir
        print(json.dumps(missao(int(n), radio, tipo, int(seed), CAMPEAO), indent=1))
        sys.exit()
    os.makedirs(PASTA, exist_ok=True)
    fim = time.time() + a.horas * 3600
    with Pool(os.cpu_count()) as pool:
        print(f"{os.cpu_count()} processos, {a.horas} h", flush=True)
        threading.Thread(target=_publicar_sempre, daemon=True).start()
        if a.etapa == "bateria":
            bateria(pool, fim)
        elif a.etapa == "treino":
            treino(pool, fim)
        else:                                             # alterna: a tabela do treino aparece cedo
            while time.time() < fim:
                ini = time.time()
                treino(pool, ini + 1)                     # uma geracao
                if time.time() < fim:
                    bateria(pool, min(fim, time.time() * 2 - ini))
    publicar()
    resumo()
    print(open(os.path.join(PASTA, "resumo.txt"), encoding="utf8").read())
