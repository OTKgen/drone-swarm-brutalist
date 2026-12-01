"""
test_dodge.py - Testa o desvio de objetos lancados em Python puro (sem ROS, sem Isaac Sim).

    python test_dodge.py
"""
import math
import random
import sys

import scene_config as cfg
from dodge import CRUISE, DODGE, DodgeController, ThreatTracker
from dodge_sim import build_planner, run
from drone_dynamics import DroneParams
from threats import Ball, ThrowGate

failures = []


def check(name, cond, info=""):
    print(("  OK   " if cond else "  FALHA"), name, info)
    if not cond:
        failures.append(name)


def test_tracker():
    print("\n[estimativa da velocidade da bola]")
    ball = Ball(0, (15.0, 5.0, 3.0), (-8.0, 1.0, 2.0), 0.0, 0.15)
    rng = random.Random(3)
    tr = ThreatTracker()
    for i in range(10):
        t = i / 30
        tr.observe(t, [(0, tuple(c + rng.gauss(0, 0.02) for c in ball.pos(t)), 0.15)])
    t_now = 9 / 30 + 0.02
    est = tr.active(t_now)
    check("1 objeto estimado", len(est) == 1)
    _, p, v, r = est[0]
    ev = math.dist(v, (-8.0, 1.0, 2.0 - 9.81 * t_now))
    ep = math.dist(p, ball.pos(t_now))
    check("velocidade estimada com erro < 0.5 m/s (ruido 2 cm)", ev < 0.5, f"({ev:.2f} m/s)")
    check("posicao estimada com erro < 5 cm", ep < 0.05, f"({ep * 100:.1f} cm)")
    tr2 = ThreatTracker()
    tr2.observe(0.0, [(0, ball.pos(0.0), 0.15)])
    tr2.observe(0.03, [(0, ball.pos(0.03), 0.15)])
    check("com so 2 medidas nao estima ainda", tr2.active(0.04) == [])
    check("objeto some se parar de ser visto", tr.active(t_now + 1.0) == [])


def test_state_machine():
    print("\n[maquina de estados]")
    pl = build_planner()
    ctrl = DodgeController(pl, DroneParams())
    pos, vel = (3.0, 15.0, 4.0), (0.0, 0.0, 0.0)
    v, s = ctrl.update(0.0, pos, vel, (0.0, 0.0, 0.0))
    check("sem ameaca: CRUISE e passa o comando da rota", s == CRUISE and v == (0.0, 0.0, 0.0))
    # bola vindo reto no drone, ~1.5 s
    ball = Ball(0, (10.0, 14.0 + 12.0, 4.0), (0.0, -8.0, 0.0), 0.0, 0.15)
    ball.v0 = (0.0, -8.0, 0.5 * 9.81 * 1.5)    # compensa a queda: chega na altura do drone
    ball.p0 = (3.0, 15.0 + 8.0 * 1.5, 4.0)
    t = 0.0
    seen = []
    drone_pos = list(pos)
    anchor = None
    v_first = None
    for i in range(30):
        t = i / 30
        ctrl.observe(t, [(0, ball.pos(t), 0.15)])
        v, s = ctrl.update(t, drone_pos, (0, 0, 0), (0.0, 0.0, 0.0))
        seen.append(s)
        if s == DODGE and anchor is None:
            anchor = ctrl.anchor
            v_first = v
    check("bola na rota de colisao dispara DODGE", DODGE in seen)
    check("ancora = posicao antes de desviar", anchor is not None and math.dist(anchor, pos) < 1e-6)
    check("primeiro comando de desvio nao e zero", v_first is not None and math.dist(v_first, (0, 0, 0)) > 0.5)


def test_gate():
    print("\n[ritmo dos lancamentos (ThrowGate)]")
    g = ThrowGate(rest_time=1.0, start_delay=3.0)
    fire = [t / 10 for t in range(0, 200) if g.update(t / 10, True, "CRUISE", 0)]
    check("primeiro lancamento so apos start_delay", fire and abs(fire[0] - 3.0) < 0.11, f"(t={fire[:1]})")
    g = ThrowGate(rest_time=1.0, start_delay=0.0)
    g.first_done = True
    check("nao lanca com bola em voo", not any(g.update(t / 10, True, "CRUISE", 1) for t in range(100)))
    check("nao lanca em DODGE nem RETURN",
          not any(g.update(t / 10, True, s_, 0) for t in range(100) for s_ in ("DODGE", "RETURN")))
    g.reset()
    seq = []
    for t10 in range(0, 60):
        t = t10 / 10
        state = "RETURN" if t < 2.0 else "CRUISE"       # volta a ancora em t = 2.0
        if g.update(t, True, state, 0):
            seq.append(t)
            break
    check("lanca 1.0 s depois de voltar a CRUISE", seq and abs(seq[0] - 3.0) < 0.11, f"(t={seq})")
    g.reset()
    seq = [t / 10 for t in range(0, 60) if g.update(t / 10, t > 1.0 and True, "CRUISE", 0)]
    check("desligado nao lanca", ThrowGate().update(10.0, False, "CRUISE", 0) is False)
    g2 = ThrowGate(rest_time=1.0, start_delay=0.0)
    g2.first_done = True
    g2.update(0.0, True, "CRUISE", 0)
    g2.update(0.5, True, "RETURN", 0)           # desviou de novo: contagem zera
    r = [t / 10 for t in range(6, 40) if g2.update(t / 10, True, "CRUISE", 0)]
    check("desvio no meio do descanso zera a contagem", r and abs(r[0] - 1.6) < 0.11, f"(t={r[:1]})")
    g3 = ThrowGate(wait_for_return=False, interval=3.0)
    f3 = [t for t in range(0, 10) if g3.update(float(t), True, "DODGE", 5)]
    check("modo antigo: 1 bola a cada intervalo", len(f3) == 4, f"({f3})")


def test_border_fixes():
    print("\n[correcoes: borda do mapa, ancora valida, reset]")
    import scene_config as cfg_
    pl = build_planner()
    # drone encostado na borda (dentro da margem do planejador): antes dava ValueError
    near_edge = (cfg_.BOUNDS_MAX[0] - 0.1, 17.0, 3.0)
    check("start colado na borda e projetado para celula livre (sem ValueError)",
          pl.plan(near_edge, (14.0, 17.5, 3.0)) is not None)
    ctrl = DodgeController(pl, DroneParams())
    a = ctrl._valid_anchor((cfg_.BOUNDS_MAX[0] + 0.2, 20.21, 3.0))
    check("ancora fora do mapa e trazida para dentro e para celula livre",
          all(cfg_.BOUNDS_MIN[k] <= a[k] <= cfg_.BOUNDS_MAX[k] for k in range(3)) and pl.is_free(a), f"({tuple(round(c, 2) for c in a)})")
    ctrl.state, ctrl.anchor = DODGE, (1.0, 1.0, 1.0)
    ctrl.reset()
    check("reset() volta a CRUISE e esquece a ancora", ctrl.state == CRUISE and ctrl.anchor is None)


def test_monte_carlo():
    print("\n[missoes completas com bolas (Monte Carlo)]")
    pl = build_planner()
    path = pl.plan(cfg.START, cfg.GOAL)
    res = [run(seed, 2.0, planner=pl, path=path) for seed in range(1, 11)]
    base = [run(seed, 2.0, dodge_on=False, planner=pl, path=path) for seed in range(1, 11)]
    thrown = sum(r["throws"] for r in res)
    hits = sum(r["hits"] for r in res)
    check("todas as 10 missoes chegam ao objetivo", all(r["arrived"] for r in res))
    check("nenhuma bola acerta o drone", hits == 0, f"({thrown} bolas, {hits} acertos)")
    check("nenhuma batida em obstaculo fixo", not any(r["wall_hit"] for r in res))
    check("SEM desvio as bolas acertam (controle)", sum(r["hits"] for r in base) >= 5,
          f"({sum(r['hits'] for r in base)} de {sum(r['throws'] for r in base)})")
    errs = [e for r in res for e in r["anchor_err"]]
    check("voltou ao ponto de antes do desvio (<= 0.31 m)", errs and max(errs) <= 0.31,
          f"({len(errs)} retornos, max {max(errs):.2f} m)")
    check("todas terminam em CRUISE", all(r["final_state"] == CRUISE for r in res))
    check("desvio maximo razoavel (< 4 m)", max(r["max_detour"] for r in res) < 4.0,
          f"(max {max(r['max_detour'] for r in res):.2f} m)")


if __name__ == "__main__":
    test_tracker()
    test_state_machine()
    test_gate()
    test_border_fixes()
    test_monte_carlo()
    print("\n" + ("TUDO OK" if not failures else f"FALHARAM: {failures}"))
    sys.exit(1 if failures else 0)
