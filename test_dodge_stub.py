"""
test_dodge_stub.py - Desvio de bolas lancadas, com os nos ROS REAIS num mini-ROS falso.

Sobe drone_sim_node + planner_node + thrower_node. Confere: nenhuma bola acerta, estados
CRUISE->DODGE->RETURN->CRUISE, volta a rota e chega ao objetivo; e que SEM desvio as bolas
acertam (prova que o teste e dificil). Tambem o aviso de odom duplicado.

Nao testa ROS/DDS/RViz de verdade (so no Ubuntu com ROS).
    python test_dodge_stub.py
"""
import math
import sys

import test_ros_nodes_stub as T

T.install_fake_ros()
sys.path.insert(0, T.PKG_DIR)
from drone_nav import scene_config as cfg                      # noqa: E402
from drone_nav.drone_sim_node import DroneSimNode              # noqa: E402
from drone_nav.planner_node import PlannerNode                 # noqa: E402
from drone_nav.thrower_node import ThrowerNode                 # noqa: E402
from drone_nav.obstacle_launcher_node import ObstacleLauncherNode  # noqa: E402
from drone_nav.dodge import DodgeController                   # noqa: E402

W = T.WORLD
check = T.check


def reset():
    W.t = 0.0
    W.subs.clear()
    W.timers.clear()
    W.log.clear()
    W.published.clear()
    W.tfs.clear()
    W.pub_count.clear()


def build(seed, kind="line", dodge=True):
    """kind='line': obstacle_launcher_node (reta, sem gravidade). 'ballistic': thrower_node (arco)."""
    import random
    reset()
    sim = DroneSimNode()
    planner = PlannerNode()
    if kind == "line":
        thr = ObstacleLauncherNode()
        thr._params["seed"] = seed
        thr.rng = random.Random(seed)
    else:
        planner.dodge = DodgeController(planner.planner, planner.params, gravity=9.81)
        thr = ThrowerNode()
        thr.period = 2.0
        thr.thrower.seed = seed
        thr.thrower.rng = random.Random(seed)
        thr.rng = random.Random(seed + 1000)
    if not dodge:
        planner.dodge.observe = lambda t, items: None
    return sim, planner, thr


def hits_of(thr):
    return thr.thrower.hits if hasattr(thr, "thrower") else sum("COLISAO com obst" in s for _, s in W.log)


def throws_of(thr):
    return thr.thrower.throws if hasattr(thr, "thrower") else sum("lancado" in s for _, s in W.log)


def states():
    return [m.data for m in W.published.get("/drone/dodge_state", [])]


def mission(seed, kind, dodge=True):
    sim, planner, thr = build(seed, kind, dodge)
    ok = W.run(120, until=lambda: T.last("/drone/status") is not None and T.last("/drone/status").data == "arrived")
    return sim, planner, thr, ok


def test_with_dodge():
    print("\n[desvio com nos ROS (mini-ROS)]")
    for kind in ("line", "ballistic"):
        tot_t = tot_h = 0
        for seed in (1, 2, 3, 4):
            sim, planner, thr, ok = mission(seed, kind)
            odom = T.last("/drone/odom").pose.pose.position
            d = math.dist((odom.x, odom.y, odom.z), cfg.GOAL)
            wall = any(l == "warn" and "COLISAO: o drone" in s for l, s in W.log)
            tot_t += throws_of(thr)
            tot_h += hits_of(thr)
            check(f"[{kind}] seed {seed}: chegou ao objetivo", ok and d < 0.3, f"(t={W.t:.0f}s, dist {d:.2f} m, bolas {throws_of(thr)})")
            check(f"[{kind}] seed {seed}: sem bola no drone e sem batida fixa", hits_of(thr) == 0 and not wall)
        check(f"[{kind}] houve bolas lancadas", tot_t >= 10, f"({tot_t} lancadas, {tot_h} acertos)")
    st = states()
    check("estados DODGE e RETURN apareceram", "DODGE" in st and "RETURN" in st and st[-1] == "CRUISE", f"({st[:6]})")


def instrument(planner, thr):
    """Registra transicoes do estado de desvio e o estado/atividade no instante de cada lancamento."""
    rec = {"cruise_since": 0.0, "launches": []}
    orig = planner.dodge.update

    def upd(t, pos, vel, v_nom):
        prev = planner.dodge.state
        out = orig(t, pos, vel, v_nom)
        if out[1] == "CRUISE" and prev != "CRUISE":
            rec["cruise_since"] = W.t
        return out
    planner.dodge.update = upd
    if hasattr(thr, "thrower"):
        orig_throw = thr.thrower.throw

        def throw(t, pos, vel):
            rec["launches"].append((W.t, planner.dodge.state, len(thr.thrower.balls), rec["cruise_since"]))
            return orig_throw(t, pos, vel)
        thr.thrower.throw = throw
    else:
        orig_spawn = thr._spawn

        def spawn():
            rec["launches"].append((W.t, planner.dodge.state, len(thr.active), rec["cruise_since"]))
            return orig_spawn()
        thr._spawn = spawn
    return rec


def test_pacing_and_toggle():
    print("\n[ritmo: 1 bola por vez, so depois de voltar + 1 s de descanso; liga/desliga]")
    from std_msgs.msg import Bool
    for kind in ("line", "ballistic"):
        sim, planner, thr = build(3, kind)
        rec = instrument(planner, thr)
        W.run(60)
        L = rec["launches"]
        check(f"[{kind}] lancou varias bolas", len(L) >= 4, f"({len(L)} lancamentos)")
        check(f"[{kind}] nunca 2 bolas ao mesmo tempo", all(n == 0 for _, _, n, _ in L))
        check(f"[{kind}] sempre lanca em CRUISE", all(st == "CRUISE" for _, st, _, _ in L))
        check(f"[{kind}] >= 1 s de descanso depois de voltar a ancora",
              all(t - c >= 1.0 - 1e-6 for t, _, _, c in L),
              f"(menor descanso {min(t - c for t, _, _, c in L):.2f} s)")
        n0 = len(L)
        WORLD_publish = W.publish
        WORLD_publish("/drone/throw_enable", Bool(data=False))
        ball_count = len(thr.thrower.balls) if kind == "ballistic" else len(thr.active)
        W.run(15)
        check(f"[{kind}] desligado: bola em voo some e nada novo e lancado",
              ball_count == 0 and len(rec["launches"]) == n0, f"({len(rec['launches']) - n0} novos)")
        WORLD_publish("/drone/throw_enable", Bool(data=True))
        W.run(15)
        check(f"[{kind}] ligado de novo: volta a lancar", len(rec["launches"]) > n0)
    # comeca desligado pelo parametro
    reset()
    DroneSimNode()
    PlannerNode()
    la = ObstacleLauncherNode()
    la.enabled = False
    W.run(20)
    check("enabled=false: nenhum lancamento", la.next_id == 0)


def test_hover_after_arrival():
    print("\n[parado no objetivo, bolas continuam vindo (bug do codigo antigo: ignorava)]")
    sim, planner, thr, ok = mission(1, "line")
    h0 = hits_of(thr)
    W.run(40)
    check("chegou", ok)
    check("depois de chegar: 0 acertos em 40 s de bolas", hits_of(thr) == h0, f"({throws_of(thr)} lancadas no total)")
    check("ancora so existe durante o desvio", planner.dodge.anchor is None or planner.dodge.state != "CRUISE")


def test_control_without_dodge():
    print("\n[controle: SEM desvio as bolas acertam]")
    sim, planner, thr = build(1, "line", dodge=False)
    W.run(40)
    check("sem desvio, pelo menos 1 acerto", hits_of(thr) >= 1, f"({hits_of(thr)} de {throws_of(thr)})")


def test_ros_fixes():
    print("\n[correcoes vistas no ROS real (Humble)]")
    from geometry_msgs.msg import PoseStamped
    from drone_nav.scene_markers_node import SceneMarkersNode
    reset()
    SceneMarkersNode()
    W.run(1.5)
    bad = []
    for topic in ("/drone/scene", "/drone/model"):
        for m in T.last(topic).markers:
            vals = [m.pose.position.x, m.pose.position.y, m.pose.position.z, m.scale.x, m.scale.y, m.scale.z,
                    m.color.r, m.color.g, m.color.b, m.color.a]
            bad += [v for v in vals if not isinstance(v, float)]
    check("marcadores com campos float (ROS real recusa int)", not bad, f"({len(bad)} valores nao-float)")
    reset()
    sim = DroneSimNode()
    planner = PlannerNode()
    W.run(2.0)
    sim.drone.pos[1] = cfg.BOUNDS_MAX[1] + 0.3
    sim.drone.vel[1] = 2.0
    W.run(0.05)
    check("simulador limita o drone aos limites do mapa", sim.drone.pos[1] <= cfg.BOUNDS_MAX[1] and sim.drone.vel[1] <= 0.5)
    goal = PoseStamped()
    goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = cfg.BOUNDS_MAX[0] - 0.2, 10.0, 3.0
    W.run(1.0)
    W.publish("/goal_pose", goal)
    W.run(0.5)
    check("objetivo colado na parede externa e recusado", planner.pending_goal is None and T.last("/drone/status").data == "invalid_goal")
    # novo objetivo no meio de um desvio reinicia o desvio
    planner.dodge.state, planner.dodge.anchor = "DODGE", (5.0, 5.0, 3.0)
    planner._plan((18.0, 18.0, 3.0))
    check("novo objetivo durante desvio: volta a CRUISE e limpa a ancora",
          planner.dodge.state == "CRUISE" and planner.dodge.anchor is None and T.last("/drone/dodge_state").data == "CRUISE")


def test_duplicate_guard():
    print("\n[aviso de 2 publicadores em /drone/odom]")
    reset()
    DroneSimNode()
    DroneSimNode()
    PlannerNode()
    W.run(2.5)
    check("avisa odom duplicado", any(l == "error" and "drone_sim_node duplicado" in s for l, s in W.log))


if __name__ == "__main__":
    test_with_dodge()
    test_ros_fixes()
    test_pacing_and_toggle()
    test_hover_after_arrival()
    test_control_without_dodge()
    test_duplicate_guard()
    print("\n" + ("TUDO OK" if not T.failures else f"FALHARAM: {T.failures}"))
    sys.exit(1 if T.failures else 0)
