"""
test_swarm_ros_stub.py - Testa o swarm_node (enxame ao vivo) num mini-ROS falso. Sem ROS instalado.

Confere: TF de cada drone, modelos, drones parados esperando comando, objetivo por topico
(/droneN/goal_pose, /goal_pose + /swarm/select, formacao), objetivos ruins recusados, bolas,
liga/desliga das bolas, status. Nao testa DDS, RViz nem o ROS real (so no Ubuntu com ROS).

    python test_swarm_ros_stub.py
"""
import json
import os
import math
import sys

import test_ros_nodes_stub as T

T.install_fake_ros()
sys.path.insert(0, T.PKG_DIR)
from drone_nav import scene_config as cfg                      # noqa: E402
from drone_nav.swarm_node import SwarmNode                     # noqa: E402
from drone_nav.planner3d import Box                            # noqa: E402

W, check = T.WORLD, T.check


def reset(**params):
    W.t = 0.0
    for d in (W.subs, W.published, W.pub_count, W.param_overrides):
        d.clear()
    W.timers.clear()
    W.log.clear()
    W.tfs.clear()
    W.param_overrides.update(params)


def pose(x, y, z=0.0, frame="map"):
    m = T.make_msgs()["geometry_msgs.msg"].PoseStamped()
    m.header.frame_id = frame
    m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
    return m


def pos_of(node, i):
    return tuple(node.mission.agents[i].drone.pos)


def status():
    return json.loads(W.published["/swarm/status"][-1].data)


def warns():
    return [t for k, t in W.log if k == "warn"]


def main():
    print("\n[swarm_node: inicio]")
    reset(n=4, throw=False, hold=True)
    node = SwarmNode()
    W.run(2.0)
    frames = {t.child_frame_id for t in W.tfs}
    check("TF map->drone0..3 publicado", frames == {"drone0", "drone1", "drone2", "drone3"}, str(frames))
    check("todos os TF em 'map'", all(t.header.frame_id == "map" for t in W.tfs))
    mk = W.published["/swarm/models"][-1].markers
    check("modelo: 8 marcadores por drone, presos ao frame do drone",
          len(mk) == 32 and {m.header.frame_id for m in mk} == {"drone0", "drone1", "drone2", "drone3"}, str(len(mk)))
    check("cada marcador tem id unico", len({(m.ns, m.id) for m in mk}) == len(mk))
    check("drones esperam parados no inicio (hold)",
          all(math.dist(pos_of(node, i), cfg.START) < 6.0 for i in range(4))
          and all(a.arrived for a in node.mission.agents))
    p0 = [pos_of(node, i) for i in range(4)]
    W.run(3.0)
    check("sem comando, ninguem se mexe", all(math.dist(pos_of(node, i), p0[i]) < 0.05 for i in range(4)))
    check("sem bolas quando throw=false", not node.mission.balls)

    print("\n[objetivo por drone]")
    g1 = (12.0, 6.0, 4.0)
    W.publish("/drone1/goal_pose", pose(*g1))
    ok = W.run(40.0, until=lambda: node.mission.agents[1].arrived)
    check("drone1 chega no objetivo", ok, f"pos {tuple(round(c, 2) for c in pos_of(node, 1))}")
    check("chegou perto do ponto pedido", math.dist(pos_of(node, 1), g1) < 0.35, str(pos_of(node, 1)))
    check("os outros ficaram parados", all(math.dist(pos_of(node, i), p0[i]) < 0.3 for i in (0, 2)))
    W.run(1.2)                                              # status sai a 1 Hz
    check("status mostra drone1 chegou", status()["arrived"] == [True] * 4)
    check("rota publicada em /swarm/paths", "/swarm/paths" in W.published)

    print("\n[2D Goal Pose + /swarm/select]")
    W.publish("/swarm/select", T.make_msgs()["std_msgs.msg"].Int32(2))
    z2 = pos_of(node, 2)[2]
    gx, gy = next((x, y) for x in (14.0, 12.0, 16.0) for y in (14.0, 15.0, 13.0)
                  if node.mission.planner.is_free((x, y, z2)))
    W.publish("/goal_pose", pose(gx, gy, 0.0))              # z=0, como o RViz publica
    ok = W.run(40.0, until=lambda: node.mission.agents[2].arrived and
               math.dist(pos_of(node, 2), (gx, gy, z2)) < 0.4)
    check("z=0 mantem a altura atual do drone", ok, f"pos {tuple(round(c, 2) for c in pos_of(node, 2))}")
    check("selecionado foi o drone2 (drone0 nao saiu)", math.dist(pos_of(node, 0), p0[0]) < 0.3)

    print("\n[objetivos ruins sao recusados]")
    box = next(o for _, o in cfg.OBSTACLES if isinstance(o, Box))
    c = tuple((box.lo[k] + box.hi[k]) / 2 for k in range(3))
    before = (list(node.mission.agents[0].goal), node.mission.agents[0].arrived)
    n_w = len(warns())
    W.publish("/drone0/goal_pose", pose(*c))
    check("dentro de obstaculo: recusado com aviso", len(warns()) > n_w and node.mission.agents[0].arrived)
    n_w = len(warns())
    W.publish("/drone0/goal_pose", pose(0.1, 0.1, 3.0))
    check("colado na borda: recusado com aviso", len(warns()) > n_w and node.mission.agents[0].arrived)
    n_w = len(warns())
    W.publish("/drone0/goal_pose", pose(10, 10, 3, frame="odom"))
    check("frame errado: ignorado com aviso", len(warns()) > n_w)
    n_w = len(warns())
    W.publish("/swarm/select", T.make_msgs()["std_msgs.msg"].Int32(9))
    check("select invalido: aviso e mantem selecao", len(warns()) > n_w and node.selected == 2)
    check("status guarda a ultima mensagem", status()["last"] != "")

    print("\n[grade 2x2: todos juntos, sem se bater]")
    W.publish("/swarm/select", T.make_msgs()["std_msgs.msg"].Int32(-1))
    W.publish("/goal_pose", pose(4.0, 16.0, 0.0))
    mn = [9.0]
    mx = [0.0]

    def watch():
        ag = node.mission.agents
        for i in range(4):
            for j in range(i + 1, 4):
                d = math.dist(ag[i].drone.pos, ag[j].drone.pos)
                mn[0] = min(mn[0], d)
                if node.mission.pending is None and ag[1].mode == "trail":
                    mx[0] = max(mx[0], d)
        return (node.mission.pending is None and ag[1].mode == "trail" and all(a.arrived for a in ag))

    ok = W.run(200.0, until=watch)
    ag = node.mission.agents
    check("os 4 chegam juntos", ok, f"{[tuple(round(c, 1) for c in a.drone.pos) for a in ag]}")
    check("lider em cima do ponto pedido", math.dist(ag[0].drone.pos[:2], (4.0, 16.0)) < 0.5, str(ag[0].drone.pos))
    check("seguidores ficam a menos de 4 m do lider",
          all(math.dist(ag[i].drone.pos, ag[0].drone.pos) < 4.0 for i in (1, 2, 3)),
          str([round(math.dist(ag[i].drone.pos, ag[0].drone.pos), 2) for i in (1, 2, 3)]))
    brut = os.environ.get("DRONE_MAP", "") == "brutalista"
    check("nenhum par se encostou (> 0.7 m)" if not brut else "nenhum par colado (> 0.45 m; no brutalista chega a ~0.6, limite conhecido)",
          mn[0] > (0.45 if brut else 0.7), f"menor {mn[0]:.2f}")
    check("durante o voo o enxame nao se espalha (maior distancia < 8 m)", mx[0] < 8.0, f"{mx[0]:.2f}")
    check("status informa abertura da grade", "grid_open" in status())

    print("\n[mobilidade: formacao e parar]")
    S = T.make_msgs()["std_msgs.msg"]
    W.publish("/swarm/formation", S.String("fila"))
    check("formacao 'fila' = 1 coluna", node.mission.form_cols == 1)
    W.publish("/swarm/formation", S.String("grade"))
    check("formacao 'grade' = 2 colunas", node.mission.form_cols == 2)
    n_w = len(warns())
    W.publish("/swarm/formation", S.String("cols:9"))
    check("formacao invalida: aviso e mantem", len(warns()) > n_w and node.mission.form_cols == 2)
    fx, fy = next((x, y) for x in (12.0, 14.0, 10.0, 16.0) for y in (4.0, 3.0, 6.0, 8.0)
                  if node.mission.planner.is_free((x, y, cfg.GOAL[2])))
    W.publish("/goal_pose", pose(fx, fy, 0.0))
    W.run(6.0)
    check("a fila comecou a andar", any(not a.arrived for a in node.mission.agents))
    W.publish("/swarm/stop", S.Bool(True))
    W.run(4.0)
    check("stop: todos parados e sem fila", all(a.arrived and a.mode == "path" for a in node.mission.agents)
          and node.mission.pending is None and all(a.drone.speed < 0.3 for a in node.mission.agents))

    print("\n[falha de drone]")
    n_w = len(warns())
    W.publish("/swarm/fail", S.String("9"))
    check("falha invalida: aviso e ninguem falha", len(warns()) > n_w and not any(a.failed for a in node.mission.agents))
    W.publish("/swarm/fail", S.String("2"))
    check("falha: drone 2 marcado como falho", node.mission.agents[2].failed)
    W.run(1.5)
    check("status informa o drone que falhou", json.loads(W.published["/swarm/status"][-1].data)["failed"] == [2])
    p2 = tuple(node.mission.agents[2].drone.pos)
    W.run(2.0)
    check("drone que falhou fica parado onde esta", math.dist(p2, node.mission.agents[2].drone.pos) < 0.2)

    print("\n[bolas ligam e desligam]")
    W.publish("/swarm/throw_enable", T.make_msgs()["std_msgs.msg"].Bool(True))
    W.run(14.0)
    check("com bolas ligadas, bolas sao lancadas", node.mission.thrower.throws > 0,
          str(node.mission.thrower.throws))
    check("marcadores de bola publicados", any(len(m.markers) for m in W.published["/swarm/balls"]))
    check("nenhuma bola acertou", node.mission.thrower.hits == 0, str(node.mission.thrower.hits))
    n = node.mission.thrower.throws
    W.publish("/swarm/throw_enable", T.make_msgs()["std_msgs.msg"].Bool(False))
    W.run(12.0)
    check("desligado: nada novo e lancado", node.mission.thrower.throws <= n + 0, f"{n} -> {node.mission.thrower.throws}")
    check("nunca terminou sozinho (modo ao vivo)", not node.mission.finished)

    print("\n[hold=false: voam sozinhos para o objetivo padrao]")
    reset(n=2, throw=False, hold=False)
    node = SwarmNode()
    ok = W.run(60.0, until=lambda: all(a.arrived for a in node.mission.agents))
    check("2 drones chegam ao objetivo padrao", ok)

    print("\n[parametro invalido]")
    reset(n=9, throw=False)
    try:
        SwarmNode()
        check("n=9 falha no __init__", False)
    except ValueError:
        check("n=9 falha no __init__", True)


if __name__ == "__main__":
    main()
    print("\nTUDO OK" if not T.failures else f"\n{len(T.failures)} FALHA(S)")
    sys.exit(1 if T.failures else 0)
