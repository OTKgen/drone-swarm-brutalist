"""Simulacao de formacao com exportacao dos pontos de telemetria em JSONL."""
import argparse
import json
import os
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mapa", choices=["padrao", "brutalista", "labirinto"])
    parser.add_argument("--formacao", choices=["fila", "grade", "linha", "v"], default="grade")
    parser.add_argument("--drones", type=int, choices=range(1, 7), default=3)
    parser.add_argument("--semente", type=int, default=1)
    parser.add_argument("--bolas", action="store_true")
    parser.add_argument("--saida", default="telemetria.jsonl")
    parser.add_argument("--sensor", action="store_true", help="sensor e rede simulados")
    parser.add_argument("--aleatorio", type=int, metavar="SEMENTE_MAPA", help="gera mapa aleatorio resolvivel")
    parser.add_argument("--tipo", choices=["esparso","paredes","floresta"], default="esparso")
    parser.add_argument("--descobrir", action="store_true", help="comeca sem saber o mapa; descobre com os sensores")
    parser.add_argument("--sensores", default="ideal", help="ideal | lista de uwb,cam,tof,lidar")
    parser.add_argument("--cams", type=int, choices=(2,4), default=2)
    parser.add_argument("--alcance", type=float, default=6)
    parser.add_argument("--fov", type=float, default=220)
    parser.add_argument("--ruido-pos", type=float, default=0.025)
    parser.add_argument("--ruido-vel", type=float, default=0.10)
    parser.add_argument("--atraso", type=float, default=0.20)
    parser.add_argument("--perda", type=float, default=0.10)
    targets = parser.add_mutually_exclusive_group()
    targets.add_argument("--ponto", nargs=3, type=float, action="append", metavar=("X","Y","Z"))
    targets.add_argument("--destino", nargs=3, type=float, metavar=("X","Y","Z"),
                         help="destino da formacao em metros")
    parser.add_argument("--pontos-aleatorios", type=int, metavar="RODADAS", help="sorteia pontos de chegada alcancaveis, RODADAS etapas por drone (usa --semente)")
    parser.add_argument("--falha", nargs=2, metavar=("ID","SEGUNDOS"))
    args = parser.parse_args()
    if args.mapa:
        os.environ["DRONE_MAP"] = args.mapa
    # scene_config carrega o mapa durante a importacao.
    import scene_config as cfg
    from field_mission import FieldMission
    from sim_network import SensorConfig
    from sensores import SuiteConfig
    if args.aleatorio is not None:
        import mapas
        mapas.mapa_aleatorio(args.aleatorio, args.tipo, drones=args.drones)
    suite = SuiteConfig.parse(args.sensores if not (args.descobrir and args.sensores == 'ideal') else 'cam,tof,uwb,lidar', args.cams if args.cams != 2 or not args.descobrir else 4)
    sensor = SensorConfig(args.alcance,args.fov,args.ruido_pos,args.ruido_vel,
                          delay=args.atraso,loss=args.perda) if (args.sensor or suite) else None
    failure = (int(args.falha[0]),float(args.falha[1])) if args.falha else None
    if failure and not (0 <= failure[0] < args.drones and failure[1] >= 0):
        parser.error("falha fora dos limites")
    mission = FieldMission(args.drones, sensor=sensor, suite=suite, seed=args.semente, throw=args.bolas, hold=True, descobrir=args.descobrir)
    rodadas = []
    if args.pontos_aleatorios:
        import mapas
        rodadas = mapas.pontos_aleatorios(args.semente, args.drones, args.pontos_aleatorios)
        args.ponto = [list(p) for p in rodadas.pop(0)]
        print("pontos sorteados:", [tuple(round(v, 1) for v in p) for p in args.ponto])
    try:
        if args.ponto:
            mission.set_tasks(args.ponto)
        else:
            mission.set_formation(args.destino or cfg.GOAL, formation=args.formacao)
    except ValueError as error:
        parser.error(str(error))
    reported = {}
    with open(args.saida, "w", encoding="utf8") as log:
        tick = 0
        while True:
            if tick % 6 == 0 or mission.finished or mission.plan_errors:
                print(json.dumps(mission.telemetry_point()), file=log)
                for i, change in mission.goal_adjustments.items():
                    if reported.get(i) != change:
                        point = tuple(round(v, 3) for v in change["resolved"])
                        print(f'D{i}: {change["requested"]} -> {point} (ajuste de {change["distance_m"]:.2f} m)')
                reported = dict(mission.goal_adjustments)
            if mission.finished and mission.success and rodadas and not mission.plan_errors:
                pts = rodadas.pop(0)
                print("proxima rodada:", [tuple(round(v, 1) for v in p) for p in pts])
                mission.finished = False; mission.success = False
                mission.set_goals([(i, p) for i, p in enumerate(pts)])
                continue
            if mission.finished or (mission.plan_errors and not mission.transient_errors()):
                break
            if failure and mission.t >= failure[1]:
                mission.fail(failure[0])
                failure = None
            mission.step(1 / 60)
            tick += 1
    print("tarefas" if args.ponto else args.formacao, mission.plan_errors or mission.reason, f"{mission.t:.2f} s",
          f"{mission.collisions} contatos", args.saida)
    if mission.suite:
        print("sensores", args.sensores, json.dumps(mission.suite.stats()))
    return 0 if mission.success and not mission.plan_errors else 1


if __name__ == "__main__":
    sys.exit(main())
