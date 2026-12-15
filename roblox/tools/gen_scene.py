#!/usr/bin/env python3
"""Gera roblox/src/core/SceneData.lua a partir dos mapas do Python (scene_config / scene_brutalist).
Rodar da raiz do repositorio:  python3 roblox/tools/gen_scene.py
Assim o mapa do Roblox e EXATAMENTE o que o planejador Python enxerga."""
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, ROOT)
os.environ.pop("DRONE_MAP", None)

import scene_brutalist  # noqa: E402
import scene_config as cfg  # noqa: E402
from planner3d import Box  # noqa: E402


def lua_obs(items):
    out = []
    for name, o in items:
        if isinstance(o, Box):
            out.append('\t\t\t{ name = "%s", kind = "box", lo = {%r, %r, %r}, hi = {%r, %r, %r} },' % (name, *o.lo, *o.hi))
        else:
            out.append('\t\t\t{ name = "%s", kind = "sphere", center = {%r, %r, %r}, radius = %r },' % (name, *o.center, o.radius))
    return "\n".join(out)


def main():
    pad = cfg.OBSTACLES
    bru = scene_brutalist.build()
    txt = f"""--!nonstrict
-- SceneData.lua - GERADO por roblox/tools/gen_scene.py (nao edite a mao).
-- Mapas e parametros iguais aos de scene_config.py / scene_brutalist.py. Unidades: metros, Z para cima.
return {{
	config = {{
		bounds_min = {{{', '.join(map(repr, cfg.BOUNDS_MIN))}}},
		bounds_max = {{{', '.join(map(repr, cfg.BOUNDS_MAX))}}},
		start = {{{', '.join(map(repr, cfg.START))}}},
		goal = {{{', '.join(map(repr, cfg.GOAL))}}},
		resolution = {cfg.RESOLUTION!r},
		drone_radius = {cfg.DRONE_RADIUS!r},
		safety = {cfg.SAFETY!r},
	}},
	maps = {{
		padrao = {{
{lua_obs(pad)}
		}},
		brutalista = {{
{lua_obs(bru)}
		}},
	}},
}}
"""
    out = os.path.join(ROOT, "roblox", "src", "core", "SceneData.lua")
    with open(out, "w") as f:
        f.write(txt.replace("\n\t\t\t", "\n\t\t\t"))
    print("ok", out, len(pad), "obstaculos (padrao),", len(bru), "(brutalista)")


main()
