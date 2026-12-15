#!/usr/bin/env python3
"""Monta e roda o teste da camada visual contra o Roblox FALSO.
Junta roblox_stub.lua + src/view/*.lua + o corpo do teste num unico arquivo (tests/_view_bundle.lua),
porque os globais do Roblox falso precisam ficar no mesmo chunk dos modulos. Precisa do Luau CLI:
  LUAU=/caminho/para/luau python3 roblox/tools/run_view_stub.py     (ou `luau` no PATH)"""
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
RB = os.path.abspath(os.path.join(HERE, ".."))


def read(*p):
    with open(os.path.join(RB, *p), encoding="utf-8") as f:
        return f.read()


def wrap(src):
    return "(function()\n" + src + "\nend)()"


def main():
    parts = ["--!nonstrict\n-- GERADO por tools/run_view_stub.py (nao edite)\n"]
    parts.append("local Stub = " + wrap(read("tests", "roblox_stub.lua")) + "\n")
    mods = ["Config", "World", "Hud", "CameraRig", "App"]
    parts.append("local View = {}\n")
    for m in mods:
        parts.append(f"View.{m} = " + wrap(read("src", "view", m + ".lua")) + "\n")
    parts.append("local App = View.App\n")
    parts.append(read("tests", "test_view_stub.lua"))
    out = os.path.join(RB, "tests", "_view_bundle.lua")
    with open(out, "w", encoding="utf-8") as f:
        f.write("".join(parts))
    luau = os.environ.get("LUAU") or shutil.which("luau")
    if not luau:
        sys.exit("Luau CLI nao encontrado: defina LUAU=/caminho/luau")
    r = subprocess.run([luau, os.path.relpath(out, RB)], cwd=RB)
    sys.exit(r.returncode)


main()
