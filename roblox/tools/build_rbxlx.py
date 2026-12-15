#!/usr/bin/env python3
"""Gera, a partir de roblox/src/:
  - roblox/DroneSwarm.rbxlx          : place do Roblox Studio com todos os scripts ja no lugar
  - roblox/InstalarNoStudio.lua      : alternativa: colar na Barra de Comandos do Studio (View > Command Bar)
Rodar da raiz do repositorio:  python3 roblox/tools/build_rbxlx.py
Arvore criada (igual ao default.project.json do Rojo):
  ReplicatedStorage/SwarmCore/*  (nucleo puro: Vec, Dynamics, Planner, Orca, Rng, Threats, Dodge, SceneData, Swarm)
  ReplicatedStorage/SwarmView/*  (Config, World, Hud, CameraRig, App)
  ServerScriptService/Setup      (Script)
  StarterPlayer/StarterPlayerScripts/Sim (LocalScript)
NAO TESTADO no Studio: o XML e conferido so por um parser e por uma checagem de estrutura."""
import os
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape

HERE = os.path.dirname(os.path.abspath(__file__))
RB = os.path.abspath(os.path.join(HERE, ".."))
SRC = os.path.join(RB, "src")

CORE = ["Vec", "Dynamics", "Planner", "Orca", "Rng", "Threats", "Dodge", "SceneData", "Swarm"]
VIEW = ["Config", "World", "Hud", "CameraRig", "App"]


def read(*p):
    with open(os.path.join(SRC, *p), encoding="utf-8") as f:
        return f.read()


# arvore: (classe, nome, fonte ou None, [filhos])
def tree():
    core = ("Folder", "SwarmCore", None, [("ModuleScript", n, read("core", n + ".lua"), []) for n in CORE])
    view = ("Folder", "SwarmView", None, [("ModuleScript", n, read("view", n + ".lua"), []) for n in VIEW])
    return [
        ("ReplicatedStorage", "ReplicatedStorage", None, [core, view]),
        ("ServerScriptService", "ServerScriptService", None,
         [("Script", "Setup", read("roblox", "Setup.server.lua"), [])]),
        ("StarterPlayer", "StarterPlayer", None,
         [("StarterPlayerScripts", "StarterPlayerScripts", None,
           [("LocalScript", "Sim", read("roblox", "Sim.client.lua"), [])])]),
    ]


def cdata(s):
    return "<![CDATA[" + s.replace("]]>", "]]]]><![CDATA[>") + "]]>"


def emit(node, ref, out, ind):
    cls, name, src, kids = node
    ref[0] += 1
    t = "\t" * ind
    out.append(f'{t}<Item class="{cls}" referent="RBX{ref[0]}">')
    out.append(f"{t}\t<Properties>")
    out.append(f'{t}\t\t<string name="Name">{escape(name)}</string>')
    if src is not None:
        out.append(f'{t}\t\t<ProtectedString name="Source">{cdata(src)}</ProtectedString>')
    out.append(f"{t}\t</Properties>")
    for k in kids:
        emit(k, ref, out, ind + 1)
    out.append(f"{t}</Item>")


def build_rbxlx():
    out = ['<?xml version="1.0" encoding="utf-8"?>',
           '<roblox xmlns:xmime="http://www.w3.org/2005/05/xmlmime" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" '
           'xsi:noNamespaceSchemaLocation="http://www.roblox.com/roblox.xsd" version="4">',
           '\t<Meta name="ExplicitAutoJoints">true</Meta>', "\t<External>null</External>", "\t<External>nil</External>"]
    ref = [0]
    emit(("Workspace", "Workspace", None, []), ref, out, 1)
    for n in tree():
        emit(n, ref, out, 1)
    out.append("</roblox>")
    return "\n".join(out) + "\n"


def lua_long(s):
    lvl = 5
    while f"]{'=' * lvl}]" in s:
        lvl += 1
    eq = "=" * lvl
    return f"[{eq}[\n{s}]{eq}]"


def build_installer():
    L = ["-- InstalarNoStudio.lua - GERADO por roblox/tools/build_rbxlx.py. Cole TUDO na Barra de Comandos do Studio",
         "-- (View > Command Bar) e tecle Enter. Cria os scripts nos lugares certos. Depois: Play (F5).",
         "local RS = game:GetService('ReplicatedStorage')",
         "local SSS = game:GetService('ServerScriptService')",
         "local SP = game:GetService('StarterPlayer'):WaitForChild('StarterPlayerScripts')",
         "for _, p in ipairs({RS, SSS, SP}) do",
         "\tfor _, n in ipairs({'SwarmCore', 'SwarmView', 'Setup', 'Sim'}) do",
         "\t\tlocal old = p:FindFirstChild(n)",
         "\t\tif old then old:Destroy() end",
         "\tend",
         "end",
         "local function mk(parent, class, name, source)",
         "\tlocal o = Instance.new(class)",
         "\to.Name = name",
         "\tif source then o.Source = source end",
         "\to.Parent = parent",
         "\treturn o",
         "end",
         "local core = mk(RS, 'Folder', 'SwarmCore')",
         "local view = mk(RS, 'Folder', 'SwarmView')"]
    for n in CORE:
        L.append(f"mk(core, 'ModuleScript', '{n}', {lua_long(read('core', n + '.lua'))})")
    for n in VIEW:
        L.append(f"mk(view, 'ModuleScript', '{n}', {lua_long(read('view', n + '.lua'))})")
    L.append(f"mk(SSS, 'Script', 'Setup', {lua_long(read('roblox', 'Setup.server.lua'))})")
    L.append(f"mk(SP, 'LocalScript', 'Sim', {lua_long(read('roblox', 'Sim.client.lua'))})")
    L.append("print('Drone Swarm instalado. Aperte Play (F5).')")
    return "\n".join(L) + "\n"


def check_rbxlx(path):
    root = ET.parse(path).getroot()
    assert root.tag == "roblox"
    items = list(root.iter("Item"))
    refs = [i.get("referent") for i in items]
    assert len(refs) == len(set(refs)), "referentes repetidos"
    classes = {}
    for i in items:
        classes[i.get("class")] = classes.get(i.get("class"), 0) + 1
    assert classes.get("ModuleScript") == len(CORE) + len(VIEW), classes
    assert classes.get("Script") == 1 and classes.get("LocalScript") == 1, classes
    for i in items:
        if i.get("class") in ("ModuleScript", "Script", "LocalScript"):
            src = [p.text for p in i.iter("ProtectedString") if p.get("name") == "Source"]
            assert src and src[0].strip(), "script sem fonte"
    return classes


def main():
    p = os.path.join(RB, "DroneSwarm.rbxlx")
    with open(p, "w", encoding="utf-8") as f:
        f.write(build_rbxlx())
    classes = check_rbxlx(p)
    q = os.path.join(RB, "InstalarNoStudio.lua")
    with open(q, "w", encoding="utf-8") as f:
        f.write(build_installer())
    print("ok", p, os.path.getsize(p) // 1024, "KB", classes)
    print("ok", q, os.path.getsize(q) // 1024, "KB")


main()
