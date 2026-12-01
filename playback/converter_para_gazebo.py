#!/usr/bin/env python3
import os
import re
import zipfile

def extrair_usda_de_usdz(usdz_path, destino_usda="voo_animado.usda"):
    if not os.path.exists(usdz_path):
        return False
    with zipfile.ZipFile(usdz_path, 'r') as z:
        for name in z.namelist():
            if name.endswith(".usda"):
                with z.open(name) as src, open(destino_usda, "wb") as dst:
                    dst.write(src.read())
                print(f"[INFO] Extraído '{name}' -> '{destino_usda}'")
                return True
    return False

def gerar_sdf():
    usda_file = "voo_animado.usda"
    if not os.path.exists(usda_file):
        usdas = [f for f in os.listdir(".") if f.endswith(".usda")]
        if usdas:
            usda_file = usdas[0]
        else:
            usdzs = [f for f in os.listdir(".") if f.endswith(".usdz")]
            if usdzs and extrair_usda_de_usdz(usdzs[0], usda_file):
                pass
            else:
                print("[ERRO] Nenhum arquivo .usda ou .usdz encontrado na pasta atual!")
                return

    with open(usda_file, "r", errors="ignore") as f:
        linhas = f.readlines()

    obstaculos = []
    obj, tipo, tr, sc = None, None, None, None

    for linha in linhas:
        s = linha.strip()
        m_def = re.match(r'^def\s+(\w+)\s+"([^"]+)"', s)
        if m_def:
            if tipo == "Cube" and tr and sc and obj not in ("ground", "blade"):
                obstaculos.append((obj, tr, sc))
            tipo, obj = m_def.group(1), m_def.group(2).lower()
            tr, sc = None, None
            continue

        if "xformOp:translate =" in s and "timeSamples" not in s:
            m = re.search(r'\(([^)]+)\)', s)
            if m:
                tr = [float(x.strip()) for x in m.group(1).split(",")]
        elif "xformOp:scale =" in s and "timeSamples" not in s:
            m = re.search(r'\(([^)]+)\)', s)
            if m:
                sc = [float(x.strip()) for x in m.group(1).split(",")]

    if tipo == "Cube" and tr and sc and obj not in ("ground", "blade"):
        obstaculos.append((obj, tr, sc))

    sdf_models = []
    for idx, (nome, trans, scale) in enumerate(obstaculos):
        sdf_models.append(f"""
    <model name="{nome}_{idx}">
      <static>true</static>
      <pose>{trans[0]} {trans[1]} {trans[2]} 0 0 0</pose>
      <link name="link">
        <collision name="col">
          <geometry><box><size>{scale[0]} {scale[1]} {scale[2]}</size></box></geometry>
        </collision>
        <visual name="vis">
          <geometry><box><size>{scale[0]} {scale[1]} {scale[2]}</size></box></geometry>
          <material>
            <ambient>0.8 0.35 0.25 1</ambient>
            <diffuse>0.8 0.35 0.25 1</diffuse>
          </material>
        </visual>
      </link>
    </model>""")

    with open("mundo_drones.sdf", "w") as f:
        f.write(f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="voo_animado">
    <include><uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Sun</uri></include>
    <include><uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Ground Plane</uri></include>
    {''.join(sdf_models)}
  </world>
</sdf>""")

    print(f"[SUCESSO] {len(sdf_models)} obstáculos extraídos para 'mundo_drones.sdf'!")

if __name__ == "__main__":
    gerar_sdf()
