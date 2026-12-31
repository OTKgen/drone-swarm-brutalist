"""Valida o genoma vencedor de um treino (evolucao.py) em mapas que ele NUNCA viu.

Uso:
    PYTHONPATH=. DRONE_MAP=padrao python3 validar.py evolucao.jsonl [semente_base]

Le a ULTIMA linha do jsonl (geracao mais recente), pega o genoma_vencedor, poe ele nos 4 drones
(nao e mais uma corrida entre genomas diferentes - e o mesmo genoma repetido, pra medir so a
consistencia dele) e roda em 15 mapas novos (esparso/paredes/floresta x 5 sementes cada, a partir
de `semente_base`, que por padrao fica bem longe das sementes usadas no treino pra nao repetir
nenhum mapa ja visto).
"""
import json
import sys

import evolucao as ev

TIPOS = ("esparso", "paredes", "floresta")


def validar(jsonl_treino, semente_base=9001, n_sementes=5, descobrir=False):
    with open(jsonl_treino, encoding="utf8") as f:
        ultima = [l for l in f if l.strip()][-1]
    final = json.loads(ultima)["genoma_vencedor"]
    print("genoma final:", final)
    genomas = [final] * 4
    ok = bateu = tocou = 0
    tempos = []
    linhas = []
    for tipo in TIPOS:
        for seed in range(semente_base, semente_base + n_sementes):
            resultados, ponto = ev.correr(tipo, seed, genomas, ponto_seed=seed + 700000, descobrir=descobrir)
            for r in resultados:
                if r["chegou"] and not r["bateu"] and not r["tocou"]:
                    ok += 1
                    tempos.append(r["tempo"])
                if r["bateu"]:
                    bateu += 1
                if r["tocou"]:
                    tocou += 1
            linha = dict(tipo=tipo, seed=seed, resultados=resultados)
            linhas.append(linha)
            print(tipo, seed, [round(r["tempo"], 1) for r in resultados],
                  "chegou", [r["chegou"] for r in resultados],
                  "bateu", [r["bateu"] for r in resultados])
    total = 4 * len(TIPOS) * n_sementes
    print(f"\ntotal ok: {ok}/{total}  bateu: {bateu}  tocou: {tocou}  "
          f"tempo medio (so quem chegou limpo): {sum(tempos) / len(tempos) if tempos else None}")
    return linhas


if __name__ == "__main__":
    jsonl = sys.argv[1] if len(sys.argv) > 1 else "evolucao.jsonl"
    base = int(sys.argv[2]) if len(sys.argv) > 2 else 9001
    descobrir = len(sys.argv) > 3 and sys.argv[3] == "descobrir"
    validar(jsonl, base, descobrir=descobrir)
