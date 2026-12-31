import json
r = [json.loads(l) for l in open("demo.jsonl") if l.strip()]
m = [x for x in r if not x.get("sem_mapa")]
print("missoes", len(m), "sem mapa", len(r) - len(m), "drones", 4 * len(m), "chegaram", sum(x["chegou"] for x in m),
      "todos4", sum(x["chegou"] == 4 for x in m), "batidas", sum(x["bateu"] for x in m),
      "missoes com toque", sum(x["toques"] > 0 for x in m), "toques", sum(x["toques"] for x in m))
for t in ("esparso", "paredes", "floresta"):
    g = [x for x in m if x["tipo"] == t]
    if g: print(t, len(g), "chegaram %.1f%%" % (100 * sum(x["chegou"] for x in g) / (4 * len(g))))
