import json
r = [json.loads(l) for l in open("demo.jsonl") if l.strip()]
m = [x for x in r if not x.get("sem_mapa")]
ms = sorted((x for x in m if "quadros" in x), key=lambda x: x["k"])
for x in ms:                                              # voxel -> centro, na ordem em que foi visto
    res, ac, lista, ate = x["res"], 0, [], []
    for passo in x.pop("novos"):
        lista += [[round((c + .5) * res, 2) for c in v] for v in passo]
        ate.append(len(lista))
    x["vox"], x["ate"] = lista, ate
S = lambda f: sum(f(x) for x in m)
resumo = (f"<b>{S(lambda x: x['chegou'])} de {4 * len(m)}</b> drones chegaram ao ponto em <b>{len(m)}</b> mapas sorteados. "
          f"<b>{S(lambda x: x['bateu'])}</b> batidas em obstáculo. Em {S(lambda x: x['toques'] > 0)} missões dois drones se encostaram.")
html = open("painel.html", encoding="utf8").read()
a, b = html.index("<h2>Melhor de cada geração</h2>"), html.index("<script>")
html = html[:a] + f"<p>{resumo}</p><p style='color:#9aa4b2;font-size:12px'>Resultado de simulação em computador, com drones simulados. Ainda não testado em drone real.</p>\n" + html[b:]
a, b = html.index("let visto=''"), html.index("</script>")
html = html[:a] + "const MS=" + json.dumps(ms, separators=(",", ":")) + r""";
let k=0;
function tocar(n){k=(n+MS.length)%MS.length;novo=MS[k];atual=null;const R=MS[k];
 $('st').textContent=`Missão ${k+1} de ${MS.length}`;
 $('info').textContent=`Mapa ${R.tipo} sorteado · ponto de destino em (${R.ponto.map(v=>v.toFixed(1)).join(', ')}) · chegaram ${R.chegou}/4`}
$('ant').onclick=()=>tocar(k-1);$('prox').onclick=()=>tocar(k+1);
setInterval(()=>{if(atual&&!novo&&(performance.now()-ini)/1000*2>(atual.quadros.length-1)*.2+1.5)tocar(k+1)},300);
tocar(0);requestAnimationFrame(desenhar);
""" + html[b:]
def sub(x, y):
    global html
    assert html.count(x) == 1, x
    html = html.replace(x, y)
sub("for(const o of R.obstaculos)o[0]=='caixa'?caixa(o[1],o[2]):bola(o[1],o[2],'rgba(120,140,170,.45)');",
    """if($('real').checked)for(const o of R.obstaculos)o[0]=='caixa'?caixa(o[1],o[2]):bola(o[1],o[2],'rgba(120,140,170,.3)');
 const nv=R.ate[Math.min(i,R.ate.length-1)],t_=R.res*.8;x.fillStyle='rgba(255,159,67,.75)';
 for(let v=0;v<nv;v++){const q=proj(R.vox[v]),s=Math.max(2,t_*q[2]*.55);x.fillRect(q[0]-s/2,q[1]-s/2,s,s)}""")
sub("acabou=atual&&(ms-ini)/1000*2>(atual.quadros.length-1)*.2+1.5", "acabou=false")
a, b = html.index("const G=R.ponto;"), html.index("for(let n=0;n<Q[0].length;n++)")
html = html.replace("bola(G,.35+.08*Math.sin(ms/200),'rgba(255,255,255,.85)');", "bola(G,.4+.12*Math.sin(ms/200),'#ff3b3b');")
a = html.index("<div style=\"color:#9aa4b2;font-size:12px\">Repetição"); b = html.index("</div>", a) + 6
html = html[:a] + "<div style='color:#9aa4b2;font-size:12px'>Vermelho: ponto de destino. Laranja: o que os drones já descobriram com os sensores. Arraste para girar.</div>" + html[b:]
html = html.replace("<title>Enxame no Colab</title>", "<title>Enxame de drones</title>")
sub("Enxame de drones no Colab</h1>", "Enxame de drones: sensores e movimento</h1>")
sub('<canvas id="c">', '<p><button id="ant">◀ anterior</button> <button id="prox">próxima ▶</button> <label><input type="checkbox" id="real" checked> mostrar o mapa real (os drones não o recebem)</label></p><canvas id="c">')
i = html.index(";const R=atual;$('info')"); j = html.index("`}", i)
html = html[:i] + "}" + html[j + 2:]
open("demo.html", "w", encoding="utf8").write(html)
print(len(ms), resumo)
