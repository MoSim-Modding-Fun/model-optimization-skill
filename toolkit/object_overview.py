# object_overview.py <shots dir> <objects dir>: after object_compose.py, pages of 40 visible parts each (CAD beside the simplified part, with
# its finishes), same ids as the big pictures. Thumbnails go to <shots dir>/overview. J=<jobs> (default 12).
import csv,json,os,re,subprocess,sys
from concurrent.futures import ThreadPoolExecutor
os.environ["MAGICK_THREAD_LIMIT"]="1"
sh,out=sys.argv[1:3]; m={x["key"]:x for x in json.load(open(sh+"/meta.json"))}; order=sorted(m.values(),key=lambda x:(bool(x["review"]),-x["tris_before"]*x["count"]))
rows=list(csv.DictReader(open(out+"/index.csv",encoding="utf-8"))); T=sh+"/overview"; os.makedirs(T,exist_ok=True); L=[]
assert len(rows)==len(order)
for r,x in zip(rows,order):
    assert r["objects"]==" | ".join(x["objects"]),(r["id"],x["part"])
    if not r["review"]: L.append((r,x))
def th(q):
    r,x=q; f=f"{sh}/renders/{x['i']:03d}"; p=[]
    for k in ("before","after"): p+=["(",f"{f}_{k}_1.png","-background","#5a5e68","-flatten","-scale","150x130","-gravity","center","-extent","156x134",")"]
    fin=r.get("finishes","").split(" | "); lab=[f"{r['id']} {r['name'][:38]}",(", ".join(fin[:2])+(f" +{len(fin)-2}" if len(fin)>2 else ""))[:50]]
    subprocess.run(["magick",*p,"+append","-gravity","South","-background","#202228","-splice","0x34","-fill","white","-pointsize","12","-gravity","SouthWest","-annotate","+4+18",lab[0].replace("%","%%"),"-fill","#c8c8c8","-pointsize","11","-annotate","+4+4",lab[1].replace("%","%%"),f"{T}/{r['id']}.png"],check=True)
with ThreadPoolExecutor(int(os.environ.get("J","12"))) as ex: list(ex.map(th,L))
P=40; n=(len(L)+P-1)//P
for f in os.listdir(out):
    if f.startswith("_overview ") and f.endswith(".jpg"): os.remove(os.path.join(out,f))
def page(p):
    subprocess.run(["magick","montage",*[f"{T}/{r['id']}.png" for r,_ in L[p*P:(p+1)*P]],"-background","#cfd3da","-geometry","+4+4","-tile","5x","-quality","90",f"{out}/_overview {p+1:02d} of {n:02d}.jpg"],check=True)
with ThreadPoolExecutor(4) as ex: list(ex.map(page,range(n)))
print(len(L),"visible parts on",n,"pages")
