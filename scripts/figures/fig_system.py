"""planner-bench system figure: lettered blocks, one mechanism each. Every planner name and every count is read from
benchmark/planners.yaml (planner_bench.entries) and results/*.json; nothing about them is typed in here.
  python3 scripts/figures/fig_system.py  (from the repository root)  ->  docs/figs/fig_system.(pdf|svg|png)"""
import json, sys
from pathlib import Path
import numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle, Circle, FancyArrowPatch
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from planner_bench import entries
plt.rcParams.update({"font.family":["Times New Roman","Liberation Serif","DejaVu Serif"],"font.size":7,"pdf.fonttype":42,"svg.fonttype":"none","mathtext.fontset":"stix"})
INK="#111111"; MUTE="#666666"; PANEL="#f7f7f7"; EDGE="#bdbdbd"; BLUE="#0072B2"; GREEN="#009E73"; ORANGE="#D55E00"
# ---- what the figure says about the benchmark, from the planners file and the result files
ABOUT=entries.about(); COUNT=entries.counts()
RES=[d for d in (json.loads(f.read_text()) for f in sorted(Path("results").glob("*.json"))) if isinstance(d,dict) and d.get("tier")=="full"]
N_SETS=len(RES); N_RUN=sum(d["queries"] for d in RES); N_ALL=sum(d.get("queries_in_set") or d["queries"] for d in RES)
N_ROBOTS=len({d["robot"].split("/")[-1] for d in RES})
def members(family):
    """the family's planners, each once (an entry that is a second setting of another is not another planner), by their figure names without the setting"""
    out=[]
    for k,v in ABOUT.items():
        if v.get("family")==family and not v.get("of"):
            n=v["fig"].split(",")[0]
            if n not in out: out.append(n)
    return ", ".join(out)
fig=plt.figure(figsize=(7.2,2.45)); ax=fig.add_axes([0,0,1,1]); ax.set_xlim(0,720); ax.set_ylim(0,245); ax.axis("off")
def panel(x,y,w,h,title):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle="round,pad=0,rounding_size=6",fc=PANEL,ec=EDGE,lw=0.7,zorder=1))
    ax.text(x+8,y+h-9,title,fontsize=7.0,fontweight="bold",va="top",family=["Helvetica","Arial","Liberation Sans","DejaVu Sans"],zorder=5)
def box(x,y,w,h,fc="white",ec=INK,lw=0.7,r=2.5):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle=f"round,pad=0,rounding_size={r}",fc=fc,ec=ec,lw=lw,zorder=3))
def arrow(p,q,dashed=False,c=INK,rad=0):
    ax.add_patch(FancyArrowPatch(p,q,arrowstyle="-|>",mutation_scale=6,lw=0.8,color=c,ls=(0,(3,2)) if dashed else "-",connectionstyle=f"arc3,rad={rad}",zorder=6,shrinkA=0,shrinkB=0))
T=lambda x,y,s,**k: ax.text(x,y,s,zorder=7,**k)
Y0,H=30,200
# A problem
panel(8,Y0,150,H,"A) Problem")
box(18,118,130,82)
ax.add_patch(Rectangle((28,126),110,5,fc="#d0d0d0",ec="none",zorder=4))                       # table
for (x,y,w,h) in [(96,131,16,30),(116,131,14,18)]: ax.add_patch(Rectangle((x,y),w,h,fc="#d0d0d0",ec=MUTE,lw=0.5,zorder=4))
J=np.array([[44,131],[44,158],[64,176],[84,166]]); G=np.array([[44,131],[44,158],[70,170],[126,160]])
ax.plot(G[:,0],G[:,1],color=MUTE,lw=0.8,ls=(0,(2,1.5)),zorder=5)
ax.plot(J[:,0],J[:,1],color=INK,lw=1.1,zorder=5)
for a,b in zip(J[:-1],J[1:]):
    for t in (0.0,0.5,1.0): ax.add_patch(Circle(a+(b-a)*t,4.2,fc="none",ec=BLUE,lw=0.5,zorder=6))
T(58,186,"start",fontsize=6,ha="center",color=INK); T(134,168,"goal",fontsize=6,ha="center",color=MUTE)
T(83,104,"robot as spheres, scene, limits",fontsize=6.4,ha="center")
T(83,92,r"query: $q_{\mathrm{start}} \rightarrow q_{\mathrm{goal}}$",fontsize=6.4,ha="center")
box(18,42,130,36,fc="white",ec=EDGE)
T(83,66,f"{N_SETS} problem sets, {N_ROBOTS} robot models,\n{N_ALL:,} problems ({N_RUN} run)",fontsize=6.0,ha="center",va="center",color=MUTE,linespacing=1.1); T(83,49,"your own: one YAML file",fontsize=6.0,ha="center",color=MUTE)
# B planners
panel(176,Y0,196,H,"B) Planners, one adapter each")
rowsB=[(BLUE,"Sampling, VAMP",members("vamp")),(GREEN,"Sampling, OMPL",members("ompl")),(ORANGE,"Optimisation",members("optimisation"))]
for i,(c,name,mem) in enumerate(rowsB):
    y=158-i*48
    box(186,y,176,38,fc="white",ec=c,lw=1.0); ax.add_patch(Rectangle((186,y),5,38,fc=c,ec="none",zorder=4))
    if len(mem)>46:                                           # too long for the box: two lines, broken at the comma nearest the middle
        cut=min((i for i,ch in enumerate(mem) if ch==","),key=lambda i:abs(i-len(mem)/2)); mem=mem[:cut+1]+"\n"+mem[cut+2:]
    two="\n" in mem
    T(198,y+(29 if two else 26),name,fontsize=7,fontweight="bold",va="center"); T(198,y+(12.5 if two else 11),mem,fontsize=5.8 if two else 6.1,va="center",color="#333333",linespacing=1.05)
T(274,49,f"{COUNT['planners']} planners in {COUNT['planner_entries']} entries, and {COUNT['baselines']} baselines;",fontsize=6.0,ha="center",color=MUTE); T(274,40,"each returns a path, or its own timed trajectory",fontsize=6.0,ha="center",color=MUTE)
# C gate
panel(390,Y0,170,H,"C) One gate for every planner")
steps=["to a timed trajectory: the planner's\nown timing, or the harness's","sample at 1 kHz","one check of every sample: collision,\njoint range; velocity, acceleration\nand jerk from the positions"]
ys=[158,118,66]; hs=[36,24,36]
for s,y,h in zip(steps,ys,hs):
    box(400,y,150,h); T(475,y+h/2,s,fontsize=6.4,ha="center",va="center",linespacing=1.15)
arrow((475,158),(475,143)); arrow((475,118),(475,103))
T(475,49,r"pass within the budget $\Rightarrow$ solved",fontsize=6.4,ha="center",color=INK)
# D measures
panel(578,Y0,134,H,"D) Measures")
ms=["solved","planning time","time to trajectory","path length","closest approach","trajectory duration","strict re-check","energy per plan"]
for i,m in enumerate(ms):
    y=188-i*15.5-8; ax.add_patch(Circle((592,y),2.2,fc=INK,ec="none",zorder=5)); T(600,y,m,fontsize=6.8,va="center")
T(645,45,"tables and figures,\nall from result files",fontsize=6.2,ha="center",color=MUTE,linespacing=1.15)
# arrows between panels
arrow((158,130),(176,130)); arrow((372,130),(390,130)); arrow((560,130),(578,130))
T(381,137,r"$q$",fontsize=6.4,ha="center")
# dashed: the gate reads the same model as the planners
ax.plot([83,83,475],[Y0,14,14],color=MUTE,lw=0.8,ls=(0,(3,2)),zorder=2); arrow((475,14),(475,Y0),dashed=False,c=MUTE)
T(279,18,"the gate checks against the same spheres and limits the planners were given",fontsize=6.2,ha="center",color=MUTE)
for e in ("pdf","svg"): fig.savefig(f"docs/figs/fig_system.{e}")
fig.savefig("docs/figs/fig_system.png",dpi=270)
