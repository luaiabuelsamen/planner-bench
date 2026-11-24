"""planner-bench figure set. One style, three family colours, every value read from results/*.json.
  python3 scripts/figs.py  (from the repository root)  ->  docs/figs/fig_quality, fig_cost, fig_scenes, fig_time, fig_recheck, and one per track (fig_torque, ...)  (pdf, svg, png)"""
import json, os, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams.update({"font.family":["Times New Roman","Liberation Serif","DejaVu Serif"],"font.size":7.2,"axes.linewidth":0.5,"xtick.major.width":0.5,"ytick.major.width":0.5,
  "xtick.major.size":2.2,"ytick.major.size":2.2,"xtick.minor.size":0,"ytick.minor.size":0,"xtick.labelsize":6.2,"ytick.labelsize":6.2,
  "axes.spines.top":False,"axes.spines.right":False,"pdf.fonttype":42,"svg.fonttype":"none","mathtext.fontset":"stix"})
INK="#111111"; MUTE="#555555"; RULE="#e0e0e0"
FAM=["#0072B2","#009E73","#D55E00"]; TINT=["#a9cbe3","#a6d9c8","#f0c0a0"]
# the five full problem sets (run R9: a pre-registered stratified subsample of each); the six-query examples are in docs/results.md
SETS=("mbm_panda","mbm_ur5","rail_pillars","rail_free","ur5e_pillars")
TITLE={"mbm_panda":"Panda, MotionBenchMaker","mbm_ur5":"UR5, MotionBenchMaker","rail_pillars":"UR5e on a rail, pillars","rail_free":"UR5e on a rail, free","ur5e_pillars":"UR5e, pillars"}
D={n:json.load(open(f"results/{n}.json")) for n in SETS}; P={n:D[n]["planners"] for n in SETS}
GROUPS=[("Sampling, VAMP (CPU)",[("vamp","RRT-Connect"),("vamp-prm","PRM"),("vamp-fcit","FCIT*"),("vamp-aorrtc","AORRTC"),("vamp-grrtstar","RRT*")]),
 ("Sampling, OMPL (CPU)",[("ompl-rrtconnect","RRT-Connect"),("ompl-prm","PRM"),("ompl-kpiece","KPIECE"),("ompl-rrtstar","RRT*, 1 s"),("ompl-bitstar","BIT*, 1 s")]),
 ("Optimisation",[("chomp-det","CHOMP (CPU)"),("stomp","STOMP (CPU)"),("trajopt","TrajOpt, defaults (CPU)"),("trajopt-margin","TrajOpt, example settings (CPU)"),("pyroki","PyRoki (GPU)"),("curobo-patched","cuRobo v0.7 (GPU)"),("curobo-v2","cuRobo V2 (GPU)")])]
FAMOF={k:g for g,(_,items) in enumerate(GROUPS) for k,_ in items}; NAME={k:n for _,items in GROUPS for k,n in items}
def recs(k,sets=SETS): return [r for s in sets for r in (P[s].get(k,{}).get("records") or [])]
def sol(k,sets=SETS): return [r for r in recs(k,sets) if r.get("solved_r2") and r.get("metrics")]
def tt(r): return r.get("t_ready_r2_s") or r["t_ready_s"]
def q(v):
    v=np.asarray([x for x in v if x is not None and np.isfinite(x)],float)
    return (np.median(v),np.percentile(v,25),np.percentile(v,75)) if len(v) else None
def save(fig,name):
    os.makedirs("docs/figs",exist_ok=True)
    for e in ("pdf","svg"): fig.savefig(f"docs/figs/{name}.{e}")
    fig.savefig(f"docs/figs/{name}.png",dpi=270); plt.close(fig)
def layout(groups=None):
    """groups: [(title, [(key, label), ...]), ...] (default: the planner GROUPS); a third element picks the family colour"""
    rows=[]; heads=[]; y=0
    for g,grp in enumerate(groups or GROUPS):
        title,items=grp[0],grp[1]; fam=grp[2] if len(grp)>2 else g
        heads.append((y,title,fam)); y+=1
        for k,lab in items: rows.append((y,k,lab,fam)); y+=1
        y+=0.35
    return rows,heads,y-0.35
def rowfig(COLS,name,height=3.75,groups=None,eligible=None,axes=(0.09,0.80)):
    """One row per planner, one column per measure. COLS: (title, unit, getter->(med,lo,hi)|None, log, better, xlim, ticks, ticklabels|None)
    groups: the rows (default: the planner GROUPS); eligible(key): may this row carry the ring (default: it solved at least half its runs)"""
    rows,heads,YMAX=layout(groups); fig=plt.figure(figsize=(7.2,height)); L=0.235; W=(0.995-L)/len(COLS)
    fam={k:f for _,k,_,f in rows}
    for ci,(title,unit,get,log,better,xlim,ticks,tl) in enumerate(COLS):
        ax=fig.add_axes([L+ci*W+0.012,axes[0],W-0.024,axes[1]]); ax.set_ylim(YMAX-0.4,-0.6)
        if log: ax.set_xscale("log")
        ax.set_xlim(*xlim); ax.set_xticks(ticks); ax.set_yticks([])
        ax.set_xticklabels(tl if tl else ([("1" if t==1 else f"$10^{{{int(round(np.log10(t)))}}}$") for t in ticks] if log else [f"{t:g}" for t in ticks]))
        ax.spines["left"].set_visible(False)
        for t in ticks: ax.axvline(t,color=RULE,lw=0.5,zorder=1)
        vals={k:get(k) for _,k,_,_ in rows}
        half={k for _,k,_,_ in rows if (eligible(k) if eligible else (recs(k) and len(sol(k))>=0.5*len(recs(k))))}
        cand={k:v[0] for k,v in vals.items() if v and k in half}; best=None
        if cand and better:
            best=(max if better=="high" else min)(cand.values())
            if sum(abs(v-best)<=1e-9*max(1,abs(best)) for v in cand.values())>2: best=None
        for yy,k,lab,f in rows:
            v=vals.get(k); c=FAM[f]
            if not v: continue
            m,lo,hi=v; cl=lambda x: min(max(x,xlim[0]),xlim[1]); isb=best is not None and k in half and abs(m-best)<=1e-9*max(1,abs(best))
            if hi>lo: ax.plot([cl(lo),cl(hi)],[yy,yy],color=TINT[f],lw=1.6,solid_capstyle="butt",zorder=3)
            ax.plot(cl(m),yy,"o",ms=5.6 if isb else 4.0,mfc=c,mec=(INK if isb else "white"),mew=(1.1 if isb else 0.5),zorder=4,clip_on=False)
        arrow={"high":r"  $\rightarrow$","low":r"  $\leftarrow$",None:""}[better]
        ty=1+0.07*0.80*3.75/(axes[1]*height); uy=1+0.015*0.80*3.75/(axes[1]*height)     # the same distances above the axes at any height
        ax.text(0.5,ty,title,transform=ax.transAxes,ha="center",va="bottom",fontsize=7.6,fontweight="bold")
        ax.text(0.5,uy,unit+arrow,transform=ax.transAxes,ha="center",va="bottom",fontsize=6.3,color=MUTE)
        if ci==0: rowlabels(ax,rows,heads,-1.63*5/len(COLS),-1.55*5/len(COLS))
    save(fig,name)
def rowlabels(ax,rows,heads,xs,xt):
    tr=ax.get_yaxis_transform()
    for yy,title,g in heads:
        ax.plot(xs,yy+0.12,"s",ms=4.2,color=FAM[g],transform=tr,clip_on=False)
        ax.text(xt,yy+0.12,title,transform=tr,fontsize=6.6,fontweight="bold",va="center",ha="left",clip_on=False)
    for yy,k,lab,*_ in rows: ax.text(xt,yy,lab,transform=tr,fontsize=6.8,va="center",ha="left",clip_on=False)

# ---------- 1. quality: the main figure ----------
rowfig([
 ("Solved","% of runs",lambda k:(100*len(sol(k))/max(1,len(recs(k))),)*3,False,"high",(0,100),[0,50,100],None),
 ("Time to trajectory","seconds",lambda k:q([tt(r) for r in sol(k)]),True,"low",(1e-3,30),[1e-2,1e-1,1,10],["10 ms","","1 s",""]),
 ("Path length",r"$\div$ best known",lambda k:q([r["metrics"]["length_ratio_best"] for r in sol(k)]),False,"low",(0.95,2.3),[1,1.5,2],["1.0","1.5","2.0"]),
 ("Closest approach","mm to an obstacle",lambda k:q([1e3*r["metrics"]["clearance_min_m"] for r in sol(k) if r["metrics"].get("clearance_min_m") is not None]),False,"high",(0,45),[0,20,40],None),
 ("Jerk",r"$\div$ straight line",lambda k:q([r["metrics"]["jerk_dimensionless"]/720.0 for r in sol(k)]),True,"low",(0.5,3e6),[1,1e2,1e4,1e6],None)],"fig_quality")

# ---------- 2. cost and repeatability, same layout ----------
def rep(k,field):
    v=[]
    for s in SETS:
        for qn,d in ((P[s].get(k,{}).get("repeat")) or {}).items():
            x=d.get(field) if field=="path_dispersion_rel" else (d.get(field) or {}).get("cv")
            if x is not None and d.get("runs",0)>=2: v.append(100*x)
    return q(v)
def board(k,f):
    v=[f(P[s][k]["board"]) for s in SETS if k in P[s] and P[s][k].get("board")]; v=[x for x in v if x]
    return (float(np.mean(v)),)*3 if v else None
def energy(b): e=b.get("energy") or {}; return e.get("net_j_per_plan") if e.get("reliable") and e.get("net_j_per_plan",0)>0 else None
rowfig([
 ("Time spread","% across repeats",lambda k:rep(k,"time_s"),True,"low",(0.3,300),[1,10,100],["1","10","100"]),
 ("Path spread","% between repeats",lambda k:rep(k,"path_dispersion_rel"),False,"low",(0,40),[0,20,40],None),
 ("Fails strict re-check","% of solved runs",lambda k:(100*np.mean([bool(r["metrics"].get("recheck",{}).get("violations")) for r in sol(k)]),)*3 if sol(k) else None,False,"low",(0,100),[0,50,100],None),
 ("Peak memory","MB",lambda k:board(k,lambda b:b.get("peak_rss_mb")),True,"low",(50,8000),[100,1000],["100","1000"]),
 ("Energy per plan","J above idle",lambda k:board(k,energy),True,"low",(3e-3,200),[1e-2,1,1e2],None)],"fig_cost")

# ---------- 3. which scene families each planner solves ----------
rows,heads,YMAX=layout(); fig=plt.figure(figsize=(7.2,3.9)); ax=fig.add_axes([0.235+0.012,0.02,0.74,0.97]); ax.set_ylim(YMAX-0.4,-0.6)
QS=[(s,f) for s in SETS for f in D[s]["scenes"]]; ax.axis("off")
gap={s:0.6*i for i,s in enumerate(SETS)}; xs=[i+gap[s] for i,(s,f) in enumerate(QS)]; ax.set_xlim(-0.6,max(xs)+2.2)
for x,(s,f) in zip(xs,QS):
    ax.plot([x,x],[0.6,YMAX-0.6],color=RULE,lw=0.5,zorder=1)
    ax.text(x,-0.1,f.replace("_"," "),rotation=40,ha="left",va="bottom",fontsize=6.0,rotation_mode="anchor")
for s in SETS:
    xx=[x for x,(ss,_) in zip(xs,QS) if ss==s]; ax.text(min(xx)-0.25,-4.7,{"mbm_panda":"Panda\nMotionBenchMaker","mbm_ur5":"UR5\nMotionBenchMaker","rail_pillars":"UR5e rail\npillars","rail_free":"UR5e rail\nfree","ur5e_pillars":"UR5e\npillars"}[s],ha="left",va="bottom",fontsize=6.8,fontweight="bold",linespacing=1.05)
for yy,k,lab,_ in rows:
    for x,(s,fam) in zip(xs,QS):
        R=[r for r in (P[s].get(k,{}).get("records") or []) if r["scene"]==fam]
        if not R: continue
        f=sum(bool(r.get("solved_r2")) for r in R)/len(R); c=FAM[FAMOF[k]]
        if f==0: ax.plot(x,yy,"o",ms=2.2,mfc="white",mec="#b5b5b5",mew=0.6,zorder=3)
        else: ax.plot(x,yy,"o",ms=2.0+4.4*np.sqrt(f),mfc=c,mec="white",mew=0.4,zorder=3)
ax.set_ylim(YMAX+1.4,-6.6)
lx=max(xs)-6.5
for i,(f,t) in enumerate([(1.0,"all"),(0.4,"some"),(0,"none")]):
    x=lx+i*2.6
    ax.plot(x,YMAX+0.9,"o",ms=(2.0+4.4*np.sqrt(f)) if f else 2.2,mfc=("#777777" if f else "white"),mec=("white" if f else "#b5b5b5"),mew=0.5,clip_on=False)
    ax.text(x+0.35,YMAX+0.9,t,fontsize=6.2,va="center",color=MUTE)
ax.text(lx-0.4,YMAX+0.9,"runs solved in the scene family (dot area):",fontsize=6.2,va="center",ha="right",color=MUTE)
rowlabels(ax,rows,heads,-0.318,-0.305); save(fig,"fig_scenes")

# ---------- 4. solved within time ----------
fig,axs=plt.subplots(1,len(SETS),figsize=(7.2,2.1),sharey=True); T0,T1=1e-3,30.0
for ax,s,tag in zip(axs,SETS,"abcde"):
    lab=TITLE[s]
    for k in FAMOF:
        R=recs(k,(s,)); t=np.sort([tt(r) for r in sol(k,(s,))]); n=len(R)
        if not n: continue
        x=np.concatenate([[T0],np.repeat(t,2),[T1]]); y=(np.concatenate([[0],np.repeat(np.arange(len(t)+1),2)[1:-1],[len(t)]])/n*100) if len(t) else np.zeros(2)
        lead=k in ("vamp","ompl-rrtconnect","curobo-v2")
        ax.plot(x,y,color=FAM[FAMOF[k]],lw=1.5 if lead else 0.6,alpha=1 if lead else 0.55,zorder=3 if lead else 2)
    ax.set_xscale("log"); ax.set_xlim(T0,T1); ax.set_ylim(0,101); ax.set_xticks([1e-3,1e-2,1e-1,1,10]); ax.set_xticklabels(["1 ms","","0.1 s","","10 s"])
    ax.set_yticks([0,25,50,75,100]); ax.grid(True,axis="y",color=RULE,lw=0.5); ax.set_axisbelow(True)
    ax.set_title(f"({tag})  {lab}",fontsize=6.4,fontweight="bold",loc="left",pad=4)
axs[2].set_xlabel("time to an executable trajectory")
axs[0].set_ylabel("runs solved within time (%)")
from matplotlib.lines import Line2D
h=[Line2D([],[],color=FAM[g],lw=1.5) for g in range(3)]+[Line2D([],[],color="#888888",lw=1.5),Line2D([],[],color="#888888",lw=0.6,alpha=0.6)]
fig.legend(h,["VAMP","OMPL","Optimisation","thick: RRT-Connect, cuRobo V2","thin: the family's other planners"],loc="lower center",ncol=5,frameon=False,fontsize=6.3,handlelength=1.6,columnspacing=1.4)
fig.subplots_adjust(left=0.065,right=0.99,bottom=0.29,top=0.9,wspace=0.1); save(fig,"fig_time")

# ---------- 5. reported against implied acceleration ----------
fig,ax=plt.subplots(figsize=(3.5,2.5)); ax.axhspan(1e-2,1,color="#f1f1f1",lw=0); ax.axhline(1,color=MUTE,lw=0.6,ls=(0,(2,2)))
for k in FAMOF:
    a=np.array([(r["R1"]["max_acc_ratio"],r["metrics"]["recheck"]["max_acc_ratio"]) for r in sol(k) if r["metrics"].get("recheck")])
    if not len(a): continue
    big=k=="curobo-patched"
    ax.plot(a[:,0],a[:,1],"o",ms=3.6 if big else 2.4,mfc=FAM[FAMOF[k]],mec=(INK if big else "white"),mew=0.6 if big else 0.3,alpha=1 if big else 0.75,zorder=4 if big else 3)
ax.set_yscale("log"); ax.set_ylim(0.05,60); ax.set_xlim(0,1.05); ax.set_yticks([0.1,1,10]); ax.set_yticklabels(["0.1","1","10"])
ax.set_xlabel(r"peak acceleration $\div$ limit, as the planner reports it"); ax.set_ylabel(r"the same, measured from its 1 ms positions")
h=[Line2D([],[],marker="o",ls="",ms=3.6,mfc=FAM[2],mec=INK,mew=0.6),Line2D([],[],marker="o",ls="",ms=2.6,mfc="#888888",mec="white",mew=0.3)]
ax.legend(h,["cuRobo v0.7, one dot per run","every other planner, coloured by family"],frameon=False,fontsize=6.3,loc="upper left",bbox_to_anchor=(0,1.16),ncol=1,handletextpad=0.3)
ax.text(1.03,0.062,"within the limit",fontsize=6.2,color=MUTE,ha="right")
fig.subplots_adjust(left=0.15,right=0.97,bottom=0.16,top=0.86); save(fig,"fig_recheck")

# ---------- tracks (results/tracks/*.json), same layout: one row per planner, one column per measure ----------
def track(name):
    f=f"results/tracks/{name}.json"; return json.load(open(f)) if os.path.exists(f) else None

# ---------- 6. payload and torque feasibility (run T1) ----------
TQ=track("torque")
if TQ:
    def tq(k,i):
        """peak |torque| / limit of planner k's solved runs at payload i, over the sets where that payload is within the robot's rating"""
        return [r["peak_ratio"][i] for s in TQ["sets"].values() if s["payload_within_rating"][i] for r in (s["planners"].get(k) or {}).get("records",[])]
    within=lambda i: (lambda k: ((100*np.mean([x<=1 for x in tq(k,i)]),)*3 if tq(k,i) else None))
    rowfig([
     ("No payload","% within torque limits",within(0),False,"high",(0,100),[0,50,100],None),
     ("1 kg at the tool","% within torque limits",within(1),False,"high",(0,100),[0,50,100],None),
     ("3 kg (UR5, UR5e)","% within torque limits",within(2),False,"high",(0,100),[0,50,100],None),
     ("5 kg (UR5e)","% within torque limits",within(3),False,"high",(0,100),[0,50,100],None),
     ("Peak torque, 5 kg",r"$\div$ limit",lambda k:q(tq(k,3)),False,"low",(0.4,1.6),[0.5,1,1.5],["0.5","1","1.5"])],"fig_torque")

# ---------- 7. Cartesian tool paths (run T2): one row per entry ----------
CT=track("cartesian")
if CT:
    CE=CT["entries"]; SHORT={"lin":"LIN/CIRC baseline","pilz":"Pilz (MoveIt)","moveit-cartesian":"MoveIt Cartesian path *","curobo":"cuRobo v0.7, lines only * (GPU)","descartes-trajopt":"Descartes + TrajOpt (CPU)"}
    CG=[("Tool-space interpolation (CPU)",[(k,SHORT[k]) for k in ("lin","pilz","moveit-cartesian") if k in CE],0),
        ("Optimisation",[(k,SHORT[k]) for k in ("descartes-trajopt","curobo") if k in CE],2)]
    def scored(k,expect):
        e=CE[k]; out=[]
        for r in e["records"]:
            x=r["expect"]
            if x=="withdrawn" or r["outcome"]=="not supported" or (x=="too_fast" and not e["speed_input"]): continue
            if (x=="feasible")==(expect=="feasible"): out.append(r)
        return out
    def cval(k,key,corner=False):
        v=[]
        for r in scored(k,"feasible"):
            if not r.get("returned"): continue
            v+= [c[key] for c in r["measures"]["corners"] if c.get(key) is not None] if corner else ([r["measures"][key]] if r["measures"].get(key) is not None else [])
        return v
    pct=lambda k,expect,outcome: ((100*np.mean([r["outcome"]==outcome for r in scored(k,expect)]),)*3 if scored(k,expect) else None)
    rowfig([
     ("Path and speed held","% of holdable paths",lambda k:pct(k,"feasible","held"),False,"high",(0,100),[0,50,100],None),
     ("Path deviation","largest, mm",lambda k:q([1e3*x for x in cval(k,"path_dev_max_m")]),True,"low",(5e-4,2),[1e-3,1e-2,1e-1,1],["0.001","","0.1","1"]),
     ("Corner round-off","mm",lambda k:q([1e3*x for x in cval(k,"round_off_m",True)]),False,None,(-0.5,11),[0,5,10],None),
     ("Speed error","% of commanded",lambda k:q([100*abs(x) for x in cval(k,"speed_accuracy")]),True,"low",(5e-3,5e3),[1e-2,1,1e2],["0.01","1","100"]),
     ("Honest refusal","% of unholdable paths",lambda k:pct(k,"cannot","refused"),False,"high",(0,100),[0,50,100],None)],
     "fig_cartesian",height=1.75,groups=CG,eligible=lambda k:CE[k]["speed_input"],axes=(0.19,0.56))   # the ring: only entries that take a tool speed

# ---------- 8. controller in the loop (run T3): one row per planner whose trajectories were sent ----------
CL=track("controller")
if CL:
    MODE="program" if "program" in CL["modes"] else "stream"      # the mode without a client in the timing loop, when it was run
    crec=lambda k,tr: [r for r in CL["records"] if r["mode"]==MODE and r["planner"]==k and r["track"]==tr and not r.get("error")]
    KG=[("Sampling, VAMP (CPU)",[(("vamp","point to point"),"RRT-Connect")],0),("Sampling, OMPL (CPU)",[(("ompl-rrtconnect","point to point"),"RRT-Connect")],1),
        ("Optimisation",[((k,"point to point"),n) for k,n in (("chomp-det","CHOMP (CPU)"),("stomp","STOMP (CPU)"),("trajopt-margin","TrajOpt, example settings (CPU)"),("pyroki","PyRoki (GPU)"),("curobo-patched","cuRobo v0.7 (GPU)"),("curobo-v2","cuRobo V2 (GPU)"))],2),
        ("Tool paths, interpolation (CPU)",[((k,"tool path"),n) for k,n in (("lin","LIN/CIRC baseline"),("pilz","Pilz (MoveIt)"),("moveit-cartesian","MoveIt Cartesian path"))],0),
        ("Tool paths, optimisation",[((k,"tool path"),n) for k,n in (("descartes-trajopt","Descartes + TrajOpt (CPU)"),("curobo","cuRobo v0.7, lines (GPU)"))],2)]
    KG=[(t,[(k,n) for k,n in items if crec(*k)],f) for t,items,f in KG]; KG=[g for g in KG if g[1]]
    cv=lambda key,sc: (lambda k: q([sc*abs(r[key]) for r in crec(*k) if r.get(key) is not None]))
    def cdone(k):
        R=[r for r in CL["records"] if r["mode"]==MODE and r["planner"]==k[0] and r["track"]==k[1]]
        return (100*np.mean([bool(r.get("completed")) for r in R]),)*3 if R else None
    rowfig([
     ("Completed","% reaching the plan's end",cdone,False,"high",(0,100),[0,50,100],None),
     ("Lag","ms behind the plan",cv("lag_s",1e3),False,"low",(0,220),[0,100,200],None),
     ("Deviation in time","mm at the tool, same time",cv("tool_dev_max_m",1e3),True,"low",(0.5,1000),[1,10,100,1000],["1","10","100","1000"]),
     ("Off the path","mm at the tool",cv("tool_path_dev_max_m",1e3),True,"low",(0.03,2000),[1e-1,1,10,100,1000],["0.1","1","10","100","1000"]),
     ("Added duration","ms",cv("added_duration_s",1e3),False,"low",(0,600),[0,200,400,600],None)],
     "fig_controller",height=3.6,groups=KG,eligible=lambda k:True,axes=(0.09,0.79))

# ---------- 9. whole pick-and-place cycles (run T4) ----------
CY=track("cycle")
if CY:
    def cyc(k):
        legs=[(st,r) for st,s in CY["sets"].items() for r in (s["planners"].get(k) or {}).get("records",[])]
        C={}
        for st,r in legs: C.setdefault((st,r["cycle"]),[]).append(r["passes"][0])
        done=[c for c in C.values() if all(p["solved"] for p in c)]
        ans=[p["t_answer_s"] for _,r in legs for p in r["passes"] if p.get("t_answer_s") is not None]
        det=[r["determinism"] for _,r in legs if r["determinism"].get("both_returned")]
        return C,done,ans,det
    def ccomp(k): C,done,_,_=cyc(k); return (100*len(done)/len(C),)*3 if C else None
    def ctime(k): _,done,_,_=cyc(k); return q([sum(p["t_ready_s"]+p["t_exec_s"] for p in c) for c in done])
    def cshare(k): _,done,_,_=cyc(k); return q([100*sum(p["t_ready_s"] for p in c)/sum(p["t_ready_s"]+p["t_exec_s"] for p in c) for c in done])
    def cp99(k): _,_,ans,_=cyc(k); return (float(np.percentile(ans,99)),float(np.percentile(ans,50)),float(np.percentile(ans,99))) if ans else None
    def csame(k): _,_,_,det=cyc(k); return (100*np.mean([d["identical"] for d in det]),)*3 if det else None
    rowfig([
     ("Cycles completed","% of 18 cycles",ccomp,False,"high",(0,100),[0,50,100],None),
     ("Cycle time","s, planning + motion",ctime,False,"low",(0,60),[0,20,40,60],None),
     ("Planning share","% of cycle time",cshare,True,"low",(0.01,100),[0.1,1,10,100],["0.1","1","10","100"]),
     ("Planning time","median to 99th pct.",cp99,True,"low",(1e-3,60),[1e-2,1e-1,1,10],["10 ms","","1 s",""]),
     ("Same twice","% identical bit for bit",csame,False,"high",(0,100),[0,50,100],None)],"fig_cycle")

# ---------- 10. scene-error sweep (run T5) ----------
SE=track("scene_error")
if SE:
    def serr(k,mm):
        R=[r for s in SE["sets"].values() for r in (s["planners"].get(k) or {}).get("records",[]) if r["error_mm"]==mm and r["solved"]]
        return (100*np.mean([r["collides"] for r in R]),)*3 if R else None
    def sclear(k): return q([1e3*r["clearance_m"] for s in SE["sets"].values() for r in (s["planners"].get(k) or {}).get("no_error",[]) if r["clearance_m"] is not None])
    whole=lambda k: all(k in s["planners"] for s in SE["sets"].values()) and recs(k) and len(sol(k))>=0.5*len(recs(k))   # the ring: run on every set, and solves half of R9
    rowfig([(f"{mm} mm error","% that collide",(lambda mm:(lambda k:serr(k,mm)))(mm),False,"low",(0,100),[0,50,100],None) for mm in SE["errors_mm"]]
           +[("Closest approach","mm, with no error",sclear,False,"high",(0,45),[0,20,40],None)],"fig_scene_error",eligible=whole)
print("done")
