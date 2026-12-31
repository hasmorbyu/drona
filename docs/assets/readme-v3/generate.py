#!/usr/bin/env python3
"""Generate DRONA's README figures from checked-in evidence and real world captures.
Run from repository root: python3 docs/assets/readme-v3/generate.py
Requires matplotlib and Pillow. No network, simulator, or third-party assets.
"""
import argparse
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyArrowPatch, Polygon, Arc
import numpy as np
from PIL import Image, ImageOps

parser = argparse.ArgumentParser()
parser.add_argument("--repo", type=Path, default=Path.cwd())
parser.add_argument("--out", type=Path)
parser.add_argument("--preview", type=Path)
args = parser.parse_args()
ROOT = args.repo.resolve()
OUT = (args.out or ROOT / "docs/assets/readme-v3").resolve()
OUT.mkdir(parents=True, exist_ok=True)
PREVIEW = args.preview
if PREVIEW:
    PREVIEW.mkdir(parents=True, exist_ok=True)

PAPER = "#FAFAF7"
INK = "#142A2C"
MUTED = "#526666"
LINE = "#CFD8D2"
TEAL = "#08776D"
TEAL_LIGHT = "#E1EEEA"
RUST = "#B45327"
RUST_LIGHT = "#F3E4DA"
NAVY = "#123335"
WHITE = "#FFFFFF"
BLUE = "#376C91"

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 12,
    "text.color": INK, "axes.labelcolor": MUTED,
    "xtick.color": MUTED, "ytick.color": MUTED,
    "svg.fonttype": "none", "svg.hashsalt": "drona-readme-v3",
    "figure.facecolor": PAPER, "axes.facecolor": PAPER,
})

def read(path):
    return json.loads((ROOT / path).read_text())

def canvas(w=10, h=4):
    fig = plt.figure(figsize=(w, h), facecolor=PAPER)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, 100), ylim=(100, 0))
    ax.axis("off")
    return fig, ax

def txt(ax, x, y, value, size=12, color=INK, weight="normal", ha="left", va="center", **kwargs):
    return ax.text(x, y, value, fontsize=size, color=color, fontweight=weight,
                   ha=ha, va=va, **kwargs)

def line(ax, x1, y1, x2, y2, color=LINE, lw=1.2, ls="-"):
    ax.plot([x1, x2], [y1, y2], color=color, lw=lw, ls=ls, solid_capstyle="round")

def arrow(ax, x1, y1, x2, y2, color=TEAL, ls="-", lw=1.5):
    ax.add_patch(FancyArrowPatch((x1, y1), (x2, y2), arrowstyle="-|>",
                 mutation_scale=11, linewidth=lw, color=color, linestyle=ls,
                 shrinkA=0, shrinkB=0))

def rect(ax, x, y, w, h, fill=PAPER, edge=LINE, lw=1):
    ax.add_patch(Rectangle((x, y), w, h, facecolor=fill, edgecolor=edge, linewidth=lw))

def heading(ax, title, subtitle=None):
    txt(ax, 4, 8, title, 19, weight="bold")
    if subtitle:
        txt(ax, 4, 16, subtitle, 10, MUTED)
    line(ax, 4, 22, 96, 22)

def footer(ax, label):
    line(ax, 4, 91, 96, 91)
    txt(ax, 4, 95.5, label, 9.2, MUTED)

def save(fig, name):
    path = OUT / (name + ".svg")
    fig.savefig(path, metadata={"Date": None})
    path.write_text("\n".join(row.rstrip() for row in path.read_text().splitlines()) + "\n")
    if PREVIEW:
        fig.savefig(PREVIEW / (name + ".png"), dpi=110)
    plt.close(fig)

# Banner: original technical illustration, deliberately schematic.
fig, ax = canvas(10, 2.85)
fig.patch.set_facecolor(NAVY)
rect(ax, 0, 0, 100, 100, NAVY, NAVY)
txt(ax, 5, 18, "DRONA", 39, WHITE, "bold")
txt(ax, 5, 40, "Autonomous indoor search & rescue", 17, WHITE, "bold")
txt(ax, 5, 55, "A simulation-first UAV navigation project", 11.5, "#B6D5CC")
line(ax, 5, 69, 51, 69, "#5B8880")
txt(ax, 5, 81, "PX4   /   ROS 2   /   GAZEBO   /   SLAM TOOLBOX", 10, "#B6D5CC")
# Right-side original conceptual occupancy grid and drone silhouette.
for x in range(59, 99, 4):
    line(ax, x, 6, x, 94, "#244B4B", 0.7)
for y in range(6, 95, 11):
    line(ax, 58, y, 98, y, "#244B4B", 0.7)
walls = [[(60,13),(95,13),(95,86),(60,86),(60,13)],
         [(69,13),(69,48),(83,48),(83,24)],
         [(60,69),(77,69),(77,86)],
         [(87,48),(95,48)]]
for wall in walls:
    ax.plot(*zip(*wall), color="#6D9189", lw=2.6, solid_capstyle="butt")
route = [(64,82),(64,56),(75,56),(75,32),(90,32),(90,65)]
ax.plot(*zip(*route), color="#74DAC1", lw=2.0, ls="--")
ax.scatter([64],[82], s=18, c="#74DAC1")
cx, cy = 90,65
# Quadrotor stylization only. Shape designed in display coordinates.
for dx,dy in [(-3.5,-12),(3.5,-12),(-3.5,12),(3.5,12)]:
    line(ax,cx,cy,cx+dx,cy+dy,"#FCFEFA",1.9)
    ax.scatter([cx+dx],[cy+dy],s=115,facecolors=NAVY,edgecolors="#BDE8DA",lw=1.4,zorder=3)
ax.scatter([cx],[cy],s=65,marker="s",c="#74DAC1",zorder=4)
txt(ax, 98, 96, "SCHEMATIC ILLUSTRATION", 7.8, "#B6D5CC", ha="right")
save(fig,"banner")

# Architecture uses lanes, spatial grouping and clear one-way flows.
fig, ax = canvas(10, 5.35)
heading(ax,"How DRONA works","Observation, decision and control are separated from independent evaluation.")
# flight layer
rect(ax,4,27,92,16,TEAL_LIGHT,TEAL_LIGHT)
txt(ax,6,31,"SIMULATED AIRCRAFT",9.5,TEAL,"bold")
for x,t,s in [(25,"IMU · flow · range","motion sensing"),(52,"LiDAR","horizontal scan"),(79,"Camera","image observations")]:
    txt(ax,x,35,t,13,weight="bold",ha="center")
    txt(ax,x,40,s,10,MUTED,ha="center")
# processing layer
for x,head,sub in [(25,"PX4 / EKF2","local state"),(52,"SLAM Toolbox","occupancy map + localization"),(79,"Visual tagging","simulated target cells")]:
    arrow(ax,x,43,x,49)
    txt(ax,x,53,head,13,weight="bold",ha="center")
    txt(ax,x,58,sub,9.8,MUTED,ha="center")
arrow(ax,35,53,42,53)
txt(ax,38.5,49,"odom",8.8,MUTED,ha="center")
# navigation layer at bottom, separated feedback loop
line(ax,52,61,52,65,TEAL,1.4)
arrow(ax,52,65,52,69)
line(ax,79,61,79,65,TEAL,1.4)
arrow(ax,79,65,66,69)
rect(ax,36,69,40,13,TEAL_LIGHT,TEAL_LIGHT)
txt(ax,56,73,"Exploration + mission control",13,weight="bold",ha="center")
txt(ax,56,78,"Frontier / V7 · A* · guidance · safety",10,MUTED,ha="center")
line(ax,36,75,15,75,TEAL,1.5)
line(ax,15,75,15,53,TEAL,1.5)
arrow(ax,15,53,18,53)
txt(ax,5,64,"Bounded",9.1,TEAL)
txt(ax,5,68,"setpoints",9.1,TEAL)
arrow(ax,76,75,83,75)
txt(ax,91,72,"Ground",11,weight="bold",ha="center")
txt(ax,91,77,"station",11,weight="bold",ha="center")
# evaluator rail outside autonomy path
line(ax,4,86,96,86,LINE,1)
txt(ax,4,91,"EVALUATOR ONLY",9.5,RUST,"bold")
txt(ax,24,91,"Gazebo ground truth",11)
arrow(ax,46,91,56,91,RUST,ls="--")
txt(ax,59,91,"Independent verdicts + metrics",11)
txt(ax,4,97,"Ground truth is isolated from operational navigation.",9.3,MUTED)
save(fig,"architecture")

# Communication flow: protocol routes on rows, no spaghetti.
fig, ax = canvas(10,4.55)
heading(ax,"Communication interfaces","Arrow direction represents the message flow. Transport and ROS ownership are explicit.")
for x,label in [(4,"SOURCE"),(33,"TRANSPORT / ADAPTER"),(67,"CONSUMER / OUTPUT")]:
    txt(ax,x,27,label,9.6,TEAL,"bold")
rows=[
    ("Gazebo","ros_gz_bridge","ROS 2 scan, camera, /clock"),
    ("PX4 SITL","Micro XRCE-DDS","ROS 2 PX4 state topics"),
    ("PX4 state topics","Odometry adapter","/drona/odom · odom → base_link"),
    ("LaserScan + odometry","SLAM Toolbox","/map · map → odom"),
    ("Pilot / safety layer","MAVLink (loopback)","PX4 bounded commands"),
]
for i,(src,mid,dst) in enumerate(rows):
    y=35+i*10
    line(ax,4,y+5,96,y+5)
    txt(ax,4,y,src,11.1,weight="bold")
    arrow(ax,27,y,31,y)
    txt(ax,33,y,mid,10.9)
    arrow(ax,60,y,65,y)
    txt(ax,67,y,dst,10.2)
rect(ax,4,86,92,8,RUST_LIGHT,RUST_LIGHT)
txt(ax,6,90,"Gazebo truth → independent evaluator only",11,RUST,"bold")
save(fig,"communications")

# Mission lifecycle, conceptual user-facing sequence, not a literal enum mapping.
fig, ax=canvas(10,3.55)
heading(ax,"Rescue mission lifecycle","Operational sequence with a separate safety response path.")
stages=[("Preflight","Health checks"),("Takeoff","Arm + hover"),("Explore","Map + tag"),("Return","Known free space"),("Land","Disarm + score")]
xs=[10,30,50,70,90]
for i,(x,(title,sub)) in enumerate(zip(xs,stages)):
    if i<len(xs)-1: arrow(ax,x+2.7,38,xs[i+1]-2.7,38)
    ax.scatter([x],[38],s=125,c=TEAL,zorder=3,edgecolors=PAPER,linewidths=1.5)
    txt(ax,x,50,title,13,weight="bold",ha="center")
    txt(ax,x,60,sub,10,MUTED,ha="center")
# branching off after airborne states
for x in xs[1:4]:
    line(ax,x,64,x,72,RUST,1,":")
line(ax,30,72,70,72,RUST,1,":")
arrow(ax,50,72,50,77,RUST)
rect(ax,21,77,58,11,RUST_LIGHT,RUST_LIGHT)
txt(ax,50,82.5,"Health fault / operator abort → hold or land as applicable",10.2,RUST,"bold",ha="center")
footer(ax,"Conceptual lifecycle. See mission implementation for exact transitions and failure conditions.")
save(fig,"mission")

# Milestones, status labels encode meaning independently of colour.
fig,ax=canvas(10,4.8)
heading(ax,"Development milestones","Verified results, ongoing acceptance and physical validation.")
milestones=[
    ("1","GNSS-assisted flight","Baseline flight verified","Verified"),
    ("2","GPS-denied mapping","5-world acceptance suite","Verified"),
    ("3","Shared navigation","7 selected normal / fault cases passed","Selected cases passed"),
    ("4","Dual exploration","Bounded live component trials","Partial validation"),
    ("5","Camera & return","Integrated simulated rescue trials","Partial validation"),
    ("6","Paired rescue evaluation","Map-policy acceptance remains incomplete","Ongoing"),
]
for i,(num,title,detail,status) in enumerate(milestones):
    y=29+i*10
    if i<5: line(ax,7,y,7,y+10,LINE,2)
    col=TEAL if i<3 else RUST
    ax.scatter([7],[y],s=160,c=col,edgecolors=PAPER,linewidths=1.5,zorder=4)
    txt(ax,7,y,num,9.5,WHITE,"bold",ha="center")
    txt(ax,12,y-1,title,12,weight="bold")
    txt(ax,12,y+3.3,detail,10,MUTED)
    txt(ax,95,y,status,10.3,col,"bold",ha="right")
footer(ax,"Next: repeat all rescue pairs on one revision; remaining failsafes; physical hardware validation.")
save(fig,"roadmap")

# Headline metrics read from the underlying official records.
suite=read("evidence/evaluator/phase2/phase2-acceptance-01-suite.json")
nav=read("docs/experiments/results/navigation-results.json")
smoke=read("docs/experiments/results/readme-smoke.json")
score_text=(ROOT/"docs/RESCUE_SCORECARD.md").read_text()
score=[]
for row in score_text.splitlines():
    if re.match(r"^\| M\d\d \|",row):
        _,name,front,v7,_=row.split("|")
        score.append((name.strip(),front.strip().startswith("Passed ("),v7.strip().startswith("Passed (")))
assert len(score)==15, "Review scorecard format or suite size before rendering"
accepted=sum(int(f)+int(v) for _,f,v in score)
npass=sum(r["passed"] for r in nav["runs"])
mpass=sum(r["pass"] for r in suite["runs"])
checks=smoke["make_check"]["tests_passed"]
fig,ax=canvas(10,2.2)
for i,(num,head,sub,color) in enumerate([
    (f"{mpass}/{len(suite['runs'])}","Mapping","Frozen scripted suite",TEAL),
    (f"{npass}/{len(nav['runs'])}","Navigation","Selected normal / fault cases",TEAL),
    (f"{accepted}/{2*len(score)}","Rescue pairs","Accepted across revisions",RUST),
    (str(checks),"Automated tests",f"Recorded {smoke['date_ist']}",TEAL)]):
    x=4+i*24
    if i: line(ax,x-2,14,x-2,81,LINE)
    txt(ax,x,29,num,25,color,"bold")
    txt(ax,x,54,head,12,weight="bold")
    txt(ax,x,68,sub,8.9,MUTED)
txt(ax,4,91,"Rescue pair coverage is cumulative; it does not measure per-attempt success or repeatability.",9.3,MUTED)
save(fig,"evidence-summary")

# Live SITL matrix.
fig,ax=canvas(10,3.2)
heading(ax,"Live rescue evaluation","A pair is accepted if at least one independently accepted flight exists across revisions.")
x0,dx=24,4.65
for i,(name,f,v) in enumerate(score):
    x=x0+i*dx
    txt(ax,x+1.8,32,name,8.7,MUTED,ha="center")
    for j,ok in enumerate((f,v)):
        y=38+j*19
        rect(ax,x,y,3.7,12,TEAL_LIGHT if ok else RUST_LIGHT,TEAL if ok else RUST,.9)
        txt(ax,x+1.85,y+6,"✓" if ok else "–",12,TEAL if ok else RUST,"bold",ha="center")
for j,key in enumerate(("Frontier","V7")):
    txt(ax,4,40+j*19,key,12,weight="bold")
    txt(ax,4,47+j*19,f"{sum(r[j+1] for r in score)}/15 accepted",10,MUTED)
txt(ax,4,81,"✓ Accepted",10,TEAL,"bold")
txt(ax,25,81,"– Acceptance pending",10,RUST,"bold")
txt(ax,96,81,f"{accepted}/30 pairs",15,weight="bold",ha="right")
footer(ax,"Source: RESCUE_SCORECARD.md · not a controlled single-revision comparison.")
save(fig,"rescue-matrix")

# Mapping accuracy, actual per-world metrics in cm.
worlds=["m01","m02","m03","m06","m08"]
accuracy=[read(f"evidence/evaluator/phase2/phase2-acceptance-01-{w}/accuracy.json") for w in worlds]
rmse=[x["trajectory"]["horizontal_rmse_m"]*100 for x in accuracy]
wall=[x["map"]["occupied_wall_distance_p95_m"]*100 for x in accuracy]
fig,axes=plt.subplots(1,2,figsize=(10,3.6),facecolor=PAPER)
fig.subplots_adjust(left=.09,right=.94,bottom=.18,top=.74,wspace=.36)
fig.text(.04,.92,"Five-world mapping accuracy",fontsize=19,fontweight="bold")
fig.text(.04,.84,"Frozen Phase 2 acceptance suite · scripted flight · lower error is better",fontsize=10,color=MUTED)
for a,data,title in zip(axes,[rmse,wall],["Horizontal odometry RMSE","Occupied wall distance p95"]):
    yy=np.arange(5)
    a.barh(yy,data,color=TEAL if a is axes[0] else BLUE,height=.55)
    a.set_yticks(yy,labels=[w.upper() for w in worlds]);a.invert_yaxis()
    a.set_xlim(0,max(data)*1.31)
    a.set_title(title,loc="left",fontsize=11,fontweight="bold",pad=8)
    a.set_xlabel("Error (cm)",fontsize=10)
    a.spines[:].set_visible(False)
    a.grid(axis="x",color=LINE,linewidth=.7);a.set_axisbelow(True)
    a.tick_params(axis="both",length=0,labelsize=10)
    for y,v in zip(yy,data):a.text(v+.2,y,f"{v:.1f}",va="center",fontsize=10)
save(fig,"mapping-accuracy")

# Independent observed pose trace and verified targets, actual samples.
path=ROOT/"evidence/evaluator/phase2/phase2-acceptance-01-m06/trajectory.jsonl"
trace=np.array([(r["sim_s"],*r["xyz_m"]) for r in map(json.loads,path.read_text().splitlines())])
endpoints=accuracy[3]["trajectory"]["maneuver_endpoints"]
target=np.array([e["target_world_xy_m"] for e in endpoints])
actual=np.array([e["actual_world_xy_m"] for e in endpoints])
fig,axes=plt.subplots(1,2,figsize=(10,4.2),facecolor=PAPER,gridspec_kw={"width_ratios":[1,1.25]})
fig.subplots_adjust(left=.085,right=.96,top=.77,bottom=.15,wspace=.32)
fig.text(.04,.93,"M06 · recorded scripted flight",fontsize=19,fontweight="bold")
fig.text(.04,.86,"Independent Gazebo truth trace and verified maneuver endpoints",fontsize=10,color=MUTED)
a,b=axes
a.plot(trace[:,1],trace[:,2],color=TEAL,lw=1.8,label="Measured pose")
a.plot(np.r_[0,target[:,0]],np.r_[0,target[:,1]],ls="--",color=MUTED,lw=1.1,label="Target segments")
a.scatter(target[:,0],target[:,1],s=16,facecolors=PAPER,edgecolors=MUTED,zorder=3)
a.scatter(actual[:,0],actual[:,1],s=13,color=TEAL,zorder=4,label="Measured endpoints")
a.set_aspect("equal");a.set_xlabel("World X (m)",fontsize=10);a.set_ylabel("World Y (m)",fontsize=10)
a.legend(fontsize=8.3,loc="upper center",bbox_to_anchor=(.5,-.23),frameon=False,ncol=2)
b.plot(trace[:,0],trace[:,3],color=TEAL,lw=1.7)
b.set_xlabel("Simulation time (s)",fontsize=10);b.set_ylabel("World Z (m)",fontsize=10)
b.set_title("Measured world height",fontsize=11,loc="left",fontweight="bold")
for a in axes:
    a.spines[["top","right"]].set_visible(False)
    a.spines[["bottom","left"]].set_color(LINE)
    a.grid(color=LINE,lw=.65);a.set_axisbelow(True);a.tick_params(labelsize=9,length=0)
# Reserve room for legend by bringing bottom up.
fig.subplots_adjust(bottom=.25)
save(fig,"m06-flight")

# Holdout comparison, exact virtual-scan data (no flight claims).
holdout=read("docs/experiments/results/holdout-results.json")
fig,a=plt.subplots(figsize=(10,3.7),facecolor=PAPER)
fig.subplots_adjust(left=.21,right=.95,top=.75,bottom=.22)
fig.text(.04,.92,"Exploration distance on holdout layouts",fontsize=19,fontweight="bold")
fig.text(.04,.84,"Virtual LiDAR replay · one run per policy per layout · all observed free-cell coverage = 100%",fontsize=10,color=MUTED)
vals=[]
for i,t in enumerate(holdout["trials"]):
    f,v=t["runs"]
    assert f["policy"].startswith("frontier") and v["policy"].startswith("v7")
    for j,r in enumerate([f,v]):
        y=i*1.5+j*.46
        d=r["distance_m"]
        vals.append(d)
        a.barh(y,d,height=.36,color=TEAL if j==0 else BLUE)
        a.text(d+2,y,f"{d:.1f} m",va="center",fontsize=10)
a.set_yticks([i*1.5+.23 for i in range(len(holdout["trials"]))],labels=[f"Seed {t['seed']}" for t in holdout["trials"]])
a.invert_yaxis();a.set_xlim(0,max(vals)*1.24);a.set_xlabel("Planned-path distance (m)",fontsize=10)
a.spines[:].set_visible(False);a.grid(axis="x",color=LINE,lw=.7);a.set_axisbelow(True);a.tick_params(length=0,labelsize=10)
fig.text(.21,.085,"● Frontier",fontsize=11,color=TEAL,fontweight="bold")
fig.text(.39,.085,"● V7",fontsize=11,color=BLUE,fontweight="bold")
fig.text(.58,.085,"Excludes flight dynamics and SLAM drift.",fontsize=9.5,color=MUTED)
save(fig,"policy-distance")

# Actual existing screenshots: unified image framing and typography.
file_names=["m01-straight","m02-l-bend","m03-t-junction","m06-ring","m08-symmetric"]
labels=["M01 · Straight","M02 · L bend","M03 · T junction","M06 · Ring","M08 · Symmetric"]
fig=plt.figure(figsize=(10,4.5),facecolor=PAPER)
fig.text(.04,.94,"Five mapping environments",fontsize=19,fontweight="bold")
fig.text(.04,.875,"Actual overhead Gazebo scene captures · no aircraft flight during capture",fontsize=10,color=MUTED)
for i,(name,label) in enumerate(zip(file_names,labels)):
    x=.04+(i%3)*.315;y=.49 if i<3 else .09
    a=fig.add_axes([x,y,.30,.29])
    im=Image.open(ROOT/f"docs/assets/worlds/{name}.webp").convert("RGB")
    a.imshow(im,interpolation="nearest");a.axis("off")
    fig.text(x+.15,y-.038,label,fontsize=11,fontweight="bold",ha="center")
a=fig.add_axes([.67,.065,.29,.34]);a.axis("off")
a.text(0,.62,"5/5",fontsize=28,color=TEAL,fontweight="bold",transform=a.transAxes)
a.text(0,.38,"Frozen Phase 2\nmapping checks passed",fontsize=12,transform=a.transAxes)
fig.savefig(OUT/"mapping-worlds.webp",dpi=140,format="webp")
if PREVIEW:fig.savefig(PREVIEW/"mapping-worlds.png",dpi=110)
plt.close(fig)
print(f"Generated figures in {OUT}")
