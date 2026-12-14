import csv
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

def rows(name):
    with open(name + ".csv", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))

ink, teal, rust = "#172f48", "#007466", "#aa481c"
def sheet(title, subtitle):
    fig = plt.figure(figsize=(9, 4.4))
    fig.text(.04, .89, title, fontsize=18, weight="bold", color=ink)
    fig.text(.04, .81, subtitle, fontsize=12, color="#41576a")
    return fig

fig = sheet("Position residual after IMU bias correction", "Rotated and offset sensor  /  200 synthetic samples at 100 Hz  /  Full reintegration as reference")
ax = fig.add_axes([.13,.19,.83,.54])
ax.set_yscale("log")
ax.set_yticks([.001,.01,.1,1,10],["0.001","0.01","0.1","1","10"])
ax.set_ylim(.001,10)
ax.set_xlim(-.12,4.1)
ax.set_ylabel("Residual (mm)")
ax.set_xticks(range(4),["1","1/2","1/4","1/8"])
ax.set_xlabel("Bias perturbation scale",labelpad=7)
ax.grid(axis="y",color="#dae2e6")
ax.spines[:].set_visible(False)
ax.tick_params(which="both",length=0,pad=6)
for name,label,color,marker in [("before","Original",rust,"s"),("after","Corrected",teal,"o")]:
    r = sorted([v for v in rows("probe-"+name) if v["mount"]=="combined"],key=lambda v:-float(v["scale"]))
    y = [float(v["position_m"])*1000 for v in r]
    ax.plot(y,marker=marker,color=color,lw=2.5,ms=7)
    ax.text(3.15,y[-1],label+"\n"+format(y[-1],".3g")+" mm",va="center",color=color,weight="bold",fontsize=11)
fig.savefig("bias.png",dpi=200)

fig = sheet("When does splitting an IMU interval pay off?", "Serial time / four-way time  ·  128 windows per trial  ·  Median times over five trials")
ax = fig.add_axes([.04,.19,.93,.57])
ax.set(xlim=(-1.43,5),ylim=(0,4.1))
ax.axis("off")
ax.text(2.5,3.86,"Samples per window",ha="center",color=ink,fontsize=11)
for j,n in enumerate([32,128,512,2048,8192]):
    ax.text(j+.5,3.26,f"{n:,}",ha="center",color=ink,fontsize=12)
    for i,b in enumerate(["Manifold","LieGroup","Galilean"]):
        if not j:
            ax.text(-1.41,2.5-i,b,va="center",color=ink,weight="bold",fontsize=12)
        x = next(float(v["ratio"]) for v in rows("summary") if v["backend"]==b and int(v["samples_per_window"])==n)
        bg = "#fae7d9" if x<1 else ("#d4eee9" if x<2 else ("#95d3c7" if x<3 else teal))
        ax.add_patch(Rectangle((j+.02,2.03-i),.96,.94,color=bg))
        ax.text(j+.5,2.5-i,f"{x:.2f}×",ha="center",va="center",fontsize=13,weight="bold",color="white" if x>=3 else (ink if x>=1 else rust))
fig.text(.04,.075,"Below 1×, serial wins. Four-way timings include worker launch and merging. Synthetic input, one CPU host.",fontsize=10.5,color=ink)
fig.savefig("intervals.png",dpi=200)
