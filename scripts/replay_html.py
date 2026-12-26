#!/usr/bin/env python3
"""Turn a fleetiq_plan JSON result into a self-contained, side-by-side HTML route replay."""
import argparse
import json
import sys
from pathlib import Path

PAGE = """<!DOCTYPE html><html lang="en"><meta charset="utf-8"><title>FleetIQ replay</title>
<style>body{font:15px system-ui;margin:20px;background:#fff;color:#1b1f24}
.row{display:flex;flex-wrap:wrap;gap:24px}figure{margin:0}figcaption{margin:6px 0;max-width:420px}
canvas{border:1px solid #c8ccd0}button,input{font:inherit;vertical-align:middle}
input{width:320px}</style>
<h1></h1><p>Discrete graph replay of logged plans. This is not a Gazebo physics run.</p>
<p><button id="play">Pause</button> <input id="t" type="range" min="0" step="0.05" value="0"
aria-label="Tick"> tick <output id="now">0</output></p><div class="row"></div>
<script>
const D=__DATA__;const S=48,P=30,C=['#0072b2','#d55e00','#009e73','#cc79a7','#e69f00','#56b4e9'];
document.querySelector('h1').textContent='FleetIQ replay: '+D.instance;
const V=D.graph.vertices,xs=V.map(v=>v.x),ys=V.map(v=>v.y);
const x0=Math.min(...xs),y0=Math.min(...ys);
let unit=Infinity;for(const [a,b] of D.graph.edges)
 unit=Math.min(unit,Math.hypot(V[a].x-V[b].x,V[a].y-V[b].y));if(!isFinite(unit))unit=1;
const X=v=>P+(v.x-x0)/unit*S,Y=v=>P+(v.y-y0)/unit*S;
const runs=D.results.filter(r=>r.paths),row=document.querySelector('.row');
for(const r of D.results){const f=document.createElement('figure'),c=document.createElement('figcaption');
 c.textContent=r.solver+': '+r.status+(r.paths?`, total cost ${r.sum_of_costs}, last arrival ${r.makespan}, conflicts ${r.checker.conflict_count}`:' - '+r.detail);
 f.append(c);if(r.paths){r.cv=document.createElement('canvas');
 r.cv.width=2*P+(Math.max(...xs)-x0)/unit*S;r.cv.height=2*P+(Math.max(...ys)-y0)/unit*S;f.append(r.cv)}
 row.append(f)}
const end=Math.max(0,...runs.map(r=>r.makespan)),slider=document.querySelector('#t');slider.max=end;
function draw(t){document.querySelector('#now').textContent=Math.floor(t);
 for(const r of runs){const g=r.cv.getContext('2d');g.clearRect(0,0,r.cv.width,r.cv.height);
 g.strokeStyle='#d5d9dd';g.lineWidth=10;for(const [a,b] of D.graph.edges){g.beginPath();
 g.moveTo(X(V[a]),Y(V[a]));g.lineTo(X(V[b]),Y(V[b]));g.stroke()}
 for(const v of V){g.fillStyle=v.bay?'#bfe3d0':'#e9ecef';g.fillRect(X(v)-9,Y(v)-9,18,18)}
 D.agents.forEach((a,i)=>{const p=r.paths[i],k=Math.floor(t),at=n=>V[p[Math.min(n,p.length-1)]];
 const u=at(k),w=at(k+1),q=t-k,cx=X(u)+(X(w)-X(u))*q,cy=Y(u)+(Y(w)-Y(u))*q,goal=V[a.goal];
 g.strokeStyle=C[i%C.length];g.lineWidth=3;g.strokeRect(X(goal)-13,Y(goal)-13,26,26);
 g.fillStyle=C[i%C.length];g.beginPath();g.arc(cx,cy,14,0,7);g.fill();g.fillStyle='#fff';
 g.font='bold 12px system-ui';g.textAlign='center';g.textBaseline='middle';g.fillText(a.name,cx,cy)});
 for(const c of r.checker.conflicts)if(Math.abs(t-c.tick)<0.6){const v=V[c.at[0]];
 g.strokeStyle='#c00000';g.lineWidth=4;g.beginPath();g.arc(X(v),Y(v),21,0,7);g.stroke()}}}
let on=true,t=0,last=0;document.querySelector('#play').onclick=e=>{on=!on;e.target.textContent=on?'Pause':'Play'};
slider.oninput=()=>{t=+slider.value;draw(t)};
requestAnimationFrame(function f(n){if(on&&last){t+=(n-last)/700;if(t>end+1.5)t=0;
 slider.value=Math.min(t,end);draw(Math.min(t,end))}last=n;requestAnimationFrame(f)});draw(0);
</script></html>"""


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("plan", type=Path)
    p.add_argument("out", type=Path)
    args = p.parse_args()
    if args.out.exists():
        sys.exit(f"refusing to overwrite {args.out}")
    data = json.loads(args.plan.read_text())
    if data.get("format") != "fleetiq-result" or "results" not in data:
        sys.exit("not a fleetiq_plan solve result")
    args.out.write_text(PAGE.replace("__DATA__", json.dumps(data).replace("<", "\\u003c")))


if __name__ == "__main__":
    main()
