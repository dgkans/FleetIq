#!/usr/bin/env python3
"""Local mission dashboard for a running fleet. Listens on 127.0.0.1 only; it has no login.

usage: ros2 run warehouse_tools dashboard.py [--port 8050] [--layout aisle]
"""
import argparse
import threading
import time
from collections import deque
from pathlib import Path

import yaml
from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import HTMLResponse, JSONResponse
from pydantic import BaseModel, Field

HOSTS = ("127.0.0.1", "localhost")


class MissionIn(BaseModel):
    job_id: str = Field(min_length=1, max_length=40, regex=r"^[A-Za-z0-9_-]+$")
    pickup: str
    dropoff: str
    deadline_s: float = Field(default=0.0, ge=0, le=86400)


def make_app(fleet, layout):
    """`fleet` offers status(), events(after) and mission(command, **fields) -> (result, reason)."""
    app = FastAPI(title="FleetIQ dashboard", docs_url=None, redoc_url=None)
    stations = [s for s in layout["stations"] if s[0] in "WE"]

    @app.middleware("http")
    async def local_only(request: Request, call_next):
        # Another web page in the same browser must not be able to command the fleet.
        host = request.headers.get("host", "").rsplit(":", 1)[0]
        origin = request.headers.get("origin")
        if host not in HOSTS or (origin and origin.split("//")[-1] != request.headers.get("host")):
            return JSONResponse({"detail": "local requests only"}, status_code=403)
        return await call_next(request)

    def send(command, **fields):
        try:
            result, reason = fleet.mission(command, **fields)
        except TimeoutError:
            raise HTTPException(503, "the dispatcher does not answer; the same request may be repeated") from None
        if result == 2:
            raise HTTPException(409, reason)
        return {"result": "already known" if result == 1 else "accepted"}

    @app.get("/", response_class=HTMLResponse)
    def page():
        return PAGE

    @app.get("/api/layout")
    def get_layout():
        return {"boxes": layout["common"] + layout["boxes"], "aisle": layout["aisle"], "stations": stations}

    @app.get("/api/status")
    def status():
        return fleet.status()

    @app.get("/api/events")
    def events(after: int = 0):
        return fleet.events(after)

    @app.post("/api/missions")
    def submit(m: MissionIn):
        for s in (m.pickup, m.dropoff):
            if s not in stations:
                raise HTTPException(422, f"unknown station: {s}")
        if m.pickup == m.dropoff:
            raise HTTPException(422, "pickup and dropoff are the same station")
        return send("submit", **m.dict())

    @app.delete("/api/missions/{job_id}")
    def cancel(job_id: str):
        return send("cancel", job_id=job_id)

    return app


class RosFleet:
    """Bridge to the dispatcher and coordinator. Holds no fleet state of its own beyond the last messages."""

    def __init__(self):
        import rclpy
        from rclpy.parameter import Parameter
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from warehouse_msgs.msg import FleetEvent, Heartbeat, ZoneState
        from warehouse_msgs.srv import Mission
        rclpy.init()
        self.Mission, self.lock = Mission, threading.Lock()
        self.robots, self.zone, self.log, self.count = {}, {}, deque(maxlen=1000), 0
        node = self.node = rclpy.create_node("dashboard", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.client = node.create_client(Mission, "/fleet/mission")
        latched = QoSProfile(depth=200, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(FleetEvent, "/fleet/events", self.on_event, latched)
        node.create_subscription(Heartbeat, "/fleet/heartbeats", self.on_heartbeat, 20)
        node.create_subscription(ZoneState, "/zone/state", self.on_zone, 10)
        threading.Thread(target=lambda: rclpy.spin(node), daemon=True).start()

    def on_event(self, m):
        with self.lock:
            self.count += 1
            self.log.append({"n": self.count, "t": round(m.stamp.sec + m.stamp.nanosec * 1e-9, 1), "source": m.source,
                             "type": m.type, "robot": m.robot, "id": m.id, "detail": m.detail})

    def on_heartbeat(self, m):
        with self.lock:
            self.robots[m.robot] = {"x": m.x, "y": m.y, "yaw": m.yaw, "idle": m.idle, "at": time.monotonic()}

    def on_zone(self, m):
        with self.lock:
            self.zone = {"holder": m.holder, "blocked": m.blocked, "reason": m.block_reason, "queue": list(m.queue)}

    def status(self):
        now = time.monotonic()
        with self.lock:
            return {"robots": {k: {**{x: v[x] for x in ("x", "y", "yaw", "idle")}, "silent_s": round(now - v["at"], 1)}
                               for k, v in self.robots.items()}, "zone": self.zone}

    def events(self, after):
        with self.lock:
            return [e for e in self.log if e["n"] > after]

    def mission(self, command, **fields):
        if not self.client.service_is_ready():
            raise TimeoutError
        code = self.Mission.Request.SUBMIT if command == "submit" else self.Mission.Request.CANCEL
        done, future = threading.Event(), self.client.call_async(self.Mission.Request(command=code, **fields))
        future.add_done_callback(lambda _: done.set())
        if not done.wait(3):
            raise TimeoutError
        return future.result().result, future.result().reason


PAGE = """<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>FleetIQ</title><style>
:root{color-scheme:light dark;--bg:#f9f9f9;--card:#fff;--ink:#191919;--mute:#666;--line:#ddd}
@media(prefers-color-scheme:dark){:root{--bg:#0b0b0b;--card:#191919;--ink:#efefef;--mute:#9c9c9c;--line:#383838}}
body{margin:0;padding:16px;background:var(--bg);color:var(--ink);font:14px/1.45 system-ui,sans-serif}
main{display:grid;grid-template-columns:minmax(0,3fr) minmax(280px,2fr);gap:16px;max-width:1200px;margin:auto}
@media(max-width:760px){main{grid-template-columns:1fr}}section{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:12px}
h1{font-size:18px;max-width:1200px;margin:0 auto 12px}h2{font-size:14px;margin:0 0 8px}svg{width:100%;height:auto}
label{display:block;margin:6px 0}input,select,button{font:inherit;padding:5px 8px;border:1px solid var(--line);border-radius:6px;background:var(--bg);color:inherit}
table{width:100%;border-collapse:collapse}td{padding:3px 6px;border-top:1px solid var(--line);vertical-align:top}#log{max-height:320px;overflow:auto}.mute{color:var(--mute)}
</style><h1>FleetIQ <span class="mute">simulated fleet</span></h1><main>
<section><h2>Floor</h2><svg id="map" viewBox="-6.3 -4.3 12.6 8.6" role="img" aria-label="Warehouse floor with robots"></svg><p id="zone" aria-live="polite"></p></section>
<section><h2>New mission</h2><form id="f"><label>Mission ID <input name="job_id" required maxlength="40" pattern="[A-Za-z0-9_\\-]+"></label>
<label>Pickup <select name="pickup"></select></label><label>Drop-off <select name="dropoff"></select></label>
<button>Submit</button> <button type="button" id="c">Cancel this ID</button></form><p id="msg" role="status"></p></section>
<section style="grid-column:1/-1"><h2>Events, newest first (simulation time)</h2><div id="log" tabindex="0"><table><tbody id="rows"></tbody></table></div></section></main><script>
const $=i=>document.getElementById(i),NS="http://www.w3.org/2000/svg",C={r1:"#257de0",r2:"#f47230",r3:"#00b894"};let last=0,bots;
const el=(n,a,p)=>{const e=document.createElementNS(NS,n);for(const k in a)e.setAttribute(k,a[k]);p.append(e);return e};
async function api(u,o){const r=await fetch(u,o),j=await r.json();if(!r.ok)throw Error(typeof j.detail=="string"?j.detail:"invalid input");return j}
async function init(){const L=await api("/api/layout"),m=$("map");
for(const[,x,y,w,h]of L.boxes)el("rect",{x:x-w/2,y:-y-h/2,width:w,height:h,fill:"#8a8a8a"},m);
if(L.aisle)el("rect",{id:"aisle",x:L.aisle.min_x,y:-L.aisle.max_y,width:L.aisle.max_x-L.aisle.min_x,height:L.aisle.max_y-L.aisle.min_y,"fill-opacity":.35},m);
bots=el("g",{},m);for(const n of["pickup","dropoff"])for(const s of L.stations)document.querySelector(`[name=${n}]`).add(new Option(s));
document.querySelector("[name=dropoff]").selectedIndex=2;tick()}
async function tick(){try{const s=await api("/api/status"),z=s.zone;bots.replaceChildren();
for(const[k,r]of Object.entries(s.robots)){const g=el("g",{transform:`translate(${r.x} ${-r.y}) rotate(${-r.yaw*180/Math.PI})`,opacity:r.silent_s>2?.35:1},bots);
el("rect",{x:-.25,y:-.23,width:.5,height:.46,rx:.06,fill:C[k]||"#6a4ce2"},g);el("path",{d:"M.05-.1L.2 0L.05.1Z",fill:"#fff"},g);
el("text",{x:r.x,y:-r.y-.32,"font-size":.3,"text-anchor":"middle",fill:"currentColor"},bots).textContent=k+(r.silent_s>2?" (silent)":"")}
if($("aisle"))$("aisle").setAttribute("fill",z.holder?C[z.holder]||"#6a4ce2":z.blocked?"#dc3c3d":"#0aac23");
$("zone").textContent=z.queue?`Aisle holder: ${z.holder||"none"}. Waiting: ${z.queue.join(", ")||"nobody"}.${z.blocked?" Closed to new entries: "+z.reason+".":""}`:"No aisle on this layout, or no fleet connected.";
for(const e of await api("/api/events?after="+last)){last=e.n;const t=document.createElement("tr");for(const v of[e.t,e.source,e.type,e.robot,e.id,e.detail]){const d=document.createElement("td");d.textContent=v;t.append(d)}$("rows").prepend(t)}
}catch(e){$("zone").textContent="Connection problem: "+e.message}setTimeout(tick,500)}
const say=p=>p.then(r=>$("msg").textContent="Mission "+r.result+".",e=>$("msg").textContent="Not done: "+e.message),F=()=>Object.fromEntries(new FormData($("f")));
$("f").onsubmit=e=>{e.preventDefault();say(api("/api/missions",{method:"POST",headers:{"content-type":"application/json"},body:JSON.stringify(F())}))};
$("c").onclick=()=>say(api("/api/missions/"+encodeURIComponent(F().job_id||"-"),{method:"DELETE"}));init();</script></html>"""


def main():
    import uvicorn
    from ament_index_python.packages import get_package_share_directory
    from rclpy.utilities import remove_ros_args
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", type=int, default=8050)
    p.add_argument("--layout", default="aisle")
    a = p.parse_args(remove_ros_args()[1:])
    share = Path(get_package_share_directory("warehouse_description"))
    layout = yaml.safe_load((share / "config/layouts.yaml").read_text())["layouts"][a.layout]
    uvicorn.run(make_app(RosFleet(), layout), host="127.0.0.1", port=a.port, log_level="warning")


if __name__ == "__main__":
    main()
