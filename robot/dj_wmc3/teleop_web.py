#!/usr/bin/env python3
# 1124 simple web teleop: http://192.168.6.2:8095  -> /cmd_vel
import threading, time, json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import rclpy
from geometry_msgs.msg import Twist

PAGE = r"""<!doctype html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1,user-scalable=no">
<title>1124 teleop</title><style>
body{font-family:sans-serif;background:#111;color:#eee;text-align:center;margin:0;padding:10px;user-select:none}
.g{display:grid;grid-template-columns:repeat(3,90px);gap:8px;justify-content:center;margin:12px}
button{height:80px;font-size:26px;border:0;border-radius:10px;background:#333;color:#fff;touch-action:none}
button:active,button.on{background:#2a7}#stop{background:#a22}
input{width:200px}#st{font-size:14px;color:#9c9}
</style></head><body>
<h3>1124 수동주행</h3>
<div>속도 <input id=v type=range min=0.1 max=0.5 step=0.05 value=0.2> <b id=vv>0.20</b> m/s</div>
<div>회전 <input id=w type=range min=0.1 max=0.8 step=0.05 value=0.3> <b id=ww>0.30</b> rad/s</div>
<div class=g>
<button data-k="1,0,1">↖</button><button data-k="1,0,0">↑</button><button data-k="1,0,-1">↗</button>
<button data-k="0,1,0">⇐</button><button id=stop data-k="0,0,0">■</button><button data-k="0,-1,0">⇒</button>
<button data-k="0,0,1">⟲</button><button data-k="-1,0,0">↓</button><button data-k="0,0,-1">⟳</button>
</div>
<div id=st>-</div>
<p style="font-size:13px;color:#888">버튼 누르고 있는 동안만 이동 · 키보드: W/S 전후, A/D 좌우(옆), Q/E 회전, Space 정지</p>
<script>
let cur=[0,0,0];const st=document.getElementById('st');
const V=()=>+v.value,W=()=>+w.value;
v.oninput=()=>vv.textContent=V().toFixed(2);w.oninput=()=>ww.textContent=W().toFixed(2);
function send(){fetch('/cmd',{method:'POST',body:JSON.stringify({x:cur[0]*V(),y:cur[1]*V(),z:cur[2]*W()})})
 .then(r=>r.text()).then(t=>st.textContent=t).catch(e=>st.textContent='연결끊김 '+e);}
setInterval(send,100);
function set(k){cur=k;}
document.querySelectorAll('button').forEach(b=>{const k=b.dataset.k.split(',').map(Number);
 b.onpointerdown=e=>{b.setPointerCapture(e.pointerId);set(k);b.classList.add('on')};
 const up=()=>{set([0,0,0]);b.classList.remove('on')};b.onpointerup=up;b.onpointercancel=up;});
const keys={};const km={w:[1,0,0],s:[-1,0,0],a:[0,1,0],d:[0,-1,0],q:[0,0,1],e:[0,0,-1]};
function upd(){let c=[0,0,0];for(const k in keys)if(keys[k]&&km[k])c=c.map((x,i)=>x+km[k][i]);set(c);}
onkeydown=e=>{const k=e.key.toLowerCase();if(k==' '){for(const x in keys)keys[x]=0;set([0,0,0]);return}keys[k]=1;upd()};
onkeyup=e=>{keys[e.key.toLowerCase()]=0;upd()};
onblur=()=>{for(const x in keys)keys[x]=0;set([0,0,0])};
</script></body></html>"""

rclpy.init()
node = rclpy.create_node('web_teleop_1124')
pub = node.create_publisher(Twist, '/cmd_vel', 10)
state = {'x': 0.0, 'y': 0.0, 'z': 0.0, 't': 0.0}
lock = threading.Lock()
LIM = {'x': 0.5, 'y': 0.5, 'z': 0.8}

def loop():
    while rclpy.ok():
        with lock:
            stale = time.time() - state['t'] > 0.3   # 브라우저 끊기면 정지
            x, y, z = (0.0, 0.0, 0.0) if stale else (state['x'], state['y'], state['z'])
        m = Twist(); m.linear.x = x; m.linear.y = y; m.angular.z = z
        pub.publish(m)
        time.sleep(0.05)

class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        b = PAGE.encode(); self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8'); self.end_headers(); self.wfile.write(b)
    def do_POST(self):
        d = json.loads(self.rfile.read(int(self.headers.get('Content-Length', 0))) or b'{}')
        with lock:
            for k in 'xyz':
                state[k] = max(-LIM[k], min(LIM[k], float(d.get(k, 0))))
            state['t'] = time.time()
            s = 'x=%.2f y=%.2f wz=%.2f' % (state['x'], state['y'], state['z'])
        self.send_response(200); self.end_headers(); self.wfile.write(s.encode())

threading.Thread(target=loop, daemon=True).start()
print('teleop: http://192.168.6.2:8095', flush=True)
try:
    ThreadingHTTPServer(('0.0.0.0', 8095), H).serve_forever()
finally:
    pub.publish(Twist())
