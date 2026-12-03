#!/usr/bin/env python3
"""Live setpoint tuning: reads the robot's USART lines, serves a live graph
at http://localhost:8765 and sends key presses back to the robot.

    python3 tune_plot.py            (auto-picks /dev/cu.usbserial-*)
    SERIAL_PORT=/dev/cu.xxx python3 tune_plot.py

No extra packages needed. Close `screen` first: only one program can hold
the serial port at a time.
"""
import glob, json, os, re, select, sys, termios, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HTTP_PORT = 8765
BAUD = termios.B115200
PAIR = re.compile(r'(\w+)=\s*(-?[\d.]+)')

lines = []            # (seq, text)
samples = []          # (seq, t, dict)
qtr = []              # latest 8 QTR readings
line = {}             # latest line-follow state
seq = 0
lock = threading.Lock()
fd = None
status = "starting"


def find_port():
    if os.environ.get("SERIAL_PORT"):
        return os.environ["SERIAL_PORT"]
    ports = sorted(glob.glob("/dev/cu.usbserial*") + glob.glob("/dev/cu.wchusbserial*")
                   + glob.glob("/dev/cu.SLAB*") + glob.glob("/dev/cu.usbmodem*"))
    return ports[0] if ports else None


def open_port(path):
    f = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(f)
    a[0] = 0; a[1] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[3] = 0; a[4] = a[5] = BAUD
    termios.tcsetattr(f, termios.TCSANOW, a)
    termios.tcflush(f, termios.TCIFLUSH)
    return f


def reader():
    while True:
        try:
            _reader()
        except Exception as e:
            global fd, status
            status = f"reader restarted after: {e}"
            fd = None
            time.sleep(1)


def _reader():
    global fd, seq, status
    buf = b""
    t0 = time.time()
    while True:
        if fd is None:
            path = find_port()
            try:
                fd = open_port(path) if path else None
                status = f"connected {path}" if fd else "no USB-serial adapter found"
            except Exception as e:
                status = f"cannot open {path}: {e}"
                fd = None
            if fd is None:
                time.sleep(1); continue
        try:
            r, _, _ = select.select([fd], [], [], 0.2)
            if not r:
                continue
            buf += os.read(fd, 4096)
        except (BlockingIOError, InterruptedError):
            continue
        except Exception as e:
            status = f"port lost: {e}"
            try: os.close(fd)
            except OSError: pass
            fd = None; continue
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            text = raw.decode("latin1").strip()
            if not text:
                continue
            with lock:
                seq += 1
                vals = {k.lower(): float(v) for k, v in PAIR.findall(text)}
                if "lf" in vals and "lp" in vals:
                    line.clear(); line.update(vals)
                    continue
                if "q1" in vals and "q8" in vals:
                    qtr[:] = [vals["q%d" % i] for i in range(1, 9)]
                    continue
                if "filt" in vals:
                    samples.append((seq, time.time() - t0, vals))
                    del samples[:-3000]
                else:
                    lines.append((seq, text))
                    del lines[:-300]


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, code, body, ctype="application/json"):
        b = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        if self.path.startswith("/data"):
            since = int(self.path.split("since=")[-1]) if "since=" in self.path else 0
            with lock:
                s = [(n, t, v) for n, t, v in samples if n > since]
                l = [(n, x) for n, x in lines if n > since]
                last = seq
            self.send(200, json.dumps({"seq": last, "status": status, "samples": s, "lines": l, "qtr": qtr, "line": line}))
        else:
            self.send(200, PAGE, "text/html; charset=utf-8")

    def do_POST(self):
        if self.path.startswith("/key"):
            n = int(self.headers.get("Content-Length", 0))
            key = self.rfile.read(n)[:1]
            if fd is not None and key:
                os.write(fd, key)
                with lock:
                    global seq
                    seq += 1
                    lines.append((seq, f"[sent '{key.decode('latin1')}']"))
                self.send(200, '{"ok":true}')
            else:
                self.send(503, '{"ok":false}')
        else:
            self.send(404, "{}")


PAGE = r"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Balance Tuner</title>
<style>
:root{--bg:#f7f7f5;--fg:#1d1d1b;--mute:#6b6b66;--card:#fff;--line:#e3e2dd;
 --filt:#2a6fdb;--sp:#d9480f;--bal:#2b8a3e;--acc:#b5b5ad;--pid:#7048e8}
@media (prefers-color-scheme:dark){:root{--bg:#161615;--fg:#ecebe6;--mute:#9a9992;
 --card:#1f1f1d;--line:#33332f;--filt:#6ea0ff;--sp:#ff8a4c;--bal:#5fcf75;--acc:#55554f;--pid:#a58bff}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);
 font:14px/1.4 -apple-system,system-ui,sans-serif;padding:16px}
h1{font-size:18px;margin:0 0 4px}.st{color:var(--mute);font-size:12px;margin-bottom:12px}
.row{display:flex;gap:12px;flex-wrap:wrap}.card{background:var(--card);border:1px solid var(--line);
 border-radius:10px;padding:12px}
.nums{display:grid;grid-template-columns:repeat(auto-fit,minmax(110px,1fr));gap:8px;margin-bottom:12px}
.n b{display:block;font-size:22px;font-variant-numeric:tabular-nums}.n span{color:var(--mute);font-size:12px}
canvas{width:100%;height:260px;display:block}
.leg{display:flex;gap:14px;font-size:12px;color:var(--mute);margin:6px 0 0;flex-wrap:wrap}
.leg i{display:inline-block;width:12px;height:3px;margin-right:5px;vertical-align:middle}
.keys{display:flex;flex-wrap:wrap;gap:6px;margin:12px 0}
button{font:inherit;padding:8px 12px;border-radius:8px;border:1px solid var(--line);
 background:var(--card);color:var(--fg);cursor:pointer}button:hover{border-color:var(--filt)}
button.main{background:var(--filt);color:#fff;border-color:var(--filt)}
pre{margin:0;max-height:180px;overflow:auto;font:12px/1.4 ui-monospace,Menlo,monospace;white-space:pre-wrap}
.hint{color:var(--mute);font-size:12px}
</style></head><body>
<h1>Balance tuner</h1><div class="st" id="st">connecting…</div>
<div class="nums">
 <div class="card n"><span>filt (angle)</span><b id="v_filt">–</b></div>
 <div class="card n"><span>setpoint</span><b id="v_sp">–</b></div>
 <div class="card n"><span>bal (avg)</span><b id="v_bal">–</b></div>
 <div class="card n"><span>error</span><b id="v_err">–</b></div>
 <div class="card n"><span>PID %</span><b id="v_pid">–</b></div>
 <div class="card n"><span>Kp / Kd</span><b id="v_g">–</b></div>
 <div class="card n"><span>Line follow</span><b id="v_lf">–</b><span id="v_lfd"></span></div>
 <div class="card n"><span>Encoder R (count)</span><b id="v_er">–</b><span id="v_ers"></span></div>
 <div class="card n"><span>Encoder L (count)</span><b id="v_el">–</b><span id="v_els"></span></div>
</div>
<div class="card"><canvas id="c1"></canvas>
<div class="leg"><span><i style="background:var(--filt)"></i>filt</span><span><i style="background:var(--sp)"></i>setpoint</span>
<span><i style="background:var(--bal)"></i>bal</span><span><i style="background:var(--acc)"></i>acc</span></div></div>
<div class="card" style="margin-top:12px"><div style="display:flex;justify-content:space-between"><b>QTR-8A &middot; all 8 sensors</b><span class="hint">below 4010 = WHITE &middot; 4010+ = BLACK</span></div>
<div id="qtiles" style="display:grid;grid-template-columns:repeat(8,1fr);gap:6px;margin-top:8px"></div>
<div id="qbars" style="display:grid;grid-template-columns:repeat(8,1fr);gap:6px;align-items:end;height:160px;margin-top:8px"></div>
<div id="qnums" style="display:grid;grid-template-columns:repeat(8,1fr);gap:6px;text-align:center;font-size:12px;font-variant-numeric:tabular-nums"></div></div>
<div class="card" style="margin-top:12px"><div style="display:flex;justify-content:space-between;gap:8px;flex-wrap:wrap"><b>Steering &middot; where it would turn</b><span class="hint" id="lf_mode">line follow off: preview only, wheels not steered</span></div>
<div style="display:grid;grid-template-columns:1fr auto 1fr;align-items:center;gap:12px;margin-top:10px">
 <div id="lf_left" style="text-align:right;font-size:28px;font-weight:700;opacity:.15">&larr; LEFT</div>
 <div id="lf_pct" style="font-size:22px;font-weight:600;font-variant-numeric:tabular-nums;min-width:70px;text-align:center">–</div>
 <div id="lf_right" style="font-size:28px;font-weight:700;opacity:.15">RIGHT &rarr;</div></div>
<div style="position:relative;height:34px;margin-top:10px;border:1px solid var(--line);border-radius:8px;overflow:hidden">
 <div style="position:absolute;left:50%;top:0;bottom:0;width:1px;background:var(--line)"></div>
 <div id="lf_bar" style="position:absolute;top:6px;bottom:6px;left:50%;width:0;background:var(--pid);border-radius:4px"></div></div>
<div style="display:flex;justify-content:space-between;font-size:11px;color:var(--mute);margin-top:2px"><span>turn left 30%</span><span>0</span><span>turn right 30%</span></div>
<div style="position:relative;height:26px;margin-top:12px;background:linear-gradient(90deg,var(--line) 1px,transparent 1px) 0 0/14.2857% 100%;border:1px solid var(--line);border-radius:8px">
 <div id="lf_dot" style="position:absolute;top:3px;width:18px;height:18px;margin-left:-9px;border-radius:50%;background:#111;border:2px solid #fff;left:50%;box-shadow:0 0 0 1px #111"></div></div>
<div style="display:flex;justify-content:space-between;font-size:11px;color:var(--mute);margin-top:2px"><span>S1 side (pos −1)</span><span>line position</span><span>S8 side (pos +1)</span></div>
<div id="lf_txt" class="hint" style="margin-top:8px"></div></div>
<div class="card" style="margin-top:12px"><canvas id="c2" style="height:140px"></canvas>
<div class="leg"><span><i style="background:var(--pid)"></i>PID output %</span></div></div>
<div class="card" style="margin-top:12px"><canvas id="c3" style="height:160px"></canvas>
<div class="leg"><span><i style="background:var(--filt)"></i>encoder R speed (counts/s)</span><span><i style="background:var(--sp)"></i>encoder L speed (counts/s)</span></div></div>
<div class="keys">
 <button data-k="{">sp −0.5</button><button data-k="[">sp −0.1</button>
 <button data-k="]">sp +0.1</button><button data-k="}">sp +0.5</button>
 <button class="main" data-k="h">h: setpoint = angle now</button>
 <button class="main" data-k="b">b: setpoint = bal</button>
 <button data-k="p">Kp −0.5</button><button data-k="P">Kp +0.5</button>
 <button data-k="d">Kd −0.02</button><button data-k="D">Kd +0.02</button>
 <button data-k="?">? print for config.h</button>
</div>
<div class="keys">
 <button class="main" data-k="f" style="background:#2b8a3e;border-color:#2b8a3e">f: line follow on/off</button>
 <button data-k="n">line push &minus;2%</button><button data-k="N">line push +2%</button>
 <button data-k="v">v: speed mode</button>
 <button data-k="k">pos gain &minus;</button><button data-k="K">pos gain +</button>
 <button data-k="j">speed gain &minus;</button><button data-k="J">speed gain +</button>
 <button class="main" data-k="z">z: home = here</button>
</div>
<div class="keys">
 <button class="main" data-k="w">w forward</button><button class="main" data-k="s">s backward</button>
 <button data-k="a">a left</button><button data-k="r">r right</button>
 <button data-k=" " style="background:var(--sp);color:#fff;border-color:var(--sp)">STOP (space)</button>
</div>
<div class="hint">Keyboard works too while this page has focus: ] [ } { h b P p D d ? and w s a r space</div>
<div class="card" style="margin-top:8px"><pre id="log"></pre></div>
<script>
const N=600;let S=[],since=0;const $=id=>document.getElementById(id);
function css(v){return getComputedStyle(document.documentElement).getPropertyValue(v).trim()}
async function key(k){try{await fetch('/key',{method:'POST',body:k})}catch(e){}}
document.querySelectorAll('button').forEach(b=>b.onclick=()=>key(b.dataset.k));
document.addEventListener('keydown',e=>{if(e.metaKey||e.ctrlKey)return;
 if("[]{}hbPpDd?wsar KkJjzvfnN".includes(e.key)){key(e.key);e.preventDefault()}});
function draw(id,series,fixed){const c=$(id),r=devicePixelRatio||1,w=c.clientWidth,h=c.clientHeight;
 c.width=w*r;c.height=h*r;const g=c.getContext('2d');g.scale(r,r);g.clearRect(0,0,w,h);
 if(!S.length)return;let lo=Infinity,hi=-Infinity;
 series.forEach(s=>S.forEach(p=>{const v=p[s.k];if(v!==undefined){lo=Math.min(lo,v);hi=Math.max(hi,v)}}));
 if(fixed){lo=Math.min(lo,fixed[0]);hi=Math.max(hi,fixed[1])}
 if(hi-lo<2){const m=(hi+lo)/2;lo=m-1;hi=m+1}const pad=(hi-lo)*.08;lo-=pad;hi+=pad;
 const L=44,y=v=>h-18-(v-lo)/(hi-lo)*(h-26),x=i=>L+i/(N-1)*(w-L-6);
 g.font='11px system-ui';g.fillStyle=css('--mute');g.strokeStyle=css('--line');g.lineWidth=1;
 for(let k=0;k<=4;k++){const v=lo+(hi-lo)*k/4,yy=y(v);g.beginPath();g.moveTo(L,yy);g.lineTo(w-6,yy);g.stroke();
  g.fillText(v.toFixed(1),2,yy+4)}
 const off=N-S.length;series.forEach(s=>{g.strokeStyle=css(s.c);g.lineWidth=s.w||1.5;g.beginPath();
  S.forEach((p,i)=>{const v=p[s.k];if(v===undefined)return;i?g.lineTo(x(i+off),y(v)):g.moveTo(x(i+off),y(v))});g.stroke()})}
async function tick(){try{const r=await fetch('/data?since='+since),d=await r.json();
 $('st').textContent=d.status+'  ·  '+(S.length?S.length+' samples':'waiting for data…');
 d.samples.forEach(s=>{const v=s[2];v.t=s[1];if(v.er!==undefined){const k=Math.max(0,S.length-5),q=S[k];if(q&&q.er!==undefined&&v.t>q.t){v.ers=(v.er-q.er)/(v.t-q.t);v.els=(v.el-q.el)/(v.t-q.t);}else{v.ers=0;v.els=0;}}S.push(v)});if(S.length>N)S=S.slice(-N);
 if(d.lines.length){const lg=$('log');d.lines.forEach(l=>lg.textContent+=l[1]+'\n');
  lg.textContent=lg.textContent.split('\n').slice(-200).join('\n');lg.scrollTop=1e9}
 since=d.seq;const p=S[S.length-1],f=(v,n)=>v===undefined?'–':v.toFixed(n);if(p){$('v_filt').textContent=f(p.filt,2);
  $('v_sp').textContent=f(p.sp,2);$('v_bal').textContent=f(p.bal,2);
  $('v_err').textContent=p.sp!==undefined?(p.filt-p.sp).toFixed(2):'–';$('v_pid').textContent=f(p.pid,1);
  $('v_g').textContent=p.kp!==undefined?p.kp.toFixed(2)+' / '+p.kd.toFixed(3):'old firmware';
  if(p.er!==undefined){$('v_er').textContent=Math.round(p.er);$('v_el').textContent=Math.round(p.el);
   const q=S[Math.max(0,S.length-21)];if(q&&q.er!==undefined){const n=Math.min(20,S.length-1)||1;
    $('v_ers').textContent=' '+Math.round((p.er-q.er)*20/n)+' /s';$('v_els').textContent=' '+Math.round((p.el-q.el)*20/n)+' /s';}}}
 const st=$('st');st.style.color=/no USB|cannot open|port lost/.test(d.status)?'#e03131':'';
 if(d.line&&d.line.lf!==undefined){const L=d.line,tn=+L.turn,ps=+L.lp,nb=+L.nb,ok=nb>0&&nb<8;
  $('v_lf').textContent=(L.lf?'ON':'off')+' · pos '+ps.toFixed(2);$('v_lfd').textContent=' black '+nb+' · turn '+tn.toFixed(0)+'%'+(L.lpush!==undefined?' · push '+(+L.lpush).toFixed(0)+'%':'');
  $('lf_mode').textContent=L.lf?'line follow ON: wheels are being steered':(+L.lwait>0?'auto start in '+(L.lwait/1000).toFixed(1)+' s':(+L.lblk?'line follow off (stopped by key: pick it up to re-enable auto start)':'line follow off: auto starts after 3 s with the line in the middle'));
  $('lf_mode').style.color=L.lf?'#2b8a3e':'';
  const lt=tn>0.5,rt=tn<-0.5;$('lf_left').style.opacity=lt?1:.15;$('lf_right').style.opacity=rt?1:.15;
  $('lf_pct').textContent=ok?(Math.abs(tn).toFixed(0)+'%'):'no line';
  const b=$('lf_bar'),wp=Math.min(Math.abs(tn),30)/30*50;b.style.width=wp+'%';b.style.left=(tn>0?50-wp:50)+'%';
  $('lf_dot').style.left=(50+Math.max(-1,Math.min(1,ps))*50)+'%';$('lf_dot').style.opacity=ok?1:.25;
  let t;if(!ok)t=nb>=8?'All 8 sensors see black: robot lifted or lying down, counts as no line.':'No sensor sees black: no line under it.';
  else{const side=ps<-0.05?'S1 side':ps>0.05?'S8 side':'centre';t='Line is on the '+side+' → it would steer '+(lt?'LEFT':rt?'RIGHT':'straight')+'.';
   if(Math.abs(ps)>0.05&&(lt||rt))t+=' To follow the line it must turn TOWARD the side the line is on (S1 is on the robot\'s left, so a line on the S1 side should mean LEFT). If it turns away, flip LINE_TURN_SIGN.';}
  $('lf_txt').textContent=t;}
 if(d.qtr&&d.qtr.length==8){
  const r=d.qtr, PIN=['PB1','PB0','PB13','PD10','PD11','PD12','PD13','PD14'];
  const v=r.slice();
  const qb=$('qbars'),qn=$('qnums'),qt=$('qtiles');
  if(qt.children.length!=8){qt.innerHTML='';qb.innerHTML='';qn.innerHTML='';
   for(let i=0;i<8;i++){qt.innerHTML+='<div style="border:2px solid var(--line);border-radius:10px;padding:10px 2px;text-align:center;font-weight:600;font-size:12px"></div>';
    qb.innerHTML+='<div style="border-radius:4px 4px 0 0;height:0;border:1px solid var(--line)"></div>';qn.innerHTML+='<div></div>'}}
  v.forEach((x,i)=>{const n=i+1,est=false,blk=x>=4010,t=qt.children[i],b=qb.children[i];
   t.style.background=blk?'#111':'#fff';t.style.color=blk?'#fff':'#111';t.style.borderStyle=est?'dashed':'solid';t.style.opacity=est?'0.75':'1';
   t.innerHTML='S'+n+' &middot; '+PIN[i]+'<br><span style="font-size:15px">'+(blk?'BLACK':'WHITE')+'</span>';
   b.style.height=(4+96*x/4095)+'%';b.style.background=blk?'#222':'#e8e6df';b.style.borderStyle=est?'dashed':'solid';b.style.opacity=est?'0.6':'1';
   qn.children[i].innerHTML='S'+n+': '+Math.round(x)+(est?' (est.)':'')})}
 draw('c1',[{k:'acc',c:'--acc',w:1},{k:'bal',c:'--bal'},{k:'sp',c:'--sp',w:2},{k:'filt',c:'--filt',w:2}]);
 draw('c2',[{k:'pid',c:'--pid'}],[-10,10]);draw('c3',[{k:'ers',c:'--filt',w:2},{k:'els',c:'--sp',w:2}],[-50,50]);}catch(e){$('st').textContent='server not reachable'}
 setTimeout(tick,100)}tick();
</script></body></html>"""

if __name__ == "__main__":
    threading.Thread(target=reader, daemon=True).start()
    print(f"Open http://localhost:{HTTP_PORT}")
    ThreadingHTTPServer(("127.0.0.1", HTTP_PORT), H).serve_forever()
