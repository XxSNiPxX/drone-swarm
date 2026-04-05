//! Fleet orchestrator with web dashboard.
//! Two tabs: Swarm (visualization) and Network (consensus data per node).

use std::collections::VecDeque;
use std::convert::Infallible;
use std::process::Stdio;
use std::sync::Arc;
use std::time::Duration;

use axum::extract::{Path, State};
use axum::response::sse::{Event, KeepAlive, Sse};
use axum::response::Html;
use axum::routing::{get, post};
use axum::{Json, Router};
use serde::{Deserialize, Serialize};
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::process::{Child, ChildStdin, Command};
use tokio::sync::{broadcast, Mutex, RwLock};
use tokio_stream::wrappers::BroadcastStream;
use tokio_stream::StreamExt;

// ── Types ──────────────────────────────────────────────────────────────────

#[derive(Clone, Serialize, Default)]
struct DroneInfo {
    id: usize, x: f32, y: f32, group: usize,
    role: String, status: String, alive: bool,
    // physics
    vx: f32, vy: f32, fx: f32, fy: f32, speed: f32, step: u64,
}

#[derive(Clone, Serialize)]
struct WireMsg { id: usize, dir: String, msg_type: String, payload: String, ts: u64 }

#[derive(Deserialize)]
struct CmdReq { cmd: String }

#[derive(Clone, Serialize)]
#[serde(tag = "type")]
enum SseMsg {
    #[serde(rename="state")]   State { drones: Vec<DroneInfo> },
    #[serde(rename="log")]     Log { msg: String },
    #[serde(rename="wire")]    Wire { msg: WireMsg },
}

#[derive(Deserialize)]
#[serde(tag = "ev")]
enum DroneEvent {
    #[serde(rename="pos")]     Pos { id: usize, x: f32, y: f32, group: usize, vx: f32, vy: f32 },
    #[serde(rename="log")]     Log { id: usize, msg: String },
    #[serde(rename="peer")]    Peer { id: usize, status: String, role: String, last_seen_ms: u64 },
    #[serde(rename="ready")]   Ready { id: usize, bind: String },
    #[serde(rename="physics")] Physics { id: usize, x: f32, y: f32, vx: f32, vy: f32, fx: f32, fy: f32, speed: f32, step: u64 },
    #[serde(rename="wire")]    Wire { id: usize, dir: String, msg_type: String, payload: String },
}

// ── Shared state ───────────────────────────────────────────────────────────

struct AppState {
    n: usize,
    drones: RwLock<Vec<DroneInfo>>,
    logs: RwLock<VecDeque<String>>,
    wire_log: RwLock<VecDeque<WireMsg>>,
    sse_tx: broadcast::Sender<String>,
    children: Mutex<Vec<Option<Child>>>,
    stdins: Mutex<Vec<Option<ChildStdin>>>,
    config_path: String,
    node_bin: String,
}
type Shared = Arc<AppState>;

impl AppState {
    async fn add_log(&self, msg: String) {
        { let mut l = self.logs.write().await; if l.len()>=500{l.pop_front();} l.push_back(msg.clone()); }
        let _ = self.sse_tx.send(serde_json::to_string(&SseMsg::Log{msg}).unwrap_or_default());
    }
    async fn add_wire(&self, w: WireMsg) {
        { let mut wl = self.wire_log.write().await; if wl.len()>=1000{wl.pop_front();} wl.push_back(w.clone()); }
        let _ = self.sse_tx.send(serde_json::to_string(&SseMsg::Wire{msg:w}).unwrap_or_default());
    }
    async fn broadcast_state(&self) {
        let d = self.drones.read().await.clone();
        let _ = self.sse_tx.send(serde_json::to_string(&SseMsg::State{drones:d}).unwrap_or_default());
    }
}

// ── Drone process management ───────────────────────────────────────────────

async fn spawn_drone(node_bin:&str, config:&str, index:usize, state:Shared) -> anyhow::Result<()> {
    let mut child = Command::new(node_bin)
        .args(["run","--config",config,"--index",&index.to_string()])
        .stdout(Stdio::piped()).stdin(Stdio::piped()).stderr(Stdio::piped())
        .kill_on_drop(true).spawn()?;
    let stdout = child.stdout.take().unwrap();
    let stderr = child.stderr.take().unwrap();
    let stdin = child.stdin.take().unwrap();
    { let mut c=state.children.lock().await; c[index]=Some(child); }
    { let mut s=state.stdins.lock().await; s[index]=Some(stdin); }
    { let mut d=state.drones.write().await; d[index].alive=true; d[index].status="starting".into(); }

    // Stderr reader — surface Vertex errors in the log
    let st2 = state.clone();
    tokio::spawn(async move {
        let reader = BufReader::new(stderr);
        let mut lines = reader.lines();
        while let Ok(Some(line)) = lines.next_line().await {
            st2.add_log(format!("[{index:>2} ERR] {line}")).await;
        }
    });

    let st = state.clone();
    let now = || std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_millis() as u64;
    tokio::spawn(async move {
        let reader = BufReader::new(stdout);
        let mut lines = reader.lines();
        while let Ok(Some(line)) = lines.next_line().await {
            if let Ok(ev) = serde_json::from_str::<DroneEvent>(&line) {
                match ev {
                    DroneEvent::Pos{id,x,y,group,vx,vy} if id<st.n => {
                        let mut d=st.drones.write().await; d[id].x=x; d[id].y=y; d[id].group=group; d[id].vx=vx; d[id].vy=vy;
                    }
                    DroneEvent::Physics{id,x,y,vx,vy,fx,fy,speed,step} if id<st.n => {
                        let mut d=st.drones.write().await;
                        d[id].x=x; d[id].y=y; d[id].vx=vx; d[id].vy=vy; d[id].fx=fx; d[id].fy=fy; d[id].speed=speed; d[id].step=step;
                        drop(d);
                        // Forward every 10th physics step to network tab
                        if step % 10 == 0 {
                            st.add_wire(WireMsg{
                                id, dir:"local".into(), msg_type:"Physics".into(),
                                payload: format!("pos=({x:.1},{y:.1}) vel=({vx:.2},{vy:.2}) F=({fx:.3},{fy:.3}) spd={speed:.2}"),
                                ts:now()
                            }).await;
                        }
                    }
                    DroneEvent::Log{id,msg} => { st.add_log(format!("[{id:>2}] {msg}")).await; }
                    DroneEvent::Peer{id,status,role,..} if id<st.n => {
                        let mut d=st.drones.write().await; d[id].status=status; d[id].role=role;
                    }
                    DroneEvent::Ready{id,bind} if id<st.n => {
                        { let mut d=st.drones.write().await; d[id].status="ready".into(); }
                        st.add_log(format!("[{id:>2}] READY on {bind}")).await;
                    }
                    DroneEvent::Wire{id,dir,msg_type,payload} => {
                        st.add_wire(WireMsg{id,dir,msg_type,payload,ts:now()}).await;
                    }
                    _ => {}
                }
            }
        }
        let mut d=st.drones.write().await;
        if index<st.n { d[index].alive=false; d[index].status="dead".into(); }
    });
    Ok(())
}

// ── Handlers ───────────────────────────────────────────────────────────────

async fn index_html() -> Html<&'static str> { Html(HTML) }

async fn sse_handler(State(s): State<Shared>) -> Sse<impl tokio_stream::Stream<Item=Result<Event,Infallible>>> {
    let rx = s.sse_tx.subscribe();
    let stream = BroadcastStream::new(rx)
        .filter_map(|r:Result<String,_>| r.ok())
        .map(|m:String| Ok(Event::default().data(m)));
    Sse::new(stream).keep_alive(KeepAlive::default())
}

async fn cmd_handler(State(s):State<Shared>, Json(r):Json<CmdReq>) -> &'static str {
    let mut si=s.stdins.lock().await;
    if let Some(ref mut w)=si[0] { let _=w.write_all(format!("{}\n",r.cmd).as_bytes()).await; let _=w.flush().await; }
    s.add_log(format!("[CMD] {}",r.cmd)).await; "ok"
}

async fn kill_handler(State(s):State<Shared>, Path(id):Path<usize>) -> &'static str {
    if id>=s.n{return "bad id";}
    { let mut c=s.children.lock().await; if let Some(mut ch)=c[id].take(){ let _=ch.kill().await; } }
    { let mut si=s.stdins.lock().await; si[id]=None; }
    { let mut d=s.drones.write().await; d[id].alive=false; d[id].status="dead".into(); }
    s.add_log(format!("[KILLED] drone {id}")).await; s.broadcast_state().await; "ok"
}

async fn restart_handler(State(s):State<Shared>, Path(id):Path<usize>) -> &'static str {
    if id>=s.n{return "bad id";}
    let nb=s.node_bin.clone(); let cp=s.config_path.clone();
    match spawn_drone(&nb,&cp,id,s.clone()).await {
        Ok(_)=>{ s.add_log(format!("[RESTART] drone {id}")).await; "ok" }
        Err(e)=>{ s.add_log(format!("[ERROR] {e}")).await; "error" }
    }
}

async fn get_state(State(s):State<Shared>) -> Json<Vec<DroneInfo>> { Json(s.drones.read().await.clone()) }
async fn get_logs(State(s):State<Shared>) -> Json<Vec<String>> { Json(s.logs.read().await.iter().cloned().collect()) }
async fn get_wire(State(s):State<Shared>) -> Json<Vec<WireMsg>> { Json(s.wire_log.read().await.iter().cloned().collect()) }

// ── Main ───────────────────────────────────────────────────────────────────

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let n = parse_n();
    eprintln!("Building node..."); assert!(Command::new("cargo").args(["build","-p","node"]).status().await?.success());
    let nb = find_bin();
    let cp = "fleet.json";
    eprintln!("Generating {n} drones...");
    assert!(Command::new(&nb).args(["gen-config","-n",&n.to_string(),"-p","9000","-o",cp]).status().await?.success());

    let (tx,_)=broadcast::channel::<String>(512);
    let state = Arc::new(AppState {
        n, drones: RwLock::new((0..n).map(|i|{ let mut d=DroneInfo::default(); d.id=i; d.role="scout".into(); d.status="starting".into(); d }).collect()),
        logs: RwLock::new(VecDeque::new()), wire_log: RwLock::new(VecDeque::new()), sse_tx: tx,
        children: Mutex::new((0..n).map(|_|None).collect()), stdins: Mutex::new((0..n).map(|_|None).collect()),
        config_path: cp.into(), node_bin: nb.clone(),
    });

    eprintln!("Spawning {n} drones (1s delay between each)...");
    for i in 0..n {
        spawn_drone(&nb,cp,i,state.clone()).await?;
        state.add_log(format!("[SPAWN] drone {i} on port {}", 9000+i)).await;
        if i < n-1 { tokio::time::sleep(Duration::from_millis(1000)).await; }
    }
    eprintln!("All {n} drones spawned. Waiting for consensus to establish...");
    state.add_log(format!("All {n} drones spawned — waiting for consensus...")).await;

    let st=state.clone();
    tokio::spawn(async move { let mut t=tokio::time::interval(Duration::from_millis(100)); loop { t.tick().await; st.broadcast_state().await; } });

    let app = Router::new()
        .route("/",get(index_html)).route("/events",get(sse_handler))
        .route("/state",get(get_state)).route("/logs",get(get_logs)).route("/wire",get(get_wire))
        .route("/cmd",post(cmd_handler)).route("/kill/{id}",post(kill_handler)).route("/restart/{id}",post(restart_handler))
        .with_state(state);

    eprintln!("\n  Dashboard: http://localhost:3000\n");
    #[cfg(target_os="linux")] { let _=std::process::Command::new("xdg-open").arg("http://localhost:3000").spawn(); }
    #[cfg(target_os="macos")] { let _=std::process::Command::new("open").arg("http://localhost:3000").spawn(); }

    let l = tokio::net::TcpListener::bind("0.0.0.0:3000").await?;
    axum::serve(l,app).await?; Ok(())
}

fn parse_n()->usize { let a:Vec<String>=std::env::args().collect(); for(i,v)in a.iter().enumerate(){ if v=="-n"{ return a.get(i+1).and_then(|s|s.parse().ok()).unwrap_or(5); }} 5 }
fn find_bin()->String { for p in ["target/debug/node","target/release/node"]{ if std::path::Path::new(p).exists(){return p.into();}} panic!("node binary not found"); }

// ── HTML ───────────────────────────────────────────────────────────────────

const HTML: &str = r##"<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Drone Swarm Fleet</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{background:#0d1117;color:#c9d1d9;font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',sans-serif;font-size:14px}
.hdr{padding:10px 20px;border-bottom:1px solid #21262d;display:flex;align-items:center;gap:14px;background:#161b22}
.hdr h1{font-size:18px;color:#58a6ff;font-weight:600}
.badge{padding:2px 10px;border-radius:12px;font-size:12px;font-weight:500}
.bg{background:#238636;color:#fff}.by{background:#9e6a03;color:#fff}
.tabs{display:flex;gap:0;border-bottom:1px solid #21262d;background:#161b22}
.tab{padding:10px 24px;cursor:pointer;color:#8b949e;border-bottom:2px solid transparent;font-weight:500;transition:all .15s}
.tab:hover{color:#c9d1d9}.tab.active{color:#58a6ff;border-color:#58a6ff}
.page{display:none;height:calc(100vh - 93px)}.page.active{display:grid}
#page-debug.active{display:block!important}
/* Swarm tab */
.swarm-page{grid-template-columns:1fr 340px;grid-template-rows:1fr 200px}
.canvas-wrap{padding:12px}
canvas{width:100%;height:100%;border:1px solid #21262d;border-radius:8px;background:#0d1117}
.sidebar{border-left:1px solid #21262d;display:flex;flex-direction:column;overflow:hidden}
.sidebar-sec{padding:10px 12px;border-bottom:1px solid #21262d}
.sidebar-sec h3{font-size:11px;text-transform:uppercase;color:#8b949e;margin-bottom:6px;letter-spacing:.5px}
.drone-list{flex:1;overflow-y:auto;padding:4px 10px}
.dc{display:flex;align-items:center;gap:6px;padding:4px 6px;border-radius:4px;font-size:12px;cursor:pointer}
.dc:hover{background:#161b22}
.dc.sel{background:#1f2937;border:1px solid #30363d}
.dot{width:8px;height:8px;border-radius:50%;flex-shrink:0}
.da{background:#3fb950}.dd{background:#f85149}.ds{background:#d29922}
.did{color:#8b949e;width:24px;font-size:11px}
.dr{flex:1;color:#c9d1d9}.dst{font-size:10px;padding:1px 5px;border-radius:3px}
.dst-ready{background:#238636;color:#fff}.dst-dead{background:#da3633;color:#fff}
.dst-stale{background:#9e6a03;color:#fff}.dst-starting{background:#388bfd;color:#fff}
.bs{background:transparent;border:1px solid #30363d;color:#c9d1d9;padding:1px 6px;border-radius:3px;cursor:pointer;font-size:10px}
.bs:hover{background:#21262d}
.bk{border-color:#da3633;color:#f85149}.br{border-color:#238636;color:#3fb950}
.cmds{padding:8px 12px;display:flex;gap:6px;flex-wrap:wrap;border-bottom:1px solid #21262d}
.cb{background:#21262d;border:1px solid #30363d;color:#c9d1d9;padding:6px 14px;border-radius:6px;cursor:pointer;font-size:13px;transition:background .15s}
.cb:hover{background:#30363d}
.ci{flex:1;background:#0d1117;border:1px solid #30363d;color:#c9d1d9;padding:6px 10px;border-radius:6px;font-size:13px;min-width:100px}
.ci:focus{outline:none;border-color:#58a6ff}
.logs{border-top:1px solid #21262d;padding:6px 12px;overflow-y:auto;font-family:'SF Mono',Consolas,monospace;font-size:11px;line-height:1.5;background:#010409;grid-column:1/3}
.ll{white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.lh{color:#3fb950}.lc{color:#58a6ff}.ls{color:#f85149}.lr{color:#d29922}.lk{color:#f85149}.lR{color:#a371f7}.ld{color:#8b949e}
/* Network tab */
.net-page{grid-template-columns:1fr 380px;grid-template-rows:1fr}
.wire-panel{padding:8px;overflow-y:auto;font-family:'SF Mono',Consolas,monospace;font-size:11px;line-height:1.6;background:#010409}
.wm{padding:3px 6px;border-radius:3px;margin-bottom:2px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.wm-tx{background:#0d2818;border-left:3px solid #3fb950}.wm-rx{background:#0d1b2a;border-left:3px solid #58a6ff}.wm-local{background:#1a1520;border-left:3px solid #a371f7}
.inspector{border-left:1px solid #21262d;padding:12px;overflow-y:auto}
.inspector h3{font-size:11px;text-transform:uppercase;color:#8b949e;margin-bottom:8px;letter-spacing:.5px}
.irow{display:flex;justify-content:space-between;padding:3px 0;font-size:12px;border-bottom:1px solid #161b22}
.ik{color:#8b949e}.iv{color:#c9d1d9;font-family:'SF Mono',Consolas,monospace}
.iv-pos{color:#58a6ff}.iv-vel{color:#3fb950}.iv-force{color:#d29922}
.sel-drone{background:#0d1117;border:1px solid #30363d;color:#c9d1d9;padding:6px 10px;border-radius:6px;font-size:13px;width:100%;margin-bottom:12px}
.filter-btns{display:flex;gap:4px;margin-bottom:8px;flex-wrap:wrap}
.fb{background:#21262d;border:1px solid #30363d;color:#8b949e;padding:2px 8px;border-radius:4px;cursor:pointer;font-size:10px}
.fb.active{color:#58a6ff;border-color:#58a6ff}
</style></head><body>

<div class="hdr">
  <h1>Drone Swarm Fleet</h1>
  <span class="badge bg" id="ha">0/0</span>
  <span class="badge by" id="hr">0 ready</span>
  <span style="flex:1"></span>
  <span style="color:#8b949e;font-size:12px">Tashi Vertex Consensus</span>
</div>

<div class="tabs">
  <div class="tab active" onclick="showTab('swarm')">Swarm</div>
  <div class="tab" onclick="showTab('network')">Network</div>
  <div class="tab" onclick="showTab('debug')">Debug</div>
</div>

<div id="consensus-banner" style="display:none;padding:8px 20px;background:#9e6a03;color:#fff;font-size:13px;text-align:center">
  ⚠ WAITING FOR CONSENSUS — nodes are connecting... (this may take 10-30s)
</div>

<!-- SWARM TAB -->
<div class="page swarm-page active" id="page-swarm">
  <div class="canvas-wrap"><canvas id="cv"></canvas></div>
  <div class="sidebar">
    <div class="cmds">
      <button class="cb" onclick="sc('circle 120')">Circle</button>
      <button class="cb" onclick="sc('split 3')">Split 3</button>
      <button class="cb" onclick="sc('merge')">Merge</button>
      <button class="cb" onclick="sc('flock')">Flock</button>
      <button class="cb" onclick="sc('spread 2')">Spread</button>
      <input class="ci" id="cc" placeholder="custom..." onkeydown="if(event.key==='Enter')sc(this.value)">
    </div>
    <div class="drone-list" id="dl"></div>
  </div>
  <div class="logs" id="lg"></div>
</div>

<!-- NETWORK TAB -->
<div class="page net-page" id="page-network">
  <div class="wire-panel" id="wp">
    <div class="filter-btns" id="wf"></div>
    <div id="wl"></div>
  </div>
  <div class="inspector">
    <h3>Node inspector</h3>
    <select class="sel-drone" id="sel" onchange="selNode(this.value)"></select>
    <div id="insp"></div>
    <h3 style="margin-top:16px">Peers seen by this node</h3>
    <div id="insp-peers"></div>
  </div>
</div>

<!-- DEBUG TAB -->
<div class="page" id="page-debug" style="padding:16px;overflow-y:auto;height:calc(100vh - 93px)">
  <h3 style="color:#f0883e;margin-bottom:12px;font-size:14px">Debug: per-node connection status</h3>
  <div id="debug-grid" style="display:grid;grid-template-columns:repeat(auto-fill,minmax(280px,1fr));gap:12px"></div>
  <h3 style="color:#f0883e;margin:20px 0 12px;font-size:14px">Warmup checklist</h3>
  <div id="warmup-check" style="font-family:monospace;font-size:13px;line-height:2"></div>
</div>

<script>
const W=600,H=400;
let drones=[], selId=0, wireFilter='all';
const cv=document.getElementById('cv');
const ctx=cv.getContext('2d');
cv.width=W; cv.height=H;
const colors=['#3fb950','#58a6ff','#d29922','#f85149','#a371f7','#f0883e'];

function draw(){
  ctx.fillStyle='#0d1117'; ctx.fillRect(0,0,W,H);
  ctx.strokeStyle='#21262d'; ctx.lineWidth=0.5;
  for(let x=0;x<=W;x+=50){ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,H);ctx.stroke();}
  for(let y=0;y<=H;y+=50){ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(W,y);ctx.stroke();}
  for(const d of drones){
    if(!d.alive)continue;
    const c=colors[d.group%colors.length];
    ctx.shadowColor=c; ctx.shadowBlur=8; ctx.fillStyle=c;
    ctx.beginPath(); ctx.arc(d.x,d.y,5,0,Math.PI*2); ctx.fill();
    ctx.shadowBlur=0;
    if(d.id===selId){ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.beginPath();ctx.arc(d.x,d.y,9,0,Math.PI*2);ctx.stroke();}
    ctx.fillStyle='#8b949e'; ctx.font='9px monospace'; ctx.fillText(d.id,d.x+8,d.y+3);
  }
  requestAnimationFrame(draw);
}
draw();

function renderDL(){
  const el=document.getElementById('dl');
  el.innerHTML=drones.map(d=>{
    const dc=d.alive?(d.status==='stale'?'ds':'da'):'dd';
    const sc=d.status==='ready'?'dst-ready':d.status==='dead'?'dst-dead':d.status==='stale'?'dst-stale':'dst-starting';
    const s=d.id===selId?'sel':'';
    return `<div class="dc ${s}" onclick="pickDrone(${d.id})">
      <span class="dot ${dc}"></span><span class="did">#${d.id}</span>
      <span class="dr">${d.role||'-'}</span><span class="dst ${sc}">${d.status}</span>
      ${d.alive?`<button class="bs bk" onclick="event.stopPropagation();killD(${d.id})">kill</button>`
               :`<button class="bs br" onclick="event.stopPropagation();restartD(${d.id})">restart</button>`}
    </div>`;
  }).join('');
  const alive=drones.filter(d=>d.alive).length, ready=drones.filter(d=>d.status==='ready').length;
  document.getElementById('ha').textContent=`${alive}/${drones.length} alive`;
  document.getElementById('ha').className=`badge ${alive===drones.length?'bg':'by'}`;
  document.getElementById('hr').textContent=`${ready} ready`;
}

function addLog(m){
  const el=document.getElementById('lg');
  let c='ld';
  if(m.includes('HELLO')||m.includes('READY'))c='lh'; else if(m.includes('CMD'))c='lc';
  else if(m.includes('STALE'))c='ls'; else if(m.includes('RECOVERY'))c='lr';
  else if(m.includes('KILLED'))c='lk'; else if(m.includes('RESTART')||m.includes('SPAWN'))c='lR';
  el.innerHTML+=`<div class="ll ${c}">${m}</div>`;
  if(el.children.length>300)el.removeChild(el.firstChild);
  el.scrollTop=el.scrollHeight;
}

// Wire messages
let wireTypes=new Set();
function addWire(w){
  wireTypes.add(w.msg_type);
  renderWireFilters();
  if(wireFilter!=='all' && w.msg_type!==wireFilter)return;
  const el=document.getElementById('wl');
  const cls=w.dir==='tx'?'wm-tx':w.dir==='rx'?'wm-rx':'wm-local';
  const arrow=w.dir==='tx'?'&uarr;':w.dir==='rx'?'&darr;':'&bull;';
  const short=w.payload.length>80?w.payload.substring(0,80)+'...':w.payload;
  el.innerHTML+=`<div class="wm ${cls}"><b>${arrow} [${w.id}]</b> <span style="color:#58a6ff">${w.msg_type}</span> <span style="color:#8b949e">${short}</span></div>`;
  if(el.children.length>500)el.removeChild(el.firstChild);
  el.scrollTop=el.scrollHeight;
}

function renderWireFilters(){
  const el=document.getElementById('wf');
  let h=`<span class="fb ${wireFilter==='all'?'active':''}" onclick="setWF('all')">all</span>`;
  for(const t of wireTypes) h+=`<span class="fb ${wireFilter===t?'active':''}" onclick="setWF('${t}')">${t}</span>`;
  el.innerHTML=h;
}
function setWF(f){wireFilter=f;renderWireFilters();document.getElementById('wl').innerHTML='';}

// Inspector
function renderInspector(){
  const d=drones.find(x=>x.id===selId);
  if(!d){document.getElementById('insp').innerHTML='<i style="color:#8b949e">No data</i>';return;}
  document.getElementById('insp').innerHTML=`
    <div class="irow"><span class="ik">Position</span><span class="iv iv-pos">(${d.x.toFixed(1)}, ${d.y.toFixed(1)})</span></div>
    <div class="irow"><span class="ik">Velocity</span><span class="iv iv-vel">(${d.vx.toFixed(2)}, ${d.vy.toFixed(2)})</span></div>
    <div class="irow"><span class="ik">Speed</span><span class="iv iv-vel">${d.speed.toFixed(2)}</span></div>
    <div class="irow"><span class="ik">Force</span><span class="iv iv-force">(${d.fx.toFixed(3)}, ${d.fy.toFixed(3)})</span></div>
    <div class="irow"><span class="ik">Group</span><span class="iv">${d.group}</span></div>
    <div class="irow"><span class="ik">Role</span><span class="iv">${d.role}</span></div>
    <div class="irow"><span class="ik">Status</span><span class="iv">${d.status}</span></div>
    <div class="irow"><span class="ik">Consensus step</span><span class="iv">${d.step}</span></div>
    <div class="irow"><span class="ik">Alive</span><span class="iv">${d.alive?'yes':'NO'}</span></div>
  `;
  // Peers seen by this node = all OTHER alive drones
  const el=document.getElementById('insp-peers');
  const peers=drones.filter(p=>p.id!==selId);
  if(!peers.length){el.innerHTML='<i style="color:#8b949e">No peers yet</i>';return;}
  el.innerHTML=peers.map(p=>{
    const c=p.status==='ready'?'#3fb950':p.status==='stale'?'#f85149':p.alive?'#d29922':'#8b949e';
    const dist=Math.sqrt(Math.pow(p.x-d.x,2)+Math.pow(p.y-d.y,2)).toFixed(1);
    return `<div style="font-size:12px;padding:3px 0;border-bottom:1px solid #161b22">
      <span style="color:${c}">●</span> <b>Drone ${p.id}</b> ${p.status} ${p.role}
      <span style="color:#8b949e;float:right">dist: ${dist} pos:(${p.x.toFixed(0)},${p.y.toFixed(0)})</span>
    </div>`;
  }).join('');
}

function pickDrone(id){selId=id;renderDL();renderInspector();document.getElementById('sel').value=id;}
function selNode(v){selId=parseInt(v);renderDL();renderInspector();}

function initSel(){
  const el=document.getElementById('sel');
  el.innerHTML=drones.map(d=>`<option value="${d.id}">Drone ${d.id}</option>`).join('');
  el.value=selId;
}

function showTab(t){
  document.querySelectorAll('.tab').forEach((e,i)=>{
    e.classList.toggle('active', ['swarm','network','debug'][i]===t);
  });
  document.querySelectorAll('.page').forEach(e=>e.classList.remove('active'));
  document.getElementById('page-'+t).classList.add('active');
}

function renderDebug(){
  const el=document.getElementById('debug-grid');
  el.innerHTML=drones.map(d=>{
    const bc=d.alive?(d.step>0?'#238636':'#9e6a03'):'#da3633';
    const cs=d.step>0?`<span style="color:#3fb950">ACTIVE (step ${d.step})</span>`:'<span style="color:#f85149">NO CONSENSUS</span>';
    return `<div style="background:#161b22;border:1px solid #21262d;border-left:3px solid ${bc};border-radius:6px;padding:10px;font-size:12px">
      <div style="font-weight:600;margin-bottom:6px">Drone ${d.id} <span style="color:${d.alive?'#3fb950':'#f85149'}">${d.alive?'ALIVE':'DEAD'}</span></div>
      <div style="color:#8b949e">Port: 127.0.0.1:${9000+d.id}</div>
      <div>Consensus: ${cs}</div>
      <div style="color:#8b949e">Pos: (${d.x.toFixed(1)}, ${d.y.toFixed(1)})</div>
      <div style="color:#8b949e">Vel: (${d.vx.toFixed(2)}, ${d.vy.toFixed(2)}) spd=${d.speed.toFixed(2)}</div>
      <div style="color:#8b949e">Force: (${d.fx.toFixed(3)}, ${d.fy.toFixed(3)})</div>
      <div style="color:#8b949e">Role: ${d.role} | Status: ${d.status} | Group: ${d.group}</div>
    </div>`;
  }).join('');

  // Warmup checklist
  const anyConsensus = drones.some(d=>d.step>0);
  const anyReady = drones.some(d=>d.status==='ready');
  const multiReady = drones.filter(d=>d.status==='ready').length>=2;
  const anyDead = drones.some(d=>!d.alive);
  const ck=document.getElementById('warmup-check');
  ck.innerHTML=`
    <div>${anyConsensus?'✅':'❌'} <b>Handshake</b> — HELLO sent (consensus step > 0)</div>
    <div>${anyConsensus?'✅':'❌'} <b>Heartbeats</b> — periodic position broadcasts</div>
    <div>${anyReady?'✅':'❌'} <b>Replicated state</b> — at least 1 drone reports "ready"</div>
    <div>${multiReady?'✅':'❌'} <b>Trigger action</b> — 2+ drones synchronized (type "role carrier")</div>
    <div>${anyDead?'✅':'⬜'} <b>Stale detection</b> — kill a drone to test (press kill button)</div>
    <div>⬜ <b>Recovery</b> — restart a dead drone to test</div>
  `;

  // Consensus banner
  const banner=document.getElementById('consensus-banner');
  if(anyConsensus){banner.style.display='none';}
  else if(drones.some(d=>d.alive)){banner.style.display='block';}
}

// SSE
const es=new EventSource('/events');
es.onmessage=e=>{
  try{const d=JSON.parse(e.data);
    if(d.type==='state'){drones=d.drones;renderDL();renderInspector();renderDebug();if(!document.getElementById('sel').children.length)initSel();}
    else if(d.type==='log'){addLog(d.msg);}
    else if(d.type==='wire'){addWire(d.msg);}
  }catch(x){}
};
es.onerror=()=>{setTimeout(()=>location.reload(),3000)};

fetch('/state').then(r=>r.json()).then(d=>{drones=d;renderDL();initSel();renderInspector();renderDebug();});
fetch('/logs').then(r=>r.json()).then(l=>{for(const m of l)addLog(m)});
fetch('/wire').then(r=>r.json()).then(w=>{for(const m of w)addWire(m)});

function sc(c){if(!c)return;fetch('/cmd',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({cmd:c})});document.getElementById('cc').value='';}
function killD(i){fetch('/kill/'+i,{method:'POST'})}
function restartD(i){fetch('/restart/'+i,{method:'POST'})}
</script></body></html>
"##;
