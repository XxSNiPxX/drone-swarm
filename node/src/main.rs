//! Single-drone Vertex node. Outputs physics state + wire messages as JSON.

use std::collections::HashMap;
use std::io::{self, BufRead, Write};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use clap::{Parser, Subcommand};
use serde::{Deserialize, Serialize};
use tashi_vertex::{Context, Engine, KeyPublic, KeySecret, Message, Options, Peers, Socket, Transaction};
use fluid_swarm::agent::Agent;
use fluid_swarm::forces::{self, ForceParams};
use fluid_swarm::vec2::Vec2;

const STEPS_PER_EVENT: u32 = 20;
const DT: f32 = 1.0 / 60.0;
const SWARM_W: f32 = 600.0;
const SWARM_H: f32 = 400.0;
const CENTER: Vec2 = Vec2 { x: 300.0, y: 200.0 };
const HEARTBEAT_INTERVAL: Duration = Duration::from_millis(800);
const STALE_THRESHOLD_MS: u64 = 10_000;

#[derive(Debug, Clone, Serialize, Deserialize)]
struct FleetConfig { nodes: Vec<NodeEntry> }
#[derive(Debug, Clone, Serialize, Deserialize)]
struct NodeEntry { bind: String, secret: String, pubkey: String }

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "type")]
enum TxMsg {
    Hello { id: usize, role: String, x: f32, y: f32, ts: u64 },
    Heartbeat { id: usize, role: String, x: f32, y: f32, vx: f32, vy: f32, group: usize, ts: u64 },
    RoleChange { id: usize, new_role: String, ts: u64 },
    Cmd { cmd: String, ts: u64 },
}
impl TxMsg {
    fn name(&self) -> &'static str {
        match self { TxMsg::Hello{..}=>"Hello", TxMsg::Heartbeat{..}=>"Heartbeat", TxMsg::RoleChange{..}=>"RoleChange", TxMsg::Cmd{..}=>"Cmd" }
    }
}

#[derive(Serialize)]
#[serde(tag = "ev")]
enum Out {
    #[serde(rename="pos")]     Pos { id: usize, x: f32, y: f32, vx: f32, vy: f32, group: usize },
    #[serde(rename="log")]     Log { id: usize, msg: String },
    #[serde(rename="peer")]    Peer { id: usize, status: String, role: String, last_seen_ms: u64 },
    #[serde(rename="ready")]   Ready { id: usize, bind: String },
    #[serde(rename="physics")] Physics { id: usize, x: f32, y: f32, vx: f32, vy: f32, fx: f32, fy: f32, speed: f32, step: u64 },
    #[serde(rename="wire")]    Wire { id: usize, dir: String, msg_type: String, payload: String },
}
fn emit(ev: &Out) { if let Ok(j) = serde_json::to_string(ev) { let _ = writeln!(io::stdout(), "{j}"); let _ = io::stdout().flush(); } }

#[derive(Parser)] #[command(name="node")]
struct Cli { #[command(subcommand)] command: CliCmd }
#[derive(Subcommand)]
enum CliCmd {
    GenKey,
    GenConfig { #[arg(short, default_value_t=10)] n: usize, #[arg(short, default_value_t=9000)] p: u16, #[arg(short, default_value="fleet.json")] o: String },
    Run { #[arg(long)] config: String, #[arg(long)] index: usize },
}

#[derive(Debug, Clone)]
struct PeerInfo { id: usize, role: String, status: String, last_seen_ms: u64 }

struct Drone { idx: usize, n: usize, agents: Vec<Agent>, params: ForceParams, targets: Vec<Vec2>,
               has_formation: bool, role: String, peers: HashMap<usize,PeerInfo>, hb_count: u64, last_hb: Instant, step: u64 }

impl Drone {
    fn new(idx: usize, n: usize) -> Self {
        use rand::{Rng, SeedableRng};
        let mut rng = rand::rngs::StdRng::seed_from_u64(0xDEAD_BEEF_CAFE);
        let agents: Vec<Agent> = (0..n).map(|i| Agent::new(i as u32, Vec2::new(rng.gen_range(20.0..SWARM_W-20.0), rng.gen_range(20.0..SWARM_H-20.0)))).collect();
        let mut p = ForceParams::default();
        p.collision_radius=3.0; p.separation_radius=35.0; p.separation_weight=3.0; p.damping=0.93; p.max_speed=80.0; p.formation_weight=0.5;
        Self { idx, n, agents, params: p, targets: vec![CENTER;n], has_formation: false, role: "scout".into(),
               peers: HashMap::new(), hb_count: 0, last_hb: Instant::now(), step: 0 }
    }
    fn step_physics(&mut self) {
        for _ in 0..STEPS_PER_EVENT {
            for a in &mut self.agents { a.force = Vec2::ZERO; }
            forces::compute_forces(&mut self.agents, &self.params);
            if self.has_formation { forces::apply_formation_targets(&mut self.agents, &self.targets, self.params.formation_weight, self.params.max_force); }
            let a = &mut self.agents[self.idx];
            a.integrate(DT, self.params.max_speed, self.params.damping);
            a.pos.x = a.pos.x.clamp(5.0, SWARM_W-5.0);
            a.pos.y = a.pos.y.clamp(5.0, SWARM_H-5.0);
        }
        self.step += 1;
    }
    fn apply_cmd(&mut self, cmd: &str) {
        let p: Vec<&str> = cmd.split_whitespace().collect();
        match p.first().copied().unwrap_or("") {
            "circle" => {
                let r: f32 = p.get(1).and_then(|s| s.parse().ok()).unwrap_or(120.0);
                for a in &mut self.agents { a.group = 0; }
                self.targets = (0..self.n).map(|i| { let ang = 2.0*std::f32::consts::PI*i as f32/self.n as f32; Vec2::new(CENTER.x+r*ang.cos(), CENTER.y+r*ang.sin()) }).collect();
                self.has_formation = true;
            }
            "split" => {
                let g: usize = p.get(1).and_then(|s| s.parse().ok()).unwrap_or(3).max(1).min(self.n);
                let ch = (self.n+g-1)/g;
                for (i,a) in self.agents.iter_mut().enumerate() { a.group = i/ch; }
                self.targets = self.agents.iter().map(|a| { let ang = 2.0*std::f32::consts::PI*a.group as f32/g as f32; Vec2::new(CENTER.x+130.0*ang.cos(), CENTER.y+130.0*ang.sin()) }).collect();
                self.has_formation = true;
            }
            "merge" => { for a in &mut self.agents { a.group = 0; } self.targets = vec![CENTER;self.n]; self.has_formation = true; }
            "flock" => { for a in &mut self.agents { a.group = 0; } self.has_formation = false; }
            "spread" => { let s: f32 = p.get(1).and_then(|s| s.parse().ok()).unwrap_or(2.0); self.params.preferred_distance = 40.0+s*25.0; self.has_formation = false; }
            _ => {}
        }
    }
    fn process_rx(&mut self, bytes: &[u8]) {
        let msg: TxMsg = match serde_json::from_slice(bytes) { Ok(m)=>m, Err(_)=>return };
        if let Ok(pl) = std::str::from_utf8(bytes) { emit(&Out::Wire { id: self.idx, dir: "rx".into(), msg_type: msg.name().into(), payload: pl.into() }); }
        match msg {
            TxMsg::Hello { id, role, x, y, ts } => {
                if id < self.n { self.agents[id].pos = Vec2::new(x,y); }
                self.peers.insert(id, PeerInfo { id, role: role.clone(), status: "ready".into(), last_seen_ms: ts });
                emit(&Out::Log { id: self.idx, msg: format!("[RX] HELLO drone {id} role={role}") });
            }
            TxMsg::Heartbeat { id, role, x, y, vx, vy, group, ts } => {
                if id < self.n && id != self.idx { self.agents[id].pos=Vec2::new(x,y); self.agents[id].vel=Vec2::new(vx,vy); self.agents[id].group=group; }
                let was_stale = self.peers.get(&id).map(|p| p.status=="stale").unwrap_or(false);
                self.peers.insert(id, PeerInfo { id, role, status: "ready".into(), last_seen_ms: ts });
                if was_stale { emit(&Out::Log { id: self.idx, msg: format!("[RECOVERY] drone {id}") }); }
            }
            TxMsg::RoleChange { id, new_role, ts } => {
                if let Some(p) = self.peers.get_mut(&id) { p.role=new_role.clone(); p.last_seen_ms=ts; }
                emit(&Out::Log { id: self.idx, msg: format!("[RX] ROLE drone {id} -> {new_role}") });
            }
            TxMsg::Cmd { cmd, .. } => { self.apply_cmd(&cmd); emit(&Out::Log { id: self.idx, msg: format!("[RX] CMD: {cmd}") }); }
        }
    }
}

fn now_ms() -> u64 { SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_millis() as u64 }
fn send_tx(engine: &Engine, msg: &TxMsg, my_id: usize) -> anyhow::Result<()> {
    let json = serde_json::to_vec(msg)?;
    emit(&Out::Wire { id: my_id, dir: "tx".into(), msg_type: msg.name().into(), payload: String::from_utf8_lossy(&json).into() });
    let mut tx = Transaction::allocate(json.len()); tx.copy_from_slice(&json); engine.send_transaction(tx)?; Ok(())
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let cli = Cli::parse();
    match cli.command {
        CliCmd::GenKey => { let s = KeySecret::generate(); println!("Secret: {s}"); println!("Public: {}", s.public()); }
        CliCmd::GenConfig { n, p, o } => {
            let nodes: Vec<NodeEntry> = (0..n).map(|i| { let s = KeySecret::generate(); NodeEntry { bind: format!("127.0.0.1:{}", p+i as u16), secret: s.to_string(), pubkey: s.public().to_string() } }).collect();
            std::fs::write(&o, serde_json::to_string_pretty(&FleetConfig { nodes })?)?;
            println!("Generated {n} nodes -> {o}");
        }
        CliCmd::Run { config, index } => {
            let cfg: FleetConfig = serde_json::from_str(&std::fs::read_to_string(&config)?)?;
            let n = cfg.nodes.len(); assert!(index < n);
            let my = &cfg.nodes[index]; let key: KeySecret = my.secret.parse()?;
            let my_public = key.public();

            // Register peers — CRITICAL: use key.public() for self, not parsed config string
            let mut peers = Peers::with_capacity(n)?;
            for (i, e) in cfg.nodes.iter().enumerate() {
                if i == index {
                    peers.insert(&e.bind, &my_public, Default::default())?;
                } else {
                    peers.insert(&e.bind, &e.pubkey.parse::<KeyPublic>()?, Default::default())?;
                }
            }

            let mut opts = Options::default(); opts.set_report_gossip_events(true); opts.set_fallen_behind_kick_s(-1);
            let ctx = Context::new()?; let sock = Socket::bind(&ctx, &my.bind).await?;
            emit(&Out::Log { id: index, msg: format!("Engine starting... bind={} peers={n}", my.bind) });
            let engine = Engine::start(&ctx, sock, opts, &key, peers, false)?;
            emit(&Out::Log { id: index, msg: "Engine started, entering consensus loop".into() });
            let mut drone = Drone::new(index, n);
            emit(&Out::Ready { id: index, bind: my.bind.clone() });
            let me = &drone.agents[index];
            send_tx(&engine, &TxMsg::Hello { id: index, role: drone.role.clone(), x: me.pos.x, y: me.pos.y, ts: now_ms() }, index)?;
            emit(&Out::Log { id: index, msg: format!("[TX] HELLO drone {index}") });
            let (stx, mut srx) = tokio::sync::mpsc::channel::<String>(16);
            std::thread::spawn(move || { for line in io::stdin().lock().lines().map_while(Result::ok) { if stx.blocking_send(line).is_err() { break; } } });
            let my_pub_str = key.public().to_string();
            while let Some(msg) = engine.recv_message().await? {
                if let Message::Event(ev) = &msg {
                    for tx_bytes in ev.transactions() { drone.process_rx(tx_bytes); }
                    drone.step_physics();
                }
                let me = &drone.agents[index];
                emit(&Out::Pos { id: index, x: me.pos.x, y: me.pos.y, vx: me.vel.x, vy: me.vel.y, group: me.group });
                emit(&Out::Physics { id: index, x: me.pos.x, y: me.pos.y, vx: me.vel.x, vy: me.vel.y, fx: me.force.x, fy: me.force.y, speed: me.vel.length(), step: drone.step });
                if drone.last_hb.elapsed() >= HEARTBEAT_INTERVAL {
                    drone.hb_count += 1; let me = &drone.agents[index];
                    send_tx(&engine, &TxMsg::Heartbeat { id: index, role: drone.role.clone(), x: me.pos.x, y: me.pos.y, vx: me.vel.x, vy: me.vel.y, group: me.group, ts: now_ms() }, index)?;
                    drone.last_hb = Instant::now();
                    let now = now_ms();
                    for (pid, pi) in drone.peers.iter_mut() { if *pid==index { continue; } if now.saturating_sub(pi.last_seen_ms)>STALE_THRESHOLD_MS && pi.status!="stale" { pi.status="stale".into(); emit(&Out::Log { id: index, msg: format!("[STALE] drone {pid}") }); } }
                    for (pid, pi) in &drone.peers { emit(&Out::Peer { id: *pid, status: pi.status.clone(), role: pi.role.clone(), last_seen_ms: pi.last_seen_ms }); }
                }
                while let Ok(line) = srx.try_recv() {
                    let t = line.trim().to_string();
                    match t.split_whitespace().next().unwrap_or("") {
                        "role" => { if let Some(r) = t.split_whitespace().nth(1) { drone.role=r.into(); send_tx(&engine, &TxMsg::RoleChange { id: index, new_role: r.into(), ts: now_ms() }, index)?; } }
                        "circle"|"split"|"merge"|"flock"|"spread" => { drone.apply_cmd(&t); send_tx(&engine, &TxMsg::Cmd { cmd: t, ts: now_ms() }, index)?; }
                        _ => {}
                    }
                }
            }
        }
    }
    Ok(())
}
