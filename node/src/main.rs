//! Single-drone Vertex node. Physics coupled to consensus events.
//!
//! --rigid flag: Khatib P-controller (straight-line, no collision avoidance)
//! default:      Reynolds + Olfati-Saber fluid physics
//!
//! FIXES:
//! - Main loop now uses timeout so consensus stalls don't freeze physics/heartbeats
//! - consensus_peers (# of ready peers) added to Physics event (distinct from spatial neighbors)
//! - Watchdog: logs if no Event received for WATCHDOG_SECS
//! - Better startup diagnostics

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
/// If no consensus Event received for this long, emit a watchdog warning log
const WATCHDOG_SECS: u64 = 3;
/// Timeout on engine.recv_message so we can still heartbeat/watchdog when consensus stalls
const RECV_TIMEOUT: Duration = Duration::from_millis(500);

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
    Rejoin { id: usize, role: String, x: f32, y: f32, ts: u64 },
}
impl TxMsg {
    fn name(&self) -> &'static str {
        match self {
            TxMsg::Hello{..}=>"Hello", TxMsg::Heartbeat{..}=>"Heartbeat",
            TxMsg::RoleChange{..}=>"RoleChange", TxMsg::Cmd{..}=>"Cmd",
            TxMsg::Rejoin{..}=>"Rejoin",
        }
    }
}

#[derive(Serialize)]
#[serde(tag = "ev")]
enum Out {
    #[serde(rename="pos")]     Pos { id: usize, x: f32, y: f32, vx: f32, vy: f32, group: usize },
    #[serde(rename="log")]     Log { id: usize, msg: String },
    #[serde(rename="peer")]    Peer { id: usize, status: String, role: String, last_seen_ms: u64 },
    #[serde(rename="ready")]   Ready { id: usize, bind: String },
    /// neighbors = spatial proximity count; consensus_peers = # of Vertex-consensus ready peers
    #[serde(rename="physics")] Physics {
        id: usize, x: f32, y: f32, vx: f32, vy: f32, fx: f32, fy: f32,
        speed: f32, step: u64, collisions: usize, neighbors: usize,
        /// NEW: number of peers in "ready" state per this node's consensus view
        consensus_peers: usize,
    },
    #[serde(rename="wire")]    Wire { id: usize, dir: String, msg_type: String, payload: String },
}
fn emit(ev: &Out) {
    if let Ok(j) = serde_json::to_string(ev) {
        let _ = writeln!(io::stdout(), "{j}");
        let _ = io::stdout().flush();
    }
}

#[derive(Parser)] #[command(name="node")]
struct Cli { #[command(subcommand)] command: CliCmd }
#[derive(Subcommand)]
enum CliCmd {
    GenKey,
    GenConfig {
        #[arg(short, default_value_t=10)] n: usize,
        #[arg(short, default_value_t=9000)] p: u16,
        #[arg(short, default_value="fleet.json")] o: String,
    },
    Run {
        #[arg(long)] config: String,
        #[arg(long)] index: usize,
        #[arg(long, default_value_t=false)] join: bool,
        #[arg(long, default_value_t=false)] rigid: bool,
    },
}

#[derive(Debug, Clone)]
struct PeerInfo { id: usize, role: String, status: String, last_seen_ms: u64 }

struct Drone {
    idx: usize, n: usize, agents: Vec<Agent>, params: ForceParams, targets: Vec<Vec2>,
    has_formation: bool, role: String, peers: HashMap<usize, PeerInfo>,
    last_hb: Instant, step: u64, rigid: bool, last_cmd: String,
}

impl Drone {
    fn new(idx: usize, n: usize, rigid: bool) -> Self {
        use rand::{Rng, SeedableRng};
        let mut rng = rand::rngs::StdRng::seed_from_u64(0xDEAD_BEEF_CAFE);
        let agents: Vec<Agent> = (0..n).map(|i| {
            Agent::new(i as u32, Vec2::new(
                rng.gen_range(20.0..SWARM_W-20.0),
                rng.gen_range(20.0..SWARM_H-20.0),
            ))
        }).collect();
        let mut p = ForceParams::default();
        p.collision_radius=3.0; p.separation_radius=35.0; p.separation_weight=3.0;
        p.damping=0.93; p.max_speed=80.0; p.formation_weight=0.5;
        Self {
            idx, n, agents, params: p, targets: vec![CENTER; n],
            has_formation: false,
            role: if rigid {"rigid"} else {"scout"}.into(),
            peers: HashMap::new(), last_hb: Instant::now(),
            step: 0, rigid, last_cmd: String::new(),
        }
    }

    /// Count consensus peers (peers with status=="ready")
    fn consensus_peers(&self) -> usize {
        self.peers.values().filter(|p| p.status == "ready").count()
    }

    fn step_physics(&mut self) {
        if self.rigid {
            for _ in 0..STEPS_PER_EVENT {
                let target = if self.has_formation { self.targets[self.idx] } else { CENTER };
                let a = &mut self.agents[self.idx];
                let diff = target - a.pos;
                let dist = diff.length();
                let steer = if dist > 1.0 {
                    diff.normalized() * (1.2 * dist).min(self.params.max_force)
                } else { Vec2::ZERO };
                a.force = steer;
                a.vel = (a.vel + steer * DT) * 0.94;
                a.vel = a.vel.clamp_length(self.params.max_speed);
                a.pos += a.vel * DT;
                a.pos.x = a.pos.x.clamp(5.0, SWARM_W - 5.0);
                a.pos.y = a.pos.y.clamp(5.0, SWARM_H - 5.0);
            }
        } else {
            for _ in 0..STEPS_PER_EVENT {
                for a in &mut self.agents { a.force = Vec2::ZERO; }
                forces::compute_forces(&mut self.agents, &self.params);
                if self.has_formation {
                    forces::apply_formation_targets(
                        &mut self.agents, &self.targets,
                        self.params.formation_weight, self.params.max_force,
                    );
                }
                let a = &mut self.agents[self.idx];
                a.integrate(DT, self.params.max_speed, self.params.damping);
                a.pos.x = a.pos.x.clamp(5.0, SWARM_W - 5.0);
                a.pos.y = a.pos.y.clamp(5.0, SWARM_H - 5.0);
            }
        }
        self.step += 1;
    }

    fn apply_cmd(&mut self, cmd: &str) {
        self.last_cmd = cmd.to_string();
        let p: Vec<&str> = cmd.split_whitespace().collect();
        match p.first().copied().unwrap_or("") {
            "circle" => {
                let r: f32 = p.get(1).and_then(|s| s.parse().ok()).unwrap_or(120.0);
                for a in &mut self.agents { a.group = 0; }
                self.targets = (0..self.n).map(|i| {
                    let ang = 2.0*std::f32::consts::PI*i as f32/self.n as f32;
                    Vec2::new(CENTER.x+r*ang.cos(), CENTER.y+r*ang.sin())
                }).collect();
                self.has_formation = true;
                emit(&Out::Log { id: self.idx, msg: format!("[FORMATION] circle r={r} targets={}", self.n) });
            }
            "split" => {
                let g: usize = p.get(1).and_then(|s| s.parse().ok()).unwrap_or(3).max(1).min(self.n);
                let ch = (self.n+g-1)/g;
                for (i,a) in self.agents.iter_mut().enumerate() { a.group = i/ch; }
                self.targets = self.agents.iter().map(|a| {
                    let ang = 2.0*std::f32::consts::PI*a.group as f32/g as f32;
                    Vec2::new(CENTER.x+130.0*ang.cos(), CENTER.y+130.0*ang.sin())
                }).collect();
                self.has_formation = true;
                emit(&Out::Log { id: self.idx, msg: format!("[FORMATION] split groups={g} my_group={}", self.agents[self.idx].group) });
            }
            "merge" => {
                for a in &mut self.agents { a.group = 0; }
                self.targets = vec![CENTER;self.n];
                self.has_formation = true;
                emit(&Out::Log { id: self.idx, msg: "[FORMATION] merge → center".into() });
            }
            "flock" => {
                for a in &mut self.agents { a.group = 0; }
                self.has_formation = false;
                emit(&Out::Log { id: self.idx, msg: "[FORMATION] flock (free)".into() });
            }
            "spread" => {
                let s: f32 = p.get(1).and_then(|s| s.parse().ok()).unwrap_or(2.0);
                self.params.preferred_distance = 40.0+s*25.0;
                self.has_formation = false;
                emit(&Out::Log { id: self.idx, msg: format!("[FORMATION] spread dist={:.0}", self.params.preferred_distance) });
            }
            _ => {}
        }
    }

    fn process_rx(&mut self, bytes: &[u8], engine: &Engine) {
        let msg: TxMsg = match serde_json::from_slice(bytes) { Ok(m)=>m, Err(_)=>return };
        if let Ok(pl) = std::str::from_utf8(bytes) {
            emit(&Out::Wire { id: self.idx, dir: "rx".into(), msg_type: msg.name().into(), payload: pl.into() });
        }
        match msg {
            TxMsg::Hello { id, role, x, y, ts } => {
                if id < self.n { self.agents[id].pos = Vec2::new(x,y); }
                let is_new = !self.peers.contains_key(&id);
                let was_stale = self.peers.get(&id).map(|p| p.status=="stale").unwrap_or(false);
                self.peers.insert(id, PeerInfo { id, role: role.clone(), status: "ready".into(), last_seen_ms: ts });
                if is_new || was_stale {
                    let me = &self.agents[self.idx];
                    let _ = send_tx(engine, &TxMsg::Hello {
                        id: self.idx, role: self.role.clone(),
                        x: me.pos.x, y: me.pos.y, ts: now_ms(),
                    }, self.idx);
                    if !self.last_cmd.is_empty() {
                        let _ = send_tx(engine, &TxMsg::Cmd { cmd: self.last_cmd.clone(), ts: now_ms() }, self.idx);
                        emit(&Out::Log { id: self.idx, msg: format!("[RESYNC] cmd '{}' → drone {id}", self.last_cmd) });
                    }
                    if was_stale {
                        emit(&Out::Log { id: self.idx, msg: format!("[RECOVERY] drone {id}") });
                    }
                }
                emit(&Out::Log { id: self.idx, msg: format!("[RX] HELLO drone {id} role={role} (now have {} peers)", self.peers.len()) });
            }
            TxMsg::Rejoin { id, role, x, y, ts } => {
                if id < self.n { self.agents[id].pos = Vec2::new(x,y); }
                self.peers.insert(id, PeerInfo { id, role: role.clone(), status: "ready".into(), last_seen_ms: ts });
                let me = &self.agents[self.idx];
                let _ = send_tx(engine, &TxMsg::Hello {
                    id: self.idx, role: self.role.clone(), x: me.pos.x, y: me.pos.y, ts: now_ms(),
                }, self.idx);
                if !self.last_cmd.is_empty() {
                    let _ = send_tx(engine, &TxMsg::Cmd { cmd: self.last_cmd.clone(), ts: now_ms() }, self.idx);
                    emit(&Out::Log { id: self.idx, msg: format!("[RESYNC] cmd '{}' → drone {id}", self.last_cmd) });
                }
                emit(&Out::Log { id: self.idx, msg: format!("[RX] REJOIN drone {id} (now have {} peers)", self.peers.len()) });
            }
            TxMsg::Heartbeat { id, role, x, y, vx, vy, group, ts } => {
                if id < self.n && id != self.idx {
                    self.agents[id].pos = Vec2::new(x,y);
                    self.agents[id].vel = Vec2::new(vx,vy);
                    self.agents[id].group = group;
                }
                let was_stale = self.peers.get(&id).map(|p| p.status=="stale").unwrap_or(false);
                self.peers.insert(id, PeerInfo { id, role, status: "ready".into(), last_seen_ms: ts });
                if was_stale {
                    let me = &self.agents[self.idx];
                    let _ = send_tx(engine, &TxMsg::Hello {
                        id: self.idx, role: self.role.clone(), x: me.pos.x, y: me.pos.y, ts: now_ms(),
                    }, self.idx);
                    if !self.last_cmd.is_empty() {
                        let _ = send_tx(engine, &TxMsg::Cmd { cmd: self.last_cmd.clone(), ts: now_ms() }, self.idx);
                    }
                    emit(&Out::Log { id: self.idx, msg: format!("[RECOVERY] drone {id}") });
                }
            }
            TxMsg::RoleChange { id, new_role, ts } => {
                if let Some(p) = self.peers.get_mut(&id) { p.role=new_role.clone(); p.last_seen_ms=ts; }
                emit(&Out::Log { id: self.idx, msg: format!("[RX] ROLE drone {id} -> {new_role}") });
            }
            TxMsg::Cmd { cmd, .. } => {
                self.apply_cmd(&cmd);
                emit(&Out::Log { id: self.idx, msg: format!("[RX] CMD: {cmd}") });
            }
        }
    }
}

fn now_ms() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_millis() as u64
}

fn send_tx(engine: &Engine, msg: &TxMsg, my_id: usize) -> anyhow::Result<()> {
    let json = serde_json::to_vec(msg)?;
    emit(&Out::Wire {
        id: my_id, dir: "tx".into(), msg_type: msg.name().into(),
        payload: String::from_utf8_lossy(&json).into(),
    });
    let mut tx = Transaction::allocate(json.len());
    tx.copy_from_slice(&json);
    engine.send_transaction(tx)?;
    Ok(())
}

/// Emit current physics snapshot (called both from Event path and from watchdog timeout path)
fn emit_physics(drone: &Drone, index: usize) {
    let me = &drone.agents[index];
    let collisions = forces::count_collisions(&drone.agents, drone.params.collision_radius) as usize;
    let neighbors = drone.agents.iter()
        .filter(|a| a.id != me.id && me.pos.distance(a.pos) < drone.params.separation_radius)
        .count();
    let consensus_peers = drone.consensus_peers();
    emit(&Out::Pos { id: index, x: me.pos.x, y: me.pos.y, vx: me.vel.x, vy: me.vel.y, group: me.group });
    emit(&Out::Physics {
        id: index, x: me.pos.x, y: me.pos.y,
        vx: me.vel.x, vy: me.vel.y, fx: me.force.x, fy: me.force.y,
        speed: me.vel.length(), step: drone.step,
        collisions, neighbors, consensus_peers,
    });
}

fn emit_heartbeat_and_peers(drone: &mut Drone, engine: &Engine, index: usize) {
    let me = &drone.agents[index];
    let _ = send_tx(engine, &TxMsg::Heartbeat {
        id: index, role: drone.role.clone(),
        x: me.pos.x, y: me.pos.y, vx: me.vel.x, vy: me.vel.y,
        group: me.group, ts: now_ms(),
    }, index);
    drone.last_hb = Instant::now();

    let now = now_ms();
    let mut ready_count = 0usize;
    let mut stale_count = 0usize;
    for (pid, pi) in drone.peers.iter_mut() {
        if *pid == index { continue; }
        if now.saturating_sub(pi.last_seen_ms) > STALE_THRESHOLD_MS && pi.status != "stale" {
            pi.status = "stale".into();
            emit(&Out::Log {
                id: index,
                msg: format!("[STALE] drone {pid} — no heartbeat for {:.1}s",
                    (now - pi.last_seen_ms) as f32 / 1000.0),
            });
        }
        if pi.status == "ready" { ready_count += 1; } else { stale_count += 1; }
    }
    emit(&Out::Wire {
        id: index, dir: "local".into(), msg_type: "PeerSummary".into(),
        payload: format!("consensus_peers={ready_count} stale={stale_count} step={} spd={:.1}",
            drone.step, drone.agents[index].vel.length()),
    });
    for (pid, pi) in &drone.peers {
        emit(&Out::Peer { id: *pid, status: pi.status.clone(), role: pi.role.clone(), last_seen_ms: pi.last_seen_ms });
    }
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let cli = Cli::parse();
    match cli.command {
        CliCmd::GenKey => {
            let s = KeySecret::generate();
            println!("Secret: {s}");
            println!("Public: {}", s.public());
        }
        CliCmd::GenConfig { n, p, o } => {
            let nodes: Vec<NodeEntry> = (0..n).map(|i| {
                let s = KeySecret::generate();
                NodeEntry { bind: format!("127.0.0.1:{}", p+i as u16), secret: s.to_string(), pubkey: s.public().to_string() }
            }).collect();
            std::fs::write(&o, serde_json::to_string_pretty(&FleetConfig { nodes })?)?;
            println!("Generated {n} nodes -> {o}");
        }
        CliCmd::Run { config, index, join, rigid } => {
            let cfg: FleetConfig = serde_json::from_str(&std::fs::read_to_string(&config)?)?;
            let n = cfg.nodes.len();
            assert!(index < n, "index {index} out of range for config with {n} nodes");

            let my = &cfg.nodes[index];
            let key: KeySecret = my.secret.parse()?;
            let my_public = key.public();

            let mut peers = Peers::with_capacity(n)?;
            for (i, e) in cfg.nodes.iter().enumerate() {
                if i == index {
                    peers.insert(&e.bind, &my_public, Default::default())?;
                } else {
                    peers.insert(&e.bind, &e.pubkey.parse::<KeyPublic>()?, Default::default())?;
                }
            }

            let mut opts = Options::default();
            opts.set_report_gossip_events(true);
            opts.set_fallen_behind_kick_s(60);

            let ctx = Context::new()?;
            let sock = Socket::bind(&ctx, &my.bind).await?;
            emit(&Out::Log { id: index, msg: format!("bind={} peers={n} join={join} rigid={rigid}", my.bind) });
            let engine = Engine::start(&ctx, sock, opts, &key, peers, join)?;
            emit(&Out::Log { id: index, msg: format!("Engine started (join={join})") });

            let mut drone = Drone::new(index, n, rigid);
            let mode = if rigid { "RIGID (Khatib P-controller)" } else { "FLUID (Reynolds + Olfati-Saber)" };
            emit(&Out::Log { id: index, msg: format!("MODE: {mode}") });
            emit(&Out::Ready { id: index, bind: my.bind.clone() });

            // Announce — Rejoin if joining existing group
            let me = &drone.agents[index];
            let announce = if join {
                TxMsg::Rejoin { id: index, role: drone.role.clone(), x: me.pos.x, y: me.pos.y, ts: now_ms() }
            } else {
                TxMsg::Hello { id: index, role: drone.role.clone(), x: me.pos.x, y: me.pos.y, ts: now_ms() }
            };
            emit(&Out::Log { id: index, msg: format!("[TX] {} drone {index} (attempting {} times)", announce.name(), 5) });
            for i in 0..5usize {
                let _ = send_tx(&engine, &announce, index);
                emit(&Out::Log { id: index, msg: format!("[ANNOUNCE] attempt {}/{} — {}", i+1, 5, announce.name()) });
                tokio::time::sleep(Duration::from_millis(500)).await;
            }

            let (stx, mut srx) = tokio::sync::mpsc::channel::<String>(16);
            std::thread::spawn(move || {
                for line in io::stdin().lock().lines().map_while(Result::ok) {
                    if stx.blocking_send(line).is_err() { break; }
                }
            });

            // ═══ Main consensus loop ═══
            // IMPORTANT: We use timeout on recv_message so the loop never stalls completely.
            // Without this, if the consensus engine stops delivering Event messages (e.g. V0
            // falls behind), the entire node freezes: no physics, no heartbeats, no watchdog.
            let mut last_event = Instant::now();
            let mut watchdog_warned = false;

            loop {
                let msg_opt = tokio::time::timeout(RECV_TIMEOUT, engine.recv_message()).await;

                match msg_opt {
                    Ok(Ok(Some(msg))) => {
                        if let Message::Event(ev) = &msg {
                            last_event = Instant::now();
                            watchdog_warned = false;
                            for tx_bytes in ev.transactions() { drone.process_rx(tx_bytes, &engine); }
                            drone.step_physics();
                            emit_physics(&drone, index);
                        }
                        // other message types (gossip etc): still update heartbeat timer below
                    }
                    Ok(Ok(None)) => {
                        emit(&Out::Log { id: index, msg: "[ENGINE] recv_message returned None — engine closed".into() });
                        break;
                    }
                    Ok(Err(e)) => {
                        emit(&Out::Log { id: index, msg: format!("[ENGINE ERR] recv_message: {e}") });
                        break;
                    }
                    Err(_timeout) => {
                        // Timeout: no message — check watchdog, still do heartbeat below
                        let stalled_secs = last_event.elapsed().as_secs();
                        if stalled_secs >= WATCHDOG_SECS && !watchdog_warned {
                            watchdog_warned = true;
                            let cp = drone.consensus_peers();
                            emit(&Out::Log {
                                id: index,
                                msg: format!(
                                    "[WATCHDOG] No consensus Event for {stalled_secs}s! \
                                     step={} consensus_peers={cp}/{} join={join}. \
                                     Peer IDs in map: {:?}",
                                    drone.step, n - 1,
                                    drone.peers.keys().collect::<Vec<_>>(),
                                ),
                            });
                            // Re-announce to try to rejoin
                            let me = &drone.agents[index];
                            let reannounce = TxMsg::Hello {
                                id: index, role: drone.role.clone(),
                                x: me.pos.x, y: me.pos.y, ts: now_ms(),
                            };
                            let _ = send_tx(&engine, &reannounce, index);
                            emit(&Out::Log { id: index, msg: "[WATCHDOG] Re-sent Hello to trigger peer discovery".into() });
                        }
                        // Emit a physics snapshot even when stalled so UI doesn't go dark
                        emit_physics(&drone, index);
                    }
                }

                // Heartbeat — runs regardless of whether we got an Event or timed out
                if drone.last_hb.elapsed() >= HEARTBEAT_INTERVAL {
                    emit_heartbeat_and_peers(&mut drone, &engine, index);
                }

                // Stdin commands
                while let Ok(line) = srx.try_recv() {
                    let t = line.trim().to_string();
                    match t.split_whitespace().next().unwrap_or("") {
                        "role" => {
                            if let Some(r) = t.split_whitespace().nth(1) {
                                drone.role = r.into();
                                let _ = send_tx(&engine, &TxMsg::RoleChange {
                                    id: index, new_role: r.into(), ts: now_ms(),
                                }, index);
                            }
                        }
                        "circle"|"split"|"merge"|"flock"|"spread" => {
                            drone.apply_cmd(&t);
                            let _ = send_tx(&engine, &TxMsg::Cmd { cmd: t, ts: now_ms() }, index);
                        }
                        _ => {}
                    }
                }
            }
        }
    }
    Ok(())
}
