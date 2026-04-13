//! Native fleet orchestrator — egui window, no browser.
//!
//! Spawns 10 real node processes: 5 fluid (Reynolds+Olfati-Saber) + 5 rigid (Khatib P-controller).
//! Each group has its own Vertex consensus. GPU-rendered comparison dashboard.
//!
//! CHANGES vs original:
//! - consensus_peers field on Drone (distinct from spatial neighbors)
//! - Consensus tab shows consensus_peers with green/yellow/red coloring
//! - Auto-stale/auto-dead detection when nodes stop sending events
//! - raw_log_buf: String for copy-pastable log textarea in Logs tab
//! - Watchdog warning banner in Debug tab when peers < expected
//!
//! Cargo.toml deps:
//! ```toml
//! [dependencies]
//! eframe = "0.31"
//! egui = "0.31"
//! egui_plot = "0.31"
//! serde = { version = "1", features = ["derive"] }
//! serde_json = "1"
//! tokio = { version = "1", features = ["full"] }
//! anyhow = "1"
//! ```

use std::collections::VecDeque;
use std::process::Stdio;
use std::sync::{mpsc, Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use eframe::egui::{self, Color32, FontId, Pos2, RichText, Stroke, StrokeKind, Vec2};
use egui_plot::{Line, Plot, PlotPoints};
use serde::Deserialize;
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::process::{Child, ChildStdin, Command};

// ════════════════════════════════════════════════════════════════════════════
//  TYPES
// ════════════════════════════════════════════════════════════════════════════

#[derive(Clone)]
struct Drone {
    id: usize,
    x: f32,
    y: f32,
    tx: f32,
    ty: f32,
    group: usize,
    role: String,
    status: String,
    alive: bool,
    vx: f32,
    vy: f32,
    fx: f32,
    fy: f32,
    speed: f32,
    step: u64,
    collisions: usize,
    neighbors: usize,
    /// Number of consensus-ready peers as reported by the node itself
    consensus_peers: usize,
    is_vertex: bool,
    last_update: Instant,
    trail: VecDeque<(f32, f32)>,
}

impl Default for Drone {
    fn default() -> Self {
        Self {
            id: 0, x: 0.0, y: 0.0, tx: 0.0, ty: 0.0, group: 0,
            role: String::new(), status: String::new(), alive: false,
            vx: 0.0, vy: 0.0, fx: 0.0, fy: 0.0, speed: 0.0, step: 0,
            collisions: 0, neighbors: 0, consensus_peers: 0,
            is_vertex: false,
            last_update: Instant::now(),
            trail: VecDeque::with_capacity(80),
        }
    }
}

#[derive(Clone)]
struct WireMsg {
    id: usize,
    dir: String,
    msg_type: String,
    payload: String,
    ts: u64,
}

#[derive(Clone)]
struct LogEntry {
    ts: Instant,
    text: String,
    severity: Severity,
}

#[derive(Clone, Copy, PartialEq)]
enum Severity {
    Info,
    Ready,
    Cmd,
    Stale,
    Recovery,
    Kill,
    Restart,
    Err,
}

enum UiEvent {
    Pos { id: usize, x: f32, y: f32, group: usize, vx: f32, vy: f32 },
    Physics { id: usize, x: f32, y: f32, vx: f32, vy: f32, fx: f32, fy: f32, speed: f32, step: u64, collisions: usize, neighbors: usize, consensus_peers: usize },
    Peer { id: usize, status: String, role: String },
    Ready { id: usize, bind: String },
    Wire { id: usize, dir: String, msg_type: String, payload: String },
    Log { text: String, severity: Severity },
    Died { id: usize },
}

enum AsyncCmd {
    SendCmd(String),
    Kill(usize),
    Restart(usize),
}

#[derive(Deserialize)]
#[serde(tag = "ev")]
enum DroneEvent {
    #[serde(rename = "pos")]
    Pos { id: usize, x: f32, y: f32, group: usize, vx: f32, vy: f32 },
    #[serde(rename = "log")]
    Log { id: usize, msg: String },
    #[serde(rename = "peer")]
    Peer { id: usize, status: String, role: String, #[allow(dead_code)] last_seen_ms: u64 },
    #[serde(rename = "ready")]
    Ready { id: usize, bind: String },
    #[serde(rename = "physics")]
    Physics {
        id: usize, x: f32, y: f32, vx: f32, vy: f32, fx: f32, fy: f32,
        speed: f32, step: u64, collisions: usize, neighbors: usize,
        /// Default=0 so old node builds without this field still parse
        #[serde(default)] consensus_peers: usize,
    },
    #[serde(rename = "wire")]
    Wire { id: usize, dir: String, msg_type: String, payload: String },
}

// ════════════════════════════════════════════════════════════════════════════
//  PALETTE
// ════════════════════════════════════════════════════════════════════════════

const BG:       Color32 = Color32::from_rgb(10, 12, 18);
const BG1:      Color32 = Color32::from_rgb(16, 20, 28);
const BG2:      Color32 = Color32::from_rgb(22, 27, 38);
const BORDER:   Color32 = Color32::from_rgb(34, 42, 58);
const TEXT1:    Color32 = Color32::from_rgb(140, 155, 175);
const TEXT2:    Color32 = Color32::from_rgb(80, 95, 115);
const ACCENT:   Color32 = Color32::from_rgb(56, 189, 248);
const GREEN:    Color32 = Color32::from_rgb(52, 211, 153);
const YELLOW:   Color32 = Color32::from_rgb(251, 191, 36);
const RED:      Color32 = Color32::from_rgb(248, 113, 113);
const PURPLE:   Color32 = Color32::from_rgb(167, 139, 250);
const ORANGE:   Color32 = Color32::from_rgb(251, 146, 60);

const GROUP_PAL: [Color32; 8] = [GREEN, ACCENT, YELLOW, RED, PURPLE, ORANGE,
    Color32::from_rgb(34, 211, 238), Color32::from_rgb(74, 222, 128)];

const VERTEX_COL: Color32 = ACCENT;
const NAIVE_COL:  Color32 = ORANGE;

// ════════════════════════════════════════════════════════════════════════════
//  APP STATE
// ════════════════════════════════════════════════════════════════════════════

const N_VERTEX: usize = 5;
const N_NAIVE: usize = 5;
const N_TOTAL: usize = N_VERTEX + N_NAIVE;

const HISTORY_LEN: usize = 200;
const MAX_LOGS: usize = 600;
const MAX_WIRE: usize = 800;
/// Mark stale after this many ms without a Physics event
const AUTO_STALE_MS: u128 = 5_000;
/// Mark dead after this many ms (was stale for too long)
const AUTO_DEAD_MS: u128 = 30_000;

#[derive(Clone, Copy, PartialEq)]
enum Tab { Overview, Consensus, Physics, Wire, Logs, Debug }

struct App {
    tab: Tab,
    drones: Vec<Drone>,
    logs: VecDeque<LogEntry>,
    /// Plain-text log mirror for the copy-paste textarea
    raw_log_buf: String,
    wire: VecDeque<WireMsg>,
    speed_h: Vec<VecDeque<f32>>,
    coll_h: Vec<VecDeque<f32>>,
    neigh_h: Vec<VecDeque<f32>>,
    fleet_coll_h: VecDeque<f32>,
    fleet_neigh_h: VecDeque<f32>,
    vertex_speed_h: VecDeque<f32>,
    naive_speed_h: VecDeque<f32>,
    vertex_coll_h: VecDeque<f32>,
    naive_coll_h: VecDeque<f32>,
    selected: usize,
    cmd_buf: String,
    wire_filter: String,
    log_filter: String,
    log_auto_scroll: bool,
    ui_rx: mpsc::Receiver<UiEvent>,
    async_tx: mpsc::Sender<AsyncCmd>,
    current_cmd: String,
    vertex_total_collisions: u64,
    rigid_total_collisions: u64,
    vertex_total_coll_h: VecDeque<f32>,
    rigid_total_coll_h: VecDeque<f32>,
    start: Instant,
}

impl App {
    fn new(ui_rx: mpsc::Receiver<UiEvent>, async_tx: mpsc::Sender<AsyncCmd>) -> Self {
        let mut drones = Vec::with_capacity(N_TOTAL);
        for i in 0..N_TOTAL {
            let mut d = Drone::default();
            d.id = i;
            d.role = "scout".into();
            d.status = "starting".into();
            d.is_vertex = i < N_VERTEX;
            d.x = 100.0 + (i as f32 % 5.0) * 80.0;
            d.y = 100.0 + (i as f32 / 5.0).floor() * 80.0;
            d.tx = d.x; d.ty = d.y;
            drones.push(d);
        }
        let mk_hist = || (0..N_TOTAL).map(|_| VecDeque::with_capacity(HISTORY_LEN)).collect();
        Self {
            tab: Tab::Overview,
            drones,
            logs: VecDeque::new(),
            raw_log_buf: String::new(),
            wire: VecDeque::new(),
            speed_h: mk_hist(),
            coll_h: mk_hist(),
            neigh_h: mk_hist(),
            fleet_coll_h: VecDeque::new(),
            fleet_neigh_h: VecDeque::new(),
            vertex_speed_h: VecDeque::new(),
            naive_speed_h: VecDeque::new(),
            vertex_coll_h: VecDeque::new(),
            naive_coll_h: VecDeque::new(),
            selected: 0,
            cmd_buf: String::new(),
            wire_filter: String::new(),
            log_filter: String::new(),
            log_auto_scroll: true,
            ui_rx,
            async_tx,
            current_cmd: "Flock".into(),
            vertex_total_collisions: 0,
            rigid_total_collisions: 0,
            vertex_total_coll_h: VecDeque::new(),
            rigid_total_coll_h: VecDeque::new(),
            start: Instant::now(),
        }
    }

    fn push_hist(buf: &mut VecDeque<f32>, val: f32) {
        buf.push_back(val);
        if buf.len() > HISTORY_LEN { buf.pop_front(); }
    }

    fn drain_events(&mut self) {
        while let Ok(ev) = self.ui_rx.try_recv() {
            match ev {
                UiEvent::Pos { id, x, y, group, vx, vy } if id < N_TOTAL => {
                    let d = &mut self.drones[id];
                    d.alive = true;
                    d.last_update = Instant::now();
                    d.group = group; d.vx = vx; d.vy = vy;
                    if d.is_vertex { d.tx = x; d.ty = y; }
                    else { d.x = x; d.y = y; d.tx = x; d.ty = y; }
                }
                UiEvent::Physics { id, x, y, vx, vy, fx, fy, speed, step, collisions, neighbors, consensus_peers }
                    if id < N_TOTAL =>
                {
                    let d = &mut self.drones[id];
                    d.alive = true;
                    d.last_update = Instant::now();
                    d.vx = vx; d.vy = vy;
                    d.fx = fx; d.fy = fy; d.speed = speed; d.step = step;
                    d.collisions = collisions; d.neighbors = neighbors;
                    d.consensus_peers = consensus_peers;
                    if d.is_vertex { d.tx = x; d.ty = y; }
                    else { d.x = x; d.y = y; d.tx = x; d.ty = y; }
                    Self::push_hist(&mut self.speed_h[id], speed);
                    Self::push_hist(&mut self.coll_h[id], collisions as f32);
                    Self::push_hist(&mut self.neigh_h[id], neighbors as f32);
                }
                UiEvent::Peer { id, status, role } if id < N_TOTAL => {
                    self.drones[id].alive = true;
                    self.drones[id].status = status;
                    self.drones[id].role = role;
                }
                UiEvent::Ready { id, bind } if id < N_TOTAL => {
                    self.drones[id].alive = true;
                    self.drones[id].status = "ready".into();
                    self.add_log(format!("[{id:>2}] READY on {bind}"), Severity::Ready);
                }
                UiEvent::Wire { id, dir, msg_type, payload } => {
                    let ts = SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_millis() as u64;
                    self.wire.push_back(WireMsg { id, dir, msg_type, payload, ts });
                    if self.wire.len() > MAX_WIRE { self.wire.pop_front(); }
                }
                UiEvent::Log { text, severity } => {
                    if text.contains("[CMD]") {
                        if let Some(cmd_part) = text.split("[CMD] ").nth(1) {
                            self.current_cmd = cmd_part.split(" →").next().unwrap_or(cmd_part).to_string();
                        }
                    }
                    self.add_log(text, severity);
                }
                UiEvent::Died { id } if id < N_TOTAL => {
                    self.drones[id].alive = false;
                    self.drones[id].status = "dead".into();
                }
                _ => {}
            }
        }

        // Auto-stale / auto-dead: if we stop hearing from a node, update its status
        for d in &mut self.drones {
            if d.alive {
                let age_ms = d.last_update.elapsed().as_millis();
                if age_ms > AUTO_DEAD_MS {
                    d.alive = false;
                    d.status = "dead".into();
                } else if age_ms > AUTO_STALE_MS && d.status == "ready" {
                    d.status = "stale".into();
                }
            }
        }

        // Lerp / trail
        for d in &mut self.drones {
            if d.is_vertex && d.alive { d.x = d.tx; d.y = d.ty; }
            if d.alive && d.speed > 0.1 {
                d.trail.push_back((d.x, d.y));
                if d.trail.len() > 80 { d.trail.pop_front(); }
            }
        }

        // Aggregate histories
        let (v_spd, v_coll) = self.drones[..N_VERTEX].iter()
            .filter(|d| d.alive)
            .fold((0.0f32, 0.0f32), |(s, c), d| (s + d.speed, c + d.collisions as f32));
        let (n_spd, n_coll) = self.drones[N_VERTEX..].iter()
            .filter(|d| d.alive)
            .fold((0.0f32, 0.0f32), |(s, c), d| (s + d.speed, c + d.collisions as f32));

        Self::push_hist(&mut self.vertex_speed_h, v_spd);
        Self::push_hist(&mut self.naive_speed_h, n_spd);
        Self::push_hist(&mut self.vertex_coll_h, v_coll);
        Self::push_hist(&mut self.naive_coll_h, n_coll);

        self.vertex_total_collisions += v_coll as u64;
        self.rigid_total_collisions += n_coll as u64;
        Self::push_hist(&mut self.vertex_total_coll_h, self.vertex_total_collisions as f32);
        Self::push_hist(&mut self.rigid_total_coll_h, self.rigid_total_collisions as f32);

        let total_c = v_coll + n_coll;
        let total_n: f32 = self.drones.iter().filter(|d| d.alive).map(|d| d.neighbors as f32).sum();
        Self::push_hist(&mut self.fleet_coll_h, total_c);
        Self::push_hist(&mut self.fleet_neigh_h, total_n);
    }

    fn add_log(&mut self, text: String, severity: Severity) {
        // Mirror to raw_log_buf for copy-paste
        use std::fmt::Write as _;
        let elapsed = self.start.elapsed();
        let _ = writeln!(
            self.raw_log_buf,
            "{:>4}.{:01}  {}",
            elapsed.as_secs(),
            elapsed.subsec_millis() / 100,
            &text,
        );
        // Bound raw_log_buf to last ~200 lines (trim from front)
        let line_count = self.raw_log_buf.lines().count();
        if line_count > 250 {
            // Find the offset of line 50 and drop everything before it
            let mut chars = self.raw_log_buf.char_indices();
            let mut newlines = 0usize;
            let mut trim_pos = 0;
            for (pos, ch) in chars.by_ref() {
                if ch == '\n' {
                    newlines += 1;
                    if newlines == line_count - 200 {
                        trim_pos = pos + 1;
                        break;
                    }
                }
            }
            if trim_pos > 0 {
                self.raw_log_buf = self.raw_log_buf[trim_pos..].to_string();
            }
        }

        self.logs.push_back(LogEntry { ts: Instant::now(), text, severity });
        if self.logs.len() > MAX_LOGS { self.logs.pop_front(); }
    }

    #[allow(dead_code)]
    fn elapsed_str(&self, ts: Instant) -> String {
        let d = ts.duration_since(self.start);
        format!("{:>4}.{:01}s", d.as_secs(), d.subsec_millis() / 100)
    }
}

// ════════════════════════════════════════════════════════════════════════════
//  RENDERING
// ════════════════════════════════════════════════════════════════════════════

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.drain_events();
        ctx.request_repaint_after(Duration::from_millis(16));

        let mut vis = egui::Visuals::dark();
        vis.panel_fill = BG;
        vis.window_fill = BG1;
        vis.widgets.noninteractive.bg_fill = BG1;
        vis.extreme_bg_color = BG;
        ctx.set_visuals(vis);

        egui::TopBottomPanel::top("header").exact_height(38.0).show(ctx, |ui| {
            ui.horizontal_centered(|ui| {
                ui.spacing_mut().item_spacing.x = 10.0;
                ui.colored_label(ACCENT, RichText::new("▲ DRONE SWARM").strong().size(14.0));
                ui.separator();

                let alive_v = self.drones[..N_VERTEX].iter().filter(|d| d.alive).count();
                let alive_n = self.drones[N_VERTEX..].iter().filter(|d| d.alive).count();
                // Consensus health: how many have full peer set
                let full_consensus = self.drones[..N_VERTEX].iter()
                    .filter(|d| d.alive && d.consensus_peers >= N_VERTEX - 1).count();

                badge(ui, &format!("VTX {alive_v}/{N_VERTEX}"), if alive_v == N_VERTEX { GREEN } else { YELLOW });
                badge(ui, &format!("RIG {alive_n}/{N_NAIVE}"), if alive_n == N_NAIVE { ORANGE } else { YELLOW });
                badge(ui, &format!("consensus {full_consensus}/{N_VERTEX}"),
                    if full_consensus == N_VERTEX { GREEN } else if full_consensus > 0 { YELLOW } else { RED });
                badge(ui, &format!("cmd: {}", &self.current_cmd), PURPLE);

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.colored_label(TEXT2, RichText::new("TASHI VERTEX").size(9.0).family(egui::FontFamily::Monospace));
                });
            });
        });

        egui::TopBottomPanel::top("tabs").exact_height(32.0).show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 2.0;
                for (t, label) in [
                    (Tab::Overview, "Overview"), (Tab::Consensus, "Consensus"),
                    (Tab::Physics, "Analysis"),   (Tab::Wire, "Wire"),
                    (Tab::Logs, "Logs"),          (Tab::Debug, "Debug"),
                ] {
                    let active = self.tab == t;
                    let col = if active { ACCENT } else { TEXT2 };
                    let btn = ui.add(egui::Button::new(RichText::new(label).color(col).size(11.0))
                        .fill(if active { BG2 } else { Color32::TRANSPARENT })
                        .stroke(if active { Stroke::new(1.0, ACCENT.linear_multiply(0.3)) } else { Stroke::NONE })
                        .corner_radius(4.0));
                    if btn.clicked() { self.tab = t; }
                }

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.add(egui::Button::new(RichText::new("▶").color(ACCENT).size(12.0))
                        .fill(BG2).corner_radius(3.0)).clicked() && !self.cmd_buf.is_empty()
                    {
                        let _ = self.async_tx.send(AsyncCmd::SendCmd(self.cmd_buf.clone()));
                        self.cmd_buf.clear();
                    }
                    let re = ui.add(egui::TextEdit::singleline(&mut self.cmd_buf)
                        .desired_width(140.0)
                        .font(FontId::monospace(11.0))
                        .hint_text("cmd…"));
                    if re.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) && !self.cmd_buf.is_empty() {
                        let _ = self.async_tx.send(AsyncCmd::SendCmd(self.cmd_buf.clone()));
                        self.cmd_buf.clear();
                    }
                    for (label, cmd) in [("Spread", "spread 2"), ("Flock", "flock"),
                                          ("Merge", "merge"), ("Split 3", "split 3"), ("Circle", "circle 120")]
                    {
                        if ui.add(egui::Button::new(RichText::new(label).size(10.0).color(TEXT1))
                            .fill(BG2).corner_radius(3.0).stroke(Stroke::new(0.5, BORDER))).clicked()
                        {
                            let _ = self.async_tx.send(AsyncCmd::SendCmd(cmd.into()));
                        }
                    }
                });
            });
        });

        egui::CentralPanel::default().show(ctx, |ui| {
            match self.tab {
                Tab::Overview  => self.draw_overview(ui),
                Tab::Consensus => self.draw_consensus(ui),
                Tab::Physics   => self.draw_physics(ui),
                Tab::Wire      => self.draw_wire(ui),
                Tab::Logs      => self.draw_logs(ui),
                Tab::Debug     => self.draw_debug(ui),
            }
        });
    }
}

impl App {

    fn draw_overview(&mut self, ui: &mut egui::Ui) {
        let avail = ui.available_size();
        ui.horizontal(|ui| {
            let cw = (avail.x - 16.0) / 2.0;
            let ch = (avail.y - 200.0).max(180.0);
            ui.vertical(|ui| {
                ui.colored_label(VERTEX_COL, RichText::new("VERTEX CONSENSUS").size(10.0).strong().family(egui::FontFamily::Monospace));
                self.draw_canvas(ui, cw, ch, 0..N_VERTEX, VERTEX_COL);
            });
            ui.add_space(8.0);
            ui.vertical(|ui| {
                ui.colored_label(NAIVE_COL, RichText::new("RIGID BASELINE").size(10.0).strong().family(egui::FontFamily::Monospace));
                self.draw_canvas(ui, cw, ch, N_VERTEX..N_TOTAL, NAIVE_COL);
            });
        });
        ui.add_space(4.0);
        ui.separator();
        egui::ScrollArea::vertical().auto_shrink(false).show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                for d in &self.drones {
                    let status_col = status_color(&d.status);
                    let tag = if d.is_vertex { "V" } else { "N" };
                    let frame = egui::Frame::default()
                        .fill(BG1)
                        .stroke(Stroke::new(if d.id == self.selected { 1.5 } else { 0.5 },
                            if d.id == self.selected { ACCENT } else { BORDER }))
                        .inner_margin(egui::Margin::same(6))
                        .corner_radius(5.0);
                    frame.show(ui, |ui| {
                        ui.set_min_width(110.0);
                        ui.horizontal(|ui| {
                            dot(ui, if d.alive { status_col } else { TEXT2 }, 6.0);
                            ui.colored_label(TEXT1, RichText::new(format!("{tag}{}", d.id)).family(egui::FontFamily::Monospace).size(11.0).strong());
                            ui.colored_label(status_col, RichText::new(&d.status).family(egui::FontFamily::Monospace).size(9.0));
                        });
                        ui.horizontal(|ui| {
                            ui.colored_label(TEXT2, RichText::new(format!("spd:{:.1} col:{}", d.speed, d.collisions)).family(egui::FontFamily::Monospace).size(9.0));
                        });
                        ui.horizontal(|ui| {
                            if d.alive {
                                if ui.small_button(RichText::new("kill").color(RED).size(9.0)).clicked() {
                                    let _ = self.async_tx.send(AsyncCmd::Kill(d.id));
                                }
                            } else {
                                if ui.small_button(RichText::new("restart").color(GREEN).size(9.0)).clicked() {
                                    let _ = self.async_tx.send(AsyncCmd::Restart(d.id));
                                }
                            }
                            if ui.small_button(RichText::new("select").color(ACCENT).size(9.0)).clicked() {
                                self.selected = d.id;
                            }
                        });
                    });
                }
            });
        });
    }

    fn draw_canvas(&self, ui: &mut egui::Ui, w: f32, h: f32, range: std::ops::Range<usize>, tint: Color32) {
        let (resp, painter) = ui.allocate_painter(Vec2::new(w, h), egui::Sense::click());
        let rect = resp.rect;
        painter.rect_filled(rect, 6.0, Color32::from_rgb(7, 9, 13));
        painter.rect_stroke(rect, 6.0, Stroke::new(1.0, BORDER), StrokeKind::Outside);
        let step = 25.0;
        let origin = rect.min;
        let mut gx = 0.0;
        while gx < w {
            let mut gy = 0.0;
            while gy < h {
                painter.circle_filled(Pos2::new(origin.x + gx, origin.y + gy), 0.5, Color32::from_rgba_premultiplied(40, 50, 70, 60));
                gy += step;
            }
            gx += step;
        }
        let sx = w / 600.0; let sy = h / 400.0;
        for i in range.clone() {
            let d = &self.drones[i];
            if !d.alive || d.trail.len() < 2 { continue; }
            let col = GROUP_PAL[d.group % GROUP_PAL.len()];
            let n = d.trail.len();
            for j in 1..n {
                let alpha = (j as f32 / n as f32) * 0.4;
                let (x0, y0) = d.trail[j - 1]; let (x1, y1) = d.trail[j];
                let p0 = Pos2::new(origin.x + x0 * sx, origin.y + y0 * sy);
                let p1 = Pos2::new(origin.x + x1 * sx, origin.y + y1 * sy);
                painter.line_segment([p0, p1], Stroke::new(1.2, col.linear_multiply(alpha)));
            }
        }
        for i in range {
            let d = &self.drones[i];
            if !d.alive { continue; }
            let px = origin.x + d.x * sx; let py = origin.y + d.y * sy;
            let pos = Pos2::new(px, py);
            let col = GROUP_PAL[d.group % GROUP_PAL.len()];
            if d.vx.abs() + d.vy.abs() > 0.05 {
                let tail = Pos2::new(px - d.vx * 8.0 * sx, py - d.vy * 8.0 * sy);
                painter.line_segment([tail, pos], Stroke::new(1.5, col.linear_multiply(0.2)));
            }
            if d.id == self.selected { painter.circle_stroke(pos, 10.0, Stroke::new(1.0, tint.linear_multiply(0.5))); }
            painter.circle_filled(pos, 8.0, col.linear_multiply(0.08));
            painter.circle_filled(pos, 4.0, col);
            painter.text(Pos2::new(px + 7.0, py - 3.0), egui::Align2::LEFT_CENTER, d.id.to_string(), FontId::monospace(8.0), TEXT2);
        }
    }

    fn draw_consensus(&mut self, ui: &mut egui::Ui) {
        ui.columns(2, |cols| {
            // LEFT: Vertex consensus
            cols[0].vertical(|ui| {
                section_hdr(ui, "VERTEX CONSENSUS NODES", VERTEX_COL);
                egui::Frame::default().fill(BG1).inner_margin(egui::Margin::same(6)).corner_radius(4.0)
                    .stroke(Stroke::new(0.5, BORDER)).show(ui, |ui|
                {
                    egui::Grid::new("vtx_grid").striped(true).min_col_width(40.0).show(ui, |ui| {
                        // Peers column now shows consensus peers (reported by node), not spatial neighbors
                        for label in ["ID", "Step", "Status", "Role", "C-Peers", "HB"] {
                            ui.colored_label(TEXT2, RichText::new(label).size(9.0).strong());
                        }
                        ui.end_row();

                        for d in &self.drones[..N_VERTEX] {
                            let age = d.last_update.elapsed();
                            let age_col = if age.as_millis() < 500 { GREEN }
                                         else if age.as_millis() < 2000 { YELLOW }
                                         else { RED };
                            let step_col = if d.step > 0 { GREEN } else { RED };
                            // consensus_peers: how many other nodes this node can see
                            let cp = d.consensus_peers;
                            let n_expected = N_VERTEX - 1;
                            let cp_col = if cp >= n_expected { GREEN } else if cp > 0 { YELLOW } else { RED };

                            ui.colored_label(TEXT1, RichText::new(format!("V{}", d.id)).family(egui::FontFamily::Monospace).size(11.0).strong());
                            ui.colored_label(step_col, RichText::new(format!("{}", d.step)).family(egui::FontFamily::Monospace).size(11.0));
                            ui.colored_label(status_color(&d.status), RichText::new(&d.status).family(egui::FontFamily::Monospace).size(10.0));
                            ui.colored_label(TEXT1, RichText::new(&d.role).size(10.0));
                            ui.colored_label(cp_col, RichText::new(format!("{cp}/{n_expected}")).family(egui::FontFamily::Monospace).size(10.0).strong());
                            ui.colored_label(age_col, RichText::new(format!("{:.1}s", age.as_secs_f32())).family(egui::FontFamily::Monospace).size(10.0));
                            ui.end_row();
                        }
                    });
                });

                ui.add_space(6.0);

                let v_steps: Vec<u64> = self.drones[..N_VERTEX].iter().map(|d| d.step).collect();
                let min_step = v_steps.iter().copied().min().unwrap_or(0);
                let max_step = v_steps.iter().copied().max().unwrap_or(0);
                let all_ready = self.drones[..N_VERTEX].iter().all(|d| d.status == "ready");
                let step_drift = max_step.saturating_sub(min_step);
                let full_peers = self.drones[..N_VERTEX].iter().filter(|d| d.alive && d.consensus_peers >= N_VERTEX - 1).count();

                egui::Frame::default().fill(BG2).inner_margin(egui::Margin::same(6)).corner_radius(4.0).show(ui, |ui| {
                    section_hdr(ui, "Consensus Health", if all_ready && step_drift < 5 && full_peers == N_VERTEX { GREEN } else { YELLOW });
                    ui.horizontal(|ui| {
                        ui.colored_label(TEXT2, "Synchronized:");
                        ui.colored_label(if all_ready { GREEN } else { RED },
                            RichText::new(if all_ready { "YES" } else { "NO" }).family(egui::FontFamily::Monospace).strong());
                    });
                    ui.horizontal(|ui| {
                        ui.colored_label(TEXT2, "Step range:");
                        ui.colored_label(if step_drift < 5 { GREEN } else { YELLOW },
                            RichText::new(format!("{min_step}–{max_step} (drift: {step_drift})")).family(egui::FontFamily::Monospace));
                    });
                    ui.horizontal(|ui| {
                        ui.colored_label(TEXT2, "Full peer set:");
                        ui.colored_label(if full_peers == N_VERTEX { GREEN } else { RED },
                            RichText::new(format!("{full_peers}/{N_VERTEX}")).family(egui::FontFamily::Monospace).strong());
                    });
                    ui.horizontal(|ui| {
                        ui.colored_label(TEXT2, "Alive:");
                        let alive = self.drones[..N_VERTEX].iter().filter(|d| d.alive).count();
                        ui.colored_label(if alive == N_VERTEX { GREEN } else { RED },
                            RichText::new(format!("{alive}/{N_VERTEX}")).family(egui::FontFamily::Monospace).strong());
                    });
                });
            });

            // RIGHT: Rigid baseline
            cols[1].vertical(|ui| {
                section_hdr(ui, "RIGID BASELINE NODES", NAIVE_COL);
                egui::Frame::default().fill(BG1).inner_margin(egui::Margin::same(6)).corner_radius(4.0)
                    .stroke(Stroke::new(0.5, BORDER)).show(ui, |ui|
                {
                    egui::Grid::new("nav_grid").striped(true).min_col_width(40.0).show(ui, |ui| {
                        for label in ["ID", "Step", "Status", "Speed", "Col", "HB"] {
                            ui.colored_label(TEXT2, RichText::new(label).size(9.0).strong());
                        }
                        ui.end_row();
                        for d in &self.drones[N_VERTEX..] {
                            let age = d.last_update.elapsed();
                            let age_col = if age.as_millis() < 500 { GREEN } else if age.as_millis() < 2000 { YELLOW } else { RED };
                            ui.colored_label(TEXT1, RichText::new(format!("N{}", d.id - N_VERTEX)).family(egui::FontFamily::Monospace).size(11.0).strong());
                            ui.colored_label(TEXT1, RichText::new(format!("{}", d.step)).family(egui::FontFamily::Monospace).size(11.0));
                            ui.colored_label(status_color(&d.status), RichText::new(&d.status).family(egui::FontFamily::Monospace).size(10.0));
                            ui.colored_label(GREEN, RichText::new(format!("{:.1}", d.speed)).family(egui::FontFamily::Monospace).size(10.0));
                            ui.colored_label(if d.collisions > 0 { RED } else { TEXT2 }, RichText::new(format!("{}", d.collisions)).family(egui::FontFamily::Monospace).size(10.0));
                            ui.colored_label(age_col, RichText::new(format!("{:.1}s", age.as_secs_f32())).family(egui::FontFamily::Monospace).size(10.0));
                            ui.end_row();
                        }
                    });
                });
                ui.add_space(6.0);
                egui::Frame::default().fill(BG2).inner_margin(egui::Margin::same(6)).corner_radius(4.0).show(ui, |ui| {
                    section_hdr(ui, "Rigid Health", NAIVE_COL);
                    let alive_n = self.drones[N_VERTEX..].iter().filter(|d| d.alive).count();
                    let total_col: usize = self.drones[N_VERTEX..].iter().map(|d| d.collisions).sum();
                    let avg_spd: f32 = {
                        let a: Vec<f32> = self.drones[N_VERTEX..].iter().filter(|d| d.alive).map(|d| d.speed).collect();
                        if a.is_empty() { 0.0 } else { a.iter().sum::<f32>() / a.len() as f32 }
                    };
                    ui.horizontal(|ui| { ui.colored_label(TEXT2, "Alive:"); ui.colored_label(if alive_n == N_NAIVE { GREEN } else { RED }, RichText::new(format!("{alive_n}/{N_NAIVE}")).family(egui::FontFamily::Monospace).strong()); });
                    ui.horizontal(|ui| { ui.colored_label(TEXT2, "Avg speed:"); ui.colored_label(GREEN, RichText::new(format!("{avg_spd:.2}")).family(egui::FontFamily::Monospace)); });
                    ui.horizontal(|ui| { ui.colored_label(TEXT2, "Total collisions:"); ui.colored_label(if total_col > 0 { RED } else { GREEN }, RichText::new(format!("{total_col}")).family(egui::FontFamily::Monospace)); });
                });
            });
        });

        ui.add_space(4.0);
        ui.separator();
        section_hdr(ui, "Consensus & Event Log", GREEN);
        egui::ScrollArea::vertical().auto_shrink(false).stick_to_bottom(true).show(ui, |ui| {
            for entry in &self.logs {
                if entry.text.contains("READY") || entry.text.contains("consensus")
                    || entry.text.contains("HELLO") || entry.text.contains("PEER")
                    || entry.text.contains("STALE") || entry.text.contains("RECOVERY")
                    || entry.text.contains("[CMD]") || entry.text.contains("SPAWN")
                    || entry.text.contains("RESTART") || entry.text.contains("KILLED")
                    || entry.text.contains("rejoin") || entry.text.contains("heartbeat")
                    || entry.text.contains("WATCHDOG") || entry.text.contains("ENGINE")
                    || entry.text.contains("ANNOUNCE") || entry.text.contains("peers=")
                    || entry.text.contains("consensus_peers")
                {
                    log_line(ui, entry, self.start);
                }
            }
        });
    }

    fn draw_physics(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical().auto_shrink(false).show(ui, |ui| {
            egui::Frame::default().fill(Color32::from_rgb(8, 16, 28)).inner_margin(egui::Margin::same(12)).corner_radius(8.0)
                .stroke(Stroke::new(1.0, ACCENT.linear_multiply(0.3))).show(ui, |ui|
            {
                ui.colored_label(ACCENT, RichText::new(format!("FLUID vs RIGID — cmd: {}", self.current_cmd)).size(13.0).strong().family(egui::FontFamily::Monospace));
                ui.add_space(4.0);
                ui.columns(2, |cols| {
                    cols[0].vertical(|ui| {
                        ui.colored_label(VERTEX_COL, RichText::new("▲ FLUID (Vertex Consensus)").size(10.0).strong());
                        for line in ["Reynolds separation/alignment/cohesion", "Olfati-Saber smooth collective potential", "Velocity damping → energy minimization", "Distributed consensus → shared state"] {
                            ui.colored_label(TEXT1, RichText::new(format!("  • {line}")).size(9.0));
                        }
                    });
                    cols[1].vertical(|ui| {
                        ui.colored_label(NAIVE_COL, RichText::new("■ RIGID (Khatib P-controller)").size(10.0).strong());
                        for line in ["Proportional control → straight-line paths", "No collision avoidance whatsoever", "No damping → overshoot + oscillation", "Same consensus, dumb physics"] {
                            ui.colored_label(TEXT1, RichText::new(format!("  • {line}")).size(9.0));
                        }
                    });
                });
            });
            ui.add_space(8.0);
            let v_col_now: usize = self.drones[..N_VERTEX].iter().map(|d| d.collisions).sum();
            let v_spd_avg = { let s: Vec<f32> = self.drones[..N_VERTEX].iter().filter(|d| d.alive).map(|d| d.speed).collect(); if s.is_empty() { 0.0 } else { s.iter().sum::<f32>() / s.len() as f32 } };
            let r_col_now: usize = self.drones[N_VERTEX..].iter().map(|d| d.collisions).sum();
            let r_spd_avg = { let s: Vec<f32> = self.drones[N_VERTEX..].iter().filter(|d| d.alive).map(|d| d.speed).collect(); if s.is_empty() { 0.0 } else { s.iter().sum::<f32>() / s.len() as f32 } };
            ui.columns(3, |cols| {
                cols[0].vertical(|ui| {
                    section_hdr(ui, "COLLISIONS (now)", RED);
                    ui.horizontal(|ui| {
                        ui.colored_label(VERTEX_COL, RichText::new(format!("{v_col_now}")).family(egui::FontFamily::Monospace).size(22.0).strong());
                        ui.colored_label(TEXT2, RichText::new("vs").size(10.0));
                        ui.colored_label(NAIVE_COL, RichText::new(format!("{r_col_now}")).family(egui::FontFamily::Monospace).size(22.0).strong());
                    });
                    let winner = if v_col_now <= r_col_now { "FLUID" } else { "RIGID" };
                    let wcol = if v_col_now <= r_col_now { GREEN } else { RED };
                    ui.colored_label(wcol, RichText::new(format!("{winner} wins")).family(egui::FontFamily::Monospace).size(9.0).strong());
                });
                cols[1].vertical(|ui| {
                    section_hdr(ui, "CUMULATIVE COLLISIONS", RED);
                    ui.horizontal(|ui| {
                        ui.colored_label(VERTEX_COL, RichText::new(format!("{}", self.vertex_total_collisions)).family(egui::FontFamily::Monospace).size(18.0).strong());
                        ui.colored_label(TEXT2, RichText::new("vs").size(10.0));
                        ui.colored_label(NAIVE_COL, RichText::new(format!("{}", self.rigid_total_collisions)).family(egui::FontFamily::Monospace).size(18.0).strong());
                    });
                });
                cols[2].vertical(|ui| {
                    section_hdr(ui, "AVG SPEED", GREEN);
                    ui.horizontal(|ui| {
                        ui.colored_label(VERTEX_COL, RichText::new(format!("{v_spd_avg:.1}")).family(egui::FontFamily::Monospace).size(18.0).strong());
                        ui.colored_label(TEXT2, RichText::new("vs").size(10.0));
                        ui.colored_label(NAIVE_COL, RichText::new(format!("{r_spd_avg:.1}")).family(egui::FontFamily::Monospace).size(18.0).strong());
                    });
                });
            });
            ui.add_space(8.0); ui.separator();
            ui.columns(2, |cols| {
                cols[0].vertical(|ui| {
                    section_hdr(ui, "FLUID — speed", VERTEX_COL); sparkline(ui, &self.vertex_speed_h, VERTEX_COL, 60.0);
                    section_hdr(ui, "FLUID — collisions", RED); sparkline(ui, &self.vertex_coll_h, RED, 50.0);
                    section_hdr(ui, "FLUID — cumulative collisions", RED); sparkline(ui, &self.vertex_total_coll_h, RED, 50.0);
                });
                cols[1].vertical(|ui| {
                    section_hdr(ui, "RIGID — speed", NAIVE_COL); sparkline(ui, &self.naive_speed_h, NAIVE_COL, 60.0);
                    section_hdr(ui, "RIGID — collisions", ORANGE); sparkline(ui, &self.naive_coll_h, ORANGE, 50.0);
                    section_hdr(ui, "RIGID — cumulative collisions", ORANGE); sparkline(ui, &self.rigid_total_coll_h, ORANGE, 50.0);
                });
            });
            ui.add_space(6.0);
            ui.columns(2, |cols| {
                cols[0].vertical(|ui| {
                    section_hdr(ui, "Per-drone (fluid)", TEXT1);
                    for i in 0..N_VERTEX { let d = &self.drones[i]; ui.horizontal(|ui| {
                        ui.colored_label(VERTEX_COL, RichText::new(format!("V{i}")).family(egui::FontFamily::Monospace).size(10.0).strong());
                        ui.colored_label(GREEN, RichText::new(format!("spd:{:.1}", d.speed)).family(egui::FontFamily::Monospace).size(9.0));
                        ui.colored_label(if d.collisions > 0 { RED } else { TEXT2 }, RichText::new(format!("col:{} n:{}", d.collisions, d.neighbors)).family(egui::FontFamily::Monospace).size(9.0));
                    }); }
                });
                cols[1].vertical(|ui| {
                    section_hdr(ui, "Per-drone (rigid)", TEXT1);
                    for i in N_VERTEX..N_TOTAL { let d = &self.drones[i]; ui.horizontal(|ui| {
                        ui.colored_label(NAIVE_COL, RichText::new(format!("R{}", i-N_VERTEX)).family(egui::FontFamily::Monospace).size(10.0).strong());
                        ui.colored_label(GREEN, RichText::new(format!("spd:{:.1}", d.speed)).family(egui::FontFamily::Monospace).size(9.0));
                        ui.colored_label(if d.collisions > 0 { RED } else { TEXT2 }, RichText::new(format!("col:{} n:{}", d.collisions, d.neighbors)).family(egui::FontFamily::Monospace).size(9.0));
                    }); }
                });
            });
        });
    }

    fn draw_wire(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.colored_label(TEXT2, RichText::new("Type:").size(10.0));
            if ui.small_button(RichText::new("all").color(if self.wire_filter.is_empty() { ACCENT } else { TEXT2 }).size(10.0)).clicked() { self.wire_filter.clear(); }
            let mut types: Vec<String> = self.wire.iter().map(|w| w.msg_type.clone()).collect();
            types.sort(); types.dedup();
            for t in &types {
                if ui.small_button(RichText::new(t).color(if self.wire_filter == *t { ACCENT } else { TEXT2 }).size(10.0)).clicked() { self.wire_filter = t.clone(); }
            }
        });
        ui.separator();
        ui.columns(2, |cols| {
            for (col_idx, col_ui) in cols.iter_mut().enumerate() {
                let is_fluid = col_idx == 0;
                let label = if is_fluid { "FLUID WIRE" } else { "RIGID WIRE" };
                let hdr_col = if is_fluid { VERTEX_COL } else { NAIVE_COL };
                section_hdr(col_ui, label, hdr_col);
                egui::ScrollArea::vertical().id_salt(if is_fluid { "wire_f" } else { "wire_r" })
                    .auto_shrink(false).stick_to_bottom(true).max_height(col_ui.available_height() - 10.0)
                    .show(col_ui, |ui| {
                    for w in &self.wire {
                        let w_is_fluid = w.id < N_VERTEX;
                        if w_is_fluid != is_fluid { continue; }
                        if !self.wire_filter.is_empty() && w.msg_type != self.wire_filter { continue; }
                        let dir_col = match w.dir.as_str() { "tx" => GREEN, "rx" => ACCENT, "local" => PURPLE, _ => YELLOW };
                        let arrow = match w.dir.as_str() { "tx" => "↑", "rx" => "↓", _ => "•" };
                        let tag = if w_is_fluid { format!("F{}", w.id) } else { format!("R{}", w.id - N_VERTEX) };
                        let short = if w.payload.len() > 80 { &w.payload[..80] } else { &w.payload };
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 3.0;
                            ui.colored_label(dir_col, RichText::new(arrow).family(egui::FontFamily::Monospace).size(10.0));
                            ui.colored_label(hdr_col, RichText::new(&tag).family(egui::FontFamily::Monospace).size(9.0));
                            ui.colored_label(ACCENT, RichText::new(&w.msg_type).family(egui::FontFamily::Monospace).size(9.0).strong());
                            ui.colored_label(TEXT2, RichText::new(short).family(egui::FontFamily::Monospace).size(8.0));
                        });
                    }
                });
            }
        });
    }

    fn draw_logs(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.log_auto_scroll, RichText::new("Auto-scroll").size(10.0).color(TEXT1));
            ui.colored_label(TEXT2, RichText::new(format!("{} entries", self.logs.len())).family(egui::FontFamily::Monospace).size(10.0));
            ui.separator();
            for (label, filter, col) in [("All", "", ACCENT), ("Fluid", "fluid", VERTEX_COL), ("Rigid", "rigid", NAIVE_COL)] {
                let active = self.log_filter == filter;
                if ui.small_button(RichText::new(label).color(if active { col } else { TEXT2 }).size(10.0)).clicked() {
                    self.log_filter = filter.into();
                }
            }
        });
        ui.separator();

        // Calculate height for scrolled area, leaving room for raw log at bottom
        let avail_h = ui.available_height();
        let raw_h = 210.0;
        let log_h = (avail_h - raw_h - 30.0).max(80.0);

        if self.log_filter.is_empty() {
            ui.columns(2, |cols| {
                for (col_idx, col_ui) in cols.iter_mut().enumerate() {
                    let is_fluid = col_idx == 0;
                    section_hdr(col_ui, if is_fluid { "FLUID LOGS" } else { "RIGID LOGS" }, if is_fluid { VERTEX_COL } else { NAIVE_COL });
                    egui::ScrollArea::vertical().id_salt(if is_fluid { "log_f" } else { "log_r" })
                        .auto_shrink(false).stick_to_bottom(self.log_auto_scroll)
                        .max_height(log_h / 2.0)
                        .show(col_ui, |ui| {
                        for entry in &self.logs {
                            let is_f = entry.text.contains("[F") || entry.text.contains("fluid") || entry.text.contains("FLUID");
                            let is_r = entry.text.contains("[R") || entry.text.contains("rigid") || entry.text.contains("RIGID");
                            let show = if is_fluid { is_f || (!is_f && !is_r) } else { is_r };
                            if show { log_line(ui, entry, self.start); }
                        }
                    });
                }
            });
        } else {
            let filter_fluid = self.log_filter == "fluid";
            section_hdr(ui, if filter_fluid { "FLUID LOGS" } else { "RIGID LOGS" }, if filter_fluid { VERTEX_COL } else { NAIVE_COL });
            egui::ScrollArea::vertical().auto_shrink(false).stick_to_bottom(self.log_auto_scroll)
                .max_height(log_h).show(ui, |ui| {
                for entry in &self.logs {
                    let is_f = entry.text.contains("[F") || entry.text.contains("fluid") || entry.text.contains("FLUID");
                    let is_r = entry.text.contains("[R") || entry.text.contains("rigid") || entry.text.contains("RIGID");
                    let show = if filter_fluid { is_f || (!is_f && !is_r) } else { is_r };
                    if show { log_line(ui, entry, self.start); }
                }
            });
        }

        // ── Copy-pastable raw log ────────────────────────────────────────────────
        ui.add_space(4.0);
        ui.separator();
        ui.horizontal(|ui| {
            section_hdr(ui, "RAW LOG — select all & copy to share for debugging", ACCENT);
            if ui.add(egui::Button::new(RichText::new("📋 Copy all").color(ACCENT).size(10.0))
                .fill(BG2).corner_radius(3.0)).clicked()
            {
                ui.output_mut(|o| o.copied_text = self.raw_log_buf.clone());
            }
            if ui.add(egui::Button::new(RichText::new("✕ Clear").color(RED).size(10.0))
                .fill(BG2).corner_radius(3.0)).clicked()
            {
                self.raw_log_buf.clear();
            }
        });
        egui::Frame::default()
            .fill(Color32::from_rgb(4, 6, 10))
            .stroke(Stroke::new(1.0, BORDER))
            .inner_margin(egui::Margin::same(4))
            .corner_radius(4.0)
            .show(ui, |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("raw_log_scroll")
                    .max_height(raw_h - 30.0)
                    .stick_to_bottom(true)
                    .auto_shrink(false)
                    .show(ui, |ui| {
                        ui.add(
                            egui::TextEdit::multiline(&mut self.raw_log_buf)
                                .font(FontId::monospace(9.0))
                                .desired_width(f32::INFINITY)
                                .desired_rows(8)
                                .interactive(true)
                                .text_color(TEXT1),
                        );
                    });
            });
    }

    fn draw_debug(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical().auto_shrink(false).show(ui, |ui| {

            // ── Consensus peer deficit warning ────────────────────────────────
            let cp_issues: Vec<String> = self.drones[..N_VERTEX].iter()
                .filter(|d| d.alive && d.consensus_peers < N_VERTEX - 1)
                .map(|d| format!("V{}: {}/{} c-peers (step={} hb={:.1}s)",
                    d.id, d.consensus_peers, N_VERTEX - 1,
                    d.step, d.last_update.elapsed().as_secs_f32()))
                .collect();
            if !cp_issues.is_empty() {
                egui::Frame::default().fill(RED.linear_multiply(0.08))
                    .inner_margin(egui::Margin::same(8)).corner_radius(5.0)
                    .stroke(Stroke::new(1.0, RED.linear_multiply(0.4))).show(ui, |ui|
                {
                    ui.colored_label(RED, RichText::new("⚠  CONSENSUS PEER DEFICIT").size(11.0).strong().family(egui::FontFamily::Monospace));
                    ui.add_space(2.0);
                    for s in &cp_issues {
                        ui.colored_label(YELLOW, RichText::new(s).family(egui::FontFamily::Monospace).size(10.0));
                    }
                    ui.add_space(4.0);
                    ui.colored_label(TEXT2, RichText::new(
                        "Possible causes:\n\
                         • Node 0 started but fell behind (step=0 + stale HB = consensus stall)\n\
                         • Port not reachable — check 9000-9004 are free (lsof -i :9000)\n\
                         • Fleet config mismatch — both fleets must use same fleet_fluid.json keys\n\
                         • Kill & restart the stale node to force rejoin"
                    ).size(9.0).family(egui::FontFamily::Monospace));
                });
                ui.add_space(4.0);
            }

            // ── Fleet overview ────────────────────────────────────────────────
            ui.columns(2, |cols| {
                for (col_idx, col_ui) in cols.iter_mut().enumerate() {
                    let is_fluid = col_idx == 0;
                    let range = if is_fluid { 0..N_VERTEX } else { N_VERTEX..N_TOTAL };
                    let label = if is_fluid { "FLUID FLEET" } else { "RIGID FLEET" };
                    let hdr_col = if is_fluid { VERTEX_COL } else { NAIVE_COL };
                    section_hdr(col_ui, label, hdr_col);

                    let alive = range.clone().filter(|&i| self.drones[i].alive).count();
                    let total = range.len();
                    let ready = range.clone().filter(|&i| self.drones[i].status == "ready").count();
                    let stale = range.clone().filter(|&i| self.drones[i].status == "stale").count();
                    let max_step = range.clone().map(|i| self.drones[i].step).max().unwrap_or(0);

                    egui::Frame::default().fill(BG2).inner_margin(egui::Margin::same(6)).corner_radius(4.0).show(col_ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.colored_label(if alive == total { GREEN } else { YELLOW }, RichText::new(format!("{alive}/{total} alive")).family(egui::FontFamily::Monospace).size(11.0).strong());
                            ui.colored_label(GREEN, RichText::new(format!("{ready} rdy")).family(egui::FontFamily::Monospace).size(10.0));
                            if stale > 0 { ui.colored_label(RED, RichText::new(format!("{stale} stale")).family(egui::FontFamily::Monospace).size(10.0)); }
                            ui.colored_label(TEXT2, RichText::new(format!("step:{max_step}")).family(egui::FontFamily::Monospace).size(10.0));
                        });
                    });
                    col_ui.add_space(4.0);

                    for i in range {
                        let d = &self.drones[i];
                        let tag = if is_fluid { format!("F{i}") } else { format!("R{}", i - N_VERTEX) };
                        let age = d.last_update.elapsed();
                        let hb_col = if !d.alive { RED } else if age.as_millis() < 500 { GREEN } else if age.as_millis() < 2000 { YELLOW } else { RED };
                        let frame = egui::Frame::default().fill(BG1)
                            .stroke(Stroke::new(if d.id == self.selected { 1.5 } else { 0.5 }, if d.id == self.selected { ACCENT } else { BORDER }))
                            .inner_margin(egui::Margin::same(5)).corner_radius(4.0);
                        frame.show(col_ui, |ui| {
                            ui.horizontal(|ui| {
                                dot(ui, hb_col, 4.0);
                                ui.colored_label(hdr_col, RichText::new(&tag).family(egui::FontFamily::Monospace).size(10.0).strong());
                                ui.colored_label(status_color(&d.status), RichText::new(&d.status).family(egui::FontFamily::Monospace).size(9.0));
                                let cp_str = if is_fluid { format!(" cp:{}/{}", d.consensus_peers, N_VERTEX-1) } else { String::new() };
                                ui.colored_label(TEXT2, RichText::new(format!("step:{} spd:{:.1} col:{} n:{} hb:{:.1}s{cp_str}",
                                    d.step, d.speed, d.collisions, d.neighbors, age.as_secs_f32()
                                )).family(egui::FontFamily::Monospace).size(8.0));
                                if d.alive {
                                    if ui.small_button(RichText::new("kill").color(RED).size(8.0)).clicked() { let _ = self.async_tx.send(AsyncCmd::Kill(d.id)); }
                                } else {
                                    if ui.small_button(RichText::new("restart").color(GREEN).size(8.0)).clicked() { let _ = self.async_tx.send(AsyncCmd::Restart(d.id)); }
                                }
                                if ui.small_button(RichText::new("▶").color(ACCENT).size(8.0)).clicked() { self.selected = d.id; }
                            });
                        });
                        col_ui.add_space(1.0);
                    }
                }
            });

            ui.add_space(8.0);
            ui.separator();

            // ── Inspector ─────────────────────────────────────────────────────
            let d = self.drones[self.selected].clone();
            let tag = if d.is_vertex { format!("FLUID F{}", d.id) } else { format!("RIGID R{}", d.id - N_VERTEX) };
            let age = d.last_update.elapsed();
            egui::Frame::default().fill(BG1).inner_margin(egui::Margin::same(10)).corner_radius(6.0)
                .stroke(Stroke::new(1.0, if d.is_vertex { VERTEX_COL } else { NAIVE_COL })).show(ui, |ui|
            {
                section_hdr(ui, &format!("Inspector — {tag}"), ACCENT);
                egui::Grid::new("insp_dbg").min_col_width(80.0).show(ui, |ui| {
                    let cp = d.consensus_peers;
                    let n_expected = if d.is_vertex { N_VERTEX - 1 } else { 0 };
                    for (k, v, c) in [
                        ("Position", format!("({:.1}, {:.1})", d.x, d.y), ACCENT),
                        ("Velocity", format!("({:.2}, {:.2})", d.vx, d.vy), GREEN),
                        ("Speed", format!("{:.2}", d.speed), GREEN),
                        ("Force", format!("({:.3}, {:.3})", d.fx, d.fy), YELLOW),
                        ("Step", format!("{}", d.step), if d.step > 0 { GREEN } else { RED }),
                        ("Collisions", format!("{}", d.collisions), if d.collisions > 0 { RED } else { GREEN }),
                        ("Spatial nbrs", format!("{}", d.neighbors), TEXT1),
                        ("C-Peers", format!("{cp}/{n_expected}"), if cp >= n_expected && d.is_vertex { GREEN } else if cp > 0 { YELLOW } else { RED }),
                        ("Heartbeat", format!("{:.2}s ago", age.as_secs_f32()), if age.as_millis() < 500 { GREEN } else if age.as_millis() < 2000 { YELLOW } else { RED }),
                        ("Status", d.status.clone(), status_color(&d.status)),
                        ("Role", d.role.clone(), TEXT1),
                    ] {
                        ui.colored_label(TEXT2, RichText::new(k).size(10.0));
                        ui.colored_label(c, RichText::new(v).family(egui::FontFamily::Monospace).size(10.0));
                        ui.end_row();
                    }
                });
                ui.add_space(4.0);
                section_hdr(ui, "Speed", ACCENT);
                sparkline(ui, &self.speed_h[self.selected], ACCENT, 45.0);
                section_hdr(ui, "Collisions", RED);
                sparkline(ui, &self.coll_h[self.selected], RED, 35.0);
            });
        });
    }
}

// ════════════════════════════════════════════════════════════════════════════
//  HELPERS
// ════════════════════════════════════════════════════════════════════════════

fn badge(ui: &mut egui::Ui, text: &str, col: Color32) {
    let frame = egui::Frame::default()
        .fill(col.linear_multiply(0.12))
        .stroke(Stroke::new(0.5, col.linear_multiply(0.3)))
        .inner_margin(egui::Margin::symmetric(8, 2))
        .corner_radius(10.0);
    frame.show(ui, |ui| {
        ui.colored_label(col, RichText::new(text).family(egui::FontFamily::Monospace).size(10.0).strong());
    });
}

fn dot(ui: &mut egui::Ui, col: Color32, r: f32) {
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(r * 2.0), egui::Sense::hover());
    ui.painter().circle_filled(rect.center(), r, col);
}

fn section_hdr(ui: &mut egui::Ui, text: &str, col: Color32) {
    ui.horizontal(|ui| {
        let (rect, _) = ui.allocate_exact_size(Vec2::new(3.0, 11.0), egui::Sense::hover());
        ui.painter().rect_filled(rect, 1.5, col);
        ui.colored_label(TEXT2, RichText::new(text).size(9.0).strong().family(egui::FontFamily::Monospace));
    });
    ui.add_space(2.0);
}

fn sparkline(ui: &mut egui::Ui, data: &VecDeque<f32>, col: Color32, height: f32) {
    if data.len() < 2 {
        ui.colored_label(TEXT2, RichText::new("no data").family(egui::FontFamily::Monospace).size(9.0));
        return;
    }
    let points: PlotPoints = data.iter().enumerate().map(|(i, &v)| [i as f64, v as f64]).collect();
    let line = Line::new(points).color(col).width(1.3);
    Plot::new(ui.next_auto_id()).height(height).show_axes(false).show_grid(false)
        .allow_drag(false).allow_zoom(false).allow_scroll(false).allow_boxed_zoom(false)
        .include_y(0.0).show(ui, |plot_ui| { plot_ui.line(line); });
}

fn status_color(s: &str) -> Color32 {
    match s {
        "ready"      => GREEN,
        "dead"       => RED,
        "stale"      => YELLOW,
        "starting"   => ACCENT,
        "restarting" => PURPLE,
        _            => TEXT1,
    }
}

fn log_line(ui: &mut egui::Ui, entry: &LogEntry, start: Instant) {
    let elapsed = entry.ts.duration_since(start);
    let ts = format!("{:>4}.{:01}", elapsed.as_secs(), elapsed.subsec_millis() / 100);
    let col = match entry.severity {
        Severity::Ready    => GREEN,
        Severity::Cmd      => ACCENT,
        Severity::Stale    => RED,
        Severity::Recovery => YELLOW,
        Severity::Kill     => RED,
        Severity::Restart  => PURPLE,
        Severity::Err      => RED,
        Severity::Info     => TEXT2,
    };
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        ui.colored_label(TEXT2, RichText::new(&ts).family(egui::FontFamily::Monospace).size(9.0));
        ui.colored_label(col, RichText::new(&entry.text).family(egui::FontFamily::Monospace).size(10.0));
    });
}

fn severity_of(text: &str) -> Severity {
    if text.contains("READY") || text.contains("HELLO") { Severity::Ready }
    else if text.contains("[CMD]")      { Severity::Cmd }
    else if text.contains("STALE")      { Severity::Stale }
    else if text.contains("RECOVERY")   { Severity::Recovery }
    else if text.contains("KILLED")     { Severity::Kill }
    else if text.contains("RESTART") || text.contains("SPAWN") { Severity::Restart }
    else if text.contains("ERR") || text.contains("WATCHDOG") { Severity::Err }
    else { Severity::Info }
}

// ════════════════════════════════════════════════════════════════════════════
//  ASYNC RUNTIME
// ════════════════════════════════════════════════════════════════════════════

struct ProcessHandle {
    child: Option<Child>,
    stdin: Option<ChildStdin>,
}

async fn async_main(
    ui_tx: mpsc::Sender<UiEvent>,
    cmd_rx: Arc<Mutex<mpsc::Receiver<AsyncCmd>>>,
) -> anyhow::Result<()> {
    let _ = Command::new("pkill").args(["-f", "node run --config"]).status().await;
    tokio::time::sleep(Duration::from_millis(800)).await; // extra wait for port release

    eprintln!("Building node…");
    let status = Command::new("cargo").args(["build", "-p", "node"]).status().await?;
    assert!(status.success(), "cargo build failed");
    let node_bin = find_bin();

    let fluid_cfg = "fleet_fluid.json";
    let rigid_cfg = "fleet_rigid.json";

    eprintln!("Generating {N_VERTEX} fluid drones…");
    assert!(Command::new(&node_bin)
        .args(["gen-config", "-n", &N_VERTEX.to_string(), "-p", "9000", "-o", fluid_cfg])
        .status().await?.success());

    eprintln!("Generating {N_NAIVE} rigid drones…");
    assert!(Command::new(&node_bin)
        .args(["gen-config", "-n", &N_NAIVE.to_string(), "-p", "9100", "-o", rigid_cfg])
        .status().await?.success());

    let handles: Arc<Mutex<Vec<ProcessHandle>>> = Arc::new(Mutex::new(
        (0..N_TOTAL).map(|_| ProcessHandle { child: None, stdin: None }).collect()
    ));

    // Spawn fluid drones
    for i in 0..N_VERTEX {
        spawn_drone(&node_bin, fluid_cfg, i, i, false, false, ui_tx.clone(), handles.clone()).await?;
        let _ = ui_tx.send(UiEvent::Log {
            text: format!("[SPAWN] FLUID drone {i} on port {}", 9000 + i),
            severity: Severity::Restart,
        });
        if i < N_VERTEX - 1 { tokio::time::sleep(Duration::from_millis(1200)).await; }
    }
    tokio::time::sleep(Duration::from_millis(800)).await;

    // Spawn rigid drones
    for i in 0..N_NAIVE {
        let global_id = N_VERTEX + i;
        spawn_drone(&node_bin, rigid_cfg, i, global_id, false, true, ui_tx.clone(), handles.clone()).await?;
        let _ = ui_tx.send(UiEvent::Log {
            text: format!("[SPAWN] RIGID drone {global_id} on port {} (--rigid)", 9100 + i),
            severity: Severity::Restart,
        });
        if i < N_NAIVE - 1 { tokio::time::sleep(Duration::from_millis(1200)).await; }
    }

    let _ = ui_tx.send(UiEvent::Log {
        text: format!("All {N_TOTAL} drones spawned: {N_VERTEX} fluid (9000–{}) + {N_NAIVE} rigid (9100–{})",
            9000+N_VERTEX-1, 9100+N_NAIVE-1),
        severity: Severity::Info,
    });

    let node_bin2 = node_bin.clone();
    let handles2 = handles.clone();
    let ui_tx2 = ui_tx.clone();

    tokio::spawn(async move {
        loop {
            let cmd = { let rx = cmd_rx.lock().unwrap(); rx.try_recv() };
            match cmd {
                Ok(AsyncCmd::SendCmd(c)) => {
                    let mut taken: Vec<(usize, ChildStdin)> = Vec::new();
                    { let mut h = handles2.lock().unwrap(); for i in 0..N_TOTAL { if let Some(stdin) = h[i].stdin.take() { taken.push((i, stdin)); } } }
                    let mut sent_f = 0usize; let mut sent_r = 0usize;
                    let bytes = format!("{c}\n");
                    for item in taken.iter_mut() {
                        if item.1.write_all(bytes.as_bytes()).await.is_ok() {
                            let _ = item.1.flush().await;
                            if item.0 < N_VERTEX { sent_f += 1; } else { sent_r += 1; }
                        }
                    }
                    { let mut h = handles2.lock().unwrap(); for (idx, stdin) in taken { h[idx].stdin = Some(stdin); } }
                    let _ = ui_tx2.send(UiEvent::Log { text: format!("[CMD] {c} → {sent_f} fluid + {sent_r} rigid"), severity: Severity::Cmd });
                }
                Ok(AsyncCmd::Kill(id)) => {
                    if id < N_TOTAL {
                        let port = if id < N_VERTEX { 9000 + id } else { 9100 + (id - N_VERTEX) };
                        { let mut h = handles2.lock().unwrap(); h[id].stdin = None; if let Some(ref mut ch) = h[id].child { let _ = ch.start_kill(); } h[id].child = None; }
                        let _ = Command::new("fuser").args(["-k", &format!("{port}/tcp")]).status().await;
                        let kind = if id < N_VERTEX { "fluid" } else { "rigid" };
                        let _ = ui_tx2.send(UiEvent::Log { text: format!("[KILLED] {kind} drone {id} (port {port})"), severity: Severity::Kill });
                        let _ = ui_tx2.send(UiEvent::Died { id });
                    }
                }
                Ok(AsyncCmd::Restart(id)) => {
                    if id < N_TOTAL {
                        let is_fluid = id < N_VERTEX;
                        let port = if is_fluid { 9000 + id } else { 9100 + (id - N_VERTEX) };
                        let node_idx = if is_fluid { id } else { id - N_VERTEX };
                        let cfg = if is_fluid { "fleet_fluid.json" } else { "fleet_rigid.json" };
                        let kind = if is_fluid { "fluid" } else { "rigid" };
                        let _ = ui_tx2.send(UiEvent::Peer { id, status: "restarting".into(), role: kind.into() });
                        { let mut h = handles2.lock().unwrap(); h[id].stdin = None; if let Some(ref mut ch) = h[id].child { let _ = ch.start_kill(); } h[id].child = None; }
                        let _ = Command::new("fuser").args(["-k", &format!("{port}/tcp")]).status().await;
                        let _ = ui_tx2.send(UiEvent::Log { text: format!("[RESTART] {kind} drone {id} — port {port}, waiting 3s…"), severity: Severity::Restart });
                        tokio::time::sleep(Duration::from_millis(3000)).await;
                        match spawn_drone(&node_bin2, cfg, node_idx, id, true, !is_fluid, ui_tx2.clone(), handles2.clone()).await {
                            Ok(_) => { let _ = ui_tx2.send(UiEvent::Log { text: format!("[RESTART] {kind} drone {id} :{port} — rejoining"), severity: Severity::Restart }); }
                            Err(e) => { let _ = ui_tx2.send(UiEvent::Log { text: format!("[ERROR] restart {kind} drone {id}: {e}"), severity: Severity::Err }); }
                        }
                    }
                }
                Err(_) => {}
            }
            tokio::time::sleep(Duration::from_millis(16)).await;
        }
    });

    loop { tokio::time::sleep(Duration::from_secs(3600)).await; }
}

async fn spawn_drone(
    node_bin: &str, config: &str, node_index: usize, global_id: usize,
    join: bool, rigid: bool,
    ui_tx: mpsc::Sender<UiEvent>,
    handles: Arc<Mutex<Vec<ProcessHandle>>>,
) -> anyhow::Result<()> {
    let mut args = vec!["run".to_string(), "--config".into(), config.into(), "--index".into(), node_index.to_string()];
    if join { args.push("--join".into()); }
    if rigid { args.push("--rigid".into()); }
    let mut child = Command::new(node_bin).args(&args)
        .stdout(Stdio::piped()).stdin(Stdio::piped()).stderr(Stdio::piped())
        .kill_on_drop(true).spawn()?;
    let stdout = child.stdout.take().unwrap();
    let stderr = child.stderr.take().unwrap();
    let stdin = child.stdin.take().unwrap();
    { let mut h = handles.lock().unwrap(); h[global_id] = ProcessHandle { child: Some(child), stdin: Some(stdin) }; }
    let gid = global_id;
    let tag = if gid < N_VERTEX { format!("F{gid}") } else { format!("R{}", gid - N_VERTEX) };
    let tag2 = tag.clone();
    let tx2 = ui_tx.clone();
    tokio::spawn(async move {
        let mut lines = BufReader::new(stderr).lines();
        while let Ok(Some(line)) = lines.next_line().await {
            let _ = tx2.send(UiEvent::Log { text: format!("[{tag} ERR] {line}"), severity: Severity::Err });
        }
    });
    let tx3 = ui_tx.clone();
    tokio::spawn(async move {
        let mut lines = BufReader::new(stdout).lines();
        while let Ok(Some(line)) = lines.next_line().await {
            if let Ok(ev) = serde_json::from_str::<DroneEvent>(&line) {
                match ev {
                    DroneEvent::Pos { x, y, group, vx, vy, .. } => { let _ = tx3.send(UiEvent::Pos { id: gid, x, y, group, vx, vy }); }
                    DroneEvent::Physics { x, y, vx, vy, fx, fy, speed, step, collisions, neighbors, consensus_peers, .. } => {
                        let _ = tx3.send(UiEvent::Physics { id: gid, x, y, vx, vy, fx, fy, speed, step, collisions, neighbors, consensus_peers });
                    }
                    DroneEvent::Log { msg, .. } => { let sev = severity_of(&msg); let _ = tx3.send(UiEvent::Log { text: format!("[{tag2}] {msg}"), severity: sev }); }
                    DroneEvent::Peer { status, role, .. } => { let _ = tx3.send(UiEvent::Peer { id: gid, status, role }); }
                    DroneEvent::Ready { bind, .. } => { let _ = tx3.send(UiEvent::Ready { id: gid, bind }); }
                    DroneEvent::Wire { dir, msg_type, payload, .. } => { let _ = tx3.send(UiEvent::Wire { id: gid, dir, msg_type, payload }); }
                }
            }
        }
        let _ = tx3.send(UiEvent::Died { id: gid });
    });
    Ok(())
}

fn find_bin() -> String {
    for p in ["target/release/node", "target/debug/node"] {
        if std::path::Path::new(p).exists() { return p.into(); }
    }
    panic!("node binary not found");
}

// ════════════════════════════════════════════════════════════════════════════
//  MAIN
// ════════════════════════════════════════════════════════════════════════════

fn main() -> eframe::Result<()> {
    let (ui_tx, ui_rx) = mpsc::channel::<UiEvent>();
    let (async_tx, async_rx) = mpsc::channel::<AsyncCmd>();
    let async_rx = Arc::new(Mutex::new(async_rx));
    let tx = ui_tx.clone();
    let rx = async_rx.clone();
    std::thread::spawn(move || {
        let rt = tokio::runtime::Runtime::new().expect("tokio runtime");
        rt.block_on(async move {
            if let Err(e) = async_main(tx, rx).await { eprintln!("async runtime error: {e}"); }
        });
    });
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Drone Swarm — Mission Control")
            .with_inner_size([1280.0, 800.0])
            .with_min_inner_size([900.0, 500.0]),
        ..Default::default()
    };
    eframe::run_native("drone_swarm", options, Box::new(move |_cc| Ok(Box::new(App::new(ui_rx, async_tx)))))
}
