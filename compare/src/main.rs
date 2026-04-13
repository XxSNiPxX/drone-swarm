//! Native comparison: 5 fluid Vertex nodes vs 5 rigid Vertex nodes.
//! Two independent consensus groups. Full debug UI.
//!
//!   cargo run -p compare
//!
//! Fluid: Reynolds (1987) + Olfati-Saber (2006) + velocity damping.
//! Rigid: Khatib (1986) proportional controller — no collective intelligence.

use eframe::egui;
use serde::Deserialize;
use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Write};
use std::process::{Child, ChildStdin, Command as Proc, Stdio};
use std::sync::{mpsc, Arc, Mutex};
use std::time::Duration;

const N: usize = 5;

#[derive(Deserialize)]
#[serde(tag = "ev")]
enum Ev {
    #[serde(rename = "pos")]
    Pos {
        id: usize,
        x: f32,
        y: f32,
        vx: f32,
        vy: f32,
        group: usize,
    },
    #[serde(rename = "physics")]
    Phys {
        id: usize,
        x: f32,
        y: f32,
        vx: f32,
        vy: f32,
        fx: f32,
        fy: f32,
        speed: f32,
        step: u64,
        collisions: usize,
        neighbors: usize,
    },
    #[serde(rename = "log")]
    Log { id: usize, msg: String },
    #[serde(rename = "wire")]
    Wire {
        id: usize,
        dir: String,
        msg_type: String,
        payload: String,
    },
    #[serde(rename = "peer")]
    Peer {
        id: usize,
        status: String,
        #[allow(dead_code)]
        role: String,
        #[allow(dead_code)]
        last_seen_ms: u64,
    },
    #[serde(rename = "ready")]
    Ready {
        id: usize,
        #[allow(dead_code)]
        bind: String,
    },
}

#[derive(Clone, Default)]
struct D {
    x: f32,
    y: f32,
    vx: f32,
    vy: f32,
    fx: f32,
    fy: f32,
    group: usize,
    speed: f32,
    step: u64,
    collisions: usize,
    neighbors: usize,
    alive: bool,
    status: String,
}
#[derive(Clone)]
struct WE {
    id: usize,
    dir: String,
    kind: String,
    short: String,
}
#[derive(Clone)]
struct LE {
    text: String,
    cat: u8,
}
impl LE {
    fn color(&self) -> egui::Color32 {
        match self.cat {
            1 => egui::Color32::from_rgb(63, 185, 80),
            2 => egui::Color32::from_rgb(248, 81, 73),
            3 => egui::Color32::from_rgb(210, 168, 34),
            4 => egui::Color32::from_rgb(88, 166, 255),
            5 => egui::Color32::from_rgb(248, 81, 73),
            6 => egui::Color32::from_rgb(163, 113, 247),
            _ => egui::Color32::from_rgb(110, 118, 129),
        }
    }
    fn from(id: usize, msg: &str) -> Self {
        let cat = if msg.contains("HELLO") || msg.contains("READY") {
            1
        } else if msg.contains("STALE") {
            2
        } else if msg.contains("RECOVERY") {
            3
        } else if msg.contains("CMD") {
            4
        } else if msg.contains("KILLED") {
            5
        } else if msg.contains("ERR") {
            6
        } else {
            0
        };
        LE {
            text: format!("[{id}] {msg}"),
            cat,
        }
    }
}

struct Fleet {
    name: &'static str,
    drones: [D; N],
    logs: VecDeque<LE>,
    wires: VecDeque<WE>,
    wire_types: Vec<String>,
    total_collisions: u64,
    total_stales: u64,
    total_recoveries: u64,
    coll_h: Vec<f32>,
    speed_h: Vec<f32>,
    neigh_h: Vec<f32>,
}
impl Fleet {
    fn new(name: &'static str) -> Self {
        Self {
            name,
            drones: std::array::from_fn(|_| D::default()),
            logs: VecDeque::new(),
            wires: VecDeque::new(),
            wire_types: vec![],
            total_collisions: 0,
            total_stales: 0,
            total_recoveries: 0,
            coll_h: vec![],
            speed_h: vec![],
            neigh_h: vec![],
        }
    }
    fn alive(&self) -> usize {
        self.drones.iter().filter(|d| d.alive).count()
    }
    fn ready(&self) -> usize {
        self.drones.iter().filter(|d| d.status == "ready").count()
    }
    fn ic(&self) -> usize {
        self.drones.iter().map(|d| d.collisions).sum()
    }
    fn add_wire(&mut self, w: WE) {
        if !self.wire_types.contains(&w.kind) {
            self.wire_types.push(w.kind.clone());
        }
        self.wires.push_back(w);
        if self.wires.len() > 200 {
            self.wires.pop_front();
        }
    }
    fn add_log(&mut self, l: LE) {
        if l.cat == 2 {
            self.total_stales += 1;
        }
        if l.cat == 3 {
            self.total_recoveries += 1;
        }
        self.logs.push_back(l);
        if self.logs.len() > 300 {
            self.logs.pop_front();
        }
    }
    fn record(&mut self) {
        let c: f32 = self.drones.iter().map(|d| d.collisions as f32).sum();
        self.coll_h.push(c);
        if self.coll_h.len() > 400 {
            self.coll_h.remove(0);
        }
        let a = self.alive().max(1) as f32;
        let s: f32 = self
            .drones
            .iter()
            .filter(|d| d.alive)
            .map(|d| d.speed)
            .sum::<f32>()
            / a;
        self.speed_h.push(s);
        if self.speed_h.len() > 400 {
            self.speed_h.remove(0);
        }
        let n: f32 = self.drones.iter().map(|d| d.neighbors as f32).sum();
        self.neigh_h.push(n);
        if self.neigh_h.len() > 400 {
            self.neigh_h.remove(0);
        }
    }
}

struct App {
    fluid: Arc<Mutex<Fleet>>,
    rigid: Arc<Mutex<Fleet>>,
    fc: Arc<Mutex<Vec<Option<Child>>>>,
    rc: Arc<Mutex<Vec<Option<Child>>>>,
    fs: Arc<Mutex<Vec<Option<ChildStdin>>>>,
    rs: Arc<Mutex<Vec<Option<ChildStdin>>>>,
    rx: mpsc::Receiver<(bool, usize, String)>,
    tx: mpsc::Sender<(bool, usize, String)>,
    bin: String,
    cmd: String,
    tab: usize,
    wire_filter: String,
    log_filter: i8,
}

fn spawn_fleet(
    bin: &str,
    cfg: &str,
    is_f: bool,
    rigid: bool,
    ch: Arc<Mutex<Vec<Option<Child>>>>,
    si: Arc<Mutex<Vec<Option<ChildStdin>>>>,
    tx: mpsc::Sender<(bool, usize, String)>,
    fl: Arc<Mutex<Fleet>>,
) {
    for i in 0..N {
        let mut cmd = Proc::new(bin);
        cmd.args(["run", "--config", cfg, "--index", &i.to_string()]);
        if rigid {
            cmd.arg("--rigid");
        }
        let mut child = cmd
            .stdout(Stdio::piped())
            .stdin(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .expect("spawn");
        let stdout = child.stdout.take().unwrap();
        let stdin = child.stdin.take().unwrap();
        if let Ok(mut c) = ch.lock() {
            c[i] = Some(child);
        }
        if let Ok(mut s) = si.lock() {
            s[i] = Some(stdin);
        }
        if let Ok(mut f) = fl.lock() {
            f.drones[i].alive = true;
            f.drones[i].status = "starting".into();
        }
        let tx2 = tx.clone();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines().map_while(Result::ok) {
                if tx2.send((is_f, i, line)).is_err() {
                    break;
                }
            }
        });
        std::thread::sleep(Duration::from_millis(600));
    }
}

impl App {
    fn new(bin: String) -> Self {
        let (tx, rx) = mpsc::channel();
        let fluid = Arc::new(Mutex::new(Fleet::new("FLUID")));
        let rigid = Arc::new(Mutex::new(Fleet::new("RIGID")));
        let fc: Arc<Mutex<Vec<Option<Child>>>> =
            Arc::new(Mutex::new((0..N).map(|_| None).collect()));
        let rc: Arc<Mutex<Vec<Option<Child>>>> =
            Arc::new(Mutex::new((0..N).map(|_| None).collect()));
        let fs: Arc<Mutex<Vec<Option<ChildStdin>>>> =
            Arc::new(Mutex::new((0..N).map(|_| None).collect()));
        let rs: Arc<Mutex<Vec<Option<ChildStdin>>>> =
            Arc::new(Mutex::new((0..N).map(|_| None).collect()));
        Proc::new(&bin)
            .args([
                "gen-config",
                "-n",
                "5",
                "-p",
                "9100",
                "-o",
                "fleet_fluid.json",
            ])
            .status()
            .unwrap();
        Proc::new(&bin)
            .args([
                "gen-config",
                "-n",
                "5",
                "-p",
                "9200",
                "-o",
                "fleet_rigid.json",
            ])
            .status()
            .unwrap();
        {
            let (b, c, s, t, f) = (
                bin.clone(),
                fc.clone(),
                fs.clone(),
                tx.clone(),
                fluid.clone(),
            );
            std::thread::spawn(move || {
                spawn_fleet(&b, "fleet_fluid.json", true, false, c, s, t, f)
            });
        }
        {
            let (b, c, s, t, f) = (
                bin.clone(),
                rc.clone(),
                rs.clone(),
                tx.clone(),
                rigid.clone(),
            );
            std::thread::spawn(move || {
                std::thread::sleep(Duration::from_millis(N as u64 * 700));
                spawn_fleet(&b, "fleet_rigid.json", false, true, c, s, t, f);
            });
        }
        Self {
            fluid,
            rigid,
            fc,
            rc,
            fs,
            rs,
            rx,
            tx,
            bin,
            cmd: "waiting...".into(),
            tab: 0,
            wire_filter: "all".into(),
            log_filter: -1,
        }
    }
    fn send_cmd(&mut self, cmd: &str) {
        self.cmd = cmd.into();
        for si in [&self.fs, &self.rs] {
            if let Ok(mut s) = si.lock() {
                for w in s.iter_mut().flatten() {
                    let _ = writeln!(w, "{cmd}");
                    let _ = w.flush();
                    break;
                }
            }
        }
    }
    fn kill(&self, fluid: bool, id: usize) {
        let (ch, si, fl) = if fluid {
            (&self.fc, &self.fs, &self.fluid)
        } else {
            (&self.rc, &self.rs, &self.rigid)
        };
        if let Ok(mut c) = ch.lock() {
            if let Some(ref mut x) = c[id] {
                let _ = x.kill();
            }
            c[id] = None;
        }
        if let Ok(mut s) = si.lock() {
            s[id] = None;
        }
        if let Ok(mut f) = fl.lock() {
            f.drones[id].alive = false;
            f.drones[id].status = "dead".into();
            f.add_log(LE {
                text: format!("[KILLED] drone {id}"),
                cat: 5,
            });
        }
    }
    fn restart(&self, fluid: bool, id: usize) {
        self.kill(fluid, id);
        let (ch, si, fl, cfg, rf) = if fluid {
            (
                self.fc.clone(),
                self.fs.clone(),
                self.fluid.clone(),
                "fleet_fluid.json",
                false,
            )
        } else {
            (
                self.rc.clone(),
                self.rs.clone(),
                self.rigid.clone(),
                "fleet_rigid.json",
                true,
            )
        };
        let bin = self.bin.clone();
        let tx = self.tx.clone();
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(1500));
            let mut cmd = Proc::new(&bin);
            cmd.args(["run", "--config", cfg, "--index", &id.to_string(), "--join"]);
            if rf {
                cmd.arg("--rigid");
            }
            let mut child = cmd
                .stdout(Stdio::piped())
                .stdin(Stdio::piped())
                .stderr(Stdio::null())
                .spawn()
                .unwrap();
            let stdout = child.stdout.take().unwrap();
            let stdin = child.stdin.take().unwrap();
            if let Ok(mut c) = ch.lock() {
                c[id] = Some(child);
            }
            if let Ok(mut s) = si.lock() {
                s[id] = Some(stdin);
            }
            if let Ok(mut f) = fl.lock() {
                f.drones[id].alive = true;
                f.drones[id].status = "starting".into();
                f.add_log(LE {
                    text: format!("[RESTART] drone {id}"),
                    cat: 1,
                });
            }
            let is_f = !rf;
            std::thread::spawn(move || {
                for line in BufReader::new(stdout).lines().map_while(Result::ok) {
                    if tx.send((is_f, id, line)).is_err() {
                        break;
                    }
                }
            });
        });
    }
    fn drain(&mut self) {
        let mut n = 0;
        while let Ok((is_f, _, line)) = self.rx.try_recv() {
            n += 1;
            if n > 300 {
                break;
            }
            let fl = if is_f { &self.fluid } else { &self.rigid };
            if let Ok(ev) = serde_json::from_str::<Ev>(&line) {
                if let Ok(mut f) = fl.lock() {
                    match ev {
                        Ev::Pos {
                            id,
                            x,
                            y,
                            vx,
                            vy,
                            group,
                        } if id < N => {
                            let d = &mut f.drones[id];
                            d.x = x;
                            d.y = y;
                            d.vx = vx;
                            d.vy = vy;
                            d.group = group;
                        }
                        Ev::Phys {
                            id,
                            x,
                            y,
                            vx,
                            vy,
                            fx,
                            fy,
                            speed,
                            step,
                            collisions,
                            neighbors,
                        } if id < N => {
                            let d = &mut f.drones[id];
                            d.x = x;
                            d.y = y;
                            d.vx = vx;
                            d.vy = vy;
                            d.fx = fx;
                            d.fy = fy;
                            d.speed = speed;
                            d.step = step;
                            d.collisions = collisions;
                            d.neighbors = neighbors;
                            f.total_collisions += collisions as u64;
                        }
                        Ev::Ready { id, .. } if id < N => {
                            f.drones[id].alive = true;
                            f.drones[id].status = "ready".into();
                            f.add_log(LE::from(id, "READY"));
                        }
                        Ev::Peer { id, status, .. } if id < N => {
                            f.drones[id].status = status;
                        }
                        Ev::Log { id, msg } => {
                            f.add_log(LE::from(id, &msg));
                        }
                        Ev::Wire {
                            id,
                            dir,
                            msg_type,
                            payload,
                        } => {
                            let s = if payload.len() > 60 {
                                format!("{}..", &payload[..60])
                            } else {
                                payload
                            };
                            f.add_wire(WE {
                                id,
                                dir,
                                kind: msg_type,
                                short: s,
                            });
                        }
                        _ => {}
                    }
                }
            }
        }
        if let Ok(mut f) = self.fluid.lock() {
            f.record();
        }
        if let Ok(mut f) = self.rigid.lock() {
            f.record();
        }
    }
}

fn chart(
    ui: &mut egui::Ui,
    d1: &[f32],
    d2: &[f32],
    w: f32,
    h: f32,
    c1: egui::Color32,
    c2: egui::Color32,
) {
    let (resp, p) = ui.allocate_painter(egui::vec2(w, h), egui::Sense::hover());
    let r = resp.rect;
    p.rect_filled(r, 3.0, egui::Color32::from_rgb(13, 17, 23));
    let mx = d1.iter().chain(d2.iter()).cloned().fold(1.0f32, f32::max);
    for (d, c) in [(d1, c1), (d2, c2)] {
        if d.len() >= 2 {
            let pts: Vec<egui::Pos2> = d
                .iter()
                .enumerate()
                .map(|(i, v)| {
                    egui::pos2(
                        r.left() + i as f32 / (d.len() - 1) as f32 * r.width(),
                        r.bottom() - 2.0 - (v / mx) * (r.height() - 4.0),
                    )
                })
                .collect();
            for w in pts.windows(2) {
                p.line_segment([w[0], w[1]], egui::Stroke::new(1.2, c));
            }
        }
    }
    p.text(
        egui::pos2(r.right() - 3.0, r.top() + 2.0),
        egui::Align2::RIGHT_TOP,
        format!("{mx:.1}"),
        egui::FontId::monospace(7.0),
        egui::Color32::from_rgb(72, 79, 88),
    );
}
fn draw_canvas(
    ui: &mut egui::Ui,
    drones: &[D; N],
    pw: f32,
    ph: f32,
    grp: &[egui::Color32],
    gr: egui::Color32,
) {
    let (resp, painter) = ui.allocate_painter(egui::vec2(pw, ph), egui::Sense::hover());
    let r = resp.rect;
    painter.rect_filled(r, 4.0, egui::Color32::from_rgb(10, 12, 16));
    let gc = egui::Color32::from_rgb(20, 24, 32);
    for x in (0..600).step_by(50) {
        let px = r.left() + x as f32 / 600.0 * r.width();
        painter.line_segment(
            [egui::pos2(px, r.top()), egui::pos2(px, r.bottom())],
            egui::Stroke::new(0.3, gc),
        );
    }
    for y in (0..400).step_by(50) {
        let py = r.top() + y as f32 / 400.0 * r.height();
        painter.line_segment(
            [egui::pos2(r.left(), py), egui::pos2(r.right(), py)],
            egui::Stroke::new(0.3, gc),
        );
    }
    for (i, d) in drones.iter().enumerate() {
        if !d.alive {
            continue;
        }
        let px = r.left() + d.x / 600.0 * r.width();
        let py = r.top() + d.y / 400.0 * r.height();
        painter.circle_filled(egui::pos2(px, py), 5.0, grp[d.group % grp.len()]);
        painter.text(
            egui::pos2(px + 8.0, py),
            egui::Align2::LEFT_CENTER,
            format!("{i}"),
            egui::FontId::monospace(8.0),
            gr,
        );
    }
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _: &mut eframe::Frame) {
        self.drain();
        ctx.request_repaint();
        let g = egui::Color32::from_rgb(63, 185, 80);
        let b = egui::Color32::from_rgb(88, 166, 255);
        let r = egui::Color32::from_rgb(248, 81, 73);
        let y = egui::Color32::from_rgb(210, 168, 34);
        let gr = egui::Color32::from_rgb(110, 118, 129);
        let pur = egui::Color32::from_rgb(163, 113, 247);
        let grp = [g, b, y, r, pur];

        egui::TopBottomPanel::top("top").show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.heading(egui::RichText::new("▲ Fluid vs Rigid").color(b));
                ui.separator();
                for (label, cmd) in [
                    ("Circle", "circle 120"),
                    ("Split 3", "split 3"),
                    ("Merge", "merge"),
                    ("Flock", "flock"),
                    ("Spread", "spread 2"),
                ] {
                    if ui.button(label).clicked() {
                        self.send_cmd(cmd);
                    }
                }
                ui.separator();
                ui.label(
                    egui::RichText::new(format!("Cmd: {}", self.cmd))
                        .small()
                        .color(gr),
                );
                if let (Ok(fl), Ok(rl)) = (self.fluid.lock(), self.rigid.lock()) {
                    ui.separator();
                    ui.label(egui::RichText::new(format!("F:{}/{}", fl.alive(), N)).color(g));
                    ui.label(egui::RichText::new(format!("R:{}/{}", rl.alive(), N)).color(r));
                }
            });
        });

        egui::TopBottomPanel::bottom("btm").min_height(220.0).show(ctx,|ui|{
            ui.horizontal(|ui|{for(i,n)in["Metrics","Nodes","Logs","Wire"].iter().enumerate(){if ui.selectable_label(self.tab==i,*n).clicked(){self.tab=i;}}});
            ui.separator();
            match self.tab{
                0=>{if let(Ok(fl),Ok(rl))=(self.fluid.lock(),self.rigid.lock()){ui.horizontal(|ui|{
                    ui.vertical(|ui|{
                        ui.label(egui::RichText::new("SESSION TOTALS").small().strong().color(gr));
                        ui.label(egui::RichText::new(format!("Fluid collisions: {}",fl.total_collisions)).color(b));
                        ui.label(egui::RichText::new(format!("Rigid collisions: {}",rl.total_collisions)).color(r));
                        let s=if rl.total_collisions>0{(rl.total_collisions as i64-fl.total_collisions as i64)*100/rl.total_collisions as i64}else{0};
                        ui.label(egui::RichText::new(format!("Savings: {s}%")).color(if s>0{g}else{r}).strong());
                        ui.add_space(4.0);
                        ui.label(egui::RichText::new(format!("F stales:{} rec:{}",fl.total_stales,fl.total_recoveries)).small().color(gr));
                        ui.label(egui::RichText::new(format!("R stales:{} rec:{}",rl.total_stales,rl.total_recoveries)).small().color(gr));
                        let w=if fl.total_collisions<=rl.total_collisions{"▲ FLUID WINS"}else{"▼ RIGID WINS"};
                        ui.label(egui::RichText::new(w).color(if fl.total_collisions<=rl.total_collisions{g}else{r}).heading());
                    });ui.separator();
                    ui.vertical(|ui|{ui.label(egui::RichText::new("Collisions").small().color(gr));chart(ui,&fl.coll_h,&rl.coll_h,200.0,75.0,b,r);});ui.separator();
                    ui.vertical(|ui|{ui.label(egui::RichText::new("Avg speed").small().color(gr));chart(ui,&fl.speed_h,&rl.speed_h,200.0,75.0,b,r);});ui.separator();
                    ui.vertical(|ui|{ui.label(egui::RichText::new("Neighbors").small().color(gr));chart(ui,&fl.neigh_h,&rl.neigh_h,200.0,75.0,b,r);});
                });}}
                1=>{egui::ScrollArea::vertical().max_height(180.0).show(ui,|ui|{
                    for(is_f,fleet,col)in[(true,&self.fluid,g),(false,&self.rigid,r)]{
                        let snap=if let Ok(f)=fleet.lock(){
                            Some((f.name,f.alive(),f.ready(),f.ic(),f.drones.iter().cloned().collect::<Vec<_>>()))
                        }else{None};
                        if let Some((name,alive_c,ready_c,ic,drones))=snap{
                            ui.label(egui::RichText::new(format!("{} — {}/{N} alive  {} ready  coll:{}",name,alive_c,ready_c,ic)).color(col).strong());
                            for(i,d)in drones.iter().enumerate(){ui.horizontal(|ui|{
                                let sc=if d.alive{if d.step>0{g}else{y}}else{r};
                                ui.label(egui::RichText::new(format!("D{i}")).color(sc).strong());
                                ui.label(egui::RichText::new(format!("{:<8} step:{:<6} ({:.0},{:.0}) spd:{:.1} F:({:.2},{:.2}) coll:{} neigh:{}",d.status,d.step,d.x,d.y,d.speed,d.fx,d.fy,d.collisions,d.neighbors)).small().color(gr));
                                if d.alive{if ui.small_button("kill").clicked(){self.kill(is_f,i);}}
                                else{if ui.small_button("restart").clicked(){self.restart(is_f,i);}}
                            });}
                            ui.add_space(4.0);
                        }
                    }
                });}
                2=>{ui.horizontal(|ui|{if ui.selectable_label(self.log_filter==-1,"All").clicked(){self.log_filter=-1;}for(c,n)in[(1,"Hello"),(2,"Stale"),(3,"Recovery"),(4,"Cmd"),(5,"Kill")]{if ui.selectable_label(self.log_filter==c as i8,n).clicked(){self.log_filter=c as i8;}}});
                    ui.horizontal(|ui|{for(fleet,label,col)in[(&self.fluid,"FLUID",g),(&self.rigid,"RIGID",r)]{ui.vertical(|ui|{ui.label(egui::RichText::new(label).color(col).small());egui::ScrollArea::vertical().max_height(130.0).stick_to_bottom(true).id_salt(format!("log_{label}")).show(ui,|ui|{if let Ok(f)=fleet.lock(){for l in f.logs.iter().rev().take(50){if self.log_filter>=0&&l.cat!=self.log_filter as u8{continue;}ui.label(egui::RichText::new(&l.text).small().color(l.color()));}}});});ui.separator();}});}
                3=>{ui.horizontal(|ui|{if ui.selectable_label(self.wire_filter=="all","All").clicked(){self.wire_filter="all".into();}let types:Vec<String>={let mut t=vec![];if let Ok(f)=self.fluid.lock(){t.extend(f.wire_types.clone());}if let Ok(f)=self.rigid.lock(){for wt in&f.wire_types{if!t.contains(wt){t.push(wt.clone());}}}t};for wt in&types{if ui.selectable_label(self.wire_filter==*wt,wt).clicked(){self.wire_filter=wt.clone();}}});
                    ui.horizontal(|ui|{for(fleet,label,col)in[(&self.fluid,"FLUID",b),(&self.rigid,"RIGID",y)]{ui.vertical(|ui|{ui.label(egui::RichText::new(label).color(col).small());egui::ScrollArea::vertical().max_height(130.0).stick_to_bottom(true).id_salt(format!("wire_{label}")).show(ui,|ui|{if let Ok(f)=fleet.lock(){for w in f.wires.iter().rev().take(40){if self.wire_filter!="all"&&w.kind!=self.wire_filter{continue;}let dc=match w.dir.as_str(){"tx"=>g,"rx"=>b,_=>pur};ui.label(egui::RichText::new(format!("{} [{}] {} {}",w.dir,w.id,w.kind,w.short)).small().color(dc));}}});});ui.separator();}});}
                _=>{}
            }
        });

        egui::CentralPanel::default().show(ctx, |ui| {
            let av = ui.available_size();
            let pw = (av.x - 12.0) / 2.0;
            let ph = av.y;
            ui.horizontal(|ui| {
                ui.vertical(|ui| {
                    if let Ok(f) = self.fluid.lock() {
                        ui.label(
                            egui::RichText::new(format!(
                                "FLUID (Reynolds+Olfati-Saber)  {}/{N}  coll:{} total:{}",
                                f.alive(),
                                f.ic(),
                                f.total_collisions
                            ))
                            .color(g)
                            .small()
                            .strong(),
                        );
                        draw_canvas(ui, &f.drones, pw, ph - 18.0, &grp, gr);
                    }
                });
                ui.add_space(6.0);
                ui.vertical(|ui| {
                    if let Ok(f) = self.rigid.lock() {
                        ui.label(
                            egui::RichText::new(format!(
                                "RIGID (Khatib P-controller)  {}/{N}  coll:{} total:{}",
                                f.alive(),
                                f.ic(),
                                f.total_collisions
                            ))
                            .color(r)
                            .small()
                            .strong(),
                        );
                        draw_canvas(ui, &f.drones, pw, ph - 18.0, &grp, gr);
                    }
                });
            });
        });
    }
}

fn main() {
    eprintln!("Building node...");
    assert!(Proc::new("cargo")
        .args(["build", "-p", "node"])
        .status()
        .unwrap()
        .success());
    let bin = if std::path::Path::new("target/debug/node").exists() {
        "target/debug/node"
    } else {
        "target/release/node"
    };
    eprintln!("Starting 5 fluid + 5 rigid Vertex nodes...");
    eframe::run_native(
        "Fluid vs Rigid",
        eframe::NativeOptions {
            viewport: egui::ViewportBuilder::default()
                .with_title("Fluid vs Rigid — Tashi Vertex")
                .with_inner_size([1100.0, 780.0]),
            ..Default::default()
        },
        Box::new(move |cc| {
            cc.egui_ctx.set_visuals(egui::Visuals::dark());
            Ok(Box::new(App::new(bin.into())))
        }),
    )
    .unwrap();
}
