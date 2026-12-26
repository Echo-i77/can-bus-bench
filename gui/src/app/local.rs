//! Opt-in, same-user commands. Only the GUI thread touches app or serial state.
use super::{Bus, GuiApp};
use serde_json::{Value, json};
use std::{
    fs,
    io::{self, BufRead, BufReader, Read, Write},
    os::unix::{
        fs::DirBuilderExt,
        net::{UnixListener, UnixStream},
    },
    path::PathBuf,
    sync::mpsc,
    time::{Duration, Instant},
};

struct Request {
    line: String,
    sent: Instant,
    reply: mpsc::Sender<Value>,
}

pub(super) struct Endpoint {
    pub path: PathBuf,
    inbox: mpsc::Receiver<Request>,
}

impl Drop for Endpoint {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.path);
        if let Some(dir) = self.path.parent() {
            let _ = fs::remove_dir(dir);
        }
    }
}

impl Endpoint {
    pub fn bind(ctx: eframe::egui::Context) -> io::Result<Self> {
        let home = std::env::var_os("HOME").ok_or_else(|| io::Error::other("missing HOME"))?;
        let dir = PathBuf::from(home).join(format!(".can-bus-{}", std::process::id()));
        fs::DirBuilder::new().mode(0o700).create(&dir)?;
        let path = dir.join("control.sock");
        let (tx, inbox) = mpsc::sync_channel(1);
        let endpoint = Self { path, inbox };
        let listener = UnixListener::bind(&endpoint.path)?;
        std::thread::Builder::new()
            .name("local-control".into())
            .spawn(move || {
                for stream in listener.incoming().flatten() {
                    let _ = serve(stream, &tx, &ctx);
                }
            })?;
        Ok(endpoint)
    }
}

fn serve(
    mut stream: UnixStream,
    tx: &mpsc::SyncSender<Request>,
    ctx: &eframe::egui::Context,
) -> io::Result<()> {
    let timeout = Duration::from_secs(2);
    stream.set_read_timeout(Some(timeout))?;
    stream.set_write_timeout(Some(timeout))?;
    let mut line = String::new();
    BufReader::new((&stream).take(256)).read_line(&mut line)?;
    if !line.ends_with('\n') {
        return Err(io::Error::other("expected short command line"));
    }
    let (reply, rx) = mpsc::channel();
    tx.try_send(Request {
        line,
        sent: Instant::now(),
        reply,
    })
    .map_err(|_| io::Error::other("busy"))?;
    ctx.send_viewport_cmd(eframe::egui::ViewportCommand::RequestPaintWhileHidden);
    ctx.request_repaint();
    let response = rx
        .recv_timeout(timeout)
        .map_err(|_| io::Error::other("GUI timeout"))?;
    writeln!(stream, "{response}")
}

impl GuiApp {
    pub(super) fn poll_local(&mut self) {
        let Some(req) = self.local.as_ref().and_then(|e| e.inbox.try_recv().ok()) else {
            return;
        };
        if req.sent.elapsed() >= Duration::from_secs(1) {
            return;
        }
        let result = self
            .local_command(req.line.trim())
            .unwrap_or_else(|e| json!({"error":e}));
        let _ = req.reply.send(result);
    }

    fn local_command(&mut self, line: &str) -> Result<Value, String> {
        if line == "status" {
            let buses = Bus::ALL.map(|b| {
                let s = self.state(b);
                let motors = s
                    .motors
                    .iter()
                    .map(|m| {
                        json!({
                            "id":m.can_id, "master":m.master_id, "model":m.model.info().key,
                            "mode":m.mode.key(), "mit_kp":m.mit_kp, "mit_kd":m.mit_kd,
                            "open":m.open, "target":m.target, "limit":m.limit,
                            "p_max":m.p_max, "v_max":m.v_max, "t_max":m.t_max
                        })
                    })
                    .collect::<Vec<_>>();
                let sample = s.latest.as_ref().map(|v| {
                    let slots = v
                        .motors
                        .iter()
                        .map(|m| {
                            json!({
                                "rpm":m.actual, "age_ms":m.age, "loss_permille":m.loss,
                                "state":m.state, "torque":m.torque, "temp":m.temp
                            })
                        })
                        .collect::<Vec<_>>();
                    json!({
                        "version":v.config_version, "count":v.count, "running":v.running,
                        "tec":v.tec, "bus_off":v.bus_off, "error_passive":v.error_passive,
                        "load_permille":v.load, "slots":slots, "seq":v.seq
                    })
                });
                json!({
                    "bus":b.key(), "enabled":self.enabled.contains(b), "closed_loop":s.closed_loop,
                    "dirty":s.config_dirty, "confirmed":s.confirmed_version, "motors":motors,
                    "sample":sample, "sample_age_ms":s.last_sample.map(|t|t.elapsed().as_millis())
                })
            });
            return Ok(json!({
                "sim":self.sim, "connected":self.link.is_some(), "port":self.port,
                "pending":self.config.is_some(), "profile":self.profile_name, "buses":buses
            }));
        }
        if self.arm_mode || self.config.is_some() || self.custom.is_some() {
            return Err("busy or arm mode".into());
        }
        if !self.sim
            && (self.buses.iter().any(|s| s.running)
                || (self.link.is_some()
                    && self.enabled.iter().any(|b| {
                        self.state(b)
                            .last_sample
                            .is_none_or(|t| t.elapsed() > Duration::from_millis(500))
                    })))
        {
            return Err("requires fresh stopped telemetry".into());
        }
        if let Some(name) = line.strip_prefix("load ") {
            self.try_load_profile(name)?;
            self.profile_name = name.into();
            self.show_motors = true;
            return Ok(json!({"loaded":name}));
        }
        if line == "apply" && !self.sim && self.link.is_some() && self.protocol_version >= 2 {
            self.request_config(false);
            if self.config.is_some() {
                return Ok(json!({"queued":true}));
            }
        }
        Err("unsupported or unavailable command".into())
    }
}

#[test]
fn excludes_motion_and_invalid_profiles() {
    let mut app = GuiApp::with_ports(vec![], false, true);
    for line in ["START", "apply", "load ../x", "load ", "OPEN ALL 1"] {
        assert!(app.local_command(line).is_err());
    }
    assert_eq!(
        app.local_command("status").unwrap()["buses"][0]["motors"]
            .as_array()
            .unwrap()
            .len(),
        3
    );
}
