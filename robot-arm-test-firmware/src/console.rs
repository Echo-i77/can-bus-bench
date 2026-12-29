//! USB commands for the fixed torque test.
use can_bus_core::telemetry::TextBuf;
use can_bus_core::{App, StartError};
use core::fmt::Write;

const BUFFER: usize = 2048;

pub fn handle_line(app: &mut App<32>, line: &str, now_us: u64, out: &mut TextBuf<BUFFER>) {
    out.clear();
    let mut words = line.split_whitespace();
    let Some(command) = words.next() else {
        return;
    };
    if command.eq_ignore_ascii_case("HELP") {
        help(out);
    } else if command.eq_ignore_ascii_case("PING") {
        app.touch_command(now_us);
        let _ = writeln!(out, "$R,pong,{}", now_us / 1000);
    } else if command.eq_ignore_ascii_case("CAPS") {
        let _ = writeln!(out, "$R,caps,2,1,2,FD,32");
    } else if command.eq_ignore_ascii_case("STATUS") {
        status(app, now_us, out);
    } else if command.eq_ignore_ascii_case("START") {
        start(app, now_us, out);
    } else if command.eq_ignore_ascii_case("STOP") {
        app.stop(now_us);
        notice(out, "stopped");
    } else {
        notice(out, "unknown command; send HELP");
    }
}

fn help(out: &mut TextBuf<BUFFER>) {
    notice(out, "commands: START STOP STATUS CAPS PING HELP");
    notice(
        out,
        "START runs fixed MIT torque until STOP or a protection trip",
    );
}

fn start(app: &mut App<32>, now_us: u64, out: &mut TextBuf<BUFFER>) {
    if app.running {
        notice(out, "already running");
        return;
    }
    if app.stopping(now_us) {
        notice(out, start_error(StartError::Stopping));
        return;
    }
    let missing = app.missing_count(now_us);
    if missing > 0 {
        let mut ids = [0u16; 32];
        let count = app.missing_ids(now_us, &mut ids);
        notice(out, "no feedback from CAN ID");
        for id in &ids[..count] {
            let _ = writeln!(out, "#   {id}");
        }
        return;
    }
    match app.start_bench(now_us) {
        Ok(()) => {
            let _ = writeln!(out, "$R,started,{}", app.count());
        }
        Err(error) => notice(out, start_error(error)),
    }
}

fn status(app: &App<32>, now_us: u64, out: &mut TextBuf<BUFFER>) {
    let _ = writeln!(
        out,
        "$R,status,2,{},{},{}",
        app.count(),
        u8::from(app.running),
        app.config_version
    );
    notice(out, "arm MIT torque v1");
    for index in 0..app.count() {
        let Some(slot) = app.slot(index) else {
            continue;
        };
        let target = app.position_target(index).unwrap_or(f32::NAN);
        let feedback = slot.feedback(now_us);
        let actual = feedback.map_or(f32::NAN, |feedback| feedback.position_rad);
        let state = feedback.map_or(0, |feedback| feedback.state);
        let _ = writeln!(
            out,
            "$R,joint,{},{},{},{:.4},{:.4},{},{}",
            index,
            slot.config.can_id,
            slot.config.model.info().key,
            target,
            actual,
            slot.age_ms(now_us),
            state
        );
    }
}

fn start_error(error: StartError) -> &'static str {
    match error {
        StartError::Stopping => "stop in progress",
        StartError::AlreadyRunning => "already running",
        StartError::NoMotors => "no motors configured",
        StartError::MissingFeedback => "a joint has not replied yet",
    }
}

fn notice(out: &mut TextBuf<BUFFER>, text: &str) {
    let _ = writeln!(out, "# {text}");
}
