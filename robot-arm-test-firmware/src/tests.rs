use super::{console, schedule::Schedule, torque};
use can_bus_core::{App, Bus, Model, telemetry::TextBuf};
use can_frame::Frame;

fn reply(app: &mut App<32>, id: u8, state: u8, speed: u8, at: u64) {
    let data = [(state << 4) | id, 0x80, 0, speed, 0x08, 0, 25, 25];
    assert!(app.receive(&Frame::from_array(0x10 + u16::from(id), data), at));
}

fn started() -> App<32> {
    let mut app = App::new(0, Bus::Can2);
    torque::load_joints(&mut app, 0).unwrap();
    let mut out = TextBuf::new();
    console::handle_line(&mut app, "START", 10, &mut out);
    assert!(!app.running);
    for id in 1..=9 {
        reply(&mut app, id, 0, 0x80, 1000);
    }
    console::handle_line(&mut app, "START", 2000, &mut out);
    assert!(app.running && !app.closed_loop);
    assert_eq!(app.config(6).unwrap().model, Model::Dm4310P);
    for id in 1..=8 {
        reply(&mut app, id, 1, 0x80, 3000);
    }
    assert_eq!(app.bench_ready(3000), Ok(false));
    reply(&mut app, 9, 1, 0x80, 3000);
    assert_eq!(torque::guard(&mut app, 3000), None);
    app
}

#[test]
fn nine_torque_frames_and_stop() {
    let mut app = started();
    let mut schedule = Schedule::new();
    schedule.begin_tick(&mut app, 4000, 1000);
    let mut count = 0;
    for first in [true, false] {
        schedule.send_batch(&mut app, first, |frame| {
            let data = frame.data();
            assert_eq!(&data[3..6], &[0, 0, 0]);
            assert_eq!(data[6] >> 4, 0);
            let raw = u16::from_be_bytes([data[6], data[7]]);
            let (scale, expected) = match count {
                0..=2 => (30.0, 5.0),
                3..=5 => (28.0, 5.0),
                6 => (12.5, 3.5),
                _ => (3.0, 0.8),
            };
            let nm = (f32::from(raw) / 4095.0 * 2.0 - 1.0) * scale;
            assert!((nm - expected).abs() < 0.016);
            count += 1;
            true
        });
    }
    assert_eq!(count, 9);
    assert!(!schedule.pending());
    console::handle_line(&mut app, "STOP", 5000, &mut TextBuf::new());
    assert!(!app.running);
}

#[test]
fn overspeed_or_missing_feedback_stops_all() {
    let mut app = started();
    reply(&mut app, 6, 1, 0xff, 4000);
    assert_eq!(torque::guard(&mut app, 4000), Some("overspeed"));
    assert!(!app.running);
    let mut app = started();
    assert!(torque::guard(&mut app, 13000).is_some());
    assert!(!app.running);
}
