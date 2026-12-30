use super::{console, schedule::Schedule, torque};
use can_bus_core::{App, Bus, Model, telemetry::TextBuf};
use can_frame::Frame;

fn reply(app: &mut App<32>, id: u8, state: u8, speed: u8, at: u64) {
    let data = [(state << 4) | id, 0x80, 0, speed, 0x08, 0, 25, 25];
    assert!(app.receive(&Frame::from_array(0x10 + u16::from(id), data), at));
}

fn app_model(i: usize) -> Model {
    match i {
        0..=2 => Model::Dm6248P,
        3..=5 => Model::Dm4340,
        6 => Model::Dm4310P,
        _ => Model::Dm3507,
    }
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
fn nine_speed_frames_and_stop() {
    let mut app = started();
    app.set_target_all(10.0, 3000);
    let mut schedule = Schedule::new();
    schedule.begin_tick(&mut app, 4000, 1000);
    let mut count = 0;
    for first in [true, false] {
        schedule.send_batch(&mut app, first, |frame| {
            let data = frame.data();
            let raw_v = u16::from(data[2]) * 16 + u16::from(data[3] >> 4);
            let raw_kd = u16::from(data[5]) * 16 + u16::from(data[6] >> 4);
            assert_eq!((data[3] & 15, data[4]), (0, 0));
            assert_eq!((data[6] & 15, data[7]), (8, 0));
            let info = app_model(count).info();
            let v = (f32::from(raw_v) / 4095.0 * 2.0 - 1.0) * info.default_v_max_rad_s;
            assert!((v - core::f32::consts::TAU / 6.0).abs() < 0.013);
            let kd = f32::from(raw_kd) * 5.0 / 4095.0;
            let limit = [8., 8., 8., 8., 8., 8., 3.5, 0.8, 0.8][count];
            assert!(kd > 0. && kd * (info.default_v_max_rad_s + 1.06) < limit);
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
    assert_eq!(torque::guard(&mut app, 4000), Some((6, "overspeed")));
    assert!(!app.running);
    let mut app = started();
    assert!(torque::guard(&mut app, 13000).is_some());
    assert!(!app.running);
}

#[test]
fn sustained_batches_cover_all_ids_once_and_stop_discards_backlog() {
    let mut app = started();
    let mut schedule = Schedule::new();
    for tick in 4..1004 {
        let now = tick * 1000;
        for id in 1..=9 {
            reply(&mut app, id, 1, 0x80, now);
        }
        assert_eq!(torque::guard(&mut app, now), None);
        schedule.begin_tick(&mut app, now, 1000);
        let mut seen = [0; 9];
        for offset in super::schedule::BATCH_OFFSETS_US {
            schedule.send_batch(&mut app, offset == 0, |frame| {
                seen[usize::from(frame.id()) - 1] += 1;
                true
            });
        }
        assert_eq!(seen, [1; 9]);
    }
    schedule.begin_tick(&mut app, 1_004_000, 1000);
    schedule.send_batch(&mut app, true, |_| false);
    assert!(schedule.pending());
    app.stop(1_005_000);
    schedule.begin_tick(&mut app, 1_005_000, 1000);
    let mut disabled = 0;
    for offset in super::schedule::BATCH_OFFSETS_US {
        schedule.send_batch(&mut app, offset == 0, |frame| {
            if frame.data()[7] == 0xfd {
                disabled += 1;
            } else {
                assert_eq!(frame.data()[6] & 0xf, 8);
                assert_eq!(frame.data()[7], 0);
            }
            true
        });
    }
    assert_eq!(disabled, 9);
}
