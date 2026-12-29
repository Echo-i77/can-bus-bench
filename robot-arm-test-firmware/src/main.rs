//! Fixed nine-axis MIT torque bench on CAN2 FD.

#![no_std]
#![no_main]
#![forbid(unsafe_code)]

mod console;
mod schedule;
mod torque;

use can_bus_core::telemetry::TextBuf;
use can_bus_core::{App, Bus};
use dm_mc02::{FdCanRx, FdCanTx};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use firmware_common::can::{receive_fd, try_write_fd};
use firmware_common::runtime::{ControlLoop, init_board};
use firmware_common::usb::{Console, Profile, send_notice, try_send_line};
use schedule::Schedule;
use static_cell::StaticCell;

const POSITION_BITS: usize = 512;
const CONTROL_HZ: u64 = 1000;
const TELEMETRY_MS: u64 = 10;

const _: () = assert!(core::mem::size_of::<App<32>>() <= 10_000);

static APP: StaticCell<App<32>> = StaticCell::new();
static POSITION: StaticCell<TextBuf<POSITION_BITS>> = StaticCell::new();

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let board = init_board("robot-arm-test-firmware");
    let (mut can2_tx, can2_rx) = board.can2.open_fd();
    let mut watchdog = board.watchdog.open(500_000);
    watchdog.unleash();

    let mut usb = Console::start(spawner, board.usb.open(), Profile::Arm);

    let now_us = Instant::now().as_micros();
    let app = APP.init(App::<32>::new(now_us, Bus::Can2));
    torque::load_joints(app, now_us).expect("the compiled-in joint table is valid");
    let position = POSITION.init(TextBuf::new());
    let mut schedule = Schedule::new();
    send_notice(format_args!(
        "ready: 9-joint arm on CAN2 FD, MIT torque, IDs 1-9. Send START; a command is needed every 3 s."
    ));

    let mut control = ControlLoop::new(CONTROL_HZ);
    let mut last_telemetry_us = 0;

    loop {
        let (tick_start, dt_us) = control.tick().await;
        let now_us = tick_start.as_micros();

        usb.poll(app, now_us, console::handle_line, App::stop);

        service_can2(
            app,
            &mut can2_tx,
            &can2_rx,
            tick_start,
            dt_us,
            &mut schedule,
        )
        .await;

        if now_us.saturating_sub(last_telemetry_us) >= TELEMETRY_MS * 1000 {
            last_telemetry_us = now_us;
            let seq = app.seq;
            usb.send_telemetry(app, now_us, can2_rx.budget_exhaustions());

            position.clear();
            if write_positions(app, seq, now_us, &mut *position).is_ok() {
                let _ = try_send_line(position);
            }
        }

        watchdog.pet();
    }
}

async fn service_can2(
    app: &mut App<32>,
    tx: &mut FdCanTx,
    rx: &FdCanRx,
    tick_start: Instant,
    dt_us: u32,
    schedule: &mut Schedule,
) {
    for (frame, at) in receive_fd(rx) {
        app.receive(&frame, at);
    }
    if let Some(reason) = torque::guard(app, tick_start.as_micros()) {
        send_notice(format_args!("stopped: {reason}"));
    }
    let start = Instant::now();
    schedule.begin_tick(app, tick_start.as_micros(), dt_us);
    let mut work_us = start.elapsed().as_micros();
    for offset in schedule::BATCH_OFFSETS_US {
        if !schedule.pending() {
            break;
        }
        if offset != 0 {
            Timer::at(tick_start + Duration::from_micros(offset)).await;
        }
        let start = Instant::now();
        schedule.send_batch(app, offset == 0, |frame| try_write_fd(tx, frame));
        work_us += start.elapsed().as_micros();
    }
    app.note_work(dt_us, work_us.min(u64::from(u32::MAX)) as u32);
}

/// One sample of joint angles: `$P,<seq>,<t_ms>,<count>,<target0>,<angle0>,...` in radians.
fn write_positions(
    app: &App<32>,
    seq: u32,
    now_us: u64,
    out: &mut TextBuf<POSITION_BITS>,
) -> core::fmt::Result {
    use core::fmt::Write;
    write!(out, "$P,{seq},{},{}", now_us / 1000, app.count())?;
    for index in 0..app.count() {
        let target = app.position_target(index).unwrap_or(f32::NAN);
        let actual = app
            .slot(index)
            .and_then(|slot| slot.feedback(now_us))
            .map_or(f32::NAN, |feedback| feedback.position_rad);
        write!(out, ",{target:.4},{actual:.4}")?;
    }
    Ok(())
}
