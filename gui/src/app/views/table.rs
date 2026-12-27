use crate::app::GuiApp;
use crate::theme;
use can_bus_core::{Bus, ControlMode, Family, protocol::dm};
use eframe::egui::{self, RichText};

impl GuiApp {
    pub(super) fn table_ui(&mut self, ui: &mut egui::Ui) {
        theme::section(ui, "Motors", |ui| {
            let palette = theme::Palette::of(ui.visuals());
            ui.set_min_height(ui.available_height());
            let buses: Vec<Bus> = self.enabled.iter().collect();
            egui::ScrollArea::both()
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    egui::Grid::new("motor_table")
                        .num_columns(13)
                        .striped(true)
                        .spacing([4.0, 3.0])
                        .show(ui, |ui| {
                            for heading in [
                                "Bus", "#", "ID", "Model", "State", "Target", "Actual", "Error",
                                "I", "C", "Age", "Loss", "Acc",
                            ] {
                                ui.label(
                                    RichText::new(heading)
                                        .strong()
                                        .size(12.0)
                                        .color(palette.primary_text),
                                );
                            }
                            ui.end_row();
                            for bus in buses {
                                let state = self.state(bus);
                                let sample = state.latest.clone().unwrap_or_default();
                                for (index, entry) in state.motors.iter().enumerate() {
                                    let motor =
                                        sample.motors.get(index).copied().unwrap_or_default();
                                    let text = |value: String| {
                                        RichText::new(value)
                                            .monospace()
                                            .size(12.0)
                                            .color(palette.secondary_text)
                                    };
                                    ui.label(text(bus.key().to_string()));
                                    ui.label(text(format!("{}", index + 1)));
                                    ui.label(text(entry.can_id.to_string()));
                                    ui.label(text(entry.model.info().key.to_string()));
                                    let status = if entry.model.info().family != Family::Dm
                                        || entry.mode == ControlMode::DmMultiCurrent
                                        || state.confirmed_version != Some(sample.config_version)
                                        || state.config_dirty
                                        || state
                                            .last_sample
                                            .is_none_or(|at| at.elapsed().as_millis() > 100)
                                        || index >= sample.motors.len()
                                        || u64::from(motor.age)
                                            >= can_bus_core::app::FEEDBACK_TIMEOUT_MS
                                    {
                                        "--"
                                    } else {
                                        match motor.state {
                                            0 => "Disabled",
                                            1 => "Enabled",
                                            code => dm::fault_name(code).unwrap_or("Unknown"),
                                        }
                                    };
                                    ui.label(text(status.into()).color(
                                        if status == "--" || status == "Enabled" {
                                            palette.secondary_text
                                        } else {
                                            palette.warning
                                        },
                                    ));
                                    ui.label(text(format!("{:.1}", motor.target)));
                                    ui.label(text(format!("{:.1}", motor.actual)));
                                    let error = motor.target - motor.actual;
                                    ui.label(text(format!("{error:+.1}")));
                                    ui.label(text(format!("{:.2}", motor.current)));
                                    ui.label(text(format!("{}", motor.temp)));
                                    let age =
                                        if index < sample.motors.len() && motor.age != u16::MAX {
                                            format!("{}", motor.age)
                                        } else {
                                            "--".into()
                                        };
                                    let age_color = if motor.age > 50 {
                                        palette.warning
                                    } else {
                                        palette.secondary_text
                                    };
                                    ui.label(text(age).color(age_color));
                                    let loss = motor.loss as f32 / 10.0;
                                    ui.label(text(format!("{loss:.1} %")).color(if loss > 0.0 {
                                        palette.warning
                                    } else {
                                        palette.secondary_text
                                    }));
                                    ui.label(text(format!(
                                        "{:.0} %",
                                        motor.accuracy as f32 / 10.0
                                    )));
                                    ui.end_row();
                                }
                            }
                        });
                });
        });
    }
}
