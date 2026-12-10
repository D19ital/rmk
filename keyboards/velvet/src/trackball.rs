//! Velvet pin/settings/report-cadence adapter. Lifecycle lives in common.
#![allow(unexpected_cfgs)] // Shared diagnostic cfgs belong to K04, not this board.
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_nrf::gpio::{Flex, Input, Level, Output, OutputDrive, Pull};
use embassy_time::{Duration, Instant, Timer};
use rmk::core_traits::Runnable;
use rmk::driver::bitbang_spi::BitBangSpiBus;
use rmk::event::{
    Axis, AxisEvent, AxisValType, PeripheralSettingsEvent, PointingEvent, SleepStateEvent, publish_event,
};
use rmk::input_device::pmw3610::{Pmw3610, Pmw3610Config, Pmw3610Health};
use rmk::input_device::pointing::PointingDriver;
use rmk::macros::processor;

type TrackballSensor = Pmw3610<BitBangSpiBus<Output<'static>, Flex<'static>>, Output<'static>, Input<'static>>;
const DEFAULT_CPI: u16 = 1000;

fn configured_ball_cpi(_: u8) -> u16 {
    runtime_settings::ball_cpi(0)
}
#[path = "trackball_policy.rs"]
mod trackball_policy;
use trackball_policy::{HEALTH_CHECK_INTERVAL, configured_motion_axes, configured_report_interval, take_report_axis};
mod runtime_board {
    pub fn vbus_detected() -> bool {
        embassy_nrf::pac::POWER.usbregstatus().read().vbusdetect()
    }
}
#[path = "../../common/single_ball_sensor_settings.rs"]
mod runtime_settings;
#[processor(subscribe=[PeripheralSettingsEvent,SleepStateEvent])]
pub struct TrackballSettingsSync;
impl TrackballSettingsSync {
    pub fn new() -> Self {
        Self::apply(&crate::velvet_device_settings::settings_packet());
        Self
    }
    fn apply(packet: &[u8; 27]) {
        let Some(settings) = crate::velvet_pointing::standalone_settings(packet) else {
            return;
        };
        let cpi = crate::velvet_pointing::cpi_from_packet(packet).unwrap_or(DEFAULT_CPI);
        runtime_settings::apply(cpi, settings.enabled);
    }
    async fn on_peripheral_settings_event(&mut self, event: PeripheralSettingsEvent) {
        Self::apply(&event.0);
    }
    async fn on_sleep_state_event(&mut self, event: SleepStateEvent) {
        runtime_settings::set_sleeping(event.0);
    }
}
pub fn new_trackball(
    sck: embassy_nrf::Peri<'static, embassy_nrf::peripherals::P0_08>,
    sdio: embassy_nrf::Peri<'static, embassy_nrf::peripherals::P0_17>,
    cs: embassy_nrf::Peri<'static, embassy_nrf::peripherals::P0_13>,
    motion: embassy_nrf::Peri<'static, embassy_nrf::peripherals::P0_15>,
) -> Trackball {
    let sensor = Pmw3610::new(
        0,
        BitBangSpiBus::new(Output::new(sck, Level::High, OutputDrive::Standard), Flex::new(sdio)),
        Output::new(cs, Level::High, OutputDrive::Standard),
        Some(Input::new(motion, Pull::Up)),
        Pmw3610Config {
            res_cpi: 1000,
            swap_xy: true,
            invert_x: true,
            invert_y: true,
            force_awake: false,
            smart_mode: true,
        },
    );
    Trackball::new_central(sensor, 0)
}
include!("../../common/trackball_runtime.rs");
