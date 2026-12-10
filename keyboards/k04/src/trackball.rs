use embassy_futures::select::{Either, Either3, select, select3};
use embassy_time::{Duration, Instant, Timer};
use rmk::core_traits::Runnable;
use rmk::driver::bitbang_spi::BitBangSpiBus;
use rmk::event::{Axis, AxisEvent, AxisValType, PointingEvent, publish_event};
use rmk::input_device::pmw3610::{Pmw3610, Pmw3610Config, Pmw3610Health};
use rmk::input_device::pointing::PointingDriver;

use crate::board::{TrackballCs, TrackballMotion, TrackballPins, TrackballSck, TrackballSdio};
use crate::module_settings;

// Spelled out so the module also resolves when keyboards/phenom includes
// this file through `#[path]`.
#[path = "trackball/motion_pacing.rs"]
mod motion_pacing;
use motion_pacing::{
    LEGACY_TRANSPORT_REPORT_INTERVAL_US, LOCAL_REPORT_INTERVAL_US, SPLIT_REPORT_INTERVAL_US, take_report_axis,
};

#[cfg(all(
    feature = "production_v22",
    any(
        feature = "rtt_diag",
        feature = "usb_debug",
        feature = "usb_debug_force_ble",
        feature = "host_fixed_15ms",
        feature = "pmw_force_awake_diag",
        feature = "pmw_smart_off_diag",
        feature = "pmw_raw_600_diag",
        feature = "pmw_raw_1000_diag",
        feature = "pmw_axes_600_diag"
    )
))]
compile_error!("production_v22 cannot be combined with diagnostic or USB debug features");

#[cfg(all(feature = "pmw_force_awake_diag", feature = "pmw_smart_off_diag"))]
compile_error!("pmw_force_awake_diag and pmw_smart_off_diag are mutually exclusive diagnostics");

#[cfg(all(feature = "pmw_raw_600_diag", feature = "pmw_raw_1000_diag"))]
compile_error!("pmw_raw_600_diag and pmw_raw_1000_diag are mutually exclusive diagnostics");

#[cfg(all(
    feature = "pmw_axes_600",
    any(feature = "pmw_raw_600_diag", feature = "pmw_raw_1000_diag")
))]
compile_error!("pmw_axes_600 cannot be combined with stage-10 raw diagnostics");

#[cfg(any(feature = "pmw_raw_600_diag", feature = "pmw_axes_600"))]
const DEFAULT_CPI: u16 = 600;
#[cfg(not(any(feature = "pmw_raw_600_diag", feature = "pmw_axes_600")))]
const DEFAULT_CPI: u16 = 1000;

pub type K04Trackball = Pmw3610<BitBangSpiBus<TrackballSck, TrackballSdio>, TrackballCs, TrackballMotion>;

/// Without a MOTION pin (`pins.motion` is `None`) the sensor is polled.
pub fn new_trackball_from_pins(id: u8, pins: TrackballPins) -> K04Trackball {
    let spi = BitBangSpiBus::new(pins.sck, pins.sdio);
    let config = Pmw3610Config {
        res_cpi: DEFAULT_CPI as i16,
        swap_xy: !cfg!(feature = "pmw_axes_600"),
        invert_x: false,
        invert_y: false,
        force_awake: cfg!(feature = "pmw_force_awake_diag"),
        smart_mode: !cfg!(feature = "pmw_smart_off_diag"),
    };
    Pmw3610::new(id, spi, pins.cs, pins.motion, config)
}

#[cfg(any(feature = "pmw_raw_600_diag", feature = "pmw_axes_600_diag"))]
fn configured_ball_cpi(_device_id: u8) -> u16 {
    600
}

#[cfg(feature = "pmw_raw_1000_diag")]
fn configured_ball_cpi(_device_id: u8) -> u16 {
    1000
}

#[cfg(not(any(
    feature = "pmw_raw_600_diag",
    feature = "pmw_raw_1000_diag",
    feature = "pmw_axes_600_diag"
)))]
fn configured_ball_cpi(device_id: u8) -> u16 {
    module_settings::ball_cpi(device_id)
}

// Preserve the validated v22 recovery behavior in production: check every
// motion-affecting register once a second so a briefly disconnected module
// cannot return with reset orientation/CPI state.
#[cfg(feature = "pmw_axes_600")]
const HEALTH_CHECK_INTERVAL: Duration = Duration::from_secs(1);
#[cfg(not(feature = "pmw_axes_600"))]
const HEALTH_CHECK_INTERVAL: Duration = Duration::from_secs(60);
// v22 keeps local motion at 250 Hz, but paces the split peripheral at about
// 67 Hz. At weak RSSI, retransmissions can make notifications arrive at the
// central in bursts. Fifteen milliseconds gives every motion report two full
// 7.5 ms split connection windows, while full i16 deltas preserve the exact
// accumulated movement for the central's vector-preserving HID writer.
const LOCAL_REPORT_INTERVAL: Duration = Duration::from_micros(LOCAL_REPORT_INTERVAL_US);
const SPLIT_REPORT_INTERVAL: Duration = Duration::from_micros(SPLIT_REPORT_INTERVAL_US);
const LEGACY_TRANSPORT_REPORT_INTERVAL: Duration = Duration::from_micros(LEGACY_TRANSPORT_REPORT_INTERVAL_US);

type TrackballSensor = K04Trackball;
use crate::board as runtime_board;
use crate::module_settings as runtime_settings;

fn configured_motion_axes(x: i16, y: i16) -> (i16, i16) {
    if cfg!(feature = "pmw_axes_600") { (y, x) } else { (x, y) }
}

fn configured_report_interval(is_central: bool) -> Duration {
    if cfg!(any(feature = "production_v22", feature = "pmw_axes_600_diag")) {
        if is_central || !crate::board::PACE_SPLIT_TRACKBALL {
            LOCAL_REPORT_INTERVAL
        } else {
            SPLIT_REPORT_INTERVAL
        }
    } else if is_central
        && matches!(
            rmk::state::current_connection_status().decide_active(),
            Some(rmk::types::connection::ConnectionType::Usb)
        )
    {
        LOCAL_REPORT_INTERVAL
    } else {
        LEGACY_TRANSPORT_REPORT_INTERVAL
    }
}

include!("../../common/trackball_runtime.rs");

/// Independent timer heartbeat for diagnostic builds. If both PMW reads and
/// this task become late, the executor was delayed; if only PMW/MOTION pauses,
/// the stall is inside the sensor path.
#[cfg(feature = "rtt_diag")]
pub struct RttSchedulerProbe;

#[cfg(feature = "rtt_diag")]
impl RttSchedulerProbe {
    pub const fn new() -> Self {
        Self
    }

    async fn run_loop(&mut self) -> ! {
        #[cfg(feature = "pmw_axes_600_diag")]
        defmt::info!(
            "[RIGHT_DIAG_V22] mode=split_radio_aligned_pacing cpi=600 hardware_swap=false software_swap=true report_us=15000 split_link_us=7500 windows_per_report=2 delta=i16_full accum_min=-32768 accum_max=32767 hid_us=7500 vector=preserve health_ms=1000 smart=on force_awake=off"
        );
        #[cfg(feature = "pmw_raw_600_diag")]
        defmt::info!("[RIGHT_DIAG_V13] mode=pmw_raw_sign cpi=600 smart=on force_awake=off");
        #[cfg(feature = "pmw_raw_1000_diag")]
        defmt::info!("[RIGHT_DIAG_V13] mode=pmw_raw_sign cpi=1000 smart=on force_awake=off");
        #[cfg(feature = "pmw_smart_off_diag")]
        defmt::info!("[RIGHT_DIAG_V12] mode=pmw_optics smart=off force_awake=off");
        #[cfg(all(
            not(any(
                feature = "pmw_raw_600_diag",
                feature = "pmw_raw_1000_diag",
                feature = "pmw_axes_600_diag"
            )),
            not(feature = "pmw_smart_off_diag"),
            feature = "pmw_force_awake_diag"
        ))]
        defmt::info!("[RIGHT_DIAG_V11] mode=pmw_optics smart=on force_awake=on");
        #[cfg(all(
            not(any(
                feature = "pmw_raw_600_diag",
                feature = "pmw_raw_1000_diag",
                feature = "pmw_axes_600_diag"
            )),
            not(feature = "pmw_smart_off_diag"),
            not(feature = "pmw_force_awake_diag")
        ))]
        defmt::info!("[RIGHT_DIAG_V10] mode=pmw_optics smart=on force_awake=off");
        let mut deadline = Instant::now() + SCHEDULER_PROBE_INTERVAL;
        loop {
            Timer::at(deadline).await;
            let now = Instant::now();
            rmk::rtt_diag::record_scheduler_tick(now.duration_since(deadline).as_micros() as u32);
            deadline = now + SCHEDULER_PROBE_INTERVAL;
        }
    }
}

#[cfg(feature = "rtt_diag")]
impl Runnable for RttSchedulerProbe {
    async fn run(&mut self) -> ! {
        self.run_loop().await
    }
}
