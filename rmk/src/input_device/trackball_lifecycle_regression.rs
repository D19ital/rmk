//! Real sensor owner loop with simulated GPIO/SPI, clock and event transport.
use super::*;
use crate::test_support::test_block_on as block_on;
use core::convert::Infallible;
use embedded_hal::digital::{ErrorType, InputPin};
use embedded_hal_async::digital::Wait;
use std::cell::Cell;
thread_local! { static ATTACHED: Cell<bool> = const {Cell::new(false)}; static INITIALIZATIONS: Cell<u32> = const {Cell::new(0)}; static HEALTHY:Cell<bool> = const {Cell::new(true)}; static CPI:Cell<u16> = const {Cell::new(1000)}; static HEALTH_READS:Cell<u32> = const {Cell::new(0)}; }
pub struct Pin;
impl ErrorType for Pin {
    type Error = Infallible;
}
impl InputPin for Pin {
    fn is_high(&mut self) -> Result<bool, Infallible> {
        Ok(true)
    }
    fn is_low(&mut self) -> Result<bool, Infallible> {
        Ok(false)
    }
}
impl Wait for Pin {
    async fn wait_for_high(&mut self) -> Result<(), Infallible> {
        core::future::pending().await
    }
    async fn wait_for_low(&mut self) -> Result<(), Infallible> {
        core::future::pending().await
    }
    async fn wait_for_rising_edge(&mut self) -> Result<(), Infallible> {
        core::future::pending().await
    }
    async fn wait_for_falling_edge(&mut self) -> Result<(), Infallible> {
        core::future::pending().await
    }
    async fn wait_for_any_edge(&mut self) -> Result<(), Infallible> {
        core::future::pending().await
    }
}
pub struct Sensor {
    motion: Option<Pin>,
}
impl PointingDriver for Sensor {
    type MOTION = Pin;
    async fn init(&mut self) -> Result<(), PointingDriverError> {
        INITIALIZATIONS.with(|n| n.set(n.get() + 1));
        if ATTACHED.with(Cell::get) {
            Ok(())
        } else {
            Err(PointingDriverError::InitFailed)
        }
    }
    async fn read_motion(&mut self) -> Result<MotionData, PointingDriverError> {
        Ok(MotionData { dx: 0, dy: 0 })
    }
    fn motion_pending(&mut self) -> bool {
        false
    }
    fn motion_gpio(&mut self) -> Option<&mut Pin> {
        self.motion.as_mut()
    }
    async fn set_resolution(&mut self, cpi: u16) -> Result<(), PointingDriverError> {
        CPI.with(|v| v.set(cpi));
        Ok(())
    }
}
use crate::core_traits::Runnable;
use crate::event::publish_event;
use crate::input_device::pmw3610::Pmw3610Health;
use embassy_futures::select::{Either, Either3, select, select3};
const DEFAULT_CPI: u16 = 1000;

type TrackballSensor = Sensor;
fn configured_ball_cpi(_: u8) -> u16 {
    runtime_settings::ball_cpi(0)
}
#[path = "../../../keyboards/velvet/src/trackball_policy.rs"]
mod velvet_policy;
use velvet_policy::{HEALTH_CHECK_INTERVAL, configured_motion_axes, configured_report_interval, take_report_axis};
#[path = "../../../keyboards/k04/src/trackball/motion_pacing.rs"]
mod k04_pacing;
mod runtime_board {
    pub fn vbus_detected() -> bool {
        false
    }
}
#[path = "../../../keyboards/common/single_ball_sensor_settings.rs"]
mod runtime_settings;
impl Sensor {
    async fn configuration_health(&mut self, _: u16) -> Result<Pmw3610Health, PointingDriverError> {
        HEALTH_READS.with(|value| value.set(value.get() + 1));
        Ok(Pmw3610Health {
            product_id: 0x3e,
            observation1: 15,
            performance: 0,
            res_step: if HEALTHY.with(Cell::get) { 5 } else { 0 },
            smart_mode: 0,
            expected_performance: 0,
            expected_res_step: 5,
            expected_smart_mode: 0,
        })
    }
}
include!("../../../keyboards/common/trackball_runtime.rs");
#[test]
fn velvet_sensor_late_attachment_recovers_after_initial_retry_window() {
    block_on(async {
        runtime_settings::apply(1000, true);
        runtime_settings::set_sleeping(false);
        ATTACHED.with(|v| v.set(false));
        INITIALIZATIONS.with(|v| v.set(0));
        let mut sensor = Trackball::new_central(Sensor { motion: None }, 0);
        let scenario = async {
            Timer::after_millis(2000).await;
            assert!(INITIALIZATIONS.with(Cell::get) > 3);
            ATTACHED.with(|v| v.set(true));
            Timer::after_millis(501).await;
        };
        assert!(matches!(select(sensor.run_loop(), scenario).await, Either::Second(())));
        assert!(
            sensor.ready,
            "late attachment must retry after initial failures instead of parking permanently"
        );
    });
}

#[test]
fn velvet_sensor_sleep_noise_report_residual_and_retry_cadence_controls() {
    block_on(async {
        let mut sensor = Trackball::new_central(Sensor { motion: None }, 0);
        sensor.ready = true;
        sensor.acc_x = 1;
        sensor.acc_y = -1;
        assert!(!sensor.has_reportable_motion(true));
        assert!(sensor.has_reportable_motion(false));
        sensor.resume_from_sleep();
        assert_eq!((sensor.acc_x, sensor.acc_y), (0, 0));
        sensor.acc_x = 2;
        sensor.resume_from_sleep();
        assert_eq!(sensor.acc_x, 2);
        sensor.park_for_sleep();
        assert_eq!((sensor.acc_x, sensor.acc_y), (0, 0));
        assert!(sensor.sleep_motion_deadline.is_none());
        sensor.acc_x = 40000;
        sensor.acc_y = -40000;
        let mut reports = PointingEvent::subscriber();
        sensor.send_accumulated_motion();
        let first = reports.try_next_message_pure().expect("actual pointing publication");
        assert_eq!((first.axes[0].value, first.axes[1].value), (32767, -32768));
        assert_eq!((sensor.acc_x, sensor.acc_y), (7233, -7232));
        sensor.send_accumulated_motion();
        sensor.send_accumulated_motion();
        assert_eq!((sensor.acc_x, sensor.acc_y), (0, 0));
        let now = Instant::now();
        sensor.mark_unavailable(now);
        assert_eq!(sensor.next_probe, now + Duration::from_millis(250));
        let later = now + Duration::from_secs(10);
        sensor.mark_unavailable(later);
        assert_eq!(sensor.next_probe, later + Duration::from_secs(2));
        assert_eq!(accumulate_motion(32760, 100), (32767, 93));
        assert_eq!(accumulate_motion(-32760, -100), (-32768, 92));
    });
}
#[test]
fn velvet_sensor_health_rejection_discards_motion_and_deactivation_clears_state() {
    block_on(async {
        let mut sensor = Trackball::new_central(Sensor { motion: None }, 0);
        sensor.ready = true;
        sensor.acc_x = 64;
        sensor.acc_y = -16;
        sensor.last_vbus_detect = Some(false);
        HEALTHY.with(|v| v.set(false));
        assert!(!sensor.verify_sensor_configuration_if_needed(Instant::now()).await);
        assert!(!sensor.ready);
        assert!(sensor.recovery_pending);
        assert_eq!(sensor.recovery_count, 1);
        assert_eq!((sensor.acc_x, sensor.acc_y), (0, 0));
        assert_eq!(sensor.next_probe, Instant::now());
        sensor.reject_sensor_configuration(Instant::now(), 3, None, true);
        assert_eq!(sensor.recovery_count, 1, "one failed recovery is not two incidents");
        HEALTHY.with(|v| v.set(true));
        assert!(sensor.verify_sensor_configuration_if_needed(Instant::now()).await);
        sensor.deactivate();
        assert!(!sensor.ready);
        assert!(!sensor.recovery_pending);
        assert!(sensor.last_vbus_detect.is_none());
        assert!(sensor.unavailable_since.is_none());
    });
}

#[test]
fn velvet_sensor_real_watch_live_cpi_disable_sleep_and_wake() {
    block_on(async {
        ATTACHED.with(|v| v.set(true));
        HEALTHY.with(|v| v.set(true));
        INITIALIZATIONS.with(|v| v.set(0));
        HEALTH_READS.with(|v| v.set(0));
        runtime_settings::apply(1000, true);
        runtime_settings::set_sleeping(false);
        let mut sensor = Trackball::new_central(Sensor { motion: Some(Pin) }, 0);
        let scenario = async {
            Timer::after_millis(2).await;
            assert_eq!(INITIALIZATIONS.with(Cell::get), 1);
            runtime_settings::apply(1800, true);
            Timer::after_millis(2).await;
            assert_eq!(CPI.with(Cell::get), 1800, "idle owner wakes for live CPI");
            runtime_settings::apply(1800, false);
            Timer::after_millis(2).await;
            let before = INITIALIZATIONS.with(Cell::get);
            runtime_settings::set_sleeping(true);
            runtime_settings::apply(2000, true);
            let health = HEALTH_READS.with(Cell::get);
            Timer::after_millis(1200).await;
            assert_eq!(
                INITIALIZATIONS.with(Cell::get),
                before,
                "unavailable/disabled sensor is not probed in sleep"
            );
            assert_eq!(HEALTH_READS.with(Cell::get), health);
            runtime_settings::set_sleeping(false);
            Timer::after_millis(2).await;
            assert_eq!(CPI.with(Cell::get), 2000);
            runtime_settings::set_sleeping(true);
            Timer::after_millis(2).await;
            let health = HEALTH_READS.with(Cell::get);
            Timer::after_millis(1200).await;
            assert_eq!(
                HEALTH_READS.with(Cell::get),
                health,
                "ready MOTION sensor does not health-poll in sleep"
            );
            runtime_settings::set_sleeping(false);
            Timer::after_millis(2).await;
        };
        assert!(matches!(select(sensor.run_loop(), scenario).await, Either::Second(())));
        assert!(sensor.ready);
        assert_eq!(sensor.current_cpi, 2000);
    });
}
