//! Velvet keeps its existing 125 Hz, native-width PointingEvent policy.
use embassy_time::Duration;

// Awake-only health refresh; sleep itself performs no timed SPI polling.
pub(crate) const HEALTH_CHECK_INTERVAL: Duration = Duration::from_secs(1);

pub(crate) fn configured_report_interval(_: bool) -> Duration {
    Duration::from_millis(8)
}

pub(crate) fn configured_motion_axes(x: i16, y: i16) -> (i16, i16) {
    // Pin-level Pmw3610Config already supplies Velvet's swap and inversion.
    (x, y)
}

pub(crate) fn take_report_axis(_: bool, accumulated: i32) -> i16 {
    accumulated.clamp(i16::MIN as i32, i16::MAX as i32) as i16
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn velvet_native_width_and_125hz_are_preserved() {
        assert_eq!(configured_report_interval(true), Duration::from_millis(8));
        assert_eq!(take_report_axis(true, 32000), 32000);
        assert_eq!(take_report_axis(true, -32000), -32000);
        assert_eq!(take_report_axis(true, 40000), i16::MAX);
        assert_eq!(configured_motion_axes(5, -9), (5, -9));
    }
}
