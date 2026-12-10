use rmk::core_traits::Runnable;
pub struct Diagnostic;
impl Runnable for Diagnostic {
    async fn run(&mut self) -> ! {
        // Prime the limiter without output. Then at most one summary group/sec,
        // including idle/stalled sender periods. Never signal input activity.
        rmk::central_rtt_diag::summary(0);
        loop {
            embassy_time::Timer::after_secs(1).await;
            rmk::central_rtt_diag::summary(defmt_rtt::DROPPED.load(core::sync::atomic::Ordering::Relaxed));
        }
    }
}
