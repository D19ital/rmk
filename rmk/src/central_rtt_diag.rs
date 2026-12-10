//! Opt-in observation only; producers never print or block on diagnostics.
#[path = "central_rtt_counters.rs"]
mod counters;
pub use counters::Counters;
pub static COUNTERS: Counters = Counters::new();
#[path = "host_wake_rtt.rs"]
pub(crate) mod host_wake;
use host_wake::OBS;

/// Single board task owns snapshots. Producers only update relaxed atomics.
/// Six bounded records per second, never one record per packet.
/// CTR4 totals are cumulative; tuple/time fields are last observations, not
/// proof that a controller event belongs to the last locally submitted request.
pub fn summary(dropped: u32) -> bool {
    let Some(s) = COUNTERS.snapshot(embassy_time::Instant::now().as_millis() as u32) else {
        return false;
    };
    defmt::info!(
        "[CTR3 sensor] n={} xy=({}, {}) max_us={} errors={} pub={} xy=({}, {}) processor_out={}",
        s.reads,
        s.raw_x,
        s.raw_y,
        s.read_us,
        s.sensor_errors,
        s.publishes,
        s.pub_x,
        s.pub_y,
        s.processed
    );
    defmt::info!(
        "[CTR3 queue] ok={} abort={} usb={} ble={} full={} wait_us={} high={} out={} residence_us={}",
        s.enqueued,
        s.aborted,
        s.usb_enqueued,
        s.ble_enqueued,
        s.full,
        s.enqueue_us,
        s.queue_high,
        s.dequeued,
        s.queue_us
    );
    defmt::info!(
        "[CTR3 BLE] start={} complete={} errors={} cancel={} inflight={} send_us={} producer_age_us={} xy=({}, {})",
        s.starts,
        s.completions,
        s.errors,
        s.cancelled,
        s.inflight,
        s.send_us,
        s.residence_us,
        s.sent_x,
        s.sent_y
    );
    defmt::info!(
        "[CTR3 backlog] merged={} residual_chunks={} residual_max=({}, {}) interval_us={} latency={} rtt_drops={}",
        s.merged,
        s.chunks,
        s.residual_x,
        s.residual_y,
        s.interval_us,
        s.latency,
        dropped
    );
    let h = OBS.snapshot();
    defmt::info!(
        "[CTR4 wake] activity={} context={} requests={} ok={} false={} cancel={} pending={} activity_ms={} request_ms={} result_ms={} phase=({}, {}, {}) confirmed={} failed={} retry={}",
        h.activity,
        h.context,
        h.requests,
        h.local_ok,
        h.local_false,
        h.cancelled,
        h.pending,
        h.activity_ms,
        h.request_ms,
        h.result_ms,
        h.phase_requests[0],
        h.phase_requests[1],
        h.phase_requests[2],
        h.confirmed,
        h.failed,
        h.retries
    );
    defmt::info!(
        "[CTR4 params] requested=({}, {}, {}, {}, {}, {}) applied={} observed=({}, {}, {}) applied_ms={}",
        h.requested[0],
        h.requested[1],
        h.requested[2],
        h.requested[3],
        h.requested[4],
        h.requested[5],
        h.applied,
        h.observed[0],
        h.observed[1],
        h.observed[2],
        h.applied_ms
    );
    true
}

/// GATT worker owns one session; unknown parameters are zero until observed.
pub struct HostSession;
impl HostSession {
    pub fn new(interval: u32, latency: u32) -> Self {
        COUNTERS.host(interval, latency);
        Self
    }
}
impl Drop for HostSession {
    fn drop(&mut self) {
        COUNTERS.host(0, 0);
    }
}

/// Dropping an in-progress notification is cancellation, never completion.
#[must_use]
pub struct SendGuard {
    began: embassy_time::Instant,
    finished: bool,
}
impl SendGuard {
    pub fn new(age_us: u32, queued: usize) -> Self {
        COUNTERS.start(age_us, queued);
        Self {
            began: embassy_time::Instant::now(),
            finished: false,
        }
    }
    pub fn complete(mut self, ok: bool, report: &crate::hid::Report) {
        let (x, y) = match report {
            crate::hid::Report::MouseReport(m) => (m.x, m.y),
            _ => (0, 0),
        };
        COUNTERS.complete(
            embassy_time::Instant::now().duration_since(self.began).as_micros() as u32,
            !ok,
            x,
            y,
        );
        self.finished = true;
    }
}
impl Drop for SendGuard {
    fn drop(&mut self) {
        if !self.finished {
            COUNTERS.cancel();
        }
    }
}
