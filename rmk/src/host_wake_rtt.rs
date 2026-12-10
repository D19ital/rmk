//! Opt-in host-policy observations, not acknowledgements from the peer.
//! Cumulative wrapping totals and last values; independent relaxed atomics make
//! snapshots approximate, not a transaction or request/event correlation.
use core::sync::atomic::{AtomicU32, Ordering::Relaxed};

#[derive(Debug, Default)]
pub struct Snapshot {
    pub activity: u32,
    pub context: u32,
    pub requests: u32,
    pub local_ok: u32,
    pub local_false: u32,
    pub cancelled: u32,
    pub pending: u32,
    pub requested: [u32; 6],
    pub applied: u32,
    pub observed: [u32; 3],
    pub activity_ms: u32,
    pub request_ms: u32,
    pub result_ms: u32,
    pub applied_ms: u32,
    pub phase_requests: [u32; 3],
    pub confirmed: u32,
    pub failed: u32,
    pub retries: u32,
}

pub struct Observations {
    activity: AtomicU32,
    context: AtomicU32,
    requests: AtomicU32,
    local_ok: AtomicU32,
    local_false: AtomicU32,
    cancelled: AtomicU32,
    pending: AtomicU32,
    requested: [AtomicU32; 6],
    applied: AtomicU32,
    observed: [AtomicU32; 3],
    applied_ms: AtomicU32,
    activity_ms: AtomicU32,
    request_ms: AtomicU32,
    result_ms: AtomicU32,
    phase_requests: [AtomicU32; 3],
    confirmed: AtomicU32,
    failed: AtomicU32,
    retries: AtomicU32,
}
pub static OBS: Observations = Observations {
    activity: AtomicU32::new(0),
    context: AtomicU32::new(0),
    requests: AtomicU32::new(0),
    local_ok: AtomicU32::new(0),
    local_false: AtomicU32::new(0),
    cancelled: AtomicU32::new(0),
    pending: AtomicU32::new(0),
    requested: [const { AtomicU32::new(0) }; 6],
    applied: AtomicU32::new(0),
    observed: [const { AtomicU32::new(0) }; 3],
    applied_ms: AtomicU32::new(0),
    activity_ms: AtomicU32::new(0),
    request_ms: AtomicU32::new(0),
    result_ms: AtomicU32::new(0),
    phase_requests: [const { AtomicU32::new(0) }; 3],
    confirmed: AtomicU32::new(0),
    failed: AtomicU32::new(0),
    retries: AtomicU32::new(0),
};
fn now_ms() -> u32 {
    embassy_time::Instant::now().as_millis() as u32
}
impl Observations {
    /// Phase 0 bootstrap, 1 meaningful-input wake, 2 Vial wake. Independent
    /// totals are observations, not request/event correlation.
    pub fn attempt(&self, phase: u8, attempt: u8) {
        if let Some(total) = self.phase_requests.get(usize::from(phase)) {
            total.fetch_add(1, Relaxed);
        }
        if attempt > 1 {
            self.retries.fetch_add(1, Relaxed);
        }
    }
    pub fn confirmation(&self, confirmed: bool) {
        if confirmed { &self.confirmed } else { &self.failed }.fetch_add(1, Relaxed);
    }
    /// Called only after a non-suspend input is consumed by the connected host
    /// policy. Context bits: idle=0, Vial-active=1, transport=2.. (0 none,
    /// 1 USB, 2 BLE). No additional input notification is generated.
    pub fn activity(&self, idle: bool, vial: bool, transport: u32) {
        self.context
            .store(u32::from(idle) | (u32::from(vial) << 1) | (transport << 2), Relaxed);
        self.activity_ms.store(now_ms(), Relaxed);
        self.activity.fetch_add(1, Relaxed);
    }
    /// Only a controller ConnectionParamsUpdated event calls this. It is not
    /// attributed to the last local request: the host may update independently.
    pub fn applied(&self, observed: [u32; 3]) {
        for (field, value) in self.observed.iter().zip(observed) {
            field.store(value, Relaxed);
        }
        self.applied_ms.store(now_ms(), Relaxed);
        self.applied.fetch_add(1, Relaxed);
    }
    pub fn snapshot(&self) -> Snapshot {
        Snapshot {
            activity: self.activity.load(Relaxed),
            context: self.context.load(Relaxed),
            requests: self.requests.load(Relaxed),
            local_ok: self.local_ok.load(Relaxed),
            local_false: self.local_false.load(Relaxed),
            cancelled: self.cancelled.load(Relaxed),
            pending: self.pending.load(Relaxed),
            requested: core::array::from_fn(|i| self.requested[i].load(Relaxed)),
            applied: self.applied.load(Relaxed),
            observed: core::array::from_fn(|i| self.observed[i].load(Relaxed)),
            applied_ms: self.applied_ms.load(Relaxed),
            activity_ms: self.activity_ms.load(Relaxed),
            request_ms: self.request_ms.load(Relaxed),
            result_ms: self.result_ms.load(Relaxed),
            phase_requests: core::array::from_fn(|i| self.phase_requests[i].load(Relaxed)),
            confirmed: self.confirmed.load(Relaxed),
            failed: self.failed.load(Relaxed),
            retries: self.retries.load(Relaxed),
        }
    }
}

/// The wake request's local helper may return false or be dropped while waiting
/// for the HCI mutex/controller/retry. None of these means peer acceptance.
#[must_use]
pub struct WakeRequest {
    finished: bool,
}
impl WakeRequest {
    /// min/max interval us, latency, supervision us, min/max event length us.
    pub fn new(requested: [u32; 6]) -> Self {
        for (field, value) in OBS.requested.iter().zip(requested) {
            field.store(value, Relaxed);
        }
        OBS.request_ms.store(now_ms(), Relaxed);
        OBS.requests.fetch_add(1, Relaxed);
        OBS.pending.fetch_add(1, Relaxed);
        Self { finished: false }
    }
    pub fn complete(mut self, local_result: bool) {
        if local_result { &OBS.local_ok } else { &OBS.local_false }.fetch_add(1, Relaxed);
        OBS.result_ms.store(now_ms(), Relaxed);
        OBS.pending.fetch_sub(1, Relaxed);
        self.finished = true;
    }
}
impl Drop for WakeRequest {
    fn drop(&mut self) {
        if !self.finished {
            OBS.cancelled.fetch_add(1, Relaxed);
            OBS.result_ms.store(now_ms(), Relaxed);
            OBS.pending.fetch_sub(1, Relaxed);
        }
    }
}
