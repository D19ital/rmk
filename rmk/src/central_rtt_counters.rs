use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, Ordering::Relaxed};
pub struct RateLimit {
    started: AtomicBool,
    last: AtomicU32,
}
impl RateLimit {
    pub const fn new() -> Self {
        Self {
            started: AtomicBool::new(false),
            last: AtomicU32::new(0),
        }
    }
    /// A single summary owner calls this; wrapping milliseconds are intentional.
    pub fn due(&self, now: u32) -> bool {
        if !self.started.swap(true, Relaxed) {
            self.last.store(now, Relaxed);
            return false;
        }
        let last = self.last.load(Relaxed);
        if now.wrapping_sub(last) < 1000 {
            return false;
        }
        self.last.store(now, Relaxed);
        true
    }
}

#[derive(Default, Debug)]
pub struct Snapshot {
    pub reads: u32,
    pub read_us: u32,
    pub publishes: u32,
    pub processed: u32,
    pub sensor_errors: u32,
    pub usb_enqueued: u32,
    pub ble_enqueued: u32,
    pub dequeued: u32,
    pub queue_us: u32,
    pub merged: u32,
    pub chunks: u32,
    pub residual_x: u32,
    pub residual_y: u32,
    pub enqueued: u32,
    pub aborted: u32,
    pub full: u32,
    pub enqueue_us: u32,
    pub queue_high: u32,
    pub starts: u32,
    pub completions: u32,
    pub inflight: u32,
    pub residence_us: u32,
    pub interval_us: u32,
    pub latency: u32,
    pub errors: u32,
    pub cancelled: u32,
    pub send_us: u32,
    pub raw_x: i32,
    pub raw_y: i32,
    pub pub_x: i32,
    pub pub_y: i32,
    pub sent_x: i32,
    pub sent_y: i32,
}
/// Approximate interval totals: each field is independent, not a transaction.
/// Only the once-per-second summary owner may drain a snapshot.
pub struct Counters {
    rate: RateLimit,
    reads: AtomicU32,
    read_us: AtomicU32,
    publishes: AtomicU32,
    processed: AtomicU32,
    sensor_errors: AtomicU32,
    usb_enqueued: AtomicU32,
    ble_enqueued: AtomicU32,
    dequeued: AtomicU32,
    queue_us: AtomicU32,
    merged: AtomicU32,
    chunks: AtomicU32,
    residual_x: AtomicU32,
    residual_y: AtomicU32,
    enqueued: AtomicU32,
    aborted: AtomicU32,
    full: AtomicU32,
    enqueue_us: AtomicU32,
    queue_high: AtomicU32,
    starts: AtomicU32,
    completions: AtomicU32,
    inflight: AtomicU32,
    residence_us: AtomicU32,
    interval_us: AtomicU32,
    latency: AtomicU32,
    errors: AtomicU32,
    cancelled: AtomicU32,
    send_us: AtomicU32,
    raw_x: AtomicI32,
    raw_y: AtomicI32,
    pub_x: AtomicI32,
    pub_y: AtomicI32,
    sent_x: AtomicI32,
    sent_y: AtomicI32,
}
impl Counters {
    pub const fn new() -> Self {
        Self {
            rate: RateLimit::new(),
            reads: AtomicU32::new(0),
            read_us: AtomicU32::new(0),
            publishes: AtomicU32::new(0),
            processed: AtomicU32::new(0),
            sensor_errors: AtomicU32::new(0),
            usb_enqueued: AtomicU32::new(0),
            ble_enqueued: AtomicU32::new(0),
            dequeued: AtomicU32::new(0),
            queue_us: AtomicU32::new(0),
            merged: AtomicU32::new(0),
            chunks: AtomicU32::new(0),
            residual_x: AtomicU32::new(0),
            residual_y: AtomicU32::new(0),
            enqueued: AtomicU32::new(0),
            aborted: AtomicU32::new(0),
            full: AtomicU32::new(0),
            enqueue_us: AtomicU32::new(0),
            queue_high: AtomicU32::new(0),
            starts: AtomicU32::new(0),
            completions: AtomicU32::new(0),
            inflight: AtomicU32::new(0),
            residence_us: AtomicU32::new(0),
            interval_us: AtomicU32::new(0),
            latency: AtomicU32::new(0),
            errors: AtomicU32::new(0),
            cancelled: AtomicU32::new(0),
            send_us: AtomicU32::new(0),
            raw_x: AtomicI32::new(0),
            raw_y: AtomicI32::new(0),
            pub_x: AtomicI32::new(0),
            pub_y: AtomicI32::new(0),
            sent_x: AtomicI32::new(0),
            sent_y: AtomicI32::new(0),
        }
    }
    pub fn snapshot(&self, now: u32) -> Option<Snapshot> {
        if !self.rate.due(now) {
            return None;
        }
        Some(Snapshot {
            reads: self.reads.swap(0, Relaxed),
            read_us: self.read_us.swap(0, Relaxed),
            publishes: self.publishes.swap(0, Relaxed),
            processed: self.processed.swap(0, Relaxed),
            sensor_errors: self.sensor_errors.swap(0, Relaxed),
            usb_enqueued: self.usb_enqueued.swap(0, Relaxed),
            ble_enqueued: self.ble_enqueued.swap(0, Relaxed),
            dequeued: self.dequeued.swap(0, Relaxed),
            queue_us: self.queue_us.swap(0, Relaxed),
            merged: self.merged.swap(0, Relaxed),
            chunks: self.chunks.swap(0, Relaxed),
            residual_x: self.residual_x.swap(0, Relaxed),
            residual_y: self.residual_y.swap(0, Relaxed),
            enqueued: self.enqueued.swap(0, Relaxed),
            aborted: self.aborted.swap(0, Relaxed),
            full: self.full.swap(0, Relaxed),
            enqueue_us: self.enqueue_us.swap(0, Relaxed),
            queue_high: self.queue_high.swap(0, Relaxed),
            starts: self.starts.swap(0, Relaxed),
            completions: self.completions.swap(0, Relaxed),
            inflight: self.inflight.load(Relaxed),
            residence_us: self.residence_us.swap(0, Relaxed),
            interval_us: self.interval_us.load(Relaxed),
            latency: self.latency.load(Relaxed),
            errors: self.errors.swap(0, Relaxed),
            cancelled: self.cancelled.swap(0, Relaxed),
            send_us: self.send_us.swap(0, Relaxed),
            raw_x: self.raw_x.swap(0, Relaxed),
            raw_y: self.raw_y.swap(0, Relaxed),
            pub_x: self.pub_x.swap(0, Relaxed),
            pub_y: self.pub_y.swap(0, Relaxed),
            sent_x: self.sent_x.swap(0, Relaxed),
            sent_y: self.sent_y.swap(0, Relaxed),
        })
    }
    pub fn sensor(&self, x: i16, y: i16, us: u32) {
        self.reads.fetch_add(1, Relaxed);
        self.raw_x.fetch_add(i32::from(x), Relaxed);
        self.raw_y.fetch_add(i32::from(y), Relaxed);
        self.read_us.fetch_max(us, Relaxed);
    }
    pub fn publish(&self, x: i16, y: i16) {
        self.publishes.fetch_add(1, Relaxed);
        self.pub_x.fetch_add(i32::from(x), Relaxed);
        self.pub_y.fetch_add(i32::from(y), Relaxed);
    }
    pub fn processor(&self) {
        self.processed.fetch_add(1, Relaxed);
    }
    pub fn sensor_error(&self) {
        self.sensor_errors.fetch_add(1, Relaxed);
    }
    pub fn route(&self, usb: bool) {
        if usb { &self.usb_enqueued } else { &self.ble_enqueued }.fetch_add(1, Relaxed);
    }
    pub fn dequeue(&self, us: u32) {
        self.dequeued.fetch_add(1, Relaxed);
        self.queue_us.fetch_max(us, Relaxed);
    }
    pub fn backlog(&self, merged: u32, chunk: bool, x: i32, y: i32) {
        self.merged.fetch_add(merged, Relaxed);
        self.chunks.fetch_add(u32::from(chunk), Relaxed);
        self.residual_x.fetch_max(x.unsigned_abs(), Relaxed);
        self.residual_y.fetch_max(y.unsigned_abs(), Relaxed);
    }
    pub fn enqueue(&self, depth: usize, full: u32, us: u32, ok: bool) {
        if ok { &self.enqueued } else { &self.aborted }.fetch_add(1, Relaxed);
        self.full.fetch_add(full, Relaxed);
        self.enqueue_us.fetch_max(us, Relaxed);
        self.queue_high.fetch_max(depth as u32, Relaxed);
    }
    pub fn start(&self, age: u32, depth: usize) {
        self.starts.fetch_add(1, Relaxed);
        self.inflight.fetch_add(1, Relaxed);
        self.residence_us.fetch_max(age, Relaxed);
        self.queue_high.fetch_max(depth as u32, Relaxed);
    }
    pub fn host(&self, interval: u32, latency: u32) {
        self.interval_us.store(interval, Relaxed);
        self.latency.store(latency, Relaxed);
    }
    pub fn complete(&self, us: u32, error: bool, x: i16, y: i16) {
        self.completions.fetch_add(1, Relaxed);
        self.errors.fetch_add(u32::from(error), Relaxed);
        self.inflight.fetch_sub(1, Relaxed);
        self.send_us.fetch_max(us, Relaxed);
        // Sum completed attempts, including reported errors; errors are separate.
        self.sent_x.fetch_add(i32::from(x), Relaxed);
        self.sent_y.fetch_add(i32::from(y), Relaxed);
    }
    pub fn cancel(&self) {
        self.cancelled.fetch_add(1, Relaxed);
        self.inflight.fetch_sub(1, Relaxed);
    }
}
