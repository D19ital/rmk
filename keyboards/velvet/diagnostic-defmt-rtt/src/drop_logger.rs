//! Opt-in whole-frame-drop, nonblocking defmt RTT backend for this diagnostic only.
//! Selected only by whole-frame-drop; the default module retains upstream behavior.
//! Probe-written blocking flags are deliberately ignored. flush is a no-op.
use core::{
    cell::UnsafeCell,
    sync::atomic::{AtomicBool, AtomicU32, Ordering},
};
#[path = "rtt_frame.rs"]
mod rtt_frame;
const SIZE: usize = 4096;
#[repr(C)]
struct Channel {
    name: *const u8,
    buffer: *mut u8,
    size: u32,
    write: AtomicU32,
    read: AtomicU32,
    flags: AtomicU32,
}
#[repr(C)]
struct Header {
    id: [u8; 16],
    up: u32,
    down: u32,
    channel: Channel,
}
unsafe impl Sync for Header {}
struct Buffer(UnsafeCell<[u8; SIZE]>);
unsafe impl Sync for Buffer {}
static BUFFER: Buffer = Buffer(UnsafeCell::new([0; SIZE]));
#[used]
#[unsafe(no_mangle)]
static _SEGGER_RTT: Header = Header {
    id: *b"SEGGER RTT\0\0\0\0\0\0",
    up: 1,
    down: 0,
    channel: Channel {
        name: c"defmt".as_ptr().cast(),
        buffer: BUFFER.0.get().cast(),
        size: SIZE as u32,
        write: AtomicU32::new(0),
        read: AtomicU32::new(0),
        flags: AtomicU32::new(0),
    },
};
struct State {
    encoder: defmt::Encoder,
    frame: rtt_frame::Frame,
    restore_interrupts: critical_section::RestoreState,
}
struct Cell(UnsafeCell<State>);
unsafe impl Sync for Cell {}
static STATE: Cell = Cell(UnsafeCell::new(State {
    encoder: defmt::Encoder::new(),
    frame: rtt_frame::Frame::new(),
    restore_interrupts: critical_section::RestoreState::invalid(),
}));
static TAKEN: AtomicBool = AtomicBool::new(false);
pub static DROPPED: AtomicU32 = AtomicU32::new(0);
fn stage(frame: &mut rtt_frame::Frame, bytes: &[u8]) {
    // Only the acquired logger writes buffer; host reads only up to committed write.
    let buffer = unsafe { &mut *BUFFER.0.get() };
    frame.write(buffer, _SEGGER_RTT.channel.read.load(Ordering::Acquire) as usize, bytes);
}
#[defmt::global_logger]
struct Logger;
unsafe impl defmt::Logger for Logger {
    fn acquire() {
        let restore = unsafe { critical_section::acquire() };
        if TAKEN.swap(true, Ordering::Relaxed) {
            panic!("reentrant RTT logger");
        }
        // Exclusive access until release, interrupts remain disabled for one bounded frame.
        let state = unsafe { &mut *STATE.0.get() };
        state.restore_interrupts = restore;
        state
            .frame
            .begin(_SEGGER_RTT.channel.write.load(Ordering::Relaxed) as usize);
        let State { encoder, frame, .. } = state;
        encoder.start_frame(|b| stage(frame, b));
    }
    unsafe fn write(bytes: &[u8]) {
        let State { encoder, frame, .. } = unsafe { &mut *STATE.0.get() };
        encoder.write(bytes, |b| stage(frame, b));
    }
    unsafe fn flush() {} // Never wait for a reader, even if the probe requests blocking mode.
    unsafe fn release() {
        let state = unsafe { &mut *STATE.0.get() };
        let State { encoder, frame, .. } = state;
        encoder.end_frame(|b| stage(frame, b));
        if let Some(cursor) = frame.commit() {
            _SEGGER_RTT.channel.write.store(cursor as u32, Ordering::Release);
        } else {
            DROPPED.fetch_add(1, Ordering::Relaxed);
        }
        let restore = state.restore_interrupts;
        TAKEN.store(false, Ordering::Relaxed);
        unsafe { critical_section::release(restore); }
    }
}

/// Diagnostic backend never treats probe-selected flags as blocking.
pub fn in_blocking_mode()->bool {false}
