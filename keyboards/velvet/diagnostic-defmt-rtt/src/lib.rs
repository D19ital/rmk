#![no_std]
#[cfg(not(feature="whole-frame-drop"))]
#[path="normal.rs"] mod implementation;
#[cfg(feature="whole-frame-drop")]
#[path="drop_logger.rs"] mod implementation;
pub use implementation::in_blocking_mode;
#[cfg(feature="whole-frame-drop")]
pub use implementation::DROPPED;
