//! Live single-sensor settings adapter. Packet/storage owners remain on boards.
use core::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use embassy_sync::watch::Watch;

const DEFAULT_CPI: u16 = 1000;
static CPI: AtomicU16 = AtomicU16::new(DEFAULT_CPI);
static SLEEPING: AtomicBool = AtomicBool::new(false);
static SELECTION: Watch<rmk::RawMutex, ModuleSelection, 1> = Watch::new_with(ModuleSelection {
    enabled: true,
    cpi: DEFAULT_CPI,
});
static SLEEP: Watch<rmk::RawMutex, bool, 1> = Watch::new_with(false);

#[derive(Clone, Copy, PartialEq, Eq)]
pub struct ModuleSelection {
    pub enabled: bool,
    pub cpi: u16,
}
impl ModuleSelection {
    #[allow(non_upper_case_globals)]
    pub const Trackball: Self = Self {
        enabled: true,
        cpi: DEFAULT_CPI,
    };
    pub fn allows(self, _: Self) -> bool {
        self.enabled
    }
}

pub fn apply(cpi: u16, enabled: bool) {
    CPI.store(cpi, Ordering::Release);
    // Including CPI in the selection snapshot wakes an idle sensor owner too.
    SELECTION.sender().send(ModuleSelection { enabled, cpi });
}
pub fn set_sleeping(sleeping: bool) {
    SLEEPING.store(sleeping, Ordering::Release);
    SLEEP.sender().send(sleeping);
}
pub fn ball_cpi(_: u8) -> u16 {
    CPI.load(Ordering::Acquire)
}
pub fn module_selection(_: u8) -> ModuleSelection {
    SELECTION
        .anon_receiver()
        .try_get()
        .unwrap_or(ModuleSelection::Trackball)
}
pub fn module_sleeping() -> bool {
    SLEEPING.load(Ordering::Acquire)
}
pub async fn wait_for_module_selection_change(_: u8, current: ModuleSelection) -> ModuleSelection {
    let mut rx = SELECTION.receiver().expect("single-sensor settings receiver");
    rx.get_and(|value| *value != current).await
}
pub async fn wait_for_module_sleep_change(current: bool) -> bool {
    let mut rx = SLEEP.receiver().expect("single-sensor sleep receiver");
    rx.get_and(|value| *value != current).await
}
