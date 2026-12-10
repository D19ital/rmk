#![no_main]
#![no_std]

mod battery_nrf;
#[cfg(feature = "central_rtt_diag")]
mod central_diagnostic;
#[path = "../../common/ble_host_power.rs"]
mod ble_host_power;
#[path = "../../common/default_layer_names.rs"]
mod default_layer_names;
#[allow(dead_code)]
#[path = "../../common/layer_names.rs"]
mod layer_names;
mod trackball;
#[path = "../../common/velvet_device_settings.rs"]
mod velvet_device_settings;
#[allow(dead_code)]
#[path = "../../common/velvet_pointing.rs"]
mod velvet_pointing;

const DEFAULT_LAYER_NAMES: [&str; 16] = default_layer_names::STANDARD_WITH_MOUSE;

use rmk::macros::rmk_central;

#[rmk_central]
mod keyboard_central {
    #[cfg(feature = "central_rtt_diag")]
    #[register_processor]
    fn rtt_diagnostic() -> crate::central_diagnostic::Diagnostic {
        crate::central_diagnostic::Diagnostic
    }
    #[register_processor]
    fn battery() -> crate::battery_nrf::SplitBattery {
        crate::battery_nrf::SplitBattery::new(p.SAADC, p.P0_31)
    }

    #[register_processor]
    fn pointing_mode() -> ::rmk::input_device::pointing::QubePointingModeProcessor<'static> {
        ::rmk::input_device::pointing::QubePointingModeProcessor::new(&keymap).with_single_ball_adapter(
            crate::velvet_pointing::standalone_settings,
            crate::velvet_device_settings::settings_packet(),
        )
    }

    #[register_processor]
    fn trackball() -> crate::trackball::Trackball {
        crate::trackball::new_trackball(p.P0_08, p.P0_17, p.P0_13, p.P0_15)
    }

    #[register_processor]
    fn pointing_settings() -> crate::trackball::TrackballSettingsSync {
        crate::trackball::TrackballSettingsSync::new()
    }

    #[register_processor]
    fn settings_broadcast() -> crate::velvet_device_settings::VelvetSettingsBroadcast {
        crate::velvet_device_settings::VelvetSettingsBroadcast::new()
    }

    #[register_processor]
    fn ergohaven_user_keys() -> ::rmk::processor::builtin::ergohaven::ErgohavenUserKeys {
        ::rmk::processor::builtin::ergohaven::ErgohavenUserKeys::new()
    }
}
