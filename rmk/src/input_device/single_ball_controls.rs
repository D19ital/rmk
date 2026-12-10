use super::super::QubePointingModeProcessorProcessorEventEnum as E;
use super::*;
use crate::channel::{QueuedReportPayload, USB_REPORT_CHANNEL};
fn event(x: i16, y: i16) -> PointingEvent {
    let mut e = motion();
    e.axes[0].value = x;
    e.axes[1].value = y;
    e
}
async fn settings(p: &mut QubePointingModeProcessor<'_>, packet: [u8; 27]) {
    p.process(E::PeripheralSettings(PeripheralSettingsEvent(packet))).await;
}
async fn mode_key(p: &mut QubePointingModeProcessor<'_>, id: u8, pressed: bool) {
    p.process(E::Action(ActionEvent {
        action: Action::User(id),
        keyboard_event: KeyboardEvent::key(0, 0, pressed),
    }))
    .await;
}
fn mouse() -> (i16, i16, i16, i16) {
    let report = USB_REPORT_CHANNEL
        .try_receive()
        .expect("actual HID output")
        .into_payload();
    match report {
        QueuedReportPayload::Hid(Report::MouseReport(m)) => (m.x, m.y, m.wheel, m.pan),
        _ => panic!("single-ball policy must preserve ordinary HID format"),
    }
}
#[test]
fn velvet_modes_emit_real_hid_and_caret_edges_with_live_settings() {
    block_on(async {
        let mut data = KeymapData::<1, 1, 7>::new([[[crate::k!(A)]]; 7]);
        let mut behavior = BehaviorConfig::default();
        let positional = PositionalConfig::<1, 1>::default();
        let keymap = KeyMap::new(&mut data, &mut behavior, &positional).await;
        crate::state::set_usb_state(crate::types::connection::UsbState::Configured);
        let mut packet = velvet::default_settings_packet();
        packet[9] = 15;
        let mut p =
            QubePointingModeProcessor::new(&keymap).with_single_ball_adapter(velvet::standalone_settings, packet);
        USB_REPORT_CHANNEL.clear();
        p.process(E::Pointing(event(8, 0))).await;
        assert_eq!(mouse(), (8, 0, 0, 0));
        mode_key(&mut p, 10, true).await;
        p.process(E::Pointing(event(8, 0))).await;
        assert_eq!(mouse(), (2, 0, 0, 0));
        mode_key(&mut p, 10, false).await;
        assert_eq!(p.mode_for_side(0), QubePointingMode::Normal);
        mode_key(&mut p, 11, true).await;
        p.process(E::Pointing(event(8, 8))).await;
        assert_eq!(mouse(), (0, 0, -1, 1));
        mode_key(&mut p, 11, false).await;
        let mut keys = KeyboardEvent::subscriber();
        mode_key(&mut p, 12, true).await;
        p.process(E::Pointing(event(17, 0))).await;
        for pressed in [true, false] {
            let e = keys.try_next_message_pure().expect("actual caret edge");
            assert_eq!(e.source, KeyboardEventSource::KeyCode(HidKeyCode::Right));
            assert_eq!(e.pressed, pressed);
        }
        mode_key(&mut p, 12, false).await;
        packet[7] |= 8;
        settings(&mut p, packet).await;
        mode_key(&mut p, 11, true).await;
        mode_key(&mut p, 11, false).await;
        assert_eq!(p.mode_for_side(0), QubePointingMode::Scroll);
        settings(&mut p, packet).await;
        assert_eq!(
            p.mode_for_side(0),
            QubePointingMode::Scroll,
            "reconnect replay keeps sticky state"
        );
        packet[7] &= !8;
        settings(&mut p, packet).await;
        assert_eq!(p.mode_for_side(0), QubePointingMode::Normal);
        packet[7] |= 64;
        settings(&mut p, packet).await;
        assert!(!keymap.is_layer_active(4));
        USB_REPORT_CHANNEL.clear();
        p.process(E::Pointing(event(100, 0))).await;
        assert!(USB_REPORT_CHANNEL.try_receive().is_err());
        packet[7] &= !64;
        packet[2] = 1;
        settings(&mut p, packet).await;
        p.process(E::Pointing(event(8, 0))).await;
        assert_eq!(mouse(), (0, -8, 0, 0));
        mode_key(&mut p, 60, true).await;
        assert_eq!(
            p.mode_for_side(0),
            QubePointingMode::Normal,
            "no new standalone Normal action"
        );
    });
}
#[test]
fn velvet_threshold_timeout_disable_target_change_and_option_off_controls() {
    block_on(async {
        let mut data = KeymapData::<1, 1, 7>::new([[[crate::k!(A)]]; 7]);
        let mut behavior = BehaviorConfig::default();
        let positional = PositionalConfig::<1, 1>::default();
        let keymap = KeyMap::new(&mut data, &mut behavior, &positional).await;
        crate::state::set_usb_state(crate::types::connection::UsbState::Configured);
        let mut packet = velvet::default_settings_packet();
        let mut p =
            QubePointingModeProcessor::new(&keymap).with_single_ball_adapter(velvet::standalone_settings, packet);
        let source = QubePointingSource {
            side: 0,
            kind: QubePointingKind::Ball,
        };
        for (id, timeout) in [250, 500, 750, 1000, 1250, 1500].into_iter().enumerate() {
            packet[10] = id as u8;
            settings(&mut p, packet).await;
            assert_eq!(p.settings.auto_layer_timeout_ms(), timeout);
        }
        p.sync_auto_layer_for_motion(QubePointingMode::Normal, source, 2, 0);
        assert!(!keymap.is_layer_active(4));
        p.sync_auto_layer_for_motion(QubePointingMode::Normal, source, 1, -1);
        assert!(!keymap.is_layer_active(4));
        p.sync_auto_layer_for_motion(QubePointingMode::Normal, source, 1, 0);
        assert!(
            keymap.is_layer_active(4),
            "2 percent is five accumulated absolute counts"
        );
        // Ordinary-key deactivation OFF retains auto ownership until normal idle.
        p.process(E::Action(ActionEvent {
            action: Action::Key(KeyCode::Hid(HidKeyCode::A)),
            keyboard_event: KeyboardEvent::key(0, 0, true),
        }))
        .await;
        assert!(keymap.is_layer_active(4));
        p.last_auto_motion_ms = now_ms_u32().wrapping_sub(1500);
        p.poll().await;
        assert!(!keymap.is_layer_active(4));
        p.sync_auto_layer_for_motion(QubePointingMode::Normal, source, 5, 0);
        packet[8] = 3;
        settings(&mut p, packet).await;
        assert!(!keymap.is_layer_active(4));
        assert!(!keymap.is_layer_active(3));
        p.sync_auto_layer_for_motion(QubePointingMode::Normal, source, 5, 0);
        assert!(keymap.is_layer_active(3));
        packet[9] = 0;
        settings(&mut p, packet).await;
        assert!(!keymap.is_layer_active(3));
        p.sync_auto_layer_for_motion(QubePointingMode::Normal, source, 100, 0);
        assert!(!keymap.is_layer_active(3));
    });
}
