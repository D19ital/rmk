//! Real keyboard resolution/dispatch; mock clock, event bus and USB sink.
use super::*;
use crate::config::{BehaviorConfig, PositionalConfig};
use crate::core_traits::Runnable;
use crate::event::KeyboardEventSource;
use crate::keymap::KeymapData;
use crate::processor::Processor;
use crate::test_support::test_block_on as block_on;
use crate::types::action::KeyAction;
#[path = "single_ball_controls.rs"]
mod controls;
#[allow(unexpected_cfgs, dead_code)]
#[path = "../../../keyboards/common/velvet_pointing.rs"]
mod velvet;

fn motion() -> PointingEvent {
    PointingEvent {
        device_id: 0,
        axes: [
            AxisEvent {
                typ: AxisValType::Rel,
                axis: Axis::X,
                value: 32,
            },
            AxisEvent {
                typ: AxisValType::Rel,
                axis: Axis::Y,
                value: 0,
            },
            AxisEvent {
                typ: AxisValType::Rel,
                axis: Axis::Z,
                value: 0,
            },
        ],
    }
}

#[test]
fn velvet_mo_first_resolution_and_cached_release() {
    use super::QubePointingModeProcessorProcessorEventEnum as E;
    use crate::event::{AsyncEventPublisher, AsyncPublishableEvent};
    use crate::keyboard::Keyboard;
    use embassy_futures::{
        join::join,
        select::{Either, select},
    };
    use embassy_time::with_timeout;
    for target in [2, 5] {
        for transparent in [false, true] {
            block_on(async {
                let mo = KeyAction::Single(Action::LayerOn(target));
                let mut layers = [[[KeyAction::Transparent; 2]]; 6];
                layers[0][0] = [mo, crate::k!(D)];
                layers[2][0][1] = crate::k!(B);
                layers[5][0][1] = crate::k!(A);
                layers[4][0] = [if transparent { KeyAction::Transparent } else { mo }, crate::k!(Kc4)];
                let mut data = KeymapData::<1, 2, 6>::new(layers);
                let mut behavior = BehaviorConfig::default();
                // Auto-layer ownership is owned by the registered shared processor.
                let positional = PositionalConfig::<1, 2>::default();
                let keymap = KeyMap::new(&mut data, &mut behavior, &positional).await;
                let mut keyboard = Keyboard::new(&keymap);
                let mut packet = velvet::default_settings_packet();
                packet[10] = 5;
                velvet::encode_auto_layer(&mut packet, 2, true);
                let mut runtime = QubePointingModeProcessor::new(&keymap)
                    .with_single_ball_adapter(velvet::standalone_settings, packet);
                runtime.process(E::Pointing(motion())).await;
                assert!(keymap.is_layer_active(4));
                crate::state::set_usb_state(crate::types::connection::UsbState::Configured);
                crate::channel::USB_REPORT_CHANNEL.clear();
                let sender = KeyboardEvent::publisher_async().unwrap();
                sender.clear();
                let mut actions = ActionEvent::subscriber();
                let expected = Action::Key(KeyCode::Hid(if target == 2 { HidKeyCode::B } else { HidKeyCode::A }));
                let scenario = async {
                    Timer::after_millis(1).await;
                    sender.publish_async(KeyboardEvent::key(0, 0, true)).await;
                    sender.publish_async(KeyboardEvent::key(0, 1, true)).await;
                    assert_eq!(
                        with_timeout(Duration::from_millis(100), actions.next_event())
                            .await
                            .unwrap()
                            .action,
                        Action::LayerOn(target)
                    );
                    assert_eq!(
                        with_timeout(Duration::from_millis(100), actions.next_event())
                            .await
                            .unwrap()
                            .action,
                        expected,
                        "wrong FIRST action after MO({target}), transparent={transparent}"
                    );
                    assert!(!keymap.is_layer_active(4), "MO itself must dismiss auto ownership");
                    sender.publish_async(KeyboardEvent::key(0, 0, false)).await;
                    sender.publish_async(KeyboardEvent::key(0, 1, false)).await;
                    assert_eq!(
                        with_timeout(Duration::from_millis(100), actions.next_event())
                            .await
                            .unwrap()
                            .action,
                        Action::LayerOn(target)
                    );
                    let release = with_timeout(Duration::from_millis(100), actions.next_event())
                        .await
                        .unwrap();
                    assert_eq!(release.action, expected);
                    assert!(!release.keyboard_event.pressed);
                    Timer::after_millis(60).await;
                    assert_eq!(keymap.active_layer(), 0);
                };
                assert!(matches!(
                    select(join(keyboard.run(), runtime.run()), scenario).await,
                    Either::Second(())
                ));
            });
        }
    }
}

#[test]
fn velvet_mo_same_layer_ownership_precedes_expired_poll() {
    use crate::keyboard::Keyboard;
    block_on(async {
        let mut data = KeymapData::<1, 1, 6>::new([[[KeyAction::Single(Action::LayerOn(4))]]; 6]);
        let mut behavior = BehaviorConfig::default();
        let positional = PositionalConfig::<1, 1>::default();
        let keymap = KeyMap::new(&mut data, &mut behavior, &positional).await;
        let mut keyboard = Keyboard::new(&keymap);
        let mut packet = velvet::default_settings_packet();
        velvet::encode_auto_layer(&mut packet, 2, true);
        let mut processor =
            QubePointingModeProcessor::new(&keymap).with_single_ball_adapter(velvet::standalone_settings, packet);
        processor.sync_auto_layer_for_motion(
            QubePointingMode::Normal,
            QubePointingSource {
                side: 0,
                kind: QubePointingKind::Ball,
            },
            32,
            0,
        );
        keyboard.process_inner(KeyboardEvent::key(0, 0, true)).await;
        processor.last_auto_motion_ms = now_ms_u32().wrapping_sub(4000);
        // Poll is allowed to win the select over pending ActionEvents.
        processor.poll().await;
        assert!(
            keymap.is_layer_active(4),
            "MO(4) must own layer before delayed action delivery"
        );
    });
}

#[test]
fn velvet_mo_other_after_manual_cycle_keeps_manual_auto_layer() {
    use crate::keyboard::Keyboard;
    block_on(async {
        let mut data = KeymapData::<1, 1, 6>::new([[[KeyAction::Single(Action::LayerOn(2))]]; 6]);
        let mut behavior = BehaviorConfig::default();
        let positional = PositionalConfig::<1, 1>::default();
        let keymap = KeyMap::new(&mut data, &mut behavior, &positional).await;
        let mut keyboard = Keyboard::new(&keymap);
        let mut packet = velvet::default_settings_packet();
        velvet::encode_auto_layer(&mut packet, 2, true);
        let mut processor =
            QubePointingModeProcessor::new(&keymap).with_single_ball_adapter(velvet::standalone_settings, packet);
        processor.sync_auto_layer_for_motion(
            QubePointingMode::Normal,
            QubePointingSource {
                side: 0,
                kind: QubePointingKind::Ball,
            },
            32,
            0,
        );
        keymap.activate_layer(5);
        assert!(keymap.cycle_layer(false, KeyboardEventSource::key_pos(0, 0)));
        assert_eq!(keymap.active_layer(), 4);
        keyboard.process_inner(KeyboardEvent::key(0, 0, true)).await;
        assert!(keymap.is_layer_active(4), "MO must not remove manually selected layer");
    });
}

#[test]
fn velvet_mo_other_after_external_off_keeps_manual_reactivation() {
    use crate::keyboard::Keyboard;
    block_on(async {
        let mut data = KeymapData::<1, 1, 6>::new([[[KeyAction::Single(Action::LayerOn(2))]]; 6]);
        let mut behavior = BehaviorConfig::default();
        let positional = PositionalConfig::<1, 1>::default();
        let keymap = KeyMap::new(&mut data, &mut behavior, &positional).await;
        let mut keyboard = Keyboard::new(&keymap);
        let mut packet = velvet::default_settings_packet();
        velvet::encode_auto_layer(&mut packet, 2, true);
        let mut processor =
            QubePointingModeProcessor::new(&keymap).with_single_ball_adapter(velvet::standalone_settings, packet);
        processor.sync_auto_layer_for_motion(
            QubePointingMode::Normal,
            QubePointingSource {
                side: 0,
                kind: QubePointingKind::Ball,
            },
            32,
            0,
        );
        keymap.deactivate_layer(4);
        // No subscriber runs between external off and manual reactivation.
        keymap.activate_layer(4);
        keyboard.process_inner(KeyboardEvent::key(0, 0, true)).await;
        assert!(
            keymap.is_layer_active(4),
            "MO must preserve externally reactivated manual layer"
        );
    });
}

#[test]
fn velvet_mo_press_release_without_typing_does_not_restore_auto_layer() {
    use crate::event::EventSubscriber;
    use crate::keyboard::Keyboard;
    block_on(async {
        for target in [2, 5] {
            for transparent in [false, true] {
                let mo = KeyAction::Single(Action::LayerOn(target));
                let mut layers = [[[KeyAction::Transparent]]; 6];
                layers[0][0][0] = mo;
                if !transparent {
                    layers[4][0][0] = mo;
                }
                let mut data = KeymapData::<1, 1, 6>::new(layers);
                let mut behavior = BehaviorConfig::default();
                let positional = PositionalConfig::<1, 1>::default();
                let keymap = KeyMap::new(&mut data, &mut behavior, &positional).await;
                let mut keyboard = Keyboard::new(&keymap);
                let mut packet = velvet::default_settings_packet();
                velvet::encode_auto_layer(&mut packet, 2, true);
                let mut processor = QubePointingModeProcessor::new(&keymap)
                    .with_single_ball_adapter(velvet::standalone_settings, packet);
                processor.sync_auto_layer_for_motion(
                    QubePointingMode::Normal,
                    QubePointingSource {
                        side: 0,
                        kind: QubePointingKind::Ball,
                    },
                    32,
                    0,
                );
                let mut actions = ActionEvent::subscriber();
                for pressed in [true, false] {
                    keyboard.process_inner(KeyboardEvent::key(0, 0, pressed)).await;
                    // Inspect before delivering the queued ActionEvent.
                    assert!(!keymap.is_layer_active(4));
                    assert_eq!(keymap.active_layer(), if pressed { target } else { 0 });
                    let action = actions.next_event().await;
                    assert_eq!(action.action, Action::LayerOn(target));
                    processor.on_action_event(action).await;
                }
                processor.poll().await;
                assert_eq!(keymap.active_layer(), 0);
            }
        }
    });
}

#[test]
fn velvet_mo_manual_toggle_before_subscriber_and_timer_preserves_manual_owner() {
    use crate::keyboard::Keyboard;
    block_on(async {
        let mut data = KeymapData::<1, 1, 6>::new([[[KeyAction::Single(Action::LayerToggle(4))]]; 6]);
        let mut behavior = BehaviorConfig::default();
        let positional = PositionalConfig::<1, 1>::default();
        let keymap = KeyMap::new(&mut data, &mut behavior, &positional).await;
        let mut keyboard = Keyboard::new(&keymap);
        let mut packet = velvet::default_settings_packet();
        velvet::encode_auto_layer(&mut packet, 2, true);
        let mut processor =
            QubePointingModeProcessor::new(&keymap).with_single_ball_adapter(velvet::standalone_settings, packet);
        processor.sync_auto_layer_for_motion(
            QubePointingMode::Normal,
            QubePointingSource {
                side: 0,
                kind: QubePointingKind::Ball,
            },
            32,
            0,
        );
        // TG(4) off and back on, all before subscriber delivery.
        for pressed in [true, false, true, false] {
            keyboard.process_inner(KeyboardEvent::key(0, 0, pressed)).await;
        }
        assert!(keymap.is_layer_active(4));
        processor.last_auto_motion_ms = now_ms_u32().wrapping_sub(4000);
        processor.poll().await;
        assert!(keymap.is_layer_active(4));
        assert!(!processor.auto_layer_self_activated);
    });
}
