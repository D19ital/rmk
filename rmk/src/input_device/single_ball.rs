//! Single-ball topology adapter over the K04 ownership/mode-key runtime.
//! No board packet, storage layout, pin or keycode identity lives here.
use super::*;

pub(super) struct SingleBallRuntime<'a> {
    pub(super) decode: fn(&[u8; 27]) -> Option<SingleBallSettings>,
    pub(super) settings: SingleBallSettings,
    pub(super) layer_mode: Option<QubePointingMode>,
    motion: PointingProcessor<'a>,
}

impl<'a> QubePointingModeProcessor<'a> {
    /// A board supplies its codec and policy; ownership, MO handoff and mode-key
    /// state remain the same production implementation used by K04.
    pub fn with_single_ball_adapter(
        mut self,
        decode: fn(&[u8; 27]) -> Option<SingleBallSettings>,
        defaults: [u8; 27],
    ) -> Self {
        let settings = decode(&defaults).expect("valid single-ball defaults");
        self.single_ball = Some(SingleBallRuntime {
            decode,
            settings,
            layer_mode: None,
            motion: PointingProcessor::new(
                self.keymap,
                PointingProcessorConfig {
                    device_id: 0,
                    ..Default::default()
                },
            ),
        });
        self.synchronous_layer_handoff = true;
        self.apply_single_ball_settings(settings);
        self
    }

    pub(super) fn apply_single_ball_settings(&mut self, settings: SingleBallSettings) {
        let runtime = self.single_ball.as_mut().unwrap();
        runtime.settings = settings;
        self.settings.mode = [QubePointingMode::from_value(settings.selected_mode); 2];
        self.settings.auto_layer = if settings.enabled { settings.auto_layer } else { 0 };
        self.settings.auto_flags = (settings.auto_flags & 15) | (u8::from(settings.deactivate_on_key) << 7);
        self.settings.flags = if settings.sticky { 0xc0 } else { 0 };
        self.settings.timeout_ms_override = Some(settings.timeout_ms);
        self.settings.auto_layer_threshold = settings.threshold.min(100);
        self.sides[0].mode_key.set_sticky_enabled(settings.sticky);
        self.auto_layer_arming.reset();
        self.refresh_single_ball_mode();
        self.reevaluate_auto_layer();
        self.arm_pointing_auto_layer_handoff();
    }

    pub(super) fn refresh_single_ball_mode(&mut self) {
        let mode = self.mode_for_side(0);
        let runtime = self.single_ball.as_mut().unwrap();
        runtime.motion.set_pointing_mode(if runtime.settings.enabled {
            runtime.settings.modes[mode as usize]
        } else {
            PointingMode::Disabled
        });
        if runtime.motion.runtime_rotation != runtime.settings.rotation
            || runtime.motion.runtime_acceleration != runtime.settings.acceleration
        {
            runtime.motion.accumulator.reset();
            runtime.motion.runtime_rotation = runtime.settings.rotation;
            runtime.motion.runtime_acceleration = runtime.settings.acceleration;
        }
    }

    pub(super) fn single_ball_auto_enabled(&self, mode: QubePointingMode) -> bool {
        let runtime = self.single_ball.as_ref().unwrap();
        runtime.settings.enabled && runtime.settings.auto_flags & (1 << mode as u8) != 0
    }

    pub(super) async fn single_ball_motion(&mut self, event: PointingEvent) {
        if event.device_id != 0 || !self.single_ball.as_ref().unwrap().settings.enabled {
            return;
        }
        let mut x = 0;
        let mut y = 0;
        for axis in event.axes.iter() {
            match axis.axis {
                Axis::X => x = axis.value,
                Axis::Y => y = axis.value,
                _ => {}
            }
        }
        if x != 0 || y != 0 {
            self.sync_auto_layer_for_motion(
                self.mode_for_side(0),
                QubePointingSource {
                    side: 0,
                    kind: QubePointingKind::Ball,
                },
                x,
                y,
            );
        }
        // Preserve the single-ball scaling/caret/acceleration policy by using
        // the existing common motion engine rather than K04's transport policy.
        self.single_ball.as_mut().unwrap().motion.on_pointing_event(event).await;
    }

    pub(super) fn single_ball_action(&mut self, event: ActionEvent) {
        let Action::User(id) = event.action else {
            return;
        };
        let runtime = self.single_ball.as_ref().unwrap();
        let Some(index) = runtime.settings.mode_keys.iter().position(|key| *key == id) else {
            return;
        };
        self.sides[0].mode_key.handle(
            QubePointingMode::from_value(index as u8 + 1),
            event.keyboard_event.pressed,
            runtime.settings.sticky,
        );
        self.refresh_single_ball_mode();
        self.reevaluate_auto_layer();
    }

    pub(super) fn single_ball_layer(&mut self, layer: u8) {
        let runtime = self.single_ball.as_mut().unwrap();
        runtime.layer_mode = runtime
            .settings
            .layer_modes
            .iter()
            .find(|(key, _)| *key == layer)
            .map(|(_, mode)| QubePointingMode::from_value(*mode));
        self.refresh_single_ball_mode();
        self.reevaluate_auto_layer();
    }
}
