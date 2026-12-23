// ==============================================================================
// longitudinal.rs — LONGITUDINAL (ENGINE + BRAKE) TIRE MODEL (Impulse-Based)
// src/aven_tire/longitudinal.rs
// ==============================================================================
// This model assumes:
// - Raycast suspension provides correct normal_force
// - Lateral forces are handled independently (brush model)
// ------------------------------------------------------------------------------
// Computes the longitudinal impulse demand per wheel using:
// 1) Engine force (drive wheels only)
// 2) Brake force (all wheels, brake-biased)
// 3) ABS / TCS limiting (relative demand vs capacity)
//
// Important properties:
// - No wheel angular velocity state is tracked.
// - "Slip ratio" is approximated implicitly via impulse demand and clamping.
// - Stability depends on the combined-slip ellipse in solve_step().
// - Capacity is proportional to normal force (Fz) and dt.
//
// Output:
// - LongitudinalResult { impulse }; solve.rs measures its normalized usage.
// ================================================================================
// - cardinal rules
// ================================================================================
// Impulses are in N·s (force * dt).
// Brake impulse must always oppose v_long (never accelerate you).
// Capacity is J_cap = μ_long * Fz * dt (your friction budget in impulse space).
// Actuator limit is separate: J_brake_act = brake_force * dt * share (can’t exceed this even if friction allows).
// One source of truth for J_cap — don’t use 0.8 in one file and mu_long in another.
// ===============================================================================

// use rapier3d::prelude::Real;
// use crate::physics::Wheel;
use crate::tire::types::{ContactPatch, ControlInput, SolveContext, Vec3, v_add, v_dot, v_scale};

// ====================================================================
// Result of longitudinal solve
// ====================================================================

pub struct LongitudinalResult {
    pub impulse: Vec3,
}
// ====================================================================
// Longitudinal tire model step
// - Engine + brake + ABS/TCS + traction limits.
// - Returns the longitudinal contribution for this contact; solve.rs computes ellipse usage.
// ====================================================================
pub fn solve_longitudinal(
    ctx: &SolveContext,
    ctrl: &ControlInput,
    patch: &ContactPatch,
    brake_share: f32,
) -> LongitudinalResult {
    if !patch.grounded || patch.normal_force <= 0.0 || ctx.dt <= 0.0 {
        return LongitudinalResult { impulse: [0.0; 3] };
    }

    let dt = ctx.dt.max(1e-6);

    // =========================================================
    //  Longitudinal friction capacity (impulse domain)
    // =========================================================
    let j_cap = (patch.mu_long * patch.normal_force * dt).max(1e-6);

    // =========================================================
    //  ENGINE (drive wheels only)  -> along +forward
    // =========================================================
    // Divide the configured total drive force once. Normal load already limits
    // usable traction through j_cap; multiplying by a load fraction again
    // halved the requested force for a normally loaded rear-drive car.
    let engine_force = if patch.drive {
        (ctx.engine_force / ctx.driven_wheels.max(1.0)) * ctrl.throttle.clamp(-1.0, 1.0)
    } else {
        0.0
    };

    // force -> impulse, limited by friction budget
    let engine_j = (engine_force * dt).clamp(-j_cap, j_cap);
    let mut engine_impulse = v_scale(patch.forward, engine_j);

    // =========================================================
    // BRAKE = longitudinal friction constraint
    // =========================================================
    let cable_brake = !patch.wheel.is_front() && ctrl.handbrake > 0.001;
    let brake_input = ctrl
        .brake
        .max(if cable_brake { ctrl.handbrake } else { 0.0 })
        .clamp(0.0, 1.0);
    let brake_share = if cable_brake {
        brake_share.max(0.5)
    } else {
        brake_share
    };
    let mut brake_impulse = [0.0, 0.0, 0.0];

    if brake_input > 0.001 {
        // Contact-point velocity already includes angular motion.
        let v_long_eff = patch.v_long;

        // Let full service braking reach the server's <0.08 m/s hold.
        // Overlap for wheel vs chassis velocity, keeping a rest deadband.
        let full_service = ctrl.brake == 1.0 && ctrl.throttle == 0.0 && ctrl.handbrake == 0.0;
        let deadband = if full_service { 0.04 } else { 0.15 };
        if v_long_eff.abs() > deadband {
            // Desired impulse to cancel longitudinal slip
            // This solver approximates each wheel's effective mass as mass / 4.
            let j_desired = -v_long_eff * ctx.mass * 0.25;

            // Scale by brake input (driver intent)
            let j_cmd = j_desired * brake_input;

            // Driver brake input scales actuator strength once. The desired
            // velocity-cancel impulse is a separate upper bound near rest.
            let j_act = (ctx.brake_force * brake_share * brake_input * dt).max(0.0);
            let j_limit = j_cap.min(j_act);
            let j = j_cmd.clamp(-j_limit, j_limit);

            brake_impulse = v_scale(patch.forward, j);
        } else if cable_brake {
            // A latched cable brake also opposes drive at rest. Use the same
            // post-TCS engine demand so this cannot push a stopped car backward.
            let engine_after_tcs = if ctx.tcs_enabled {
                engine_j.clamp(-j_cap * ctx.tcs_limit, j_cap * ctx.tcs_limit)
            } else {
                engine_j
            };
            let hold = (ctx.brake_force * brake_share * brake_input * dt).min(j_cap);
            brake_impulse = v_scale(patch.forward, -engine_after_tcs.clamp(-hold, hold));
        }
    }

    // =========================================================
    // Compute longitudinal usage (projection onto forward)
    // This is what ABS/TCS + solve.rs ellipse should measure.
    // =========================================================
    let engine_jx = v_dot(engine_impulse, patch.forward).abs();
    let brake_jx = v_dot(brake_impulse, patch.forward).abs();

    // =========================================================
    // TCS (traction control based on longitudinal usage)
    // =========================================================
    if ctx.tcs_enabled && ctrl.throttle.abs() > 0.01 {
        let nx = engine_jx / j_cap;
        if nx > ctx.tcs_limit {
            let s = (ctx.tcs_limit / nx).clamp(0.0, 1.0);
            engine_impulse = v_scale(engine_impulse, s);
        }
    }

    // =========================================================
    // ABS (based on longitudinal usage)
    // =========================================================
    if ctx.abs_enabled && !cable_brake && brake_input > 0.01 && patch.speed_planar > 1.0 {
        let nx = brake_jx / j_cap;
        let s = (ctx.abs_limit / nx).clamp(0.2, 1.0);
        brake_impulse = v_scale(brake_impulse, s);
    }

    // Engine and brake can oppose each other when both controls are held.
    // Their net demand is combined with lateral demand by one ellipse in solve.rs.
    let impulse = v_add(engine_impulse, brake_impulse);

    LongitudinalResult { impulse }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tire::state::TireState;
    use crate::tire::types::WheelId;

    fn context() -> SolveContext {
        SolveContext {
            dt: 1.0 / 120.0,
            mass: 1280.0,
            engine_force: 0.0,
            brake_force: 7600.0,
            abs_enabled: false,
            tcs_enabled: false,
            abs_limit: 0.9,
            tcs_limit: 0.85,
            driven_wheels: 2.0,
            base_front_bias: 0.66,
            bias_gain: 0.25,
            wheelbase: 2.6,
            mu_base: 0.9,
        }
    }

    fn patch(v_long: f32) -> ContactPatch {
        ContactPatch {
            wheel: WheelId::FL,
            grounded: true,
            hit_point: [0.0; 3],
            apply_point: [0.0; 3],
            forward: [0.0, 0.0, 1.0],
            side: [1.0, 0.0, 0.0],
            v_long,
            v_lat: 0.0,
            normal_force: 3139.2,
            mu_lat: 0.9,
            mu_long: 0.9,
            roll_factor: 0.3,
            drive: false,
            brake: 1.0,
            steer_angle: 0.0,
            compression_ratio: 0.5,
            vel_world: [0.0, 0.0, v_long],
            brake_dir: [0.0, 0.0, -1.0],
            speed_planar: v_long.abs(),
            yaw_rate: 0.4,
            relative_com: [0.0, 0.0, 1.38],
            tire_state: TireState::Grip,
        }
    }

    #[test]
    fn center_bias_is_bounded_reversible_and_requires_support() {
        use crate::tire::{differential::Differential, rotation::Rotor};
        let diff = Differential::AllWheel {
            preload_nm: 60.,
            power_lock: 0.4,
            center_lock: 0.5,
        };
        for tcs_enabled in [false, true] {
            let ctx = SolveContext {
                engine_force: 4000.,
                driven_wheels: 4.,
                tcs_enabled,
                ..context()
            };
            for throttle in [-1., 1.] {
                let input = ControlInput {
                    throttle,
                    ..Default::default()
                };
                let mut wheels =
                    [WheelId::FL, WheelId::FR, WheelId::RL, WheelId::RR].map(|wheel| {
                        ContactPatch {
                            wheel,
                            drive: true,
                            normal_force: 4000.,
                            mu_long: if wheel.is_front() { 0.08 } else { 1. },
                            ..patch(5.)
                        }
                    });
                let run = |w: &[ContactPatch]| {
                    diff.drive(&ctx, &input, w, [0.35; 4], &[Rotor::default(); 4])
                        .map(|f| f.map(|v| v * throttle))
                };
                assert_eq!(
                    run(&wheels),
                    [Some(500.), Some(500.), Some(1500.), Some(1500.)]
                );
                wheels.reverse();
                assert_eq!(run(&wheels[..3]), [None, None, Some(1000.), Some(1000.)]);
                for w in &mut wheels {
                    w.mu_long = if w.wheel.is_front() { 1. } else { 0.08 };
                }
                assert_eq!(
                    run(&wheels),
                    [Some(1500.), Some(1500.), Some(500.), Some(500.)]
                );
            }
        }
    }

    #[test]
    fn axle_bias_preserves_drive_and_free_cornering_in_both_directions() {
        use crate::tire::{differential::Differential, rotation::Rotor, solve::solve_axle};
        let lsd = Differential::LimitedSlip {
            preload_nm: 30.,
            power_lock: 0.2,
        };
        for tcs_enabled in [false, true] {
            let ctx = SolveContext {
                engine_force: 4000.,
                tcs_enabled,
                ..context()
            };
            for sign in [-1., 1.] {
                let input = ControlInput {
                    throttle: sign,
                    ..Default::default()
                };
                let a = ContactPatch {
                    drive: true,
                    brake: 0.,
                    normal_force: 4000.,
                    mu_long: 1.,
                    ..patch(5. * sign)
                };
                let b = ContactPatch {
                    wheel: WheelId::FR,
                    v_long: 7. * sign,
                    ..a
                };
                let low = ContactPatch { mu_long: 0.25, ..a };
                let run = |diff: Differential, mut pair: [ContactPatch; 2]| {
                    let mut rotors = [Rotor::default(); 4];
                    let f = solve_axle(&ctx, &input, &mut pair, [0.3; 4], &mut rotors, diff);
                    let j = |i: usize| f.impulses[i].impulse[2] * sign / ctx.dt;
                    (j(0), j(1), rotors[0].slip_speed(0.3).abs())
                };
                assert_eq!(run(lsd, [a, b]), run(Differential::Open, [a, b]));
                let open = run(Differential::Open, [low, b]);
                let limited = run(lsd, [low, b]);
                assert!((limited.1 - 2500.).abs() < 0.01);
                assert!((limited.0 - open.0).abs() < 0.01 && limited.1 > open.1);
                if !tcs_enabled {
                    assert!(limited.2 < open.2);
                    assert!(
                        (limited.0 + limited.1 + limited.2 * 12. / ctx.dt - 4000.).abs() < 0.01
                    );
                }
                assert_eq!(run(lsd, [b, low]).0, limited.1);
                let air = ContactPatch {
                    grounded: false,
                    ..b
                };
                assert_eq!(
                    lsd.drive(&ctx, &input, &[low, air], [0.3; 4], &[Rotor::default(); 4]),
                    [None; 4]
                );
            }
        }
    }

    #[test]
    fn split_grip_keeps_angular_momentum_local_and_releases_it_once() {
        use crate::tire::{rotation::Rotor, solve::solve_rotating};
        let mut ctx = context();
        ctx.engine_force = 4000.;
        let mut rotors = [Rotor::default(); 4];
        let drive = ControlInput {
            throttle: 1.,
            ..Default::default()
        };
        let low = ContactPatch {
            drive: true,
            brake: 0.,
            mu_long: 0.2,
            ..patch(4.)
        };
        let mut contacts = [
            low,
            ContactPatch {
                wheel: WheelId::FR,
                mu_long: 1.,
                ..low
            },
        ];
        let run = |ctx: &SolveContext,
                   input: &ControlInput,
                   contacts: &mut [ContactPatch],
                   rotors: &mut [Rotor; 4]| {
            solve_rotating(ctx, input, contacts, [0.3; 4], rotors).impulses[0].impulse[2]
        };
        let delivered = run(&ctx, &drive, &mut contacts, &mut rotors);
        let stored = rotors[low.wheel.index()].slip_speed(0.3) * 12.;
        assert!(stored > 0. && (stored + delivered - 2000. * ctx.dt).abs() < 0.001);
        assert_eq!(rotors[WheelId::FR.index()].slip_speed(0.3), 0.);
        contacts[0].mu_long = 1.;
        let returned = run(&ctx, &ControlInput::default(), &mut contacts, &mut rotors);
        assert!((returned - stored).abs() < 0.001);
        assert_eq!(
            run(&ctx, &ControlInput::default(), &mut contacts, &mut rotors),
            0.
        );
        contacts[0] = low;
        let reverse = ControlInput {
            throttle: -1.,
            ..drive
        };
        run(&ctx, &reverse, &mut contacts, &mut rotors);
        assert!(rotors[low.wheel.index()].slip_speed(0.3) < 0.);
        solve_rotating(&ctx, &drive, &mut [], [0.3; 4], &mut rotors);
        assert_eq!(rotors[low.wheel.index()].slip_speed(0.3), 0.);
        ctx.tcs_enabled = true;
        run(&ctx, &drive, &mut contacts, &mut rotors);
        assert_eq!(rotors[low.wheel.index()].slip_speed(0.3), 0.);
    }

    #[test]
    fn overspeed_reaches_equilibrium_and_braking_clears_spin() {
        use crate::tire::{rotation::Rotor, solve::solve_rotating};
        for hz in [60., 120., 240.] {
            let ctx = SolveContext {
                dt: 1. / hz,
                engine_force: 4800.,
                ..context()
            };
            let mut rotors = [Rotor::default(); 4];
            let mut p = [ContactPatch {
                drive: true,
                brake: 0.,
                normal_force: 2000.,
                mu_long: 1.,
                ..patch(5.)
            }];
            let drive = ControlInput {
                throttle: 1.,
                ..Default::default()
            };
            for _ in 0..hz as usize {
                solve_rotating(&ctx, &drive, &mut p, [0.32; 4], &mut rotors);
            }
            // 2400 N at rolling speed falls to the 2000 N budget at 1.6 m/s excess.
            assert!((rotors[0].slip_speed(0.32) - 1.6).abs() < 0.01);
            let stop = ControlInput {
                brake: 1.,
                ..Default::default()
            };
            solve_rotating(&ctx, &stop, &mut p, [0.32; 4], &mut rotors);
            assert_eq!(rotors[0].slip_speed(0.32), 0.);
        }
    }

    #[test]
    fn full_service_reaches_hold_from_either_direction() {
        for abs_enabled in [false, true] {
            let ctx = SolveContext { abs_enabled, ..context() };
            let full = ControlInput { brake: 1., ..Default::default() };
            for sign in [-1., 1.] {
                for speed in [0.05, 0.08, 0.109, 0.15, 0.151] {
                    for wheel in [WheelId::FL, WheelId::RR] {
                        let v = speed * sign;
                        let mut contact = ContactPatch { wheel, ..patch(v) };
                        let share = if wheel.is_front() { 0.33 } else { 0.17 };
                        let j = solve_longitudinal(&ctx, &full, &contact, share).impulse[2];
                        assert!(j * v < 0., "no opposing force at {v}");
                        assert!(j.abs() <= (ctx.brake_force * share * ctx.dt)
                            .min(contact.mu_long * contact.normal_force * ctx.dt)
                            .min(ctx.mass * 0.25 * speed) + 1e-5);
                        contact.grounded = false;
                        assert_eq!(solve_longitudinal(&ctx, &full, &contact, share).impulse, [0.; 3]);
                    }
                }
                for (speed, brake, throttle, handbrake) in [
                    (0., 1., 0., 0.), (0.04, 1., 0., 0.), (0.11, 0., 0., 0.),
                    (0.11, 0.9, 0., 0.), (0.11, 1., 0.2, 0.), (0.11, 1., 0., 1.)
                ] {
                    let input = ControlInput { brake, throttle, handbrake, ..Default::default() };
                    assert_eq!(solve_longitudinal(&ctx, &input, &patch(speed * sign), 0.33).impulse, [0.; 3]);
                }
            }
        }
    }

    #[test]
    fn braking_opposes_measured_motion_and_respects_actuator_strength() {
        let ctx = context();
        let ctrl = ControlInput {
            brake: 1.0,
            ..ControlInput::default()
        };
        for speed in [-0.2, 0.2] {
            let result = solve_longitudinal(&ctx, &ctrl, &patch(speed), 0.3);
            assert!(result.impulse[2] * speed < 0.0);
            assert!(result.impulse[2].abs() <= ctx.brake_force * 0.3 * ctx.dt + 1.0e-5);
        }
        let disabled = SolveContext {
            brake_force: 0.0,
            ..ctx
        };
        assert_eq!(
            solve_longitudinal(&disabled, &ctrl, &patch(0.2), 0.3).impulse,
            [0.0; 3]
        );
    }

    #[test]
    fn normally_loaded_driven_wheels_receive_the_configured_total_drive_force() {
        let ctx = SolveContext {
            engine_force: 8500.0,
            ..context()
        };
        let ctrl = ControlInput {
            throttle: 0.25,
            ..ControlInput::default()
        };
        let mut contact = patch(0.0);
        contact.drive = true;
        let result = solve_longitudinal(&ctx, &ctrl, &contact, 0.17);
        let total_force = result.impulse[2] * ctx.driven_wheels / ctx.dt;
        assert!((total_force - ctx.engine_force * ctrl.throttle).abs() < 0.01);
        contact.grounded = false;
        assert_eq!(
            solve_longitudinal(&ctx, &ctrl, &contact, 0.17).impulse,
            [0.0; 3]
        );
    }

    #[test]
    fn tcs_switch_changes_forward_and_reverse_drive_limits_without_changing_sign() {
        let mut contact = patch(5.0);
        contact.drive = true;
        let off = SolveContext {
            engine_force: 24_000.0,
            ..context()
        };
        let on = SolveContext {
            tcs_enabled: true,
            ..off
        };
        for throttle in [-1.0, 1.0] {
            let input = ControlInput {
                throttle,
                ..ControlInput::default()
            };
            let raw = solve_longitudinal(&off, &input, &contact, 0.17).impulse[2];
            let limited = solve_longitudinal(&on, &input, &contact, 0.17).impulse[2];
            assert!(raw * throttle > 0.0 && limited * throttle > 0.0);
            assert!(limited.abs() < raw.abs());
            assert!((limited.abs() / raw.abs() - on.tcs_limit).abs() < 0.001);
        }
    }

    #[test]
    fn cable_brake_only_slows_rear_wheels_and_bypasses_rear_abs() {
        let ctx = SolveContext {
            abs_enabled: true,
            brake_force: 100_000.0,
            ..context()
        };
        let input = ControlInput {
            handbrake: 1.0,
            ..ControlInput::default()
        };
        let front = patch(10.0);
        assert_eq!(
            solve_longitudinal(&ctx, &input, &front, 0.33).impulse,
            [0.0; 3]
        );
        let rear = ContactPatch {
            wheel: WheelId::RL,
            ..front
        };
        let raw = solve_longitudinal(&ctx, &input, &rear, 0.17).impulse[2];
        let no_abs = SolveContext {
            abs_enabled: false,
            ..ctx
        };
        assert!(raw < 0.0);
        assert_eq!(
            raw,
            solve_longitudinal(&no_abs, &input, &rear, 0.17).impulse[2]
        );
    }

    #[test]
    fn cable_brake_holds_engine_demand_at_rest_without_pushing_backward() {
        for tcs_enabled in [false, true] {
            let ctx = SolveContext {
                engine_force: 8000.0,
                brake_force: 20_000.0,
                tcs_enabled,
                ..context()
            };
            let input = ControlInput {
                throttle: 1.0,
                handbrake: 1.0,
                ..ControlInput::default()
            };
            let rear = ContactPatch {
                wheel: WheelId::RL,
                drive: true,
                ..patch(0.0)
            };
            assert!(solve_longitudinal(&ctx, &input, &rear, 0.17).impulse[2].abs() < 1e-5);
        }
    }

    #[test]
    fn abs_switch_limits_brake_usage_but_braking_always_opposes_motion() {
        let contact = patch(10.0);
        let off = SolveContext {
            brake_force: 100_000.0,
            ..context()
        };
        let on = SolveContext {
            abs_enabled: true,
            ..off
        };
        let input = ControlInput {
            brake: 1.0,
            ..ControlInput::default()
        };
        let raw = solve_longitudinal(&off, &input, &contact, 0.33).impulse[2];
        let limited = solve_longitudinal(&on, &input, &contact, 0.33).impulse[2];
        assert!(raw < 0.0 && limited < 0.0);
        assert!(limited.abs() < raw.abs());
    }
}
