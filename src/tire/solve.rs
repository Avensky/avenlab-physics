// One tire solve per grounded patch per physics substep, in N*s.
// Longitudinal: demand -> actuator/ABS/TCS limits. Lateral: brush response.
// Their final impulses share one combined-slip ellipse. The individual clamps
// enforce axis limits; the ellipse enforces simultaneous use of both axes.
// Apply the combined impulse at the tire contact. Its lever arm produces
// braking dive, launch squat, yaw and roll without applying a second torque.

use crate::tire::brush_lite::{BrushLiteConfig, solve_brush_lite};
use crate::tire::differential::Differential;
use crate::tire::longitudinal::solve_longitudinal;
use crate::tire::rotation::Rotor;
use crate::tire::state::update_tire_state;
use crate::tire::types::{
    ContactPatch, ControlInput, Impulse, SolveContext, v_dot, v_mag, v_scale,
};

// Reserved experiment; not instantiated or consumed by the active solve.
#[derive(Clone, Copy, Debug)]
pub struct AligningTorqueConfig {
    pub trail0: f32,        // meters (0.04–0.12 typical)
    pub alpha_falloff: f32, // radians (0.2–0.5)
    pub min_speed: f32,     // m/s
    pub max_mz: f32,        // clamp moment (N*m)
}

impl Default for AligningTorqueConfig {
    fn default() -> Self {
        Self {
            trail0: 0.10,
            alpha_falloff: 0.35,
            min_speed: 0.5,
            max_mz: 4500.0,
        }
    }
}

pub struct TireForces {
    pub impulses: Vec<Impulse>,
    // pub rack_torque: f32, // N·m (about steering axis)
}

pub fn solve_step(
    ctx: &SolveContext,
    ctrl: &ControlInput,
    contacts: &mut [ContactPatch],
) -> TireForces {
    solve_rotating(ctx, ctrl, contacts, [0.; 4], &mut [Rotor::default(); 4])
}

/// Opt in to driven-wheel inertia by retaining rotors across substeps.
/// Radius and rotor arrays use WheelId::index order. A zero radius opts out.
pub fn solve_rotating(
    ctx: &SolveContext,
    ctrl: &ControlInput,
    contacts: &mut [ContactPatch],
    radii: [f32; 4],
    rotors: &mut [Rotor; 4],
) -> TireForces {
    solve_axle(
        ctx,
        ctrl,
        contacts,
        radii,
        rotors,
        Differential::Independent,
    )
}

/// Apply axle coupling before the per-wheel friction ellipse and rotor update.
pub fn solve_axle(
    ctx: &SolveContext,
    ctrl: &ControlInput,
    contacts: &mut [ContactPatch],
    radii: [f32; 4],
    rotors: &mut [Rotor; 4],
    differential: Differential,
) -> TireForces {
    solve_axle_with_drag(ctx, ctrl, contacts, radii, rotors, differential, 0.)
}

/// Total engine braking in newtons, shared by the driven wheels. Keep the
/// coast impulse separate from rotor wind-up and within the tire grip budget.
pub fn solve_axle_with_drag(
    ctx: &SolveContext,
    ctrl: &ControlInput,
    contacts: &mut [ContactPatch],
    radii: [f32; 4],
    rotors: &mut [Rotor; 4],
    differential: Differential,
    drag_n: f32,
) -> TireForces {
    let previous = std::mem::take(rotors);
    let drive = differential.drive(ctx, ctrl, contacts, radii, &previous);
    let mut impulses = Vec::with_capacity(contacts.len());

    let brush_cfg = BrushLiteConfig::default();

    // --------------------------------------------------
    // Per-wheel tire solve
    // --------------------------------------------------
    for patch in contacts.iter_mut() {
        if !patch.grounded || patch.normal_force < 50.0 {
            continue;
        }

        // Total brake actuator force is split between axles, then between the
        // two wheels on each axle. These four shares sum to 1, not 2.
        let front_bias = ctx.base_front_bias.clamp(0.0, 1.0);
        let brake_share = if patch.wheel.is_front() {
            front_bias * 0.5
        } else {
            (1.0 - front_bias) * 0.5
        };

        // Longitudinal impulse (engine + brake)
        let i = patch.wheel.index();
        let request = previous[i].request(radii[i], ctx, ctrl, patch, drive[i]);
        let long = if let Some(j) = request {
            // Feed the stored impulse through the same contact limits once.
            let wheel_ctx = SolveContext {
                engine_force: j.abs() / ctx.dt,
                driven_wheels: 1.,
                ..*ctx
            };
            let input = ControlInput {
                throttle: j.signum(),
                ..*ctrl
            };
            solve_longitudinal(&wheel_ctx, &input, patch, brake_share)
        } else if let Some(force) = drive[i] {
            // TCS still clamps the redistributed demand on each contact.
            let wheel_ctx = SolveContext {
                engine_force: force.abs(),
                driven_wheels: 1.,
                ..*ctx
            };
            let input = ControlInput {
                throttle: force.signum(),
                ..*ctrl
            };
            solve_longitudinal(&wheel_ctx, &input, patch, brake_share)
        } else {
            solve_longitudinal(ctx, ctrl, patch, brake_share)
        };

        // Lateral impulse (brush model)
        let lat = solve_brush_lite(&brush_cfg, ctx, ctrl, patch);

        // =====================================================
        // combined friction ellipse
        // =====================================================

        // friction capacities
        // Final normal load comes from suspension AFTER anti-roll redistribution.
        let jx_cap = (patch.mu_long * patch.normal_force * ctx.dt).max(1e-6);
        let jy_cap = (patch.mu_lat * patch.normal_force * ctx.dt).max(1e-6);

        // Measure demand in the same 3D road frame used to apply it. Flattening
        // this axis to XZ undercounts uphill demand and changes ABS/TCS/grip.
        let coast = if patch.drive && ctrl.throttle.abs() < 0.001
            && ctrl.brake == 0. && ctrl.handbrake == 0.
        {
            -patch.v_long.signum() * (drag_n.max(0.) * ctx.dt / ctx.driven_wheels.max(1.))
                .min(patch.v_long.abs() * ctx.mass * 0.25)
        } else {
            0.
        };
        let jx = (v_dot(long.impulse, patch.forward) + coast).abs();
        let nx = jx / jx_cap;

        // lateral is fine as magnitude (since lat is aligned with side already)
        let ny = v_mag(lat) / jy_cap;

        // ellipse constraint
        // nx^2 + ny^2 <= 1 is the shared traction budget. Scaling both demands
        // once preserves their ratio; no extra brake/steer grip multiplier follows.
        let k = (nx * nx + ny * ny).sqrt();

        let scale = if k > 1.0 { 1.0 / k } else { 1.0 };

        let new_state = update_tire_state(patch.tire_state, nx, ny, ctrl.brake, patch.speed_planar);

        patch.tire_state = new_state;
        if let Some(j) = request {
            rotors[i] = Rotor::resolve(j, v_dot(long.impulse, patch.forward) * scale, radii[i]);
        }

        let combined = std::array::from_fn(|axis| long.impulse[axis] + coast * patch.forward[axis] + lat[axis]);
        impulses.push(Impulse {
            impulse: v_scale(combined, scale),
            at_point: Some(patch.hit_point),
        });
    } // Contacts iter end

    TireForces {
        impulses,
        // rack_torque: rack_torque_sum,
    }
}

/// Pre-clamp drive demand and traction control activity for the current contacts.
#[derive(Debug, Clone, Copy)]
pub struct DriveTraction {
    pub demand_n: f32,
    pub grounded: bool,
    pub saturated: bool,
    pub control_active: bool,
}

/// Report drive demand against the same resolved loads used by the force solve.
pub fn assess_drive(
    ctx: &SolveContext,
    ctrl: &ControlInput,
    contacts: &[ContactPatch],
) -> DriveTraction {
    let demand_n = ctx.engine_force * ctrl.throttle.abs() / ctx.driven_wheels.max(1.0);
    let mut result = DriveTraction {
        demand_n,
        grounded: false,
        saturated: false,
        control_active: false,
    };
    for patch in contacts
        .iter()
        .filter(|patch| patch.drive && patch.grounded)
    {
        result.grounded = true;
        let grip = patch.normal_force * patch.mu_long;
        result.saturated |= patch.normal_force >= 50.0 && demand_n > grip;
        result.control_active |= ctx.tcs_enabled && demand_n > grip * ctx.tcs_limit;
    }
    result
}
