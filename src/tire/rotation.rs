//! Grounded drive slip integrated in the rolling frame. A wheel stores the
//! angular momentum that the road could not absorb on the last substep.
use super::{ContactPatch, ControlInput, SolveContext};

#[derive(Debug, Default, Clone, Copy)]
pub struct Rotor {
    excess_rad_s: f32,
}

impl Rotor {
    pub fn slip_speed(self, radius: f32) -> f32 {
        self.excess_rad_s * radius
    }

    // A 20 kg rotating assembly with effective inertia 0.6 m r². Convert
    // angular momentum to a tangential impulse J = I Δω / r.
    const EFFECTIVE_MASS: f32 = 12.;

    pub(super) fn request(
        self,
        radius: f32,
        ctx: &SolveContext,
        ctrl: &ControlInput,
        p: &ContactPatch,
        axle_drive: Option<f32>,
    ) -> Option<f32> {
        if !p.drive
            || !p.grounded
            || p.normal_force < 100.
            || ctx.tcs_enabled
            || ctrl.brake > 0.001
            || (!p.wheel.is_front() && ctrl.handbrake > 0.001)
            || !(0.05..=3.).contains(&radius)
            || !(ctx.dt > 0. && ctx.dt <= 0.1)
        {
            return None;
        }
        let drive = ctx.engine_force * ctrl.throttle.clamp(-1., 1.) / ctx.driven_wheels.max(1.);
        // The host supplies drive at rolling RPM. Approximate the fall in
        // available torque as the driven wheel outruns that operating point.
        // Opposing torque (a reversal) still has full authority.
        let slip = self.slip_speed(radius);
        let overspeed = (slip * drive.signum()).max(0.);
        let drive = axle_drive.unwrap_or(drive / (1. + overspeed / 8.));
        // A direction change first winds down the spinning wheel. No residual
        // drive survives a lift beyond the wheel's stored angular momentum.
        Some(drive * ctx.dt + slip * Self::EFFECTIVE_MASS)
    }

    pub(super) fn resolve(request: f32, delivered: f32, radius: f32) -> Self {
        let excess = (request - delivered) / Self::EFFECTIVE_MASS;
        // Bound the simplified drivetrain's free-rev speed and suppress
        // floating point noise when the full drive impulse was transmitted.
        if !excess.is_finite() || excess.abs() < 1e-4 {
            return Self::default();
        }
        Self {
            excess_rad_s: excess.clamp(-35., 35.) / radius,
        }
    }
}
