//! Equal-radius axle drive. No wheel-speed constraint is applied in a turn.
use super::brush_lite::{BrushLiteConfig, solve_brush_lite};
use super::{ContactPatch, ControlInput, SolveContext, rotation::Rotor, v_mag};

#[derive(Clone, Copy, Debug, Default)]
pub enum Differential {
    /// Retain the 0.1.4 per-wheel torque falloff for existing callers.
    #[default]
    Independent,
    /// Shared input speed, equal output torques.
    Open,
    /// Preload in Nm plus a fraction of the nominal per-side torque.
    LimitedSlip { preload_nm: f32, power_lock: f32 },
    /// Equal nominal split with bounded front/rear and left/right transfers.
    AllWheel {
        preload_nm: f32,
        power_lock: f32,
        center_lock: f32,
    },
}

impl Differential {
    pub(super) fn drive(
        self,
        ctx: &SolveContext,
        input: &ControlInput,
        contacts: &[ContactPatch],
        radii: [f32; 4],
        previous: &[Rotor; 4],
    ) -> [Option<f32>; 4] {
        let mut out = [None; 4];
        if matches!(self, Self::Independent)
            || input.brake > 0.001
            || input.handbrake > 0.001
            || input.throttle.abs() <= 0.001
            || ctx.dt <= 0.
            || ctx.engine_force <= 0.
        {
            return out;
        }
        let mut pair = [None; 4];
        for p in contacts
            .iter()
            .filter(|p| p.drive && p.grounded && p.normal_force >= 100.)
        {
            pair[p.wheel.index()] = Some(p);
        }
        let sign = input.throttle.signum();
        let base = ctx.engine_force * input.throttle.abs().min(1.) / ctx.driven_wheels.max(1.);
        let capacity = |p: &ContactPatch| {
            let side = v_mag(solve_brush_lite(&BrushLiteConfig::default(), ctx, input, p));
            let fraction = (side / (p.mu_lat * p.normal_force * ctx.dt).max(1e-6)).min(1.);
            let limit = if ctx.tcs_enabled {
                ctx.tcs_limit.clamp(0., 1.)
            } else {
                1.
            };
            p.mu_long * p.normal_force * limit.min((1. - fraction * fraction).sqrt())
        };
        // Shift equal amounts on both shafts before applying the axle LSD.
        // Only transfer when both donor wheels are saturated and both
        // receiving wheels have spare grip. An incomplete axle gets no bias.
        let mut bias = 0.;
        if let Self::AllWheel { center_lock, .. } = self
            && let [Some(fl), Some(fr), Some(rl), Some(rr)] = pair
            && ctx.driven_wheels == 4.
            && radii
                .iter()
                .all(|r| (0.05..=3.).contains(r) && (*r - radii[0]).abs() < 1e-4)
        {
            let [a, b, c, d] = [fl, fr, rl, rr].map(capacity);
            let bound = base * center_lock.clamp(0., 1.);
            bias = ((base - a.max(b)).max(0.).min((c.min(d) - base).max(0.))
                - (base - c.max(d)).max(0.).min((a.min(b) - base).max(0.)))
            .clamp(-bound, bound);
        }
        for left in [0, 2] {
            let right = left + 1;
            let (Some(a), Some(b)) = (pair[left], pair[right]) else {
                continue;
            };
            let r = radii[left];
            if !(0.05..=3.).contains(&r) || (r - radii[right]).abs() > 1e-4 {
                continue;
            }
            // Carrier excess speed is the mean of the two shafts. Free rolling
            // differences (inside versus outside wheel) don't count as slip.
            let excess = if ctx.tcs_enabled {
                0.
            } else {
                (previous[left].slip_speed(r) + previous[right].slip_speed(r)) * 0.5 * sign
            };
            let nominal = if left == 0 { base - bias } else { base + bias };
            let drive = nominal / (1. + excess.max(0.) / 8.);
            let mut transfer = 0.;
            if let Self::LimitedSlip {
                preload_nm,
                power_lock,
            }
            | Self::AllWheel {
                preload_nm,
                power_lock,
                ..
            } = self
            {
                let (l, h) = (capacity(a), capacity(b));
                let bound = (preload_nm.max(0.) / r + drive * power_lock.clamp(0., 1.)).min(drive);
                // Only move torque the weaker tire cannot use. The opposite
                // side must have room, even under simultaneous lateral load.
                transfer = ((drive - l).max(0.).min((h - drive).max(0.))
                    - (drive - h).max(0.).min((l - drive).max(0.)))
                .clamp(-bound, bound);
            }
            out[left] = Some(sign * (drive - transfer));
            out[right] = Some(sign * (drive + transfer));
        }
        out
    }
}
