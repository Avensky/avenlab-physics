//! Six equal displacement columns for a rigid game hull, in metres and seconds.
use super::HullConfig;
use rapier3d::prelude::*;

#[derive(Clone, Copy)]
pub struct HullGeometry {
    pub half_beam: f32,
    pub half_length: f32,
    /// Distance from the keel to the undisturbed surface at rest.
    pub draft: f32,
    /// Height of that surface in body-local coordinates (+Y up, +Z bow).
    pub local_waterline: f32,
}

#[derive(Clone, Copy, Default)]
pub struct Helm {
    pub throttle: f32,
    pub brake: f32,
    /// Positive steers to port while moving ahead.
    pub steer: f32,
}

pub struct WaterSample {
    pub height: f32,
    pub velocity: Vector<Real>,
}

#[derive(Default)]
pub struct HullForces {
    /// Total world-space force (N) and moment about Rapier's world COM (N m).
    pub force: Vector<Real>,
    pub torque: Vector<Real>,
}

/// Sample an authored water surface under the rotating hull. Return forces for
/// a single integration by the caller. An absent surface is dry. Gravity is
/// the positive vertical acceleration used by the caller's world.
pub fn displacement_forces(
    body: &RigidBody,
    config: HullConfig,
    hull: HullGeometry,
    helm: Helm,
    gravity: f32,
    mut water_at: impl FnMut(f32, f32) -> Option<WaterSample>,
) -> HullForces {
    let mut total = HullForces::default();
    if !(hull.draft > 0.0
        && hull.half_beam > 0.0
        && hull.half_length > 0.0
        && gravity > 0.0
        && config.mass_kg > 0.0
        && config.top_speed_m_s > 0.0)
    {
        return total;
    }
    let up = Vector::y();
    let bow = body.rotation() * Vector::z();
    let forward = (bow - up * bow.y)
        .try_normalize(1.0e-5)
        .unwrap_or_else(|| (body.rotation() * Vector::x()).cross(&up).normalize());
    let side = up.cross(&forward);
    let share = config.mass_kg / 6.0;
    // The columns together displace one hull mass at design draft. This
    // vertical derivative gives a damped heave response at any vessel scale.
    let damping = 1.55 * (gravity / hull.draft).sqrt();
    let throttle = helm.throttle.clamp(-1.0, 1.0);
    let brake = helm.brake.clamp(0.0, 1.0);
    let steer = helm.steer.clamp(-1.0, 1.0);
    for station in [-0.72, 0.0, 0.72] {
        for across in [-0.70, 0.70] {
            let keel = body.position()
                * point![
                    across * hull.half_beam,
                    hull.local_waterline - hull.draft,
                    station * hull.half_length
                ];
            let Some(water) = water_at(keel.x, keel.z) else {
                continue;
            };
            let depth = (water.height - keel.y).clamp(0.0, 2.0 * hull.draft);
            if depth == 0.0 {
                continue;
            }
            let immersed = depth / hull.draft;
            let wet = immersed.min(1.0);
            let center = keel + up * (0.5 * depth);
            let flow = body.velocity_at_point(&center) - water.velocity;
            let surge = flow.dot(&forward);
            let sway = flow.dot(&side);
            let lift = (gravity * immersed - damping * flow.y * wet).clamp(0.0, 3.0 * gravity);
            // Quadratic surge drag balances rated thrust at design speed.
            // Transverse drag uses point velocity, so it also damps yaw.
            let ratio = surge / config.top_speed_m_s;
            let surge_drag =
                -config.thrust_n / 6.0 * ratio * ratio.abs() - share * brake * 0.55 * surge;
            let sway_drag = -share * sway * (0.45 + 0.025 * sway.abs());
            let mut force = up * (share * lift) + (forward * surge_drag + side * sway_drag) * wet;
            if station < 0.0 {
                // The two immersed stern columns share propulsion and helm.
                // A coasting hull can steer; flow over the rudder reverses astern.
                let rudder_flow = surge.clamp(-config.top_speed_m_s, config.top_speed_m_s);
                let rudder = steer * 1.5 * rudder_flow * rudder_flow.abs() / hull.half_length;
                let thrust = config.thrust_n * throttle * if throttle < 0.0 { 0.55 } else { 1.0 };
                force += (forward * thrust + side * (config.mass_kg * rudder)) * (0.5 * wet);
            }
            total.force += force;
            total.torque += (center - body.center_of_mass()).cross(&force);
        }
    }
    total
}
