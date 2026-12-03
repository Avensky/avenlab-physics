use avenlab_physics::watercraft::{
    Helm, HullConfig, HullForces, HullGeometry, WaterSample, displacement_forces,
};
use rapier3d::prelude::*;

const MASS: f32 = 12000.0;
const G: f32 = 9.81;
const HULL: HullGeometry = HullGeometry {
    half_beam: 3.0,
    half_length: 12.0,
    draft: 1.5,
    local_waterline: -1.0,
};
const CONFIG: HullConfig = HullConfig {
    mass_kg: MASS,
    thrust_n: 6000.0,
    top_speed_m_s: 10.0,
};

fn loads(
    body: &RigidBody,
    helm: Helm,
    current: Vector<Real>,
    wet: impl Fn(f32, f32) -> bool,
) -> HullForces {
    displacement_forces(body, CONFIG, HULL, helm, G, |x, z| {
        wet(x, z).then_some(WaterSample {
            height: -1.0,
            velocity: current,
        })
    })
}

#[test]
fn flat_water_balances_weight_and_partial_water_supports_only_wet_stations() {
    let hull = RigidBodyBuilder::dynamic().build();
    let full = loads(&hull, Helm::default(), Vector::zeros(), |_, _| true);
    assert!((full.force - Vector::y() * MASS * G).norm() < 0.1);
    assert!(full.torque.norm() < 0.1);
    let port_only = loads(&hull, Helm::default(), Vector::zeros(), |x, _| x < 0.0);
    assert!((port_only.force.y - full.force.y * 0.5).abs() < 0.1);
    assert!(port_only.torque.z < 0.0);
    let bow_only = loads(
        &hull,
        Helm {
            throttle: 1.0,
            ..Helm::default()
        },
        Vector::zeros(),
        |_, z| z > 0.0,
    );
    assert!((bow_only.force.y - full.force.y / 3.0).abs() < 0.1);
    assert!(bow_only.torque.x < 0.0);
    assert_eq!(bow_only.force.z, 0.0);
}

#[test]
fn dry_hull_has_no_lift_drag_thrust_or_helm() {
    let helm = Helm {
        throttle: 1.0,
        brake: 0.5,
        steer: 1.0,
    };
    for (height, present) in [(0.0, false), (5.0, true)] {
        let hull = RigidBodyBuilder::dynamic()
            .translation(vector![0.0, height, 0.0])
            .linvel(Vector::z() * 4.0)
            .build();
        let dry = loads(&hull, helm, Vector::zeros(), |_, _| present);
        assert_eq!(dry.force, Vector::zeros());
        assert_eq!(dry.torque, Vector::zeros());
    }
}

#[test]
fn helm_requires_relative_flow_and_reverses_while_coasting_astern() {
    let helm = Helm {
        steer: 1.0,
        ..Helm::default()
    };
    let yaw = |speed, current| {
        let hull = RigidBodyBuilder::dynamic()
            .linvel(Vector::z() * speed)
            .build();
        loads(&hull, helm, Vector::z() * current, |_, _| true)
            .torque
            .y
    };
    assert_eq!(yaw(3.0, 3.0), 0.0);
    assert!(yaw(3.0, 0.0) < 0.0);
    assert!(yaw(-3.0, 0.0) > 0.0);
    assert!((yaw(7.0, 4.0) - yaw(3.0, 0.0)).abs() < 0.1);
}

#[test]
fn heel_trim_and_rotation_generate_opposing_moments() {
    for axis in [Vector::x(), Vector::z()] {
        let tilted = RigidBodyBuilder::dynamic().rotation(axis * 0.08).build();
        assert!(
            loads(&tilted, Helm::default(), Vector::zeros(), |_, _| true)
                .torque
                .dot(&axis)
                < 0.0
        );
        let rotating = RigidBodyBuilder::dynamic().angvel(axis * 0.1).build();
        assert!(
            loads(&rotating, Helm::default(), Vector::zeros(), |_, _| true)
                .torque
                .dot(&axis)
                < 0.0
        );
    }
}
