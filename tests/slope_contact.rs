use avenlab_physics::suspension::{Wheel, WheelConfig, build_suspension_contact, cast_wheel_ground};
use avenlab_physics::tire::{WheelId, steering::SteeringState};
use rapier3d::math::Rotation;
use rapier3d::prelude::*;

fn wheel() -> Wheel {
    Wheel::new(WheelConfig {
        id: WheelId::FL,
        offset: Point::origin(),
        rest_length: 0.18,
        max_length: 0.12,
        radius: 0.33,
        stiffness: 48_295.38,
        damping: 8_255.57,
        drive: true,
        steer: true,
    })
}

fn road_fixture(grade: f32, bank: f32, upright_body: bool, compression: f32)
    -> (Wheel, RigidBodyHandle, RigidBodySet, ColliderSet, QueryPipeline, Vector<Real>)
{
    let road_rotation = Rotation::from_euler_angles(-grade.atan(), 0.0, bank);
    let normal = road_rotation * Vector::y();
    let body_rotation = if upright_body { Rotation::identity() } else { road_rotation };
    let strut = body_rotation * -Vector::y();
    let wheel = wheel();
    let incidence = -strut.dot(&normal);
    let length = wheel.full_droop_length() - compression;
    // A wheel center stays one radius above the plane along its normal, even
    // while its chassis strut is tilted relative to that plane.
    let origin = -strut * (length + wheel.radius / incidence);
    let mut bodies = RigidBodySet::new();
    let handle = bodies.insert(RigidBodyBuilder::dynamic()
        .position(Isometry::from_parts(origin.into(), body_rotation)).build());
    let mut colliders = ColliderSet::new();
    colliders.insert(ColliderBuilder::cuboid(1_000.0, 0.1, 1_000.0)
        .position(Isometry::from_parts((-normal * 0.1).into(), road_rotation)).build());
    let mut query = QueryPipeline::new();
    query.update(&colliders);
    (wheel, handle, bodies, colliders, query, normal)
}

#[test]
fn steady_uphill_downhill_and_banked_motion_keeps_support_and_tire_plane() {
    for grade in [0.08, -0.25, -0.08, 0.0, 0.25] {
        for bank in [0.0, -0.16, 0.16] {
            let (wheel, handle, mut bodies, colliders, query, normal) = road_fixture(grade, bank, false, 0.065);
            let forward = bodies[handle].rotation() * Vector::z();
            let mut resting_load = None;
            for speed in [0.0, 5.0, 20.0, 45.0, 70.0] {
                bodies[handle].set_linvel(forward * speed, true);
                let contact = build_suspension_contact(&wheel, &SteeringState::default(), &bodies[handle],
                    &query, &bodies, &colliders, handle, 3_140.0, InteractionGroups::all()).unwrap();
                let expected = *resting_load.get_or_insert(contact.normal_force);
                assert!((contact.normal_force-expected).abs() < 1.0,
                    "speed {speed} on grade {grade} changed support from {expected} to {}", contact.normal_force);
                assert!(contact.suspension_vel.abs() < 1.0e-4,
                    "steady speed {speed} on grade {grade} bank {bank} is not suspension travel: {}", contact.suspension_vel);
                assert!(contact.normal_force > 3_000.0);
                if speed > 0.0 {
                    assert!((contact.ground_normal-normal).norm() < 1.0e-5, "contact normal must follow the road");
                    assert!(contact.forward.dot(&normal).abs() < 1.0e-5);
                    assert!(contact.side.dot(&normal).abs() < 1.0e-5);
                }
                let patch = contact.tire_patch(&wheel, &bodies[handle], 1.0, 0.0);
                assert!(patch.normal_force > 3_000.0, "steering must retain its tire load on a climb");
            }
        }
    }
}

#[test]
fn abs_tcs_and_combined_grip_are_invariant_when_the_road_is_tilted() {
    use avenlab_physics::tire::{ControlInput, SolveContext, solve_step};
    let (wheel, handle, mut bodies, colliders, query, _) = road_fixture(0.0, 0.0, false, 0.065);
    bodies[handle].set_linvel(vector![5.0, 0.0, 30.0], true);
    let contact = build_suspension_contact(&wheel, &SteeringState::default(), &bodies[handle],
        &query, &bodies, &colliders, handle, 3_140.0, InteractionGroups::all()).unwrap();
    let base = contact.tire_patch(&wheel, &bodies[handle], 1.0, 0.0);
    let context = SolveContext { dt: 1.0 / 120.0, mass: 1_280.0, engine_force: 20_000.0,
        brake_force: 30_000.0, abs_enabled: true, tcs_enabled: true, abs_limit: 0.9,
        tcs_limit: 0.85, driven_wheels: 2.0, base_front_bias: 0.66, bias_gain: 0.25,
        wheelbase: 2.6, mu_base: 1.0 };
    let rotation = Rotation::from_euler_angles(-0.35, 0.4, 0.18);
    let rotated = |value: [f32; 3]| -> [f32; 3] { (rotation * Vector::from(value)).into() };
    for control in [ControlInput { throttle: 1.0, ..ControlInput::default() },
        ControlInput { brake: 1.0, ..ControlInput::default() },
        ControlInput { throttle: 0.6, brake: 0.4, ..ControlInput::default() }] {
        let expected = solve_step(&context, &control, &mut [base]).impulses[0].impulse;
        let mut tilted = base;
        tilted.forward = rotated(base.forward); tilted.side = rotated(base.side);
        tilted.vel_world = rotated(base.vel_world); tilted.brake_dir = rotated(base.brake_dir);
        let actual = solve_step(&context, &control, &mut [tilted]).impulses[0].impulse;
        let error = (Vector::from(actual) - Vector::from(rotated(expected))).norm();
        assert!(error < 1.0e-4, "tilting the same contact changed its grip budget by {error} N*s");
        assert!(Vector::from(actual).norm() <= base.normal_force * context.dt + 1.0e-4);
    }
}

#[test]
fn tilted_strut_radius_and_droop_match_the_surface_plane() {
    for grade in [-0.3, 0.3] {
        for compression in [0.0, 0.065, 0.12] {
            let (wheel, handle, bodies, colliders, query, normal) = road_fixture(grade, 0.18, true, compression);
            let hit = cast_wheel_ground(&wheel, &bodies[handle], &query, &bodies, &colliders,
                handle, InteractionGroups::all()).expect("a tilted tire at full droop still reaches its support");
            assert!((hit.hit_point-hit.origin).norm() <= wheel.ground_ray_length());
            assert!((hit.compression-compression).abs() < 1.0e-5,
                "slope must not add fictitious travel: expected {compression}, got {}", hit.compression);
            let center = hit.origin + bodies[handle].rotation() * -Vector::y() * (wheel.full_droop_length()-hit.compression);
            assert!((normal.dot(&center.coords)-wheel.radius).abs() < 1.0e-5,
                "wheel center must remain a radius from the supporting plane");
        }
    }
}

#[test]
fn real_motion_toward_and_away_from_a_slope_still_changes_damping() {
    let (wheel, handle, mut bodies, colliders, query, normal) = road_fixture(0.12, 0.0, false, 0.065);
    let tangent = bodies[handle].rotation() * Vector::z();
    let mut loads = Vec::new();
    for rebound in [-0.1, 0.0, 0.1] {
        bodies[handle].set_linvel(tangent * 30.0 + normal * rebound, true);
        let contact = build_suspension_contact(&wheel, &SteeringState::default(), &bodies[handle],
            &query, &bodies, &colliders, handle, 3_140.0, InteractionGroups::all()).unwrap();
        assert!((contact.suspension_vel-rebound).abs() < 1.0e-5);
        loads.push(contact.normal_force);
    }
    assert!(loads[0]>loads[1] && loads[1]>loads[2]);
}


#[test]
fn supporting_collider_is_the_surface_under_the_wheel() {
    use avenlab_physics::suspension::build_suspension_contact_with_collider;
    let (wheel, handle, bodies, mut colliders, mut query, _) = road_fixture(0.0, 0.0, false, 0.065);
    let top = colliders.insert(ColliderBuilder::cuboid(10.0, 0.01, 10.0)
        .translation(vector![0.0, 0.03, 0.0]));
    colliders.insert(ColliderBuilder::cuboid(10.0, 0.01, 10.0)
        .translation(vector![0.0, 0.08, 0.0]).sensor(true));
    query.update(&colliders);
    let (support, contact) = build_suspension_contact_with_collider(
        &wheel, &SteeringState::default(), &bodies[handle], &query, &bodies,
        &colliders, handle, 3_140.0, InteractionGroups::all(),
    ).unwrap();
    assert_eq!(support, top);
    assert!((contact.hit_point.y - 0.04).abs() < 1.0e-5);
}
