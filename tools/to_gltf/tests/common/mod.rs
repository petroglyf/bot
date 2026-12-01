//! Shared round-trip comparison: every URDF field, compared semantically.
#![allow(dead_code)] // each test binary uses a subset

use nalgebra::{Isometry3, Matrix3, Translation3, UnitQuaternion, Vector3};

const TOL: f64 = 1e-9;

fn pose(p: &urdf_rs::Pose) -> Isometry3<f64> {
    let [x, y, z] = p.xyz.0;
    let [r, pi, ya] = p.rpy.0;
    Isometry3::from_parts(
        Translation3::new(x, y, z),
        UnitQuaternion::from_euler_angles(r, pi, ya),
    )
}

fn same_pose(a: &urdf_rs::Pose, b: &urdf_rs::Pose, what: &str) {
    let (a, b) = (pose(a), pose(b));
    assert!(
        (a.translation.vector - b.translation.vector).norm() < TOL,
        "{what}: translation"
    );
    assert!(a.rotation.angle_to(&b.rotation) < TOL, "{what}: rotation");
}

fn link_frame_inertia(i: &urdf_rs::Inertial) -> Matrix3<f64> {
    let r = pose(&i.origin).rotation.to_rotation_matrix().into_inner();
    let t = &i.inertia;
    r * Matrix3::new(
        t.ixx, t.ixy, t.ixz, t.ixy, t.iyy, t.iyz, t.ixz, t.iyz, t.izz,
    ) * r.transpose()
}

fn same_geometry(a: &urdf_rs::Geometry, b: &urdf_rs::Geometry, what: &str) {
    use urdf_rs::Geometry as G;
    match (a, b) {
        (G::Box { size: x }, G::Box { size: y }) => assert_eq!(x.0, y.0, "{what}"),
        (
            G::Cylinder {
                radius: r1,
                length: l1,
            },
            G::Cylinder {
                radius: r2,
                length: l2,
            },
        )
        | (
            G::Capsule {
                radius: r1,
                length: l1,
            },
            G::Capsule {
                radius: r2,
                length: l2,
            },
        ) => {
            assert_eq!((r1, l1), (r2, l2), "{what}");
        }
        (G::Sphere { radius: r1 }, G::Sphere { radius: r2 }) => assert_eq!(r1, r2, "{what}"),
        (
            G::Mesh {
                filename: f1,
                scale: s1,
            },
            G::Mesh {
                filename: f2,
                scale: s2,
            },
        ) => {
            assert_eq!(f1, f2, "{what}");
            assert_eq!(s1.map(|s| s.0), s2.map(|s| s.0), "{what}");
        }
        _ => panic!("{what}: geometry kind changed: {a:?} vs {b:?}"),
    }
}

/// Assert that `b` (recovered) describes the same robot as `a` (original).
pub fn assert_same_robot(a: &urdf_rs::Robot, b: &urdf_rs::Robot) {
    assert_eq!(a.name, b.name);
    assert_eq!(a.materials.len(), b.materials.len());
    for (ma, mb) in a.materials.iter().zip(&b.materials) {
        assert_eq!(ma.name, mb.name);
        assert_eq!(
            ma.color.as_ref().map(|c| c.rgba.0),
            mb.color.as_ref().map(|c| c.rgba.0)
        );
    }

    let mut names_a: Vec<_> = a.links.iter().map(|l| &l.name).collect();
    let mut names_b: Vec<_> = b.links.iter().map(|l| &l.name).collect();
    names_a.sort();
    names_b.sort();
    assert_eq!(names_a, names_b);

    for la in &a.links {
        let lb = b.links.iter().find(|l| l.name == la.name).unwrap();
        let what = &la.name;
        assert_eq!(
            la.inertial.mass.value, lb.inertial.mass.value,
            "{what} mass"
        );
        if la.inertial.mass.value > 0.0 {
            let com = |i: &urdf_rs::Inertial| Vector3::from(i.origin.xyz.0);
            assert!(
                (com(&la.inertial) - com(&lb.inertial)).norm() < TOL,
                "{what} centre of mass"
            );
            let d = link_frame_inertia(&la.inertial) - link_frame_inertia(&lb.inertial);
            assert!(d.norm() < TOL, "{what} inertia in the link frame");
        }
        assert_eq!(la.visual.len(), lb.visual.len(), "{what} visuals");
        for (va, vb) in la.visual.iter().zip(&lb.visual) {
            assert_eq!(va.name, vb.name, "{what} visual name");
            same_pose(&va.origin, &vb.origin, &format!("{what} visual"));
            same_geometry(&va.geometry, &vb.geometry, &format!("{what} visual"));
            let m = |v: &urdf_rs::Visual| {
                v.material
                    .as_ref()
                    .map(|m| (m.name.clone(), m.color.as_ref().map(|c| c.rgba.0)))
            };
            assert_eq!(m(va), m(vb), "{what} visual material");
        }
        assert_eq!(la.collision.len(), lb.collision.len(), "{what} collisions");
        for (ca, cb) in la.collision.iter().zip(&lb.collision) {
            assert_eq!(ca.name, cb.name, "{what} collision name");
            same_pose(&ca.origin, &cb.origin, &format!("{what} collision"));
            same_geometry(&ca.geometry, &cb.geometry, &format!("{what} collision"));
        }
    }

    assert_eq!(a.joints.len(), b.joints.len());
    for ja in &a.joints {
        let jb = b.joints.iter().find(|j| j.name == ja.name).unwrap();
        let what = &ja.name;
        assert_eq!(ja.joint_type, jb.joint_type, "{what} type");
        assert_eq!(
            (&ja.parent.link, &ja.child.link),
            (&jb.parent.link, &jb.child.link),
            "{what} links"
        );
        same_pose(&ja.origin, &jb.origin, what);
        // URDF ignores the axis of fixed, floating and spherical joints (NAO writes
        // "0 0 0" there; the round trip returns the default "1 0 0").
        use urdf_rs::JointType as J;
        if !matches!(ja.joint_type, J::Fixed | J::Floating | J::Spherical) {
            let axis = |j: &urdf_rs::Joint| Vector3::from(j.axis.xyz.0).normalize();
            assert!((axis(ja) - axis(jb)).norm() < TOL, "{what} axis");
        }
        if matches!(
            ja.joint_type,
            urdf_rs::JointType::Revolute | urdf_rs::JointType::Prismatic
        ) {
            assert_eq!(
                (ja.limit.lower, ja.limit.upper),
                (jb.limit.lower, jb.limit.upper),
                "{what} range"
            );
        }
        assert_eq!(
            (ja.limit.effort, ja.limit.velocity),
            (jb.limit.effort, jb.limit.velocity),
            "{what} effort/velocity"
        );
        assert_eq!(
            format!("{:?}", ja.dynamics),
            format!("{:?}", jb.dynamics),
            "{what} dynamics"
        );
        assert_eq!(
            format!("{:?}", ja.mimic),
            format!("{:?}", jb.mimic),
            "{what} mimic"
        );
        assert_eq!(
            format!("{:?}", ja.safety_controller),
            format!("{:?}", jb.safety_controller),
            "{what} safety"
        );
        assert_eq!(
            format!("{:?}", ja.calibration),
            format!("{:?}", jb.calibration),
            "{what} calibration"
        );
    }
}
