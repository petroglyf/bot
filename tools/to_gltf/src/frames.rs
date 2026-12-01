//! Frame math shared by both directions: URDF poses, joint-axis frames, and inertia.

use nalgebra::{Matrix3, Quaternion, Rotation3, Translation3, Unit, UnitQuaternion, Vector3};

/// A rigid transform in f64.
pub type Pose = nalgebra::Isometry3<f64>;

/// A URDF `<origin xyz rpy>` as a transform. URDF's rpy is fixed-axis roll (X), then
/// pitch (Y), then yaw (Z): `R = Rz(yaw) · Ry(pitch) · Rx(roll)`.
#[must_use]
pub fn pose_from_urdf(origin: &urdf_rs::Pose) -> Pose {
    let [x, y, z] = origin.xyz.0;
    let [roll, pitch, yaw] = origin.rpy.0;
    Pose::from_parts(
        Translation3::new(x, y, z),
        UnitQuaternion::from_euler_angles(roll, pitch, yaw),
    )
}

/// The URDF `<origin>` for a transform.
#[must_use]
pub fn urdf_from_pose(pose: &Pose) -> urdf_rs::Pose {
    let (roll, pitch, yaw) = pose.rotation.euler_angles();
    let t = pose.translation.vector;
    urdf_rs::Pose {
        xyz: urdf_rs::Vec3([t.x, t.y, t.z].map(tidy)),
        rpy: urdf_rs::Vec3([roll, pitch, yaw].map(tidy)),
    }
}

/// Drop float noise from a recovered value: `-0` and anything below 1e-12 become `0`.
#[must_use]
pub fn tidy(v: f64) -> f64 {
    if v.abs() < 1e-12 {
        0.0
    } else {
        v
    }
}

/// The rotation that takes +X onto `axis`.
///
/// `KHR_physics_rigid_bodies` limits can only name a node's own X/Y/Z axes, so every
/// joint gets a frame whose X is the URDF joint axis. A zero axis counts as +X.
#[must_use]
pub fn rotation_x_to(axis: &Vector3<f64>) -> UnitQuaternion<f64> {
    let x = Vector3::x();
    let Some(axis) = Unit::try_new(*axis, 1e-12) else {
        return UnitQuaternion::identity();
    };
    UnitQuaternion::rotation_between(&x, &axis).unwrap_or_else(|| {
        // Exactly opposite: any half-turn about an axis perpendicular to X.
        UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f64::consts::PI)
    })
}

/// URDF cylinders and capsules run along their frame's Z; `KHR_implicit_shapes` ones run
/// along Y. A collider node's rotation is the URDF origin's rotation times this.
#[must_use]
pub fn z_along_y() -> UnitQuaternion<f64> {
    UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::FRAC_PI_2)
}

/// glTF is Y-up and URDF is Z-up: the root node applies this rotation (−90° about X).
#[must_use]
pub fn z_up_to_y_up() -> UnitQuaternion<f64> {
    UnitQuaternion::from_axis_angle(&Vector3::x_axis(), -std::f64::consts::FRAC_PI_2)
}

/// Mass properties as `KHR_physics_rigid_bodies` expresses them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Principal {
    /// Principal moments (kg·m²).
    pub diagonal: [f64; 3],
    /// Rotation from the principal axes to the link frame.
    pub orientation: UnitQuaternion<f64>,
}

/// The symmetric inertia tensor from URDF's six components.
#[must_use]
pub fn tensor(i: &urdf_rs::Inertia) -> Matrix3<f64> {
    Matrix3::new(
        i.ixx, i.ixy, i.ixz, //
        i.ixy, i.iyy, i.iyz, //
        i.ixz, i.iyz, i.izz,
    )
}

/// Decompose a link-frame inertia tensor into principal moments and orientation.
#[must_use]
pub fn principal(tensor: &Matrix3<f64>) -> Principal {
    let eigen = tensor.symmetric_eigen();
    let mut v = eigen.eigenvectors;
    if v.determinant() < 0.0 {
        // A proper rotation needs det = +1; flipping one principal axis keeps the tensor.
        v.set_column(2, &(-v.column(2)));
    }
    let rotation = Rotation3::from_matrix_unchecked(v);
    Principal {
        diagonal: [
            eigen.eigenvalues[0],
            eigen.eigenvalues[1],
            eigen.eigenvalues[2],
        ],
        orientation: UnitQuaternion::from_rotation_matrix(&rotation),
    }
}

/// The link-frame tensor `R · diag · Rᵀ` back from principal form.
#[must_use]
pub fn tensor_from_principal(p: &Principal) -> Matrix3<f64> {
    let r = p.orientation.to_rotation_matrix().into_inner();
    r * Matrix3::from_diagonal(&Vector3::from(p.diagonal)) * r.transpose()
}

/// A glTF `[x, y, z, w]` quaternion (as f64).
#[must_use]
pub fn xyzw(q: &UnitQuaternion<f64>) -> [f64; 4] {
    let q = q.quaternion();
    [q.i, q.j, q.k, q.w]
}

/// A unit quaternion from glTF `[x, y, z, w]`.
#[must_use]
pub fn from_xyzw(q: [f64; 4]) -> UnitQuaternion<f64> {
    UnitQuaternion::from_quaternion(Quaternion::new(q[3], q[0], q[1], q[2]))
}
