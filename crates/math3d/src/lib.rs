//! Small `no_std` linear algebra for 3-D rigid-body work.
//!
//! All transcendental functions go through `libm`, so results are bit-identical
//! on every platform the workspace builds for.
//!
//! Quaternions are scalar-first Hamilton quaternions. A quaternion `q` used as an
//! attitude maps body-frame vectors into the world frame: `v_world = q.rotate(v_body)`.

#![no_std]
#![allow(clippy::needless_range_loop)]

use core::ops::{Add, AddAssign, Div, Index, Mul, Neg, Sub, SubAssign};

pub use libm;

#[inline]
pub fn sqrt(x: f64) -> f64 {
    libm::sqrt(x)
}
#[inline]
pub fn sin(x: f64) -> f64 {
    libm::sin(x)
}
#[inline]
pub fn cos(x: f64) -> f64 {
    libm::cos(x)
}
#[inline]
pub fn tan(x: f64) -> f64 {
    libm::tan(x)
}
#[inline]
pub fn asin(x: f64) -> f64 {
    libm::asin(x)
}
#[inline]
pub fn acos(x: f64) -> f64 {
    libm::acos(x)
}
#[inline]
pub fn atan2(y: f64, x: f64) -> f64 {
    libm::atan2(y, x)
}
#[inline]
pub fn exp(x: f64) -> f64 {
    libm::exp(x)
}
#[inline]
pub fn tanh(x: f64) -> f64 {
    libm::tanh(x)
}
#[inline]
pub fn ln(x: f64) -> f64 {
    libm::log(x)
}
#[inline]
pub fn powf(x: f64, y: f64) -> f64 {
    libm::pow(x, y)
}
#[inline]
pub fn abs(x: f64) -> f64 {
    libm::fabs(x)
}
#[inline]
pub fn clamp(x: f64, lo: f64, hi: f64) -> f64 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

/// Standard gravity, m/s^2.
pub const G0: f64 = 9.80665;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub const ZERO: Vec3 = Vec3::new(0.0, 0.0, 0.0);
    pub const X: Vec3 = Vec3::new(1.0, 0.0, 0.0);
    pub const Y: Vec3 = Vec3::new(0.0, 1.0, 0.0);
    pub const Z: Vec3 = Vec3::new(0.0, 0.0, 1.0);

    #[inline]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Vec3 { x, y, z }
    }
    #[inline]
    pub fn from_array(a: [f64; 3]) -> Self {
        Vec3::new(a[0], a[1], a[2])
    }
    #[inline]
    pub fn to_array(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }
    #[inline]
    pub fn dot(self, o: Vec3) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    #[inline]
    pub fn cross(self, o: Vec3) -> Vec3 {
        Vec3::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    #[inline]
    pub fn norm_sq(self) -> f64 {
        self.dot(self)
    }
    #[inline]
    pub fn norm(self) -> f64 {
        sqrt(self.norm_sq())
    }
    /// Unit vector, or `fallback` when the norm is (near) zero.
    #[inline]
    pub fn normalized_or(self, fallback: Vec3) -> Vec3 {
        let n = self.norm();
        if n > 1e-12 {
            self / n
        } else {
            fallback
        }
    }
    #[inline]
    pub fn horizontal_norm(self) -> f64 {
        sqrt(self.x * self.x + self.y * self.y)
    }
    #[inline]
    pub fn scale(self, s: f64) -> Vec3 {
        Vec3::new(self.x * s, self.y * s, self.z * s)
    }
    #[inline]
    pub fn hadamard(self, o: Vec3) -> Vec3 {
        Vec3::new(self.x * o.x, self.y * o.y, self.z * o.z)
    }
    #[inline]
    pub fn lerp(self, o: Vec3, t: f64) -> Vec3 {
        self + (o - self) * t
    }
    #[inline]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}

impl Add for Vec3 {
    type Output = Vec3;
    #[inline]
    fn add(self, o: Vec3) -> Vec3 {
        Vec3::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl AddAssign for Vec3 {
    #[inline]
    fn add_assign(&mut self, o: Vec3) {
        *self = *self + o;
    }
}
impl Sub for Vec3 {
    type Output = Vec3;
    #[inline]
    fn sub(self, o: Vec3) -> Vec3 {
        Vec3::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl SubAssign for Vec3 {
    #[inline]
    fn sub_assign(&mut self, o: Vec3) {
        *self = *self - o;
    }
}
impl Mul<f64> for Vec3 {
    type Output = Vec3;
    #[inline]
    fn mul(self, s: f64) -> Vec3 {
        self.scale(s)
    }
}
impl Mul<Vec3> for f64 {
    type Output = Vec3;
    #[inline]
    fn mul(self, v: Vec3) -> Vec3 {
        v.scale(self)
    }
}
impl Div<f64> for Vec3 {
    type Output = Vec3;
    #[inline]
    fn div(self, s: f64) -> Vec3 {
        Vec3::new(self.x / s, self.y / s, self.z / s)
    }
}
impl Neg for Vec3 {
    type Output = Vec3;
    #[inline]
    fn neg(self) -> Vec3 {
        Vec3::new(-self.x, -self.y, -self.z)
    }
}
impl Index<usize> for Vec3 {
    type Output = f64;
    #[inline]
    fn index(&self, i: usize) -> &f64 {
        match i {
            0 => &self.x,
            1 => &self.y,
            _ => &self.z,
        }
    }
}

/// Row-major 3x3 matrix.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat3 {
    pub m: [[f64; 3]; 3],
}

impl Mat3 {
    pub const IDENTITY: Mat3 = Mat3 {
        m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
    };
    pub fn diag(d: Vec3) -> Mat3 {
        Mat3 {
            m: [[d.x, 0.0, 0.0], [0.0, d.y, 0.0], [0.0, 0.0, d.z]],
        }
    }
    /// Skew-symmetric matrix `[v x]` such that `skew(a) * b == a.cross(b)`.
    pub fn skew(v: Vec3) -> Mat3 {
        Mat3 {
            m: [[0.0, -v.z, v.y], [v.z, 0.0, -v.x], [-v.y, v.x, 0.0]],
        }
    }
    pub fn mul_vec(&self, v: Vec3) -> Vec3 {
        let m = &self.m;
        Vec3::new(
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
        )
    }
    pub fn mul_mat(&self, o: &Mat3) -> Mat3 {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell =
                    self.m[i][0] * o.m[0][j] + self.m[i][1] * o.m[1][j] + self.m[i][2] * o.m[2][j];
            }
        }
        Mat3 { m: r }
    }
    pub fn transpose(&self) -> Mat3 {
        let m = &self.m;
        Mat3 {
            m: [
                [m[0][0], m[1][0], m[2][0]],
                [m[0][1], m[1][1], m[2][1]],
                [m[0][2], m[1][2], m[2][2]],
            ],
        }
    }
}

/// Scalar-first Hamilton quaternion `w + xi + yj + zk`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Default for Quat {
    fn default() -> Self {
        Quat::IDENTITY
    }
}

impl Quat {
    pub const IDENTITY: Quat = Quat {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    #[inline]
    pub const fn new(w: f64, x: f64, y: f64, z: f64) -> Self {
        Quat { w, x, y, z }
    }
    pub fn from_array(a: [f64; 4]) -> Self {
        Quat::new(a[0], a[1], a[2], a[3])
    }
    pub fn to_array(self) -> [f64; 4] {
        [self.w, self.x, self.y, self.z]
    }
    /// Rotation of `angle` radians about `axis` (need not be unit).
    pub fn from_axis_angle(axis: Vec3, angle: f64) -> Quat {
        let a = axis.normalized_or(Vec3::Z);
        let (s, c) = (sin(0.5 * angle), cos(0.5 * angle));
        Quat::new(c, a.x * s, a.y * s, a.z * s)
    }
    /// Exponential map of a rotation vector (axis * angle).
    pub fn from_rotation_vector(v: Vec3) -> Quat {
        let angle = v.norm();
        if angle < 1e-9 {
            // Second-order accurate small-angle form, renormalized.
            Quat::new(1.0, 0.5 * v.x, 0.5 * v.y, 0.5 * v.z).normalized()
        } else {
            Quat::from_axis_angle(v, angle)
        }
    }
    /// Shortest rotation taking unit vector `a` onto unit vector `b`.
    pub fn from_two_vectors(a: Vec3, b: Vec3) -> Quat {
        let d = a.dot(b);
        if d < -0.999_999_999 {
            let ortho = if abs(a.x) < 0.9 { Vec3::X } else { Vec3::Y };
            return Quat::from_axis_angle(a.cross(ortho), core::f64::consts::PI);
        }
        let c = a.cross(b);
        Quat::new(1.0 + d, c.x, c.y, c.z).normalized()
    }
    #[inline]
    pub fn norm(self) -> f64 {
        sqrt(self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z)
    }
    #[inline]
    pub fn normalized(self) -> Quat {
        let n = self.norm();
        Quat::new(self.w / n, self.x / n, self.y / n, self.z / n)
    }
    #[inline]
    pub fn conj(self) -> Quat {
        Quat::new(self.w, -self.x, -self.y, -self.z)
    }
    #[inline]
    pub fn vec(self) -> Vec3 {
        Vec3::new(self.x, self.y, self.z)
    }
    /// Rotate a vector by this (unit) quaternion: `q v q*`.
    #[inline]
    pub fn rotate(self, v: Vec3) -> Vec3 {
        let u = self.vec();
        let t = u.cross(v) * 2.0;
        v + t * self.w + u.cross(t)
    }
    /// Rotate by the inverse rotation: `q* v q`.
    #[inline]
    pub fn rotate_inv(self, v: Vec3) -> Vec3 {
        self.conj().rotate(v)
    }
    pub fn to_mat3(self) -> Mat3 {
        let (w, x, y, z) = (self.w, self.x, self.y, self.z);
        Mat3 {
            m: [
                [
                    1.0 - 2.0 * (y * y + z * z),
                    2.0 * (x * y - w * z),
                    2.0 * (x * z + w * y),
                ],
                [
                    2.0 * (x * y + w * z),
                    1.0 - 2.0 * (x * x + z * z),
                    2.0 * (y * z - w * x),
                ],
                [
                    2.0 * (x * z - w * y),
                    2.0 * (y * z + w * x),
                    1.0 - 2.0 * (x * x + y * y),
                ],
            ],
        }
    }
    /// Quaternion kinematics `q_dot = 0.5 * q (x) [0, omega_body]`.
    #[inline]
    pub fn derivative(self, omega_body: Vec3) -> Quat {
        let p = self * Quat::new(0.0, omega_body.x, omega_body.y, omega_body.z);
        Quat::new(0.5 * p.w, 0.5 * p.x, 0.5 * p.y, 0.5 * p.z)
    }
    #[inline]
    pub fn add_scaled(self, d: Quat, h: f64) -> Quat {
        Quat::new(
            self.w + d.w * h,
            self.x + d.x * h,
            self.y + d.y * h,
            self.z + d.z * h,
        )
    }
    /// Normalized linear interpolation (adequate for the short arcs it is used on).
    pub fn nlerp(self, o: Quat, t: f64) -> Quat {
        let o = if self.w * o.w + self.x * o.x + self.y * o.y + self.z * o.z < 0.0 {
            Quat::new(-o.w, -o.x, -o.y, -o.z)
        } else {
            o
        };
        Quat::new(
            self.w + (o.w - self.w) * t,
            self.x + (o.x - self.x) * t,
            self.y + (o.y - self.y) * t,
            self.z + (o.z - self.z) * t,
        )
        .normalized()
    }
    /// Angle between the body +z axis and world +z (vehicle tilt from vertical), rad.
    pub fn tilt(self) -> f64 {
        let bz = self.rotate(Vec3::Z);
        acos(clamp(bz.z, -1.0, 1.0))
    }
}

impl Mul for Quat {
    type Output = Quat;
    #[inline]
    fn mul(self, o: Quat) -> Quat {
        Quat::new(
            self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
            self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Vec3, b: Vec3, tol: f64) -> bool {
        (a - b).norm() < tol
    }

    #[test]
    fn rotation_matches_matrix() {
        let q = Quat::from_axis_angle(Vec3::new(0.3, -0.5, 0.8), 1.1);
        let v = Vec3::new(1.0, 2.0, -0.5);
        assert!(close(q.rotate(v), q.to_mat3().mul_vec(v), 1e-12));
        assert!(close(q.rotate_inv(q.rotate(v)), v, 1e-12));
    }

    #[test]
    fn axis_rotation_convention() {
        // +90 deg about z takes x onto y.
        let q = Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2);
        assert!(close(q.rotate(Vec3::X), Vec3::Y, 1e-12));
    }

    #[test]
    fn two_vector_rotation() {
        let a = Vec3::new(0.0, 0.0, 1.0);
        let b = Vec3::new(0.3, -0.2, 0.9).normalized_or(Vec3::Z);
        assert!(close(Quat::from_two_vectors(a, b).rotate(a), b, 1e-12));
        assert!(close(Quat::from_two_vectors(a, -a).rotate(a), -a, 1e-9));
    }

    #[test]
    fn skew_is_cross() {
        let a = Vec3::new(1.0, -2.0, 0.5);
        let b = Vec3::new(0.2, 0.4, -3.0);
        assert!(close(Mat3::skew(a).mul_vec(b), a.cross(b), 1e-12));
    }

    #[test]
    fn tilt_of_rotation() {
        let q = Quat::from_axis_angle(Vec3::X, 0.2);
        assert!(abs(q.tilt() - 0.2) < 1e-12);
    }
}
