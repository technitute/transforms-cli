#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace transforms {

// ── Scalar ────────────────────────────────────────────────────────────────────
using Scalar = double;

// ── Vectors ───────────────────────────────────────────────────────────────────
using Vector3 = Eigen::Matrix<Scalar, 3, 1>;

// ── Matrices ──────────────────────────────────────────────────────────────────
using Matrix3 = Eigen::Matrix<Scalar, 3, 3>;

// ── Rotation representations ──────────────────────────────────────────────────
using DCM        = Matrix3;                    // Direction Cosine Matrix — SO(3)
using Quaternion = Eigen::Quaternion<Scalar>;  // unit quaternion (w, x, y, z storage)
using AngleAxis  = Eigen::AngleAxis<Scalar>;   // axis-angle

} // namespace transforms
