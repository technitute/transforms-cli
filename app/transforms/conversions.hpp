#pragma once

#include <array>
#include <cmath>
#include <numbers>
#include <vector>

#include "transforms/conventions.hpp"
#include "transforms/rigid_transform.hpp"
#include "transforms/types.hpp"

namespace transforms {

// ─── Internal helpers ─────────────────────────────────────────────────────────
namespace detail {

inline Scalar to_rad(Scalar a, AngleUnit u) noexcept {
    return u == AngleUnit::Degrees ? a * std::numbers::pi_v<Scalar> / 180 : a;
}
inline Scalar to_deg(Scalar a, AngleUnit u) noexcept {
    return u == AngleUnit::Degrees ? a * 180 / std::numbers::pi_v<Scalar> : a;
}

// Passive elementary rotation matrices (frame rotates, v_body = C * v_world).
inline DCM rx(Scalar a) noexcept {
    const Scalar c = std::cos(a);
    const Scalar s = std::sin(a);
    DCM m; m << 1, 0, 0, 0, c, s, 0, -s, c; return m;
}
inline DCM ry(Scalar a) noexcept {
    const Scalar c = std::cos(a);
    const Scalar s = std::sin(a);
    DCM m; m << c, 0, -s, 0, 1, 0, s, 0, c; return m;
}
inline DCM rz(Scalar a) noexcept {
    const Scalar c = std::cos(a);
    const Scalar s = std::sin(a);
    DCM m; m << c, s, 0, -s, c, 0, 0, 0, 1; return m;
}
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters) — axis is an internal index [0,2]
inline DCM elem(int axis, Scalar angle) noexcept {
    if (axis == 0) { return rx(angle); }
    if (axis == 1) { return ry(angle); }
    return rz(angle);
}

// Axis indices {a, b, c} for a given EulerOrder (always intrinsic interpretation).
inline std::array<int, 3> euler_axes(EulerOrder order) noexcept {
    switch (order) {
        case EulerOrder::XYZ: return {0, 1, 2};
        case EulerOrder::XZY: return {0, 2, 1};
        case EulerOrder::YXZ: return {1, 0, 2};
        case EulerOrder::YZX: return {1, 2, 0};
        case EulerOrder::ZXY: return {2, 0, 1};
        case EulerOrder::ZYX: return {2, 1, 0};
        case EulerOrder::XYX: return {0, 1, 0};
        case EulerOrder::XZX: return {0, 2, 0};
        case EulerOrder::YXY: return {1, 0, 1};
        case EulerOrder::YZY: return {1, 2, 1};
        case EulerOrder::ZXZ: return {2, 0, 2};
        default:              return {2, 1, 2};  // ZYZ
    }
}

// DCM → Euler extraction, intrinsic passive only.
// Returns {α, β, γ} for C = E_c(γ)·E_b(β)·E_a(α).
// At singularities α is set to zero (conventional choice).
inline Vector3 dcm_to_euler_intrinsic(const DCM& C, EulerOrder order) noexcept {
    constexpr auto eps = Scalar{1e-9};

    switch (order) {
        // ── Tait-Bryan ────────────────────────────────────────────────────────
        case EulerOrder::XYZ: {
            const Scalar β = std::asin(std::clamp(C(2, 0), Scalar{-1}, Scalar{1}));
            if (std::abs(std::cos(β)) < eps)
                return {0, β, std::atan2(C(0, 1), C(1, 1))};
            return {std::atan2(-C(2, 1), C(2, 2)), β, std::atan2(-C(1, 0), C(0, 0))};
        }
        case EulerOrder::XZY: {
            const Scalar β = std::asin(std::clamp(-C(1, 0), Scalar{-1}, Scalar{1}));
            if (std::abs(std::cos(β)) < eps)
                // -C(1,0)=sin(β)=±1; multiply y-arg to handle both +π/2 and -π/2
                return {0, β, std::atan2(-C(1, 0) * C(2, 1), C(2, 2))};
            return {std::atan2(C(1, 2), C(1, 1)), β, std::atan2(C(2, 0), C(0, 0))};
        }
        case EulerOrder::YXZ: {
            const Scalar β = std::asin(std::clamp(-C(2, 1), Scalar{-1}, Scalar{1}));
            if (std::abs(std::cos(β)) < eps)
                // -C(2,1)=sin(β)=±1; multiply y-arg to handle both +π/2 and -π/2
                return {0, β, std::atan2(-C(2, 1) * C(0, 2), C(0, 0))};
            return {std::atan2(C(2, 0), C(2, 2)), β, std::atan2(C(0, 1), C(1, 1))};
        }
        case EulerOrder::YZX: {
            const Scalar β = std::asin(std::clamp(C(0, 1), Scalar{-1}, Scalar{1}));
            if (std::abs(std::cos(β)) < eps)
                // C(0,1)=sin(β)=±1; multiply y-arg to handle both +π/2 and -π/2
                return {0, β, std::atan2(C(0, 1) * C(2, 0), C(2, 2))};
            return {std::atan2(-C(0, 2), C(0, 0)), β, std::atan2(-C(2, 1), C(1, 1))};
        }
        case EulerOrder::ZXY: {
            const Scalar β = std::asin(std::clamp(C(1, 2), Scalar{-1}, Scalar{1}));
            if (std::abs(std::cos(β)) < eps)
                // C(1,2)=sin(β)=±1; multiply y-arg to handle both +π/2 and -π/2
                return {0, β, std::atan2(C(1, 2) * C(0, 1), C(0, 0))};
            return {std::atan2(-C(1, 0), C(1, 1)), β, std::atan2(-C(0, 2), C(2, 2))};
        }
        case EulerOrder::ZYX: {
            const Scalar β = std::asin(std::clamp(-C(0, 2), Scalar{-1}, Scalar{1}));
            if (std::abs(std::cos(β)) < eps)
                // -C(0,2)=sin(β)=±1; multiply y-arg to handle both +π/2 and -π/2
                return {0, β, std::atan2(-C(0, 2) * C(1, 0), C(1, 1))};
            return {std::atan2(C(0, 1), C(0, 0)), β, std::atan2(C(1, 2), C(2, 2))};
        }
        // ── Proper Euler ──────────────────────────────────────────────────────
        case EulerOrder::ZXZ: {
            const Scalar β = std::acos(std::clamp(C(2, 2), Scalar{-1}, Scalar{1}));
            if (std::abs(std::sin(β)) < eps)
                // C(2,2)=cos(β)=±1 flips sign so β=0 gives α+γ and β=π gives γ-α.
                return {0, β, std::atan2(C(2, 2) * C(0, 1), C(0, 0))};
            return {std::atan2(C(2, 0), -C(2, 1)), β, std::atan2(C(0, 2), C(1, 2))};
        }
        case EulerOrder::XYX: {
            const Scalar β = std::acos(std::clamp(C(0, 0), Scalar{-1}, Scalar{1}));
            if (std::abs(std::sin(β)) < eps)
                return {0, β, std::atan2(-C(2, 1), C(2, 2))};
            return {std::atan2(C(0, 1), -C(0, 2)), β, std::atan2(C(1, 0), C(2, 0))};
        }
        case EulerOrder::YZY: {
            const Scalar β = std::acos(std::clamp(C(1, 1), Scalar{-1}, Scalar{1}));
            if (std::abs(std::sin(β)) < eps)
                return {0, β, std::atan2(-C(0, 2), C(0, 0))};
            return {std::atan2(C(1, 2), -C(1, 0)), β, std::atan2(C(2, 1), C(0, 1))};
        }
        case EulerOrder::ZYZ: {
            const Scalar β = std::acos(std::clamp(C(2, 2), Scalar{-1}, Scalar{1}));
            if (std::abs(std::sin(β)) < eps)
                return {0, β, std::atan2(C(0, 1), C(0, 0))};
            return {std::atan2(C(2, 1), C(2, 0)), β, std::atan2(C(1, 2), -C(0, 2))};
        }
        case EulerOrder::XZX: {
            const Scalar β = std::acos(std::clamp(C(0, 0), Scalar{-1}, Scalar{1}));
            if (std::abs(std::sin(β)) < eps)
                return {0, β, std::atan2(C(1, 2), C(2, 2))};
            return {std::atan2(C(0, 2), C(0, 1)), β, std::atan2(C(2, 0), -C(1, 0))};
        }
        default: /* YXY */ {
            const Scalar β = std::acos(std::clamp(C(1, 1), Scalar{-1}, Scalar{1}));
            if (std::abs(std::sin(β)) < eps)
                return {0, β, std::atan2(C(2, 0), C(0, 0))};
            return {std::atan2(C(1, 0), C(1, 2)), β, std::atan2(C(0, 1), -C(2, 1))};
        }
    }
}

} // namespace detail

// ─── Euler ↔ DCM ─────────────────────────────────────────────────────────────

// Euler angles → passive DCM.
// angles: {α, β, γ} matching the EulerOrder axis sequence left-to-right.
inline DCM euler_to_dcm(const Vector3& angles, EulerOrder order, EulerFrame frame,
                        AngleUnit unit = AngleUnit::Radians) {
    const auto [a, b, c] = detail::euler_axes(order);
    const Scalar α = detail::to_rad(angles(0), unit);
    const Scalar β = detail::to_rad(angles(1), unit);
    const Scalar γ = detail::to_rad(angles(2), unit);

    if (frame == EulerFrame::Intrinsic) {
        // C = E_c(γ)·E_b(β)·E_a(α)  — rightmost applied first
        return detail::elem(c, γ) * detail::elem(b, β) * detail::elem(a, α);
    }
    // Extrinsic [A,B,C] == intrinsic with reversed multiply order
    return detail::elem(a, α) * detail::elem(b, β) * detail::elem(c, γ);
}

// Active rotation matrix from Euler angles.
inline DCM euler_to_active_dcm(const Vector3& angles, EulerOrder order, EulerFrame frame,
                                AngleUnit unit = AngleUnit::Radians) {
    return euler_to_dcm(angles, order, frame, unit).transpose();
}

// Passive DCM → Euler angles.
// Returns {α, β, γ} matching the EulerOrder axis sequence left-to-right.
inline Vector3 dcm_to_euler(const DCM& C_passive, EulerOrder order, EulerFrame frame,
                             AngleUnit unit = AngleUnit::Radians) {
    DCM C = C_passive;
    EulerOrder extraction_order = order;

    if (frame == EulerFrame::Extrinsic) {
        // Extrinsic [A,B,C] (α,β,γ) == intrinsic [C,B,A] (γ,β,α)
        // Reverse the axes by mapping to the intrinsic-reversed order
        const auto [a, b, c] = detail::euler_axes(order);
        // Reconstruct the reversed EulerOrder from swapped axes
        // We extract as intrinsic [C,B,A] then swap α↔γ in the result
        auto find_order = [](std::array<int, 3> axes) -> EulerOrder {
            for (auto o : {EulerOrder::XYZ, EulerOrder::XZY, EulerOrder::YXZ, EulerOrder::YZX,
                           EulerOrder::ZXY, EulerOrder::ZYX, EulerOrder::XYX, EulerOrder::XZX,
                           EulerOrder::YXY, EulerOrder::YZY, EulerOrder::ZXZ, EulerOrder::ZYZ}) {
                if (detail::euler_axes(o) == axes) return o;
            }
            return EulerOrder::ZYX;
        };
        extraction_order = find_order({c, b, a});
        const Vector3 r = detail::dcm_to_euler_intrinsic(C, extraction_order);
        // r = {γ_ext, β_ext, α_ext} → return {α_ext, β_ext, γ_ext}
        const Vector3 result{detail::to_deg(r(2), unit), detail::to_deg(r(1), unit),
                             detail::to_deg(r(0), unit)};
        return result;
    }

    const Vector3 r = detail::dcm_to_euler_intrinsic(C, order);
    return Vector3{detail::to_deg(r(0), unit), detail::to_deg(r(1), unit),
                   detail::to_deg(r(2), unit)};
}

// ─── Quaternion ↔ DCM ────────────────────────────────────────────────────────

// Quaternion → passive DCM.
// Eigen stores quaternion as (x,y,z,w) internally; Quaternion(w,x,y,z) constructor.
// toRotationMatrix() returns the active rotation matrix; passive = active^T.
inline DCM quaternion_to_dcm(const Quaternion& q) {
    return q.normalized().toRotationMatrix().transpose();
}

// Passive DCM → unit quaternion (passive convention).
inline Quaternion dcm_to_quaternion(const DCM& C_passive) {
    // Construct from active matrix (C^T), then represent passively.
    return Quaternion{C_passive.transpose()}.normalized();
}

// ─── AngleAxis ↔ DCM ─────────────────────────────────────────────────────────

// AngleAxis → passive DCM.
// Eigen's AngleAxis is active; passive = active^T.
inline DCM angle_axis_to_dcm(const AngleAxis& aa) {
    return aa.toRotationMatrix().transpose();
}

// Passive DCM → AngleAxis (active convention — angle/axis represent the physical rotation).
inline AngleAxis dcm_to_angle_axis(const DCM& C_passive) {
    return AngleAxis{C_passive.transpose()};
}

// ─── Canonical RigidTransform ─────────────────────────────────────────────────

// Convert any rotation representation + translation to the canonical RigidTransform.
// Canonical: passive DCM + translation expressed in parent frame.

inline RigidTransform to_canonical(const DCM& rotation, Convention conv,
                                   const Vector3& translation = Vector3::Zero(),
                                   TranslationFrame frame = TranslationFrame::Parent) {
    const DCM C = (conv == Convention::Passive) ? rotation : rotation.transpose();
    // Child-frame translation → rotate to parent frame using C^T (active DCM = parent←child)
    const Vector3 t = (frame == TranslationFrame::Parent) ? translation : C.transpose() * translation;  // Child → parent frame
    return {.rotation = C, .translation = t};
}

inline RigidTransform to_canonical(const Quaternion& q, Convention conv,
                                   const Vector3& translation = Vector3::Zero(),
                                   TranslationFrame frame = TranslationFrame::Parent) {
    DCM C = quaternion_to_dcm(q);
    if (conv == Convention::Active) C.transposeInPlace();
    const Vector3 t = (frame == TranslationFrame::Parent) ? translation : C.transpose() * translation;  // Child → parent frame
    return {.rotation = C, .translation = t};
}

inline RigidTransform to_canonical(const AngleAxis& aa, Convention conv,
                                   const Vector3& translation = Vector3::Zero(),
                                   TranslationFrame frame = TranslationFrame::Parent) {
    DCM C = angle_axis_to_dcm(aa);
    if (conv == Convention::Active) C.transposeInPlace();
    const Vector3 t = (frame == TranslationFrame::Parent) ? translation : C.transpose() * translation;  // Child → parent frame
    return {.rotation = C, .translation = t};
}

inline RigidTransform to_canonical(const Vector3& euler_angles, EulerOrder order, EulerFrame eframe,
                                   Convention conv, AngleUnit unit = AngleUnit::Radians,
                                   const Vector3& translation = Vector3::Zero(),
                                   TranslationFrame tframe = TranslationFrame::Parent) {
    DCM C = euler_to_dcm(euler_angles, order, eframe, unit);
    if (conv == Convention::Active) C.transposeInPlace();
    const Vector3 t = (tframe == TranslationFrame::Parent) ? translation : C.transpose() * translation;  // Child → parent frame
    return {.rotation = C, .translation = t};
}

// ─── Chain ────────────────────────────────────────────────────────────────────

// Compose a sequence of RigidTransforms: first element is applied first (world→frame1→...→body).
// Result: single canonical RigidTransform from world to final body frame.
inline RigidTransform chain(const std::vector<RigidTransform>& transforms) {
    RigidTransform result;  // identity: C=I, t=0
    for (const auto& tf : transforms) {
        // t_new = t_result + C_result^T * t_tf  (brings tf.t into world frame)
        result.translation += result.rotation.transpose() * tf.translation;
        result.rotation = tf.rotation * result.rotation;
    }
    return result;
}

// ─── From canonical ───────────────────────────────────────────────────────────

inline DCM from_canonical_dcm(const RigidTransform& tf, Convention conv = Convention::Passive) {
    return (conv == Convention::Passive) ? tf.rotation : tf.rotation.transpose();
}

inline Quaternion from_canonical_quaternion(const RigidTransform& tf,
                                             Convention conv = Convention::Passive) {
    const DCM C = from_canonical_dcm(tf, conv);
    return dcm_to_quaternion(conv == Convention::Passive ? C : C.transpose());
}

inline AngleAxis from_canonical_angle_axis(const RigidTransform& tf,
                                            Convention conv = Convention::Passive) {
    return dcm_to_angle_axis(from_canonical_dcm(tf, conv));
}

inline Vector3 from_canonical_euler(const RigidTransform& tf, EulerOrder order,
                                     EulerFrame eframe, Convention conv = Convention::Passive,
                                     AngleUnit unit = AngleUnit::Radians) {
    const DCM C = from_canonical_dcm(tf, conv);
    return dcm_to_euler(C, order, eframe, unit);
}

// Translation: always returns the parent-frame offset stored in the canonical form.
// If you need it in body frame: C * translation.
inline Vector3 canonical_translation(const RigidTransform& tf) { return tf.translation; }

} // namespace transforms
