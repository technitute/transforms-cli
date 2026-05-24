#pragma once

#include <cstdint>

namespace transforms {

enum class Convention : std::uint8_t {
    Passive,  // frame rotates — v_body = C * v_world  (canonical)
    Active,   // vector rotates — v' = R * v  (R = C^T)
};

enum class QuaternionOrder : std::uint8_t {
    WXYZ,  // w first — Hamilton convention (Eigen, most maths texts)
    XYZW,  // w last  — JPL / ROS convention
};

enum class RotationDirection : std::uint8_t {
    ParentToChild,  // C maps vectors from parent frame to child frame (canonical)
    ChildToParent,  // C maps vectors from child frame to parent frame — transpose to canonicalise
};

enum class EulerFrame : std::uint8_t {
    Intrinsic,  // rotations about body-fixed (moving) axes
    Extrinsic,  // rotations about world-fixed axes; equivalent to reversed intrinsic order
};

// Rotation order for Euler angles.
// The enum names always refer to the axis sequence as written left-to-right.
// EulerFrame determines whether those axes are body-fixed (intrinsic) or world-fixed (extrinsic).
// Note: extrinsic [A,B,C] == intrinsic [C,B,A] with the same angles in reversed order.
enum class EulerOrder : std::uint8_t {
    // Tait-Bryan: all three axes distinct
    XYZ, XZY,
    YXZ, YZX,
    ZXY,
    ZYX,  // aerospace standard — intrinsic yaw→pitch→roll

    // Proper Euler: first and last axis the same
    XYX, XZX,
    YXY, YZY,
    ZXZ,  // classic precession–nutation–spin
    ZYZ,
};

enum class Representation : std::uint8_t {
    DCM,
    Quaternion,  // (w, x, y, z)
    Euler,       // requires EulerOrder + EulerFrame
    AngleAxis,
};

// Frame in which a translation vector's components are expressed.
enum class TranslationFrame : std::uint8_t {
    Parent,  // components expressed in the parent frame
    Child,   // components expressed in the child frame — rotate by C^T to canonicalise
};

// Which origin the translation vector points from/to.
enum class TranslationDirection : std::uint8_t {
    ParentToChild,  // vector = child_origin - parent_origin (canonical)
    ChildToParent,  // vector = parent_origin - child_origin — negate to canonicalise
};

enum class AngleUnit : std::uint8_t {
    Radians,
    Degrees,
};

} // namespace transforms
