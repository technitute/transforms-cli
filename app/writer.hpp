#pragma once

#include <iomanip>
#include <iostream>
#include <string>

#include "spec.hpp"
#include "transforms/conversions.hpp"
#include "transforms/rigid_transform.hpp"

namespace app {

namespace detail {

inline std::string to_string(Convention c) {
    return c == Convention::Passive ? "passive" : "active";
}
inline std::string to_string(TranslationFrame f) {
    return f == TranslationFrame::Parent ? "parent" : "child";
}
inline std::string to_string(TranslationDirection d) {
    return d == TranslationDirection::ParentToChild ? "parent_to_child" : "child_to_parent";
}
inline std::string to_string(EulerOrder o) {
    switch (o) {
        case EulerOrder::XYZ: return "XYZ"; case EulerOrder::XZY: return "XZY";
        case EulerOrder::YXZ: return "YXZ"; case EulerOrder::YZX: return "YZX";
        case EulerOrder::ZXY: return "ZXY"; case EulerOrder::ZYX: return "ZYX";
        case EulerOrder::XYX: return "XYX"; case EulerOrder::XZX: return "XZX";
        case EulerOrder::YXY: return "YXY"; case EulerOrder::YZY: return "YZY";
        case EulerOrder::ZXZ: return "ZXZ"; default:               return "ZYZ";
    }
}
inline std::string to_string(EulerFrame f) {
    return f == EulerFrame::Intrinsic ? "intrinsic" : "extrinsic";
}
inline std::string to_string(AngleUnit u) {
    return u == AngleUnit::Degrees ? "degrees" : "radians";
}

inline void write_vector3(std::ostream& out, const Vector3& v, const std::string& indent) {
    out << std::fixed << std::setprecision(8);
    out << indent << "vector: ["
        << v(0) << ", " << v(1) << ", " << v(2) << "]\n";
}

inline void write_dcm(std::ostream& out, const DCM& m, const std::string& indent) {
    out << std::fixed << std::setprecision(8);
    out << indent << "matrix:\n";
    for (int i = 0; i < 3; ++i) {
        out << indent << "  - [" << m(i, 0) << ", " << m(i, 1) << ", " << m(i, 2) << "]\n";
    }
}

} // namespace detail

// Converts a canonical RigidTransform to the requested output spec and prints YAML.
// ci (child_indent) is the indentation for direct children of "result:" — "  " for
// top-level output, "      " (6 spaces) when nested inside a "results:" list item.
inline void write_result(std::ostream& out, const transforms::RigidTransform& result,
                         const OutputSpec& spec, const std::string& ci = "  ") {
    using namespace transforms;
    using namespace detail;

    const std::string ri = ci + "  ";  // one level deeper for rotation/translation fields
    const auto& rot = spec.rotation;

    out << "result:\n";
    out << ci << "parent: " << spec.parent << "\n";
    out << ci << "child: "  << spec.child  << "\n";
    out << ci << "rotation:\n";

    switch (rot.type) {
        case Representation::DCM: {
            DCM C = from_canonical_dcm(result, rot.convention);
            out << ri << "type: dcm\n";
            out << ri << "convention: " << to_string(rot.convention) << "\n";
            write_dcm(out, C, ri);
            break;
        }
        case Representation::Quaternion: {
            Quaternion q = from_canonical_quaternion(result, rot.convention);
            out << std::fixed << std::setprecision(8);
            out << ri << "type: quaternion\n";
            out << ri << "convention: " << to_string(rot.convention) << "\n";
            if (rot.quaternion_order == QuaternionOrder::XYZW) {
                out << ri << "order: xyzw\n";
                out << ri << "xyzw: [" << q.x() << ", " << q.y() << ", " << q.z() << ", " << q.w() << "]\n";
            } else {
                out << ri << "order: wxyz\n";
                out << ri << "wxyz: [" << q.w() << ", " << q.x() << ", " << q.y() << ", " << q.z() << "]\n";
            }
            break;
        }
        case Representation::Euler: {
            Vector3 angles = from_canonical_euler(result, rot.euler_order, rot.euler_frame,
                                                   rot.convention, rot.angle_unit);
            out << std::fixed << std::setprecision(6);
            out << ri << "type: euler\n";
            out << ri << "convention: " << to_string(rot.convention) << "\n";
            out << ri << "order: " << to_string(rot.euler_order) << "\n";
            out << ri << "frame: " << to_string(rot.euler_frame) << "\n";
            out << ri << "unit: " << to_string(rot.angle_unit) << "\n";
            out << ri << "angles: [" << angles(0) << ", " << angles(1) << ", " << angles(2) << "]\n";
            break;
        }
        case Representation::AngleAxis: {
            AngleAxis aa = from_canonical_angle_axis(result, rot.convention);
            const Scalar angle = (rot.angle_unit == AngleUnit::Degrees)
                ? aa.angle() * 180 / std::numbers::pi_v<Scalar>
                : aa.angle();
            out << std::fixed << std::setprecision(8);
            out << ri << "type: angle_axis\n";
            out << ri << "convention: " << to_string(rot.convention) << "\n";
            out << ri << "unit: " << to_string(rot.angle_unit) << "\n";
            out << ri << "angle: " << angle << "\n";
            out << ri << "axis: [" << aa.axis()(0) << ", " << aa.axis()(1) << ", " << aa.axis()(2) << "]\n";
            break;
        }
    }

    {
        const TranslationFrame out_frame = spec.translation.frame;
        Vector3 t = canonical_translation(result);
        if (out_frame == TranslationFrame::Child) {
            t = result.rotation * t;  // parent → child frame
        }
        out << ci << "translation:\n";
        out << ri << "frame: "     << to_string(out_frame) << "\n";
        out << ri << "direction: " << to_string(TranslationDirection::ParentToChild) << "\n";
        write_vector3(out, t, ri);
    }
}

} // namespace app
