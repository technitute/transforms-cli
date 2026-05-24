#pragma once

#include <numbers>
#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>

#include "spec.hpp"

namespace app {

// ─── String → enum helpers ────────────────────────────────────────────────────

inline Convention parse_convention(const std::string& s) {
    if (s == "passive") { return Convention::Passive; }
    if (s == "active")  { return Convention::Active; }
    throw std::runtime_error("unknown convention '" + s + "' — expected passive | active");
}

inline TranslationFrame parse_translation_frame(const std::string& s) {
    if (s == "parent") { return TranslationFrame::Parent; }
    if (s == "child")  { return TranslationFrame::Child; }
    throw std::runtime_error("unknown translation frame '" + s + "' — expected: parent | child");
}

inline Representation parse_representation(const std::string& s) {
    if (s == "dcm")        { return Representation::DCM; }
    if (s == "quaternion") { return Representation::Quaternion; }
    if (s == "euler")      { return Representation::Euler; }
    if (s == "angle_axis") { return Representation::AngleAxis; }
    throw std::runtime_error("unknown rotation type '" + s + "' — expected dcm | quaternion | euler | angle_axis");
}

inline EulerOrder parse_euler_order(const std::string& s) {
    if (s == "XYZ") { return EulerOrder::XYZ; }
    if (s == "XZY") { return EulerOrder::XZY; }
    if (s == "YXZ") { return EulerOrder::YXZ; }
    if (s == "YZX") { return EulerOrder::YZX; }
    if (s == "ZXY") { return EulerOrder::ZXY; }
    if (s == "ZYX") { return EulerOrder::ZYX; }
    if (s == "XYX") { return EulerOrder::XYX; }
    if (s == "XZX") { return EulerOrder::XZX; }
    if (s == "YXY") { return EulerOrder::YXY; }
    if (s == "YZY") { return EulerOrder::YZY; }
    if (s == "ZXZ") { return EulerOrder::ZXZ; }
    if (s == "ZYZ") { return EulerOrder::ZYZ; }
    throw std::runtime_error("unknown euler order '" + s + "'");
}

inline EulerFrame parse_euler_frame(const std::string& s) {
    if (s == "intrinsic") { return EulerFrame::Intrinsic; }
    if (s == "extrinsic") { return EulerFrame::Extrinsic; }
    throw std::runtime_error("unknown euler frame '" + s + "' — expected intrinsic | extrinsic");
}

inline RotationDirection parse_rotation_direction(const std::string& s) {
    if (s == "parent_to_child") { return RotationDirection::ParentToChild; }
    if (s == "child_to_parent") { return RotationDirection::ChildToParent; }
    throw std::runtime_error("unknown direction '" + s + "' — expected: parent_to_child | child_to_parent");
}

inline TranslationDirection parse_translation_direction(const std::string& s) {
    if (s == "parent_to_child") { return TranslationDirection::ParentToChild; }
    if (s == "child_to_parent") { return TranslationDirection::ChildToParent; }
    throw std::runtime_error("unknown translation direction '" + s + "' — expected: parent_to_child | child_to_parent");
}

inline QuaternionOrder parse_quaternion_order(const std::string& s) {
    if (s == "wxyz") { return QuaternionOrder::WXYZ; }
    if (s == "xyzw") { return QuaternionOrder::XYZW; }
    throw std::runtime_error("unknown quaternion order '" + s + "' — expected: wxyz | xyzw");
}

inline AngleUnit parse_angle_unit(const std::string& s) {
    if (s == "degrees") { return AngleUnit::Degrees; }
    if (s == "radians") { return AngleUnit::Radians; }
    throw std::runtime_error("unknown angle unit '" + s + "' — expected degrees | radians");
}

// ─── Validation ───────────────────────────────────────────────────────────────

inline void validate_quaternion(const Quaternion& q, const std::string& context) {
    constexpr Scalar tol = Scalar{1e-6};
    const Scalar norm_err = std::abs(q.norm() - Scalar{1});
    if (norm_err > tol) {
        throw std::runtime_error(
            context + ": quaternion is not unit norm (||q|| = " +
            std::to_string(q.norm()) + ", tolerance " + std::to_string(tol) + ")");
    }
}

inline void validate_dcm(const DCM& m, const std::string& context) {
    constexpr Scalar tol = Scalar{1e-6};

    const Scalar ortho_err = (m.transpose() * m - DCM::Identity()).norm();
    if (ortho_err > tol) {
        throw std::runtime_error(
            context + ": matrix is not orthonormal (||C^T·C - I|| = " +
            std::to_string(ortho_err) + ", tolerance " + std::to_string(tol) + ")");
    }

    const Scalar det = m.determinant();
    if (std::abs(det - Scalar{1}) > tol) {
        throw std::runtime_error(
            context + ": matrix determinant is " + std::to_string(det) +
            " (expected +1 for a proper rotation — check for reflections or scaling)");
    }
}

// ─── YAML node parsers ────────────────────────────────────────────────────────

inline DCM parse_dcm(const YAML::Node& node, const std::string& context) {
    if (!node.IsSequence() || node.size() != 3) {
        throw std::runtime_error("rotation.matrix must be a 3-element sequence of rows");
    }
    DCM m;
    for (int i = 0; i < 3; ++i) {
        if (!node[i].IsSequence() || node[i].size() != 3) {
            throw std::runtime_error("each row of rotation.matrix must have 3 elements");
        }
        for (int j = 0; j < 3; ++j) {
            m(i, j) = node[i][j].as<Scalar>();
        }
    }
    validate_dcm(m, context);
    return m;
}

inline TranslationSpec parse_translation(const YAML::Node& node) {
    TranslationSpec spec;
    if (node["frame"]) {
        spec.frame = parse_translation_frame(node["frame"].as<std::string>());
    }
    if (node["direction"]) {
        spec.direction = parse_translation_direction(node["direction"].as<std::string>());
    }
    if (node["vector"]) {
        const auto& v = node["vector"];
        if (!v.IsSequence() || v.size() != 3) {
            throw std::runtime_error("translation.vector must be a 3-element sequence");
        }
        spec.vector = Vector3{v[0].as<Scalar>(), v[1].as<Scalar>(), v[2].as<Scalar>()};
    }
    return spec;
}

inline RotationSpec parse_rotation(const YAML::Node& node) {
    RotationSpec spec;

    if (!node["type"]) {
        throw std::runtime_error("rotation entry missing required field 'type'");
    }
    spec.type = parse_representation(node["type"].as<std::string>());

    if (node["convention"]) {
        spec.convention = parse_convention(node["convention"].as<std::string>());
    }
    if (node["direction"]) {
        spec.direction = parse_rotation_direction(node["direction"].as<std::string>());
    }

    switch (spec.type) {
        case Representation::DCM:
            if (!node["matrix"]) {
                throw std::runtime_error("rotation type 'dcm' requires field 'matrix'");
            }
            spec.matrix = parse_dcm(node["matrix"], "rotation.matrix");
            break;

        case Representation::Quaternion: {
            if (node["order"]) {
                spec.quaternion_order = parse_quaternion_order(node["order"].as<std::string>());
            }
            if (!node["components"]) {
                throw std::runtime_error("rotation type 'quaternion' requires field 'components: [a, b, c, d]'");
            }
            const auto& q = node["components"];
            if (!q.IsSequence() || q.size() != 4) {
                throw std::runtime_error("rotation.components must be a 4-element sequence");
            }
            const Scalar a = q[0].as<Scalar>();
            const Scalar b = q[1].as<Scalar>();
            const Scalar c = q[2].as<Scalar>();
            const Scalar d = q[3].as<Scalar>();
            if (spec.quaternion_order == QuaternionOrder::WXYZ) {
                spec.quaternion = Quaternion{a, b, c, d};  // w, x, y, z
            } else {
                spec.quaternion = Quaternion{d, a, b, c};  // w=d, x=a, y=b, z=c (xyzw → wxyz)
            }
            validate_quaternion(spec.quaternion, "rotation.quaternion");
            break;
        }

        case Representation::Euler:
            if (!node["order"]) {
                throw std::runtime_error("rotation type 'euler' requires field 'order'");
            }
            if (!node["angles"]) {
                throw std::runtime_error("rotation type 'euler' requires field 'angles: [α, β, γ]'");
            }
            spec.euler_order = parse_euler_order(node["order"].as<std::string>());
            if (node["frame"]) {
                spec.euler_frame = parse_euler_frame(node["frame"].as<std::string>());
            }
            if (node["unit"]) {
                spec.angle_unit = parse_angle_unit(node["unit"].as<std::string>());
            }
            {
                const auto& a = node["angles"];
                if (!a.IsSequence() || a.size() != 3) {
                    throw std::runtime_error("rotation.angles must be a 3-element sequence");
                }
                spec.euler_angles = Vector3{a[0].as<Scalar>(), a[1].as<Scalar>(), a[2].as<Scalar>()};
            }
            break;

        case Representation::AngleAxis:
            if (!node["axis"] || !node["angle"]) {
                throw std::runtime_error("rotation type 'angle_axis' requires fields 'axis' and 'angle'");
            }
            if (node["unit"]) {
                spec.angle_unit = parse_angle_unit(node["unit"].as<std::string>());
            }
            {
                const auto& ax = node["axis"];
                if (!ax.IsSequence() || ax.size() != 3) {
                    throw std::runtime_error("rotation.axis must be a 3-element sequence");
                }
                Vector3 axis{ax[0].as<Scalar>(), ax[1].as<Scalar>(), ax[2].as<Scalar>()};
                Scalar  angle = node["angle"].as<Scalar>();
                if (spec.angle_unit == AngleUnit::Degrees) {
                    angle *= std::numbers::pi_v<Scalar> / 180;
                }
                spec.angle_axis = AngleAxis{angle, axis.normalized()};
            }
            break;
    }

    return spec;
}

inline TransformEntry parse_transform_entry(const YAML::Node& node, std::size_t index) {
    TransformEntry entry;

    entry.name = node["name"]
        ? node["name"].as<std::string>()
        : "transform_" + std::to_string(index);

    if (!node["parent"]) {
        throw std::runtime_error("transform '" + entry.name + "' missing required field 'parent'");
    }
    entry.parent = node["parent"].as<std::string>();

    if (!node["rotation"]) {
        throw std::runtime_error("transform '" + entry.name + "' missing required field 'rotation'");
    }
    entry.rotation = parse_rotation(node["rotation"]);

    if (!node["translation"]) {
        throw std::runtime_error("transform '" + entry.name + "' missing required field 'translation'");
    }
    entry.translation = parse_translation(node["translation"]);

    return entry;
}

// Output rotation: only type/convention/euler metadata — no actual rotation data.
inline RotationSpec parse_output_rotation(const YAML::Node& node) {
    RotationSpec spec;
    if (node["type"])       { spec.type       = parse_representation(node["type"].as<std::string>()); }
    if (node["convention"]) { spec.convention  = parse_convention(node["convention"].as<std::string>()); }
    if (node["direction"])  { spec.direction   = parse_rotation_direction(node["direction"].as<std::string>()); }
    if (node["order"]) {
        const auto order_str = node["order"].as<std::string>();
        if (spec.type == Representation::Quaternion) {
            spec.quaternion_order = parse_quaternion_order(order_str);
        } else {
            spec.euler_order = parse_euler_order(order_str);
        }
    }
    if (node["frame"])      { spec.euler_frame = parse_euler_frame(node["frame"].as<std::string>()); }
    if (node["unit"])       { spec.angle_unit  = parse_angle_unit(node["unit"].as<std::string>()); }
    return spec;
}

inline OutputSpec parse_output(const YAML::Node& node) {
    OutputSpec spec;

    if (!node["parent"]) {
        throw std::runtime_error("output section missing required field 'parent'");
    }
    spec.parent = node["parent"].as<std::string>();

    if (!node["child"]) {
        throw std::runtime_error("output section missing required field 'child'");
    }
    spec.child = node["child"].as<std::string>();

    if (node["rotation"]) {
        spec.rotation = parse_output_rotation(node["rotation"]);
    }
    if (node["translation"]) {
        spec.translation = parse_translation(node["translation"]);
    }
    return spec;
}

// ─── Top-level loader ─────────────────────────────────────────────────────────

inline TransformFile load_file(const std::string& path) {
    YAML::Node root;
    try {
        root = YAML::LoadFile(path);
    } catch (const YAML::Exception& e) {
        throw std::runtime_error("failed to parse '" + path + "': " + e.what());
    }

    if (!root["transforms"] || !root["transforms"].IsSequence()) {
        throw std::runtime_error("file must contain a top-level 'transforms' sequence");
    }

    TransformFile file;
    std::size_t index = 0;
    for (const auto& item : root["transforms"]) {
        if (!item["transform"]) {
            throw std::runtime_error("each entry in 'transforms' must be keyed with 'transform:'");
        }
        file.transforms.push_back(parse_transform_entry(item["transform"], index++));
    }

    if (root["outputs"] && root["outputs"].IsSequence()) {
        for (const auto& item : root["outputs"]) {
            if (!item["output"]) {
                throw std::runtime_error("each entry in 'outputs' must be keyed with 'output:'");
            }
            file.outputs.push_back(parse_output(item["output"]));
        }
        if (file.outputs.empty()) {
            throw std::runtime_error("'outputs' sequence must contain at least one entry");
        }
    } else if (root["output"]) {
        file.outputs.push_back(parse_output(root["output"]));
    } else {
        throw std::runtime_error("file must contain a top-level 'output' or 'outputs' section");
    }

    return file;
}

} // namespace app
