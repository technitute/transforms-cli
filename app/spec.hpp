#pragma once

#include <string>
#include <vector>

#include "transforms/conventions.hpp"
#include "transforms/types.hpp"

namespace app {

using namespace transforms;

struct TranslationSpec {
    TranslationFrame     frame     = TranslationFrame::Parent;
    TranslationDirection direction = TranslationDirection::ParentToChild;
    Vector3              vector    = Vector3::Zero();
};

struct RotationSpec {
    Representation    type      = Representation::DCM;
    Convention        convention = Convention::Passive;
    RotationDirection direction  = RotationDirection::ParentToChild;

    // DCM
    DCM matrix = DCM::Identity();

    // Quaternion
    Quaternion      quaternion       = Quaternion::Identity();
    QuaternionOrder quaternion_order = QuaternionOrder::WXYZ;

    // Euler
    Vector3    euler_angles = Vector3::Zero();
    EulerOrder euler_order  = EulerOrder::ZYX;
    EulerFrame euler_frame  = EulerFrame::Intrinsic;
    AngleUnit  angle_unit   = AngleUnit::Degrees;

    // AngleAxis
    AngleAxis angle_axis{Scalar{0}, Vector3::UnitZ()};
};

struct TransformEntry {
    std::string      name;    // child frame name
    std::string      parent;  // parent frame name
    RotationSpec     rotation;
    TranslationSpec  translation;
};

struct OutputSpec {
    std::string      parent;
    std::string      child;
    RotationSpec     rotation;
    TranslationSpec  translation;
};

struct TransformFile {
    std::vector<TransformEntry> transforms;
    std::vector<OutputSpec>     outputs;
};

} // namespace app
