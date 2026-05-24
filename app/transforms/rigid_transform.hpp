#pragma once

#include "transforms/types.hpp"

namespace transforms {

// Canonical rigid body transform — aerospace passive convention.
// rotation:    passive DCM C such that v_body = C * v_world
// translation: position of child frame origin expressed in the parent frame
struct RigidTransform {
    DCM     rotation    = DCM::Identity();
    Vector3 translation = Vector3::Zero();
};

} // namespace transforms
