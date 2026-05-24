#include <iostream>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include "loader.hpp"
#include "resolver.hpp"
#include "writer.hpp"
#include "transforms/conversions.hpp"

namespace {

transforms::RigidTransform to_canonical(const app::TransformEntry& entry) {
    using namespace transforms;
    const auto& rot = entry.rotation;
    // Negate before passing to to_canonical if the vector points child→parent.
    const Scalar sign = (entry.translation.direction == TranslationDirection::ChildToParent)
        ? Scalar{-1} : Scalar{1};
    const Vector3 t = sign * entry.translation.vector;
    const TranslationFrame tf = entry.translation.frame;

    // child_to_parent flips the effective convention: passive C^T ≡ active C, and vice versa.
    Convention conv = rot.convention;
    if (rot.direction == RotationDirection::ChildToParent) {
        conv = (conv == Convention::Passive) ? Convention::Active : Convention::Passive;
    }

    switch (rot.type) {
        case Representation::DCM:
            return transforms::to_canonical(rot.matrix, conv, t, tf);
        case Representation::Quaternion:
            return transforms::to_canonical(rot.quaternion, conv, t, tf);
        case Representation::AngleAxis:
            return transforms::to_canonical(rot.angle_axis, conv, t, tf);
        case Representation::Euler:
            return transforms::to_canonical(rot.euler_angles, rot.euler_order, rot.euler_frame,
                                             conv, rot.angle_unit, t, tf);
    }
    return {};  // unreachable
}


void print_usage(const char* prog) {
    std::cerr << "Usage: " << prog << " <input.yaml>\n"
              << "\n"
              << "Resolves the named frame chain defined in the YAML file and prints\n"
              << "the result in the requested output convention.\n";
}

} // namespace

int main(int argc, char* argv[]) {
    if (argc != 2) {
        print_usage(argv[0]);
        return 1;
    }

    try {
        const app::TransformFile file = app::load_file(argv[1]);

        std::unordered_map<std::string, transforms::RigidTransform> frame_transforms;
        std::unordered_map<std::string, std::string> frame_parents;

        for (const auto& entry : file.transforms) {
            if (!frame_transforms.emplace(entry.name, to_canonical(entry)).second) {
                throw std::runtime_error("duplicate frame name '" + entry.name + "'");
            }
            frame_parents[entry.name] = entry.parent;
        }

        if (file.outputs.size() == 1) {
            const auto& out_spec = file.outputs[0];
            const auto path = app::resolve_path(frame_transforms, frame_parents,
                                                out_spec.parent, out_spec.child);
            app::write_result(std::cout, transforms::chain(path), out_spec);
        } else {
            std::cout << "results:\n";
            for (const auto& out_spec : file.outputs) {
                const auto path = app::resolve_path(frame_transforms, frame_parents,
                                                    out_spec.parent, out_spec.child);
                std::cout << "  - ";
                app::write_result(std::cout, transforms::chain(path), out_spec, "      ");
            }
        }

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }

    return 0;
}
