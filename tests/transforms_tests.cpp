#include <gtest/gtest.h>

#include <numbers>
#include <stdexcept>
#include <unordered_map>

#include "resolver.hpp"
#include "transforms/conversions.hpp"

using namespace transforms;

static constexpr Scalar pi  = std::numbers::pi_v<Scalar>;
static constexpr Scalar tol = Scalar{1e-9};

// ─── Helpers ──────────────────────────────────────────────────────────────────

// Passive 90° rotation about Z: child x-axis aligns with parent +y axis.
static DCM dcm_z90() {
    DCM m;
    m << 0,  1, 0,
        -1,  0, 0,
         0,  0, 1;
    return m;
}

// Passive 90° rotation about X.
static DCM dcm_x90() {
    DCM m;
    m << 1,  0,  0,
         0,  0,  1,
         0, -1,  0;
    return m;
}

// Passive 90° rotation about Y.
static DCM dcm_y90() {
    DCM m;
    m <<  0, 0, -1,
          0, 1,  0,
          1, 0,  0;
    return m;
}

// ─── Euler ↔ DCM ─────────────────────────────────────────────────────────────

TEST(EulerToDcm, IdentityForAllOrders) {
    for (auto order : {EulerOrder::XYZ, EulerOrder::ZYX, EulerOrder::ZXZ, EulerOrder::YZY}) {
        for (auto frame : {EulerFrame::Intrinsic, EulerFrame::Extrinsic}) {
            EXPECT_TRUE(euler_to_dcm(Vector3::Zero(), order, frame).isApprox(DCM::Identity(), tol))
                << "failed for order/frame combo";
        }
    }
}

TEST(EulerToDcm, Rz90_ZYX_Intrinsic) {
    const DCM C = euler_to_dcm({pi/2, 0, 0}, EulerOrder::ZYX, EulerFrame::Intrinsic);
    EXPECT_TRUE(C.isApprox(dcm_z90(), tol));
}

TEST(EulerToDcm, Rx90_ZYX_Intrinsic) {
    // ZYX: [yaw, pitch, roll] — roll is the last angle applied (innermost)
    const DCM C = euler_to_dcm({0, 0, pi/2}, EulerOrder::ZYX, EulerFrame::Intrinsic);
    EXPECT_TRUE(C.isApprox(dcm_x90(), tol));
}

TEST(EulerToDcm, Ry90_ZYX_Intrinsic) {
    const DCM C = euler_to_dcm({0, pi/2, 0}, EulerOrder::ZYX, EulerFrame::Intrinsic);
    EXPECT_TRUE(C.isApprox(dcm_y90(), tol));
}

TEST(EulerToDcm, Degrees) {
    const DCM C_rad = euler_to_dcm({pi/2, 0, 0}, EulerOrder::ZYX, EulerFrame::Intrinsic);
    const DCM C_deg = euler_to_dcm({90, 0, 0}, EulerOrder::ZYX, EulerFrame::Intrinsic,
                                    AngleUnit::Degrees);
    EXPECT_TRUE(C_rad.isApprox(C_deg, tol));
}

TEST(EulerToDcm, IntrinsicExtrinsicEquivalence) {
    // Extrinsic [A,B,C] with [α,β,γ] == Intrinsic [C,B,A] with [γ,β,α].
    // Extrinsic ZYX [45°, 30°, 60°] == Intrinsic XYZ [60°, 30°, 45°].
    const Vector3 angles{pi/4, pi/6, pi/3};
    const DCM C_ext = euler_to_dcm(angles, EulerOrder::ZYX, EulerFrame::Extrinsic);
    const DCM C_int = euler_to_dcm(angles.reverse(), EulerOrder::XYZ, EulerFrame::Intrinsic);
    EXPECT_TRUE(C_ext.isApprox(C_int, tol));
}

TEST(EulerToDcm, ProperEulerZXZ_Rz90) {
    // ZXZ: first rotation only → same as pure Z rotation
    const DCM C = euler_to_dcm({pi/2, 0, 0}, EulerOrder::ZXZ, EulerFrame::Intrinsic);
    EXPECT_TRUE(C.isApprox(dcm_z90(), tol));
}

TEST(DcmToEuler, RoundTrip_ZYX_Intrinsic) {
    const Vector3 angles{pi/6, pi/4, pi/3};
    const DCM C = euler_to_dcm(angles, EulerOrder::ZYX, EulerFrame::Intrinsic);
    const Vector3 recovered = dcm_to_euler(C, EulerOrder::ZYX, EulerFrame::Intrinsic);
    EXPECT_TRUE(recovered.isApprox(angles, tol));
}

TEST(DcmToEuler, RoundTrip_XYZ_Intrinsic) {
    const Vector3 angles{pi/6, pi/4, pi/3};
    const DCM C = euler_to_dcm(angles, EulerOrder::XYZ, EulerFrame::Intrinsic);
    const Vector3 recovered = dcm_to_euler(C, EulerOrder::XYZ, EulerFrame::Intrinsic);
    EXPECT_TRUE(recovered.isApprox(angles, tol));
}

TEST(DcmToEuler, RoundTrip_ZXZ_Intrinsic) {
    const Vector3 angles{pi/6, pi/4, pi/3};
    const DCM C = euler_to_dcm(angles, EulerOrder::ZXZ, EulerFrame::Intrinsic);
    const Vector3 recovered = dcm_to_euler(C, EulerOrder::ZXZ, EulerFrame::Intrinsic);
    EXPECT_TRUE(recovered.isApprox(angles, tol));
}

TEST(DcmToEuler, RoundTrip_ZYX_Extrinsic) {
    const Vector3 angles{pi/6, pi/4, pi/3};
    const DCM C = euler_to_dcm(angles, EulerOrder::ZYX, EulerFrame::Extrinsic);
    const Vector3 recovered = dcm_to_euler(C, EulerOrder::ZYX, EulerFrame::Extrinsic);
    EXPECT_TRUE(recovered.isApprox(angles, tol));
}

TEST(DcmToEuler, RoundTrip_Degrees) {
    const Vector3 angles_deg{45, 30, 60};
    const DCM C = euler_to_dcm(angles_deg, EulerOrder::ZYX, EulerFrame::Intrinsic, AngleUnit::Degrees);
    const Vector3 recovered = dcm_to_euler(C, EulerOrder::ZYX, EulerFrame::Intrinsic, AngleUnit::Degrees);
    EXPECT_TRUE(recovered.isApprox(angles_deg, tol));
}

// ─── Quaternion ↔ DCM ────────────────────────────────────────────────────────

TEST(QuaternionToDcm, Identity) {
    EXPECT_TRUE(quaternion_to_dcm(Quaternion::Identity()).isApprox(DCM::Identity(), tol));
}

TEST(QuaternionToDcm, Rz90) {
    // Passive 90° about Z: q = [w=cos(45°), x=0, y=0, z=sin(45°)]
    const Quaternion q{std::cos(pi/4), 0, 0, std::sin(pi/4)};
    EXPECT_TRUE(quaternion_to_dcm(q).isApprox(dcm_z90(), tol));
}

TEST(QuaternionToDcm, Rx90) {
    const Quaternion q{std::cos(pi/4), std::sin(pi/4), 0, 0};
    EXPECT_TRUE(quaternion_to_dcm(q).isApprox(dcm_x90(), tol));
}

TEST(DcmToQuaternion, RoundTrip) {
    const DCM C = euler_to_dcm({pi/6, pi/4, pi/3}, EulerOrder::ZYX, EulerFrame::Intrinsic);
    EXPECT_TRUE(quaternion_to_dcm(dcm_to_quaternion(C)).isApprox(C, tol));
}

TEST(DcmToQuaternion, UnitNorm) {
    const DCM C = euler_to_dcm({pi/6, pi/4, pi/3}, EulerOrder::ZYX, EulerFrame::Intrinsic);
    EXPECT_NEAR(dcm_to_quaternion(C).norm(), Scalar{1}, tol);
}

TEST(DcmToQuaternion, Identity) {
    const Quaternion q = dcm_to_quaternion(DCM::Identity());
    EXPECT_TRUE(quaternion_to_dcm(q).isApprox(DCM::Identity(), tol));
}

// ─── AngleAxis ↔ DCM ─────────────────────────────────────────────────────────

TEST(AngleAxisToDcm, ZeroAngle) {
    EXPECT_TRUE(angle_axis_to_dcm(AngleAxis{0, Vector3::UnitZ()}).isApprox(DCM::Identity(), tol));
}

TEST(AngleAxisToDcm, Rz90) {
    EXPECT_TRUE(angle_axis_to_dcm(AngleAxis{pi/2, Vector3::UnitZ()}).isApprox(dcm_z90(), tol));
}

TEST(AngleAxisToDcm, Rx90) {
    EXPECT_TRUE(angle_axis_to_dcm(AngleAxis{pi/2, Vector3::UnitX()}).isApprox(dcm_x90(), tol));
}

TEST(DcmToAngleAxis, RoundTrip) {
    const DCM C = euler_to_dcm({pi/6, pi/4, pi/3}, EulerOrder::ZYX, EulerFrame::Intrinsic);
    EXPECT_TRUE(angle_axis_to_dcm(dcm_to_angle_axis(C)).isApprox(C, tol));
}

TEST(DcmToAngleAxis, Identity) {
    const AngleAxis aa = dcm_to_angle_axis(DCM::Identity());
    EXPECT_NEAR(aa.angle(), Scalar{0}, tol);
}

// ─── to_canonical ────────────────────────────────────────────────────────────

TEST(ToCanonical, PassiveDcm_ParentFrame_Unchanged) {
    const DCM C = dcm_z90();
    const Vector3 t{1, 2, 3};
    const auto rt = to_canonical(C, Convention::Passive, t, TranslationFrame::Parent);
    EXPECT_TRUE(rt.rotation.isApprox(C, tol));
    EXPECT_TRUE(rt.translation.isApprox(t, tol));
}

TEST(ToCanonical, ActiveDcm_BecomesTransposed) {
    const DCM C = dcm_z90();
    const auto rt = to_canonical(C, Convention::Active);
    EXPECT_TRUE(rt.rotation.isApprox(C.transpose(), tol));
}

TEST(ToCanonical, ChildFrameTranslation_RotatedToParent) {
    // Passive 90° about Z: child x-axis is parent +y axis.
    // A translation of [1,0,0] in child = [0,1,0] in parent.
    const DCM C = dcm_z90();
    const auto rt = to_canonical(C, Convention::Passive, {1, 0, 0}, TranslationFrame::Child);
    EXPECT_TRUE(rt.translation.isApprox(Vector3{0, 1, 0}, tol));
}

TEST(ToCanonical, Quaternion_PassiveRz90) {
    const Quaternion q{std::cos(pi/4), 0, 0, std::sin(pi/4)};
    EXPECT_TRUE(to_canonical(q, Convention::Passive).rotation.isApprox(dcm_z90(), tol));
}

TEST(ToCanonical, Quaternion_ActiveBecomesTransposed) {
    const Quaternion q{std::cos(pi/4), 0, 0, std::sin(pi/4)};
    EXPECT_TRUE(to_canonical(q, Convention::Active).rotation.isApprox(dcm_z90().transpose(), tol));
}

TEST(ToCanonical, AngleAxis_PassiveRz90) {
    EXPECT_TRUE(
        to_canonical(AngleAxis{pi/2, Vector3::UnitZ()}, Convention::Passive)
        .rotation.isApprox(dcm_z90(), tol));
}

TEST(ToCanonical, Euler_PassiveRz90_ZYX) {
    const auto rt = to_canonical({pi/2, 0, 0}, EulerOrder::ZYX, EulerFrame::Intrinsic,
                                  Convention::Passive);
    EXPECT_TRUE(rt.rotation.isApprox(dcm_z90(), tol));
}

// ─── from_canonical ──────────────────────────────────────────────────────────

TEST(FromCanonical, Dcm_Passive_Unchanged) {
    const RigidTransform rt{dcm_z90(), {1, 2, 3}};
    EXPECT_TRUE(from_canonical_dcm(rt, Convention::Passive).isApprox(dcm_z90(), tol));
}

TEST(FromCanonical, Dcm_Active_Transposed) {
    const RigidTransform rt{dcm_z90(), {}};
    EXPECT_TRUE(from_canonical_dcm(rt, Convention::Active).isApprox(dcm_z90().transpose(), tol));
}

TEST(FromCanonical, Quaternion_RoundTrip) {
    const DCM C = euler_to_dcm({pi/6, pi/4, pi/3}, EulerOrder::ZYX, EulerFrame::Intrinsic);
    const RigidTransform rt{C, {}};
    EXPECT_TRUE(quaternion_to_dcm(from_canonical_quaternion(rt)).isApprox(C, tol));
}

TEST(FromCanonical, AngleAxis_RoundTrip) {
    const DCM C = euler_to_dcm({pi/6, pi/4, pi/3}, EulerOrder::ZYX, EulerFrame::Intrinsic);
    const RigidTransform rt{C, {}};
    EXPECT_TRUE(angle_axis_to_dcm(from_canonical_angle_axis(rt)).isApprox(C, tol));
}

TEST(FromCanonical, Euler_RoundTrip_ZYX) {
    const Vector3 angles{pi/6, pi/4, pi/3};
    const DCM C = euler_to_dcm(angles, EulerOrder::ZYX, EulerFrame::Intrinsic);
    const RigidTransform rt{C, {}};
    const Vector3 recovered = from_canonical_euler(rt, EulerOrder::ZYX, EulerFrame::Intrinsic);
    EXPECT_TRUE(recovered.isApprox(angles, tol));
}

// ─── chain ───────────────────────────────────────────────────────────────────

TEST(Chain, EmptyIsIdentity) {
    const auto result = chain({});
    EXPECT_TRUE(result.rotation.isApprox(DCM::Identity(), tol));
    EXPECT_TRUE(result.translation.isApprox(Vector3::Zero(), tol));
}

TEST(Chain, SingleTransformIsUnchanged) {
    const RigidTransform tf{dcm_z90(), {1, 2, 3}};
    const auto result = chain({tf});
    EXPECT_TRUE(result.rotation.isApprox(tf.rotation, tol));
    EXPECT_TRUE(result.translation.isApprox(tf.translation, tol));
}

TEST(Chain, TwoPureTranslationsSum) {
    const RigidTransform tf1{DCM::Identity(), {1, 0, 0}};
    const RigidTransform tf2{DCM::Identity(), {0, 1, 0}};
    EXPECT_TRUE(chain({tf1, tf2}).translation.isApprox(Vector3{1, 1, 0}, tol));
}

TEST(Chain, TwoRz90_Is_Rz180) {
    const RigidTransform tf{dcm_z90(), Vector3::Zero()};
    EXPECT_TRUE(chain({tf, tf}).rotation.isApprox(dcm_z90() * dcm_z90(), tol));
}

TEST(Chain, FourRz90_IsIdentity) {
    const RigidTransform tf{dcm_z90(), Vector3::Zero()};
    EXPECT_TRUE(chain({tf, tf, tf, tf}).rotation.isApprox(DCM::Identity(), tol));
}

TEST(Chain, RotationRotatesSubsequentTranslation) {
    // world→A: 90° about Z, no translation.
    // A→B: no rotation, translate [1,0,0] in A frame.
    // A's x-axis is parent's +y, so B is at [0,1,0] in world.
    const RigidTransform tf1{dcm_z90(), Vector3::Zero()};
    const RigidTransform tf2{DCM::Identity(), {1, 0, 0}};
    const auto result = chain({tf1, tf2});
    EXPECT_TRUE(result.rotation.isApprox(dcm_z90(), tol));
    EXPECT_TRUE(result.translation.isApprox(Vector3{0, 1, 0}, tol));
}

TEST(Chain, TranslationThenRotation) {
    // world→A: no rotation, translate [1,0,0].
    // A→B: 90° about Z, no translation.
    // B is at [1,0,0] in world, rotated 90° about Z.
    const RigidTransform tf1{DCM::Identity(), {1, 0, 0}};
    const RigidTransform tf2{dcm_z90(), Vector3::Zero()};
    const auto result = chain({tf1, tf2});
    EXPECT_TRUE(result.rotation.isApprox(dcm_z90(), tol));
    EXPECT_TRUE(result.translation.isApprox(Vector3{1, 0, 0}, tol));
}

TEST(Chain, ComposedWithInverseIsIdentity) {
    // Inverse of (C, t) is (C^T, -C*t).
    const DCM C = dcm_z90();
    const Vector3 t{1, 2, 3};
    const RigidTransform tf{C, t};
    const RigidTransform tf_inv{C.transpose(), -(C * t)};
    const auto result = chain({tf, tf_inv});
    EXPECT_TRUE(result.rotation.isApprox(DCM::Identity(), tol));
    EXPECT_TRUE(result.translation.isApprox(Vector3::Zero(), tol));
}

// ─── resolve_path ────────────────────────────────────────────────────────────

struct FrameEntry { std::string name, parent; RigidTransform tf; };

static auto make_maps(const std::vector<FrameEntry>& entries) {
    std::unordered_map<std::string, RigidTransform> tfs;
    std::unordered_map<std::string, std::string>    parents;
    for (const auto& e : entries) {
        tfs[e.name]     = e.tf;
        parents[e.name] = e.parent;
    }
    return std::make_pair(tfs, parents);
}

TEST(ResolvePath, SingleHop) {
    const RigidTransform tf{dcm_z90(), {1, 0, 0}};
    auto [tfs, parents] = make_maps({{"body", "world", tf}});
    const auto path = app::resolve_path(tfs, parents, "world", "body");
    ASSERT_EQ(path.size(), 1u);
    EXPECT_TRUE(path[0].rotation.isApprox(tf.rotation, tol));
    EXPECT_TRUE(path[0].translation.isApprox(tf.translation, tol));
}

TEST(ResolvePath, TwoHops_OrderedFromToChild) {
    const RigidTransform tf1{dcm_z90(), {1, 0, 0}};
    const RigidTransform tf2{DCM::Identity(), {0, 1, 0}};
    auto [tfs, parents] = make_maps({{"sensor", "world", tf1}, {"body", "sensor", tf2}});
    const auto path = app::resolve_path(tfs, parents, "world", "body");
    ASSERT_EQ(path.size(), 2u);
    EXPECT_TRUE(path[0].rotation.isApprox(tf1.rotation, tol));
    EXPECT_TRUE(path[1].rotation.isApprox(tf2.rotation, tol));
}

TEST(ResolvePath, PartialChain) {
    // Define world→A→B→C but only request A→C.
    auto [tfs, parents] = make_maps({
        {"A", "world", {dcm_z90(), {}}},
        {"B", "A",     {DCM::Identity(), {1, 0, 0}}},
        {"C", "B",     {dcm_x90(), {}}},
    });
    const auto path = app::resolve_path(tfs, parents, "A", "C");
    ASSERT_EQ(path.size(), 2u);
    EXPECT_TRUE(path[0].rotation.isApprox(DCM::Identity(), tol));  // A→B
    EXPECT_TRUE(path[1].rotation.isApprox(dcm_x90(), tol));        // B→C
}

TEST(ResolvePath, SameFrameReturnsEmpty) {
    auto [tfs, parents] = make_maps({{"body", "world", {dcm_z90(), {}}}});
    EXPECT_TRUE(app::resolve_path(tfs, parents, "world", "world").empty());
}

TEST(ResolvePath, ResultMatchesChain) {
    // Verify that resolving and chaining gives the same DCM as manual composition.
    const RigidTransform tf1{dcm_z90(), {1, 0, 0}};
    const RigidTransform tf2{dcm_x90(), {0, 0, 1}};
    auto [tfs, parents] = make_maps({{"A", "world", tf1}, {"B", "A", tf2}});
    const auto path   = app::resolve_path(tfs, parents, "world", "B");
    const auto result = chain(path);
    const auto manual = chain({tf1, tf2});
    EXPECT_TRUE(result.rotation.isApprox(manual.rotation, tol));
    EXPECT_TRUE(result.translation.isApprox(manual.translation, tol));
}

TEST(ResolvePath, CycleThrows) {
    auto [tfs, parents] = make_maps({{"A", "B", {}}, {"B", "A", {}}});
    EXPECT_THROW(app::resolve_path(tfs, parents, "world", "A"), std::runtime_error);
}

TEST(ResolvePath, NoPathThrows) {
    // "body" → "sensor" but "sensor" has no entry, so we can never reach "world".
    auto [tfs, parents] = make_maps({{"body", "sensor", {}}});
    EXPECT_THROW(app::resolve_path(tfs, parents, "world", "body"), std::runtime_error);
}

TEST(ResolvePath, DuplicateFrameDetectedInMain) {
    // resolve_path itself doesn't check duplicates (the maps already deduplicate),
    // so this just verifies that inserting to the map shadows the first entry.
    auto [tfs, parents] = make_maps({
        {"body", "world", {dcm_z90(), {}}},
        {"body", "world", {DCM::Identity(), {}}},  // second entry overwrites in map
    });
    const auto path = app::resolve_path(tfs, parents, "world", "body");
    ASSERT_EQ(path.size(), 1u);
    EXPECT_TRUE(path[0].rotation.isApprox(DCM::Identity(), tol));  // last write wins
}

// ─── Euler coverage gap-fill ─────────────────────────────────────────────────
//
// Helpers shared by round-trip and singularity tests below.

// Verify dcm_to_euler recovers the original angles (not at singularity).
static void check_roundtrip(EulerOrder order, EulerFrame frame = EulerFrame::Intrinsic) {
    // {pi/6, pi/4, pi/3}: middle angle pi/4 is safely away from ±pi/2 (Tait-Bryan)
    // and from 0/pi (Proper Euler).
    const Vector3 angles{pi/6, pi/4, pi/3};
    const DCM C = euler_to_dcm(angles, order, frame);
    EXPECT_TRUE(dcm_to_euler(C, order, frame).isApprox(angles, tol));
}

// At a singularity angles are not unique — verify the DCM round-trip instead.
static void check_singularity_tait_bryan(EulerOrder order) {
    // Middle angle = pi/2 triggers cos(beta) ≈ 0 branch.
    const Vector3 angles{pi/4, pi/2, pi/6};
    const DCM C = euler_to_dcm(angles, order, EulerFrame::Intrinsic);
    const Vector3 extracted = dcm_to_euler(C, order, EulerFrame::Intrinsic);
    EXPECT_TRUE(euler_to_dcm(extracted, order, EulerFrame::Intrinsic).isApprox(C, tol));
}

static void check_singularity_proper_euler(EulerOrder order) {
    // Middle angle = 0 triggers sin(beta) ≈ 0 branch.
    const Vector3 angles{pi/4, 0, pi/6};
    const DCM C = euler_to_dcm(angles, order, EulerFrame::Intrinsic);
    const Vector3 extracted = dcm_to_euler(C, order, EulerFrame::Intrinsic);
    EXPECT_TRUE(euler_to_dcm(extracted, order, EulerFrame::Intrinsic).isApprox(C, tol));
}

// ── Round-trips for the 9 previously untested orders ─────────────────────────

TEST(DcmToEuler, RoundTrip_UncoveredTaitBryan) {
    check_roundtrip(EulerOrder::XZY);
    check_roundtrip(EulerOrder::YXZ);
    check_roundtrip(EulerOrder::YZX);
    check_roundtrip(EulerOrder::ZXY);
}

TEST(DcmToEuler, RoundTrip_UncoveredProperEuler) {
    check_roundtrip(EulerOrder::XYX);
    check_roundtrip(EulerOrder::XZX);
    check_roundtrip(EulerOrder::YXY);
    check_roundtrip(EulerOrder::YZY);
    check_roundtrip(EulerOrder::ZYZ);
}

// ── Singularity (gimbal-lock) branches for all 12 orders ─────────────────────

TEST(DcmToEuler, Singularity_AllTaitBryan) {
    check_singularity_tait_bryan(EulerOrder::XYZ);
    check_singularity_tait_bryan(EulerOrder::XZY);
    check_singularity_tait_bryan(EulerOrder::YXZ);
    check_singularity_tait_bryan(EulerOrder::YZX);
    check_singularity_tait_bryan(EulerOrder::ZXY);
    check_singularity_tait_bryan(EulerOrder::ZYX);
}

TEST(DcmToEuler, Singularity_AllProperEuler) {
    check_singularity_proper_euler(EulerOrder::XYX);
    check_singularity_proper_euler(EulerOrder::XZX);
    check_singularity_proper_euler(EulerOrder::YXY);
    check_singularity_proper_euler(EulerOrder::YZY);
    check_singularity_proper_euler(EulerOrder::ZXZ);
    check_singularity_proper_euler(EulerOrder::ZYZ);
}

// ── Remaining uncovered functions ─────────────────────────────────────────────

TEST(EulerToDcm, ActiveIsTransposeOfPassive) {
    const Vector3 angles{pi/6, pi/4, pi/3};
    const DCM passive = euler_to_dcm(angles, EulerOrder::ZYX, EulerFrame::Intrinsic);
    const DCM active  = euler_to_active_dcm(angles, EulerOrder::ZYX, EulerFrame::Intrinsic);
    EXPECT_TRUE(active.isApprox(passive.transpose(), tol));
}

TEST(FromCanonical, Translation_ReturnsParentFrameVector) {
    const RigidTransform rt{DCM::Identity(), {1, 2, 3}};
    EXPECT_TRUE(canonical_translation(rt).isApprox(Vector3{1, 2, 3}, tol));
}

// ─── Cross-representation consistency ────────────────────────────────────────
// The same physical rotation expressed in different forms must produce the same
// canonical passive DCM after to_canonical.

TEST(CrossRepresentation, Rz90_AllTypesAgree) {
    // 90° passive rotation about Z.
    const DCM expected = dcm_z90();

    const Quaternion q{std::cos(pi/4), 0, 0, std::sin(pi/4)};
    const AngleAxis  aa{pi/2, Vector3::UnitZ()};
    const Vector3    euler{pi/2, 0, 0};  // ZYX: yaw=90°, pitch=0, roll=0

    EXPECT_TRUE(to_canonical(q,  Convention::Passive).rotation.isApprox(expected, tol));
    EXPECT_TRUE(to_canonical(aa, Convention::Passive).rotation.isApprox(expected, tol));
    EXPECT_TRUE(to_canonical(euler, EulerOrder::ZYX, EulerFrame::Intrinsic,
                             Convention::Passive).rotation.isApprox(expected, tol));
}

TEST(CrossRepresentation, Rx180_AllTypesAgree) {
    // 180° passive rotation about X: Y and Z axes flip.
    DCM expected;
    expected << 1,  0,  0,
                0, -1,  0,
                0,  0, -1;

    // Quaternion: half-angle = 90°, so w=0, x=1.
    const Quaternion q{0, 1, 0, 0};
    const AngleAxis  aa{pi, Vector3::UnitX()};
    const Vector3    euler{0, 0, pi};  // ZYX: roll=180° is the innermost (X) rotation

    EXPECT_TRUE(to_canonical(expected, Convention::Passive).rotation.isApprox(expected, tol));
    EXPECT_TRUE(to_canonical(q,  Convention::Passive).rotation.isApprox(expected, tol));
    EXPECT_TRUE(to_canonical(aa, Convention::Passive).rotation.isApprox(expected, tol));
    EXPECT_TRUE(to_canonical(euler, EulerOrder::ZYX, EulerFrame::Intrinsic,
                             Convention::Passive).rotation.isApprox(expected, tol));
}

TEST(CrossRepresentation, Cyclic120_DiagonalAxis) {
    // 120° passive rotation about [1,1,1]/√3: child axes cycle (X→Y, Y→Z, Z→X).
    // Passive DCM derived from Rodrigues' formula and quaternion formula.
    DCM expected;
    expected << 0, 1, 0,
                0, 0, 1,
                1, 0, 0;

    // Unit quaternion: [w=0.5, x=0.5, y=0.5, z=0.5]
    const Quaternion q{0.5, 0.5, 0.5, 0.5};
    const AngleAxis  aa{2*pi/3, Vector3{1, 1, 1}.normalized()};

    EXPECT_TRUE(to_canonical(q,  Convention::Passive).rotation.isApprox(expected, tol));
    EXPECT_TRUE(to_canonical(aa, Convention::Passive).rotation.isApprox(expected, tol));
}

TEST(CrossRepresentation, ActiveIsPassiveTranspose_ForAllTypes) {
    // An active representation is the conjugate of the same passive rotation.
    // Active canonical = passive^T, regardless of the input type.
    const Vector3 angles{pi/6, pi/4, pi/3};
    const DCM passive = euler_to_dcm(angles, EulerOrder::ZYX, EulerFrame::Intrinsic);
    const DCM active_expected = passive.transpose();

    const Quaternion q = dcm_to_quaternion(passive);
    const AngleAxis  aa = dcm_to_angle_axis(passive);

    EXPECT_TRUE(to_canonical(passive, Convention::Active).rotation.isApprox(active_expected, tol));
    EXPECT_TRUE(to_canonical(q,  Convention::Active).rotation.isApprox(active_expected, tol));
    EXPECT_TRUE(to_canonical(aa, Convention::Active).rotation.isApprox(active_expected, tol));
}

// ─── Tait-Bryan singularity at β = −π/2 ──────────────────────────────────────
// The existing Singularity_AllTaitBryan test covers +π/2; this covers −π/2.
// DCM round-trip is checked because angles are non-unique at singularity.

TEST(DcmToEuler, Singularity_AllTaitBryan_NegativeBeta) {
    for (auto order : {EulerOrder::XYZ, EulerOrder::XZY, EulerOrder::YXZ,
                       EulerOrder::YZX, EulerOrder::ZXY, EulerOrder::ZYX}) {
        const Vector3 angles{pi/4, -pi/2, pi/6};
        const DCM C = euler_to_dcm(angles, order, EulerFrame::Intrinsic);
        const Vector3 extracted = dcm_to_euler(C, order, EulerFrame::Intrinsic);
        EXPECT_TRUE(euler_to_dcm(extracted, order, EulerFrame::Intrinsic).isApprox(C, tol))
            << "failed for EulerOrder index " << static_cast<int>(order);
    }
}

// ─── Physical frame chain scenarios ──────────────────────────────────────────
// Multi-hop chains where the chained result can be verified analytically.

TEST(FrameChain, AircraftSensor) {
    // Aircraft heading east (90° about Z) at 10 m altitude.
    // Sensor: 5 m ahead in fuselage (+X), tilted 90° about fuselage-X (points down).
    //
    // Sensor world-origin = fuselage_origin + C_fuselage^T * t_sensor_in_fuselage
    //   = [0,0,10] + dcm_z90()^T * [5,0,0]
    //   = [0,0,10] + [0,5,0]  (fuselage-X points north when heading east)
    //   = [0,5,10]
    const RigidTransform fuselage{dcm_z90(), {0, 0, 10}};
    const RigidTransform sensor  {dcm_x90(), {5, 0, 0}};

    const auto result = chain({fuselage, sensor});

    EXPECT_TRUE(result.rotation.isApprox(dcm_x90() * dcm_z90(), tol));
    EXPECT_TRUE(result.translation.isApprox(Vector3{0, 5, 10}, tol));
}

TEST(FrameChain, ThreeLinks) {
    // world → link1: 90° about Z, translate [2,0,0] in world
    // link1 → link2: 90° about X, translate [0,0,2] in link1
    // link2 → ee:    no rotation,  translate [1,0,0] in link2
    //
    // Manual chain:
    //   t12 = [2,0,0] + dcm_z90()^T*[0,0,2] = [2,0,0]+[0,0,2] = [2,0,2]
    //   C12 = dcm_x90()*dcm_z90()
    //   C12^T = (dcm_x90()*dcm_z90())^T
    //   t123 = [2,0,2] + C12^T*[1,0,0]
    //        = [2,0,2] + [0,1,0]  (first column of C12^T)
    //        = [2,1,2]
    const RigidTransform tf1{dcm_z90(), {2, 0, 0}};
    const RigidTransform tf2{dcm_x90(), {0, 0, 2}};
    const RigidTransform tf3{DCM::Identity(), {1, 0, 0}};

    const auto result = chain({tf1, tf2, tf3});

    EXPECT_TRUE(result.rotation.isApprox(dcm_x90() * dcm_z90(), tol));
    EXPECT_TRUE(result.translation.isApprox(Vector3{2, 1, 2}, tol));
}

TEST(FrameChain, ResolveAndChainMatchManual) {
    // Verify resolve_path + chain agrees with explicit manual chain().
    // world → A → B: two hops with both rotation and translation.
    const RigidTransform tf_A{dcm_z90(), {1, 0, 0}};
    const RigidTransform tf_B{dcm_y90(), {0, 0, 2}};

    auto [tfs, parents] = make_maps({{"A", "world", tf_A}, {"B", "A", tf_B}});

    const auto path   = app::resolve_path(tfs, parents, "world", "B");
    const auto via_resolve = chain(path);
    const auto manual      = chain({tf_A, tf_B});

    EXPECT_TRUE(via_resolve.rotation.isApprox(manual.rotation, tol));
    EXPECT_TRUE(via_resolve.translation.isApprox(manual.translation, tol));
}

TEST(FrameChain, QuaternionAndEulerInputsChainIdentically) {
    // A yaw-pitch-roll attitude expressed as a quaternion vs. ZYX Euler
    // must produce the same chained world→sensor transform.
    const Vector3 ypr{pi/6, pi/4, pi/3};
    const DCM C_body = euler_to_dcm(ypr, EulerOrder::ZYX, EulerFrame::Intrinsic);
    const Quaternion q_body = dcm_to_quaternion(C_body);
    const Vector3 t_body{10, 5, 3};

    const RigidTransform from_euler = to_canonical(ypr, EulerOrder::ZYX, EulerFrame::Intrinsic,
                                                    Convention::Passive, AngleUnit::Radians, t_body);
    const RigidTransform from_quat  = to_canonical(q_body, Convention::Passive, t_body);

    // Sensor offset in body frame — same regardless of how body was specified.
    const RigidTransform sensor{dcm_x90(), {0, 0, 1}};

    const auto result_euler = chain({from_euler, sensor});
    const auto result_quat  = chain({from_quat,  sensor});

    EXPECT_TRUE(result_euler.rotation.isApprox(result_quat.rotation, tol));
    EXPECT_TRUE(result_euler.translation.isApprox(result_quat.translation, tol));
}
