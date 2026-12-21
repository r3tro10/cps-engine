#undef NDEBUG
#include "kinematics/kinematics.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{
    constexpr double kTol = 1e-6;

    bool isApprox(double a, double b, double tol = kTol)
    {
        return std::abs(a - b) <= tol;
    }
} // namespace

// 1. Constructor invariant check (throws on zero/negative link lengths)
void test_invalid_geometry_throws()
{
    bool threw = false;
    try
    {
        KinematicsSolver bad_solver(ArmGeometry{0.10, 0.0, -0.25});
    }
    catch (const std::invalid_argument &)
    {
        threw = true;
    }
    assert(threw && "Constructor must reject non-positive link lengths");
}

// 2. Zero-configuration pose & non-zero SO(3) rotation validity
void test_forward_kinematics_pose_and_so3()
{
    ArmGeometry geom{0.10, 0.30, 0.25}; // max reach = 0.55, min reach = 0.05
    KinematicsSolver solver(geom);

    Eigen::Matrix4d T_zero = solver.forwardKinematics(Eigen::Vector3d(0.0, 0.0, 0.0));
    assert(isApprox(T_zero(0, 3), 0.55));
    assert(isApprox(T_zero(1, 3), 0.00));
    assert(isApprox(T_zero(2, 3), 0.10));
    assert(isApprox(T_zero(3, 0), 0.0) && isApprox(T_zero(3, 1), 0.0) &&
           isApprox(T_zero(3, 2), 0.0) && isApprox(T_zero(3, 3), 1.0));

    // Validate SO(3) orthogonality and det(R) == +1 on a non-trivial 3D configuration
    Eigen::Matrix4d T_active = solver.forwardKinematics(Eigen::Vector3d(0.7, 0.5, -0.8));
    Eigen::Matrix3d R = T_active.block<3, 3>(0, 0);
    assert((R.transpose() * R).isApprox(Eigen::Matrix3d::Identity(), kTol));
    assert(isApprox(R.determinant(), 1.0));
}

// 3. Out-of-workspace, inner dead-zone, and NaN/Inf rejection
void test_invalid_and_out_of_workspace_rejection()
{
    ArmGeometry geom{0.10, 0.30, 0.25};
    KinematicsSolver solver(geom);

    // Outer boundary exceeded (reach = 2.0 > 0.55)
    assert(!solver.inverseKinematics(Eigen::Vector3d(2.0, 0.0, 0.10)).has_value());

    // Inner dead-zone violated (reach = 0.01 < |0.30 - 0.25| = 0.05)
    assert(!solver.inverseKinematics(Eigen::Vector3d(0.01, 0.0, 0.10)).has_value());

    // Non-finite IEEE 754 inputs (NaN and Inf)
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    assert(!solver.inverseKinematics(Eigen::Vector3d(qnan, 0.2, 0.2)).has_value());
    assert(!solver.inverseKinematics(Eigen::Vector3d(0.2, inf, 0.2)).has_value());
}

// 4. IK -> FK round-trip accuracy across quadrants and boundary singularities
void test_round_trip_and_singularities()
{
    ArmGeometry geom{0.10, 0.30, 0.25};
    KinematicsSolver solver(geom);

    // Positive quadrant
    const Eigen::Vector3d target_pos(0.25, 0.20, 0.30);
    const auto q_pos = solver.inverseKinematics(target_pos);
    assert(q_pos.has_value());
    assert((solver.forwardKinematics(q_pos.value()).block<3, 1>(0, 3) - target_pos).norm() < kTol);

    // Negative quadrant (negative yaw and target below base_height)
    const Eigen::Vector3d target_neg(-0.20, -0.25, 0.05);
    const auto q_neg = solver.inverseKinematics(target_neg);
    assert(q_neg.has_value());
    assert((solver.forwardKinematics(q_neg.value()).block<3, 1>(0, 3) - target_neg).norm() < kTol);

    // Exact outer singularity (reach == 0.55) and inner singularity (reach == 0.05)
    const Eigen::Vector3d outer_singularity(0.55, 0.0, 0.10);
    const auto q_outer = solver.inverseKinematics(outer_singularity);
    assert(q_outer.has_value() && q_outer.value().allFinite());
    assert((solver.forwardKinematics(q_outer.value()).block<3, 1>(0, 3) - outer_singularity).norm() < kTol);

    const Eigen::Vector3d inner_singularity(0.05, 0.0, 0.10);
    const auto q_inner = solver.inverseKinematics(inner_singularity);
    assert(q_inner.has_value() && q_inner.value().allFinite());
    assert((solver.forwardKinematics(q_inner.value()).block<3, 1>(0, 3) - inner_singularity).norm() < kTol);
}

int main()
{
    test_invalid_geometry_throws();
    test_forward_kinematics_pose_and_so3();
    test_invalid_and_out_of_workspace_rejection();
    test_round_trip_and_singularities();

    std::cout << "[PASS] All KinematicsSolver SE(3) & IK tests passed!\n";
    return 0;
}
