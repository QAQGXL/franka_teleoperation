#pragma once
#include <array>
namespace teleop_controllers {
#ifdef TELEOP_BUILD_FR3
// FR3 FCI specification ceilings.
inline constexpr std::array<double, 7> kJointLower{-2.9007, -1.8361, -2.9007, -3.0770,
                                                   -2.8763, 0.4398,  -3.0508};
inline constexpr std::array<double, 7> kJointUpper{2.9007, 1.8361, 2.9007, -0.1169,
                                                   2.8763, 4.6216, 3.0508};
inline constexpr std::array<double, 7> kJointVelocity{2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26};
inline constexpr std::array<double, 7> kJointAcceleration{10, 10, 10, 10, 10, 10, 10};
#else
// FER/Panda, not FR3. Specification ceilings, not commissioning parameters.
inline constexpr std::array<double, 7> kJointLower{-2.8973, -1.7628, -2.8973, -3.0718,
                                                   -2.8973, -0.0175, -2.8973};
inline constexpr std::array<double, 7> kJointUpper{2.8973, 1.7628, 2.8973, -0.0698,
                                                   2.8973, 3.7525, 2.8973};
inline constexpr std::array<double, 7> kJointVelocity{2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61};
inline constexpr std::array<double, 7> kJointAcceleration{15, 7.5, 10, 12.5, 15, 20, 20};
#endif
inline constexpr std::array<double, 7> kJointTorque{87, 87, 87, 87, 12, 12, 12};
inline constexpr double kJointTorqueRate{1000.0};  // Nm/s, FCI specification ceiling
inline constexpr std::array<double, 7> kHome{0, -0.7854, 0, -2.3562, 0, 1.5708, 0.7854};
}  // namespace teleop_controllers
