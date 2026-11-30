#pragma once

#include "teleop_controllers/cartesian_tracking_controller.hpp"

namespace teleop_controllers {
// Cartesian Tracking about a position captured when orientation mode begins.
// The manager supplies that fixed position and removes translational feedforward.
class OrientationOnlyController final : public TorqueController {
 public:
  explicit OrientationOnlyController(const CartesianTrackingParameters& parameters)
      : tracking_controller_(parameters) {}
  void reset(const ArmState& state) noexcept override { tracking_controller_.reset(state); }
  NominalTorque compute(const ArmState& state, const ControlReference& reference,
                        double period) noexcept override;

 private:
  CartesianTrackingController tracking_controller_;
};
}  // namespace teleop_controllers
