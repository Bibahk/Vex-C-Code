// #pragma once
// #include "pros/distance.hpp"
// //#include "main.h" // dont remove this idk why its yellow

// struct DistanceSensorConfig {
//   pros::Distance& sensor;
//   double x_offset;
//   double y_offset;
//   double heading_offset;
// };

// enum class WallSide {
//   POSITIVE,
//   NEGATIVE
// };

// double getDistanceToWallInches(
//     const DistanceSensorConfig& cfg,
//     double heading_deg,
//     double wall_normal_deg);

// void resetPoseFromWall(
//     const DistanceSensorConfig& cfg,
//     bool reset_x,
//     double wall_pos_in,
//     double wall_normal_deg,
//     WallSide side);