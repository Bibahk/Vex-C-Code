// #include "personal/DSR.hpp"
// #include "lemlib/api.hpp" // dont remove this idk why its yellow

// extern lemlib::Chassis chassis;
// constexpr double MM_TO_INCHES = 1.0 / 25.4;

// #ifndef M_PI
// constexpr double M_PI = 3.14159265358979323846;
// #endif

// constexpr double DEG_TO_RAD = M_PI / 180.0; // aah freshman yr geometry

// double getDistanceToWallInches(
//     const DistanceSensorConfig& cfg,
//     double heading_deg,
//     double wall_normal_deg) {

//   int raw_mm = cfg.sensor.get_distance();

//   if (raw_mm <= 30 || raw_mm >= 9999) {
//     return -1.0;
//   }

//   double dist_in = static_cast<double>(raw_mm) * MM_TO_INCHES;

//   // 1. Angle of the sensor's beam relative to the wall normal
//   double beam_angle_deg = std::remainder(
//       (heading_deg + cfg.heading_offset) - wall_normal_deg, 360.0);

//   // apprently the sensor is only accurate within 35 degrees of the wall, so if it's outside that range, return -1.0
//   if (std::fabs(beam_angle_deg) > 35.0) {
//     return -1.0;
//   }

//   double beam_rad = beam_angle_deg * DEG_TO_RAD;

//   // angle of robotc relative to the wall normal
//   double robot_angle_rad =
//       std::remainder(heading_deg - wall_normal_deg, 360.0) * DEG_TO_RAD;

//   // y forward x is right
//   double sensor_forward_projection =
//       cfg.y_offset * std::cos(robot_angle_rad) +
//       cfg.x_offset * std::sin(robot_angle_rad);

//   // Total perpendicular distance from tracking center to wall
//   return (dist_in * std::cos(beam_rad)) + sensor_forward_projection;
// }

// void resetPoseFromWall(
//     const DistanceSensorConfig& cfg,
//     bool reset_x,
//     double wall_pos_in,
//     double wall_normal_deg,
//     WallSide side) {

//   lemlib::Pose pose = chassis.getPose();

//   double wall_dist =
//       getDistanceToWallInches(cfg, pose.theta, wall_normal_deg);

//   if (wall_dist < 0.0) {
//     return;
//   }

//   double new_coord = (side == WallSide::POSITIVE)
//                          ? (wall_pos_in - wall_dist)
//                          : (wall_pos_in + wall_dist);

//   constexpr double MAX_CORRECTION = 6.0;

//   double current_coord = reset_x ? pose.x : pose.y;

//   if (std::fabs(new_coord - current_coord) > MAX_CORRECTION) {
//     return;
//   }

//   if (reset_x) {
//     chassis.setPose(new_coord, pose.y, pose.theta);
//   } else {
//     chassis.setPose(pose.x, new_coord, pose.theta);
//   }
// }