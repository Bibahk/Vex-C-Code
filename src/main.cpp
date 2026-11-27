#include "personal/main.h"
#include "lemlib/api.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "lemlib/pid.hpp"
#include "pros/adi.hpp"
#include "pros/distance.hpp"
#include "pros/llemu.hpp"
#include "pros/misc.h"
#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"

#include <algorithm>
#include <cmath>
#include <stdbool.h>
#include <stdlib.h>

const double MAX_MOTOR_RPM = 600.0;
// DSR_Sensor
pros::Distance dsr_sensor(10);// chage to wtv distance sensor is plugged into

// controller definition
pros::Controller master(pros::E_CONTROLLER_MASTER);

// motor definitions

pros::MotorGroup lift({15, -13}, pros::v5::MotorGears::blue);

pros::MotorGroup motors_left({-3, -4, -5}, pros::v5::MotorGears::blue);
pros::MotorGroup motors_right({18, 19, 20}, pros::v5::MotorGears::blue);
// Limit switch plugged into ADI port 'a' (change letter if needed)

// piston defs

// Encoders defs
pros::Rotation horizontal_encoder(-11); // Horizontal rotation sensor on port 11
pros::Rotation vertical_encoder(-12);   // Vertical rotation sensor on port 12

// Imu sensor definition
pros::Imu imu(7); // IMU on port 7

// drivetrain settings
lemlib::Drivetrain
    drivetrain(&motors_left,               // left motor group
               &motors_right,              // right motor group
               12.5,                       // 12.5 inch track width
               lemlib::Omniwheel::NEW_275, // using new 2.75" omnis
               450,                        // drivetrain rpm is 450
               2                           // horizontal drift is 2 (for now)
    );

// lemlib odometry settings
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, 1.95, -3);
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, 1.95, 0);

lemlib::OdomSensors sensors(
    &vertical_tracking_wheel, // vertical tracking wheel 1, set to null
    nullptr, // vertical tracking wheel 2, set to nullptr as we are using IMEs
    &horizontal_tracking_wheel, // horizontal tracking wheel 1
    nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a
             // second one
    &imu     // inertial sensor
);

// lateral PID controller
lemlib::ControllerSettings
    lateral_controller(11, // prortional gain (kP) 11?
                       0,  // integral gain (kI) 0
                       39, // derivative gain (kD) 37.5?
                       0,  // anti windup
                       0,  // small error range, in inches
                       0,  // small error range timeout, in milliseconds
                       0,  // large error range, in inches
                       0,  // large error range timeout, in milliseconds
                       0   // maximum acceleration (slew)
    );

// angular PID controller
lemlib::ControllerSettings
    angular_controller(4.5, // Best kP 4.5, Max 5
                       0,   // integral gain (kI)
                       36,  // derivative gain (kD) Best kD 34
                       0,   // anti windup
                       0,   // small error range, in inches
                       0,   // small error range timeout, in milliseconds
                       0,   // large error range, in inches
                       0,   // large error range timeout, in milliseconds
                       0    // maximum acceleration (slew)
    );

// create the chassis
lemlib::Chassis chassis(drivetrain,         // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors             // odometry sensors
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve
    throttle_curve(3,    // joystick deadband out of 127
                   10,   // minimum output where drivetrain will move out of 127
                   1.019 // expo curve gain
    );

// input curve for steer input during driver control
lemlib::ExpoDriveCurve
    steer_curve(3,    // joystick deadband out of 127
                10,   // minimum output where drivetrain will move out of 127
                1.019 // expo curve gain
    );

pros::MotorGroup lift_motors({15, -13}, pros::v5::MotorGears::blue);
pros::Motor toggle_motor(6, pros::v5::MotorGears::green);
pros::Distance clamp_detector(10);
pros::adi::Pneumatics clamp('A', false);

enum Auto { FourPin, Left, Skills, LQRight, RQLeft, Tune, None };

enum TeamColor { Red, Blue };

Auto SelectedAuto = Auto::LQRight;

void delayedGrasp(void* time) {
  int delay_ms = *((int*)time);
  delete (int*)time;

  pros::delay(delay_ms);
  clamp.retract();
}

// distance sensor config struct
struct DistanceSensorConfig {
  pros::Distance& sensor;
  double x_offset;      
  double y_offset;       
  double heading_offset; 
};

constexpr double MM_TO_INCHES = 1.0 / 25.4;

#ifndef M_PI
constexpr double M_PI = 3.14159265358979323846;
#endif

constexpr double DEG_TO_RAD = M_PI / 180.0; // aah freshman yr geometry

enum class WallSide {
  POSITIVE, // +X or +Y wall (e.g., x = +72 or y = +72)
  NEGATIVE  // -X or -Y wall (e.g., x = -72 or y = -72)
};

double getDistanceToWallInches(
    const DistanceSensorConfig& cfg,
    double heading_deg,
    double wall_normal_deg) {

  int raw_mm = cfg.sensor.get_distance();

  if (raw_mm <= 30 || raw_mm >= 9999) {
    return -1.0;
  }

  double dist_in = static_cast<double>(raw_mm) * MM_TO_INCHES;

  // 1. Angle of the sensor's beam relative to the wall normal
  double beam_angle_deg = std::remainder(
      (heading_deg + cfg.heading_offset) - wall_normal_deg, 360.0);

  // apprently the sensor is only accurate within 35 degrees of the wall, so if it's outside that range, return -1.0
  if (std::fabs(beam_angle_deg) > 35.0) {
    return -1.0;
  }

  double beam_rad = beam_angle_deg * DEG_TO_RAD;

  // angle of robotc relative to the wall normal
  double robot_angle_rad =
      std::remainder(heading_deg - wall_normal_deg, 360.0) * DEG_TO_RAD;

  // y forward x is right
  double sensor_forward_projection =
      cfg.y_offset * std::cos(robot_angle_rad) +
      cfg.x_offset * std::sin(robot_angle_rad);

  // Total perpendicular distance from tracking center to wall
  return (dist_in * std::cos(beam_rad)) + sensor_forward_projection;
}

// Resets X or Y on LemLib chassis from a known wall.
// Example:
// resetPoseFromWall(front_dsr, true, 72.0, 180.0, WallSide::POSITIVE);

void resetPoseFromWall(
    const DistanceSensorConfig& cfg,
    bool reset_x,
    double wall_pos_in,
    double wall_normal_deg,
    WallSide side) {

  lemlib::Pose pose = chassis.getPose();

  double wall_dist =
      getDistanceToWallInches(cfg, pose.theta, wall_normal_deg);

  if (wall_dist < 0.0) {
    return;
  }

  double new_coord = (side == WallSide::POSITIVE)
                         ? (wall_pos_in - wall_dist)
                         : (wall_pos_in + wall_dist);

  constexpr double MAX_CORRECTION = 6.0;

  double current_coord = reset_x ? pose.x : pose.y;

  if (std::fabs(new_coord - current_coord) > MAX_CORRECTION) {
    return;
  }

  if (reset_x) {
    chassis.setPose(new_coord, pose.y, pose.theta);
  } else {
    chassis.setPose(pose.x, new_coord, pose.theta);
  }
}

// Fill acc offsets
DistanceSensorConfig dsr_cfg{
    dsr_sensor,
    0.0, // x_offset
    0.0, // y_offset
    0.0  // heading_offset
};

void initialize() {
  pros::lcd::initialize();
  pros::lcd::set_text(1, "Hello PROS User!");

  chassis.calibrate();
  pros::Task ControllerScreenTask([&]() {
    pros::delay(1000); // wait for imu to calibrate

    while (true) {
      // master.print(0, 0, "Battery: %.1f %", (std::to_string(pros::battery::get_capacity())).c_str());
      // pros::delay(50);
      // master.print(1, 0, "Timer: %.1f", (std::to_string(pros::millis() / 1000.0) + "s").c_str());
      // pros::delay(50);
      master.print(2, 0, "%.1f %.1f %.1f", chassis.getPose().x, chassis.getPose().y, chassis.getPose().theta);
      pros::delay(50);
    }
  });

  // Force the motors to brake so turning is sharp
  motors_left.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  motors_right.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  lift.set_brake_mode(
      pros::E_MOTOR_BRAKE_HOLD); // Hold position when not moving
}

void disabled() {}
void competition_initialize() {}
void autonomous() {
  if (SelectedAuto == Auto::LQRight) {
    chassis.setPose(0, 0, 0);
    // Toggle
    toggle_motor.move_relative(-1400, 12000);
    pros::delay(1000);

    // Scoring first pin.
    lift_motors.move_relative(-700, 12000);
    chassis.moveToPoint(0, -15, 800, {.forwards = false});

    chassis.turnToPoint(-16, -15, 800, {.forwards = false});
    chassis.moveToPoint(-16, -15, 800, {.forwards = false});
    chassis.waitUntilDone();
    lift_motors.move_relative(600, 12000);
    pros::delay(500);
    clamp.extend();
    pros::delay(500);

    // Getting the second pin
    chassis.moveToPoint(0, -15, 800);
    lift_motors.move_relative(100, 12000);

    chassis.turnToPoint(-17, -33.4, 800, {.forwards = false});
    chassis.moveToPoint(-14, -30.1529, 800, {.forwards = false});
    chassis.moveToPoint(-17, -33.4, 800, {.forwards = false, .maxSpeed = 40});
    pros::Task (delayedGrasp, new int(500));

    pros::delay(500);

    lift.move_relative(-1400, 12000);

    chassis.moveToPoint(-22.5, -40, 800, {.forwards = false});
    chassis.turnToPoint(-22.5, -24, 800, {.forwards = false});
    chassis.moveToPoint(-22.5, -24, 800, {.forwards = false});
    chassis.waitUntilDone();
    lift_motors.move_relative(600, 12000);
    pros::delay(500);
    clamp.extend();

    // Getting third pin
    chassis.moveToPoint(-22.5, -40, 800);
    chassis.turnToPoint(-40.7, -21.3, 1000, {.forwards = false});//-42,-21
    chassis.moveToPoint(-40.7, -21.3, 3000, {.forwards = false, .maxSpeed = 30});//-42,-21
    clamp.extend();
    lift_motors.move_relative(800, 12000);
    pros::Task (delayedGrasp, new int(750));

  } else if (SelectedAuto == Auto::RQLeft) {
    chassis.setPose(0, 0, 0);
    // Toggle
    toggle_motor.move_relative(-1300, 12000);
    pros::delay(2000);

    // Scoring first pin.
    lift_motors.move_relative(-700, 12000);
    chassis.moveToPoint(0, -15, 800, {.forwards = false});

    chassis.turnToPoint(16, -15, 800, {.forwards = false});
    chassis.moveToPoint(16, -15, 800, {.forwards = false});
    chassis.waitUntilDone();
    lift_motors.move_relative(600, 12000);
    pros::delay(500);
    clamp.extend();
    pros::delay(1000);

    // Getting next pin
    chassis.moveToPoint(0, -15, 800);
    lift_motors.move_relative(100, 12000);

    chassis.turnToPoint(17.5, -33.5, 1000, {.forwards = false});
    chassis.moveToPoint(10, -27.7, 1000, {.forwards = false});
    chassis.moveToPoint(17.5, -33.5, 1000, {.forwards = false, .maxSpeed = 80});
    chassis.waitUntilDone();

    clamp.retract();
    pros::delay(500);

    lift.move_relative(-1200, 12000);

    chassis.moveToPoint(23.8, -40, 800, {.forwards = false});
    chassis.turnToPoint(23.8, -23, 1000, {.forwards = false});
    chassis.moveToPoint(23.8, -23, 800, {.forwards = false});
    chassis.waitUntilDone();
    // chassis.turnToPoint(16, -15, 800, {.forwards = false});
    // chassis.moveToPoint(16, -15, 800, {.forwards = false});
    lift_motors.move_relative(600, 12000);
    pros::delay(500);
    clamp.extend();

    // lift.move_relative(600, 12000);
    // pros::delay(500);
    // clamp.extend();

  } else if (SelectedAuto == Auto::Left) {
  } else if (SelectedAuto == Auto::Skills) {
    chassis.setPose(0, 0, 0);
    toggle_motor.move_relative(-1300, 12000);
    pros::delay(2000);
    lift_motors.move_relative(-1700, 12000);
    chassis.moveToPoint(-0.5, -55, 4000, {.forwards = false, .maxSpeed = 80});
    chassis.waitUntilDone();
    lift_motors.move_relative(300, 12000);
    pros::delay(600);
    clamp.extend();

  } else if (SelectedAuto == Auto::FourPin) {
    // clamp extend is opening it
    chassis.setPose(69.38, -1.3, 270.0);
    toggle_motor.move_voltage(127);
    pros::delay(500);
    toggle_motor.move_voltage(0);
    // score matchload
    chassis.moveToPoint(45.5, -0.9, 1000);
    chassis.moveToPoint(45.88, 13.58, 10);
    lift_motors.move_relative(-1500, 12000);
    pros::delay(500);
    lift_motors.move_relative(1500, 12000);
    pros::delay(500);
    clamp.extend();
    // pick up 2nd pin
    chassis.moveToPoint(45.5, -0.9, 1000);
    chassis.moveToPoint(30.28, 17.05, 1000);
    clamp.retract();
    // clamp.extend();
    //  Go score pin #2
    lift_motors.move_relative(-1500, 12000);
    chassis.moveToPoint(37.28, -4.3, 1000);
    pros::delay(500);
    chassis.moveToPoint(46.77, -11.71, 1000);
    chassis.turnToHeading(0, 500);
    lift_motors.move_relative(1500, 12000);
    clamp.extend();
    // go pick up pin 3
    pros::delay(500);
    chassis.moveToPoint(32.38, -0.4, 1000);
    chassis.turnToHeading(90, 500);
    clamp.retract();

    // score pin #3
    chassis.moveToPoint(40.65, 15.22, 1000);
    lift_motors.move_relative(-1500, 12000);
    lift_motors.move_relative(1500, 12000);
    clamp.extend();
    // Go to pin #4
    // chassis.swingToPoint(90, 0, DriveSide::LEFT, 1000);
    // go pick up pin #4
    // clamp.retract();
    // score pin #4
    // lift_motors.move_relative(1500, 12000);
    // pros::delay(500);
    // chassis.moveToPoint(53.71,26.15,1000);
  } else if (SelectedAuto == Auto::Tune) {
    chassis.moveToPoint(0, 12, 99999);
  }
}

// chassis.setPose(0, 0, 0);

// chassis.moveToPoint(0, 10, 1000);

// Scoring first pin

// chassis.moveToPoint(0, -15, 1000, {.forwards = false});

// chassis.turnToPoint(-11, -15, 3000, {.forwards = false});
// chassis.moveToPoint(-11, -15, 3000, {.forwards = false});

// chassis.moveToPoint(0, -15, 3000, {.forwards = true});

// // Getting next cup/pin

// chassis.turnToPoint(-21.5, -32, 3000, {.forwards = false});
// chassis.moveToPoint(-21.5, -32, 3000, {.forwards = false});

// chassis.moveToPoint(-29, -37.4, 1000, {.forwards = false});

// chassis.turnToPoint(-22.5, -13, 1000, {.forwards = false});
// chassis.moveToPoint(-22.5, -13, 1000, {.forwards = false});

// // Getting next cup/pin

// chassis.moveToPoint(-29, -37.4, 1000, {.forwards = true});

void opcontrol() {
  while (true) {
    int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    // move the robot
    chassis.arcade(leftY, rightX, false, 0.82);

    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
      toggle_motor.move(-127);
    } else {
      toggle_motor.move(0);
    }

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
      lift_motors.move_voltage(-12000);
    } else if (master.get_digital_new_release(pros::E_CONTROLLER_DIGITAL_R1)) {
      lift_motors.move_voltage(0);
    }
    // L2 makes it go down (Safety checks commented out for tuning max height)
    else if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2)) {
      lift_motors.move_voltage(12000);
    } else if (master.get_digital_new_release(pros::E_CONTROLLER_DIGITAL_R2)) {
      lift_motors.move_voltage(0);
    }

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
      if (clamp.is_extended()) {
        clamp.retract();
        pros::Task ShiftTask([&]() {
          pros::delay(500);
          lift_motors.move_relative(-100, 12000);
        });
      } else {
        clamp.extend();
      }
    }
  }
}