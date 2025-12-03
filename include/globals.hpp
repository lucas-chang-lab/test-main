#include "main.h"

extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;
// ---- Subsystems ----
extern pros::Motor storingIntake;
extern pros::Motor scoringIntake;
extern pros::adi::DigitalOut descore; 
extern pros::adi::DigitalOut loader; 
extern pros::adi::DigitalOut middle; 

extern pros::Imu imu;
extern lemlib::Chassis chassis;