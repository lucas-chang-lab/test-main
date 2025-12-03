#include "main.h"
#include "lemlib/api.hpp" 
#include "autons.hpp"
#include "globals.hpp"


pros::Controller controller(pros::E_CONTROLLER_MASTER);
namespace control {
    void botDrive();
    void intakeControl();
    void setUpKeyBind();
}

namespace autonSelecter {
static int prev_btns = 0;
static int lcd_buttons_rising(); // LCD rising-edge helper
static void screenTaskFn();
}
const char* AUTON_NAMES[] = {"Qual_Left", "Qual_Right", "AWP","Elim_Left","Elim_Right", "SKILLS"};
const int AUTON_COUNT = 6;
bool auton_started = false;
int  current_auton = 0;
void initialize() {
    pros::lcd::initialize(); 
    chassis.calibrate(); 

    // the default rate is 50. however, if you need to change the rate, you
    // can do the following.
    // lemlib::bufferedStdout().setRate(...);
    // If you use bluetooth or a wired connection, you will want to have a rate of 10ms

    // for more information on how the formatting for the loggers
    // works, refer to the fmtlib docs

    // thread to for brain screen and position logging
    pros::Task screenTask([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            // log position telemetry
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
            // delay to save resources
            pros::delay(50);
        }
    });
    //static pros::Task screenTask([]() {
        //autonSelecter::screenTaskFn();
    //}
    //,"screenTask");
}


void disabled() {}


void competition_initialize() {}

// get a path used for pure pursuit
// this needs to be put outside a function
ASSET(example_txt); // '.' replaced with "_" to make c++ happy

void autonomous() {
      auton_started = true;
       pros::lcd::print(5, "auto idx=%d ", current_auton);

    switch (current_auton) {
        // switch to ELIMRIGHT and ELIMLEFT during elim
        case 0: QUAL_LEFT(); break;
        case 1: QUAL_RIGHT(); break;
        case 2: AWP(); break;
        case 3: ELIM_LEFT(); break;
        case 4: ELIM_RIGHT();break;
        case 5: SKILLS(); break;
        default: break;
    }
    // Move to x: 20 and y: 15, and face heading 90. Timeout set to 4000 ms
    // chassis.moveToPose(24,24,90,5000);
    // chassis.moveToPose(0,0,0,5000);

}


namespace autonSelecter {
static int lcd_buttons_rising() {
    int now = pros::lcd::read_buttons();
    int rising = (now) & (~prev_btns); 
    prev_btns = now; 
    return rising;
}

static void screenTaskFn() {
    while (true) {
        // pros::lcd::print(5, "color: %f", color.get_hue());
        // Status lines
        pros::lcd::print(0, "Auton: %s (%d/%d)", AUTON_NAMES[current_auton], current_auton + 1, AUTON_COUNT);
        if (!imu.is_calibrating()) pros::lcd::print(1, "Heading: %.5f deg", imu.get_heading());
        else pros::lcd::print(1, "Heading: (calibrating)");
        // pros::lcd::print(2, "Alliance: %s", alliance ? "BLUE" : "RED");
        pros::lcd::print(6, "[R] & [L] Auton Select");
        pros::lcd::print(7, "[C] IMU reset");
        pros::lcd::print(3, "X: %f", chassis.getPose().x); // x
        pros::lcd::print(4, "Y: %f", chassis.getPose().y); // y
        pros::lcd::print(5, "Theta: %f", chassis.getPose().theta); // heading
        // log position telemetry
        lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
        // delay to save resources
        pros::delay(50);
        }
        // pros::lcd::print(3, "Rotation Sensor: %i", horizontalEnc.get_position());

        // Only allow changes before autonomous starts
        if (!auton_started) {
            int rising = lcd_buttons_rising(); // read ONCE per loop

            // RIGHT&LEFT: next auton (wrap)
            if (rising & LCD_BTN_LEFT) { current_auton = (current_auton + 1) % AUTON_COUNT; }
            if (rising & LCD_BTN_RIGHT) { current_auton = (current_auton + 1) % AUTON_COUNT; }
            // RIGHT: IMU reset
            if (rising & LCD_BTN_CENTER) {
                pros::lcd::print(3, "IMU: Resetting...");
                imu.reset();
                while (imu.is_calibrating()) pros::delay(100);
                imu.tare_heading();
                pros::lcd::print(3, "IMU: Ready       ");
            }
        } else {
            // Keep state fresh even when locked
            (void)lcd_buttons_rising();
        }

        pros::delay(100);
    }
}

 	double turnCurve = 4.9;
	double forwardCurve = 3.8;
    bool loader_on = false;
    bool descore_on = false;
    bool middle_on = false;

void opcontrol() {
    
    // controller
    // loop to continuously update motors
    leftMotors.set_brake_mode(pros::MotorBrake::brake);
    rightMotors.set_brake_mode(pros::MotorBrake::brake);
    while (true) {        
        control::botDrive();
        control::intakeControl();
        control::setUpKeyBind();

        pros::delay(10);
    }
}

namespace control {
    void botDrive() {
        double a1_raw = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X); // turn
        double a2_raw = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);  // forward
        double a1 = a1_raw / 127.0 * 100.0;
        double a2 = a2_raw / 127.0 * 100.0;
        double curvea2 = (powf(M_E, -(forwardCurve / 10.0)) +
                  powf(M_E, (fabs(a2) - 100.0) / 10.0) *
                      (1 - powf(M_E, -(forwardCurve / 10.0)))) *
                 a2;
        double curvea1 = (powf(M_E, -(turnCurve / 10.0)) +
                  powf(M_E, (fabs(a1) - 100.0) / 10.0) *
                      (1 - powf(M_E, -(turnCurve / 10.0)))) *
                 a1;
        double driveL_pct = curvea1 + curvea2;
        double driveR_pct = curvea2 - curvea1;
        driveL_pct = std::clamp(driveL_pct, -100.0, 100.0);
        driveR_pct = std::clamp(driveR_pct, -100.0, 100.0);
        double driveL_cmd = driveL_pct * 1.27; 
        double driveR_cmd = driveR_pct * 1.27;
        leftMotors.move(driveL_cmd);
        rightMotors.move(driveR_cmd);
    }
    void intakeControl() {
        bool r1 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        bool r2 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);

        if (r1) {
            scoringIntake.move_voltage(-12000);
            storingIntake.move_voltage(-12000);
        } else if (r2) {
            storingIntake.move_voltage(12000); // 10800
            scoringIntake.move_voltage(12000); // 7000
        } else {
            scoringIntake.move_voltage(0);
            storingIntake.move_voltage(0);
        }
    }
    void setUpKeyBind() {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
        loader_on = !loader_on;
        loader.set_value(loader_on);
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            descore_on = !descore_on;
            descore.set_value(descore_on);
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
            middle_on = !middle_on;
            middle.set_value(middle_on);
        }
    }
}
