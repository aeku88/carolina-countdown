#include "main.h"
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp"
#include "pros/misc.h"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include <cmath>

pros::MotorGroup left_motors({-17, 18, -19}, pros::v5::MotorGears::blue);
pros::MotorGroup right_motors({14, -13, 12}, pros::v5::MotorGears::blue);

pros::MotorGroup intake({-11, 20}, pros::v5::MotorGears::blue);

lemlib::Drivetrain drivetrain(&left_motors, &right_motors, 10.5, lemlib::Omniwheel::NEW_325, 450, 1.5);
pros::Imu imu(15);

double targetVelocity = 600;

pros::Rotation vertical_sensor(-10), horizontal_sensor(-16);
lemlib::TrackingWheel vertical_tracker(&vertical_sensor, lemlib::Omniwheel::NEW_2, 0.0),
                      horizontal_tracker(&horizontal_sensor, lemlib::Omniwheel::NEW_2, 0.0);
lemlib::OdomSensors sensors(&vertical_tracker, nullptr, &horizontal_tracker, nullptr, &imu);

pros::ADIDigitalOut matchload('E'), pto('B'), lift('A'), wing_main('C'), wing_sdry('D');
bool matchload_state = false, dp_state = false, lift_state = false, wing_main_state = false, wing_sdry_state = false;

lemlib::ControllerSettings lateral_controller(30, // proportional gain (kP)
                                              0, // integral gain (kI)
                                            330, // derivative gain (kD)
                                               3, // anti windup
                                              .5, // small error range, in inches
                                              200, // small error range timeout, in milliseconds
                                              1, // large error range, in inches
                                              700, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(5.5, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              66, // derivative gain (kD)
                                            3, // anti windup
                                              .5, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              0
);
// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttle_curve(0, // joystick deadband out of 127
                                     2, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steer_curve(0, // joystick deadband out of 127
                                  0, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);
// create the chassis
lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors, // odometry sensors
						&throttle_curve,
						&steer_curve
);

/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}


// initialize function. Runs on program startup
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
    
    lift.set_value(true);
    // print position to brain screen
    pros::Task screen_task([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", imu.get_heading() /*chassis.getPose().theta*/); // heading
            // delay to save resources
            pros::delay(30);
        }
    });
}



/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */

void right_side()
{
    
    wing_main.set_value(true);
    wing_sdry.set_value(true);
    chassis.setPose(87.01987308618111, 23.75, 90);
    chassis.moveToPoint(120, 23.75, 2000);
    chassis.turnToHeading(180, 2000, {}, false);
    matchload.set_value(true);
    pros::delay(175);
    chassis.moveToPoint(120, 14.2, 1000, {.maxSpeed=110}, true);
    intake.move_velocity(600);
    pros::delay(500);
    chassis.moveToPoint(119.8, 49, 1300, {.forwards=false, .maxSpeed=100}, true);
    intake.move_velocity(0);
    chassis.waitUntilDone();
    matchload.set_value(false);
    intake.move_velocity(600);
    pto.set_value(true);
    pros::delay(1200);
    pto.set_value(false);
    chassis.moveToPoint(120, 42, 5000, {.maxSpeed=90});
    chassis.moveToPoint(112, 42, 3000, {.maxSpeed=90});
    /*chassis.turnToHeading(180, 1000);
    chassis.moveToPoint(112, 80, 3000, {.forwards=false, .maxSpeed=100});
    wing_main.set_value(true);
    wing_sdry.set_value(true);
    wing_main_state = true;
    wing_sdry_state = true;*/
}

void left_side()
{
    
    wing_main.set_value(true);
    wing_sdry.set_value(true);
    chassis.setPose(53.9801269138, 22.5, -90);
    chassis.moveToPoint(23.75, 23.75, 1000);
    
    chassis.turnToHeading(180, 1000);
    matchload.set_value(true);
    
    intake.move_velocity(600);
    chassis.moveToPoint(23.75, 5.9, 700, {.maxSpeed=100}, false);
    
    pros::delay(550);
    intake.move_velocity(0);
    matchload.set_value(false);
    chassis.moveToPoint(22.5, 49, 1400, {.forwards=false, .maxSpeed=100}, false);

    pros::delay(100);
    intake.move_velocity(600);
    pto.set_value(true);
    pros::delay(2000);
    pto.set_value(false);
    chassis.moveToPoint(22.8, 30, 2000, {.maxSpeed=110});
    chassis.moveToPoint(48, 52, 3000, {.maxSpeed=80});
    chassis.turnToHeading(-135, 2000);
    lift.set_value(false);
    chassis.moveToPoint(56.2, 67, 3000, {.forwards=false}, false);
    pto.set_value(true);
    pros::delay(1000);
    pto.set_value(false);
}

void sawp()
{
    chassis.setPose(87.01987308618111, 23.75, 90);
    chassis.moveToPoint(117.5, 23.75, 2000);
    chassis.turnToHeading(180, 1000);
    matchload.set_value(true);
    chassis.moveToPoint(117.5, 6, 600, {}, false);
    
    intake.move_velocity(600);
    pros::delay(400);
    chassis.moveToPoint(120, 45, 1300, {.forwards=false}, false);
    pto.set_value(true);
    pros::delay(900);
    pto.set_value(false);
    chassis.moveToPoint(118, 32, 5000);
    matchload.set_value(false);
    chassis.moveToPose(88, 60, -45, 5000);
    chassis.waitUntilDone();
    intake.move_velocity(-300);
    pros::delay(700);
    intake.move_velocity(600);
    chassis.moveToPoint(96, 55, 5000, {.forwards=false});
    chassis.turnToHeading(-90, 500);
    chassis.moveToPoint(45, 55, 5000);
    chassis.moveToPoint(25.5, 22, 5000);
    chassis.turnToHeading(180, 600);
    matchload.set_value(true);
    chassis.moveToPoint(25.5, 5.5, 900, {}, false);
    chassis.moveToPoint(25.5, 46, 5000, {.forwards=false});
    chassis.waitUntilDone();
    pto.set_value(true);
    //matchload.set_value(true);
}

void autonomous() 
{
    //pros::Task dejamTask(dejam);
    left_side();
    //right_side();
    //skills();
    //chassis.moveToPoint(0, 2, 1000);
    //chassis.turnToHeading(90, 1000000);    
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */

pros::Controller controller(pros::E_CONTROLLER_MASTER);

pros::MotorGroup m = {};

void opcontrol() {
    //left_side();
    // loop forever
    while (true) {
        // get left y and right x positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

        // move the robot
        chassis.arcade(leftY, rightX, false, 0.75);
	
		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1))
			intake.move_velocity(600);
		else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2))
		 	intake.move_velocity(-600);
		else
		 	intake.move_velocity(0);
        
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y))
        { 
            matchload.set_value(!matchload_state);
            matchload_state = !matchload_state;
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A))
        {
            wing_sdry.set_value(!wing_sdry_state);
            wing_sdry_state = !wing_sdry_state;
        }
        
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN))
        {
            lift.set_value(!lift_state);
            wing_main.set_value(!lift_state);
            lift_state = !lift_state;
        }
 
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1))
            intake.move_velocity(600);

        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2))
            intake.move_velocity(-600);

        else
            intake.move_velocity(0);

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1))
        {
            pto.set_value(true);
        }

        else if (controller.get_digital_new_release(pros::E_CONTROLLER_DIGITAL_L1)) 
        {
            pto.set_value(false);
        }
        pros::delay(10);
    };
}