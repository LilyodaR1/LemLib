#include "main.h"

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

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	pros::lcd::initialize();
	pros::lcd::set_text(1, "Hello PROS User!");

	pros::lcd::register_btn1_cb(on_center_button);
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
void autonomous() {}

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
void opcontrol() {



pros::Controller Controller1(pros::E_CONTROLLER_MASTER);


// LIFT VARIABLES

double liftSpeed = 0;
const double liftRampStep = 6;

// Lift movement triggered by B or distance sensor
bool bLiftMoveActive = false;
double bLiftTarget = 0;
int bLiftMoveTime = 0;

const int bLiftMoveDurationMs = 500;
const double bLiftMoveSpeed = 35;

// CLAW SENSOR VARIABLES

bool clawSensorEnabled = true;
bool clawCloseDelayActive = false;
int clawCloseTime = 0;

const int clawCloseDelayMs = 1000;


// INITIALIZE

void initialize() {
    pros::lcd::initialize();

    Lift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
}


// DRIVER CONTROL

void DriverCont() {

    FrontRot.reset_position();
    SideRot.reset_position();

    int FB = 0;
    int turn = 0;

    // Piston state: starts open
    bool pistonOpen = true;
    bool bWasPressed = false;

    while (true) {

        // TOGGLE CLAW WITH B

        bool bIsPressed =
            Controller1.get_digital(pros::E_CONTROLLER_DIGITAL_B);

        bool bPressedThisLoop = bIsPressed && !bWasPressed;

        if (bPressedThisLoop) {

            pistonOpen = !pistonOpen;
            Claw.set_value(pistonOpen);

            if (pistonOpen) {

                // Disable distance sensor while claw is open
                clawSensorEnabled = false;
                clawCloseDelayActive = false;

                bLiftTarget = bLiftMoveSpeed;
                bLiftMoveTime = bLiftMoveDurationMs;
                bLiftMoveActive = true;

            } else {

                // Keep sensor disabled for one second
                clawSensorEnabled = false;
                clawCloseDelayActive = true;
                clawCloseTime = clawCloseDelayMs;

                bLiftMoveActive = false;
                bLiftTarget = 0;
            }
        }

        bWasPressed = bIsPressed;


        // RE-ENABLE DISTANCE SENSOR

        if (clawCloseDelayActive) {

            clawCloseTime -= 30;

            if (clawCloseTime <= 0 && !pistonOpen) {

                clawSensorEnabled = true;
                clawCloseDelayActive = false;
            }
        }


        // DISTANCE SENSOR CLAW CONTROL

        if (clawSensorEnabled && !bPressedThisLoop) {

            double distanceMm = ClawD.get();

            if (distanceMm >= 1 &&
                distanceMm <= 25 &&
                !pistonOpen) {

                pistonOpen = true;
                Claw.set_value(true);

                // Disable sensor while claw is open
                clawSensorEnabled = false;
                clawCloseDelayActive = false;

                bLiftTarget = bLiftMoveSpeed;
                bLiftMoveTime = bLiftMoveDurationMs;
                bLiftMoveActive = true;
            }
        }


        // DRIVETRAIN

        // Convert PROS controller values (-127 to 127)
        // into the original VEX percent scale (-100 to 100)

        FB = Controller1.get_analog(
            pros::E_CONTROLLER_ANALOG_LEFT_Y
        ) * 127 / 127;

        turn = Controller1.get_analog(
            pros::E_CONTROLLER_ANALOG_RIGHT_X
        ) * 127 / 127;

        // Original VEX voltage behavior converted to millivolts
        LeftDrive.move_voltage((FB - turn) * 120);
        RightDrive.move_voltage((FB + turn) * 120);


        // LIFT CONTROLS

        double liftTarget = 0;

        if (bLiftMoveActive) {

            liftTarget = bLiftTarget;
            bLiftMoveTime -= 30;

            if (bLiftMoveTime <= 0) {
                bLiftMoveActive = false;
            }
        }

        if (Controller1.get_digital(
            pros::E_CONTROLLER_DIGITAL_L1)) {

            liftTarget = 75;
            bLiftMoveActive = false;

        } else if (Controller1.get_digital(
            pros::E_CONTROLLER_DIGITAL_L2)) {

            liftTarget = -60;
            bLiftMoveActive = false;
        }


        // LIFT RAMPING

        if (liftSpeed < liftTarget) {

            liftSpeed += liftRampStep;

            if (liftSpeed > liftTarget) {
                liftSpeed = liftTarget;
            }

        } else if (liftSpeed > liftTarget) {

            liftSpeed -= liftRampStep;

            if (liftSpeed < liftTarget) {
                liftSpeed = liftTarget;
            }
        }


        // LIFT MOTOR MOVEMENT

        if (liftSpeed != 0) {

            Lift.move(
                static_cast<int>(liftSpeed * 127 / 100)
            );

        } else {

            Lift.brake();
        }


        // SENSOR DISPLAY

        pros::lcd::print(0, "Forward");
        pros::lcd::print(1, "%.2f", FrontRot.get_position() / 100.0);

        pros::lcd::print(2, "Sideways");
        pros::lcd::print(3, "%.2f", SideRot.get_position() / 100.0);

        pros::lcd::print(4, "%.2f", Inert.get_rotation());


        pros::delay(30);
    }
}


// PROS DRIVER CONTROL ENTRY

void opcontrol() {
    DriverCont();
}


	while (true) {
		pros::lcd::print(0, "%d %d %d", (pros::lcd::read_buttons() & LCD_BTN_LEFT) >> 2,
		                 (pros::lcd::read_buttons() & LCD_BTN_CENTER) >> 1,
		                 (pros::lcd::read_buttons() & LCD_BTN_RIGHT) >> 0);  // Prints status of the emulated screen LCDs

		// Arcade control scheme
		int dir = master.get_analog(ANALOG_LEFT_Y);    // Gets amount forward/backward from left joystick
		int turn = master.get_analog(ANALOG_RIGHT_X);  // Gets the turn left/right from right joystick
		left_mg.move(dir - turn);                      // Sets left motor voltage
		right_mg.move(dir + turn);                     // Sets right motor voltage
		pros::delay(20);                               // Run for 20 ms then update
	}
}






