#include "main.h"
#include "devices.h" 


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
	pros::lcd::set_text(1, "VEX Override");
	pros::lcd::register_btn1_cb(on_center_button);
    claw_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	left_bar_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    right_bar_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD); // initialize the bar motors to hold their positions when stopped
	chassis.calibrate();  // calibrate the chassis sensors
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
// Autonomous settings
// All the numbers below are TEMPORARY. Tune them on the real field.
// ---------------------------------------------------------------
// Auton is 15 seconds long. Do not start a new pin cycle after this.
const int AUTON_TIME_LIMIT = 13000;

// How many pins we try to score before auton ends
const int PINS_TO_TRY = 3;

// One pick-and-score cycle
const double DRIVE_TO_PIN = 6;     // drive this far to reach the pin
const double TURN_TO_GOAL = 58;    // turn this far toward the goal
const double DRIVE_TO_GOAL = 20;   // drive this far to the goal
const double BACK_AWAY = 10;       // back off after dropping the pin
const double TOGGLE_NUDGE = 6;     // push the toggle this far

// Claw positions and speed used by autonomous.
const double CLAW_OPEN = 20;
const double CLAW_CLOSED = 185;
const int CLAW_SPEED = 100;

// Drive relative to the robot's current position and heading.
void driveStraight(double distance) {
    lemlib::Pose pose = chassis.getPose();
    double angleRadians = pose.theta * M_PI / 180.0;
    double targetX = pose.x + distance * cos(angleRadians);
    double targetY = pose.y + distance * sin(angleRadians);

    chassis.moveToPoint(targetX, targetY, 2500);
}

// Turn relative to the robot's current heading.
void turnDegrees(double degrees) {
    lemlib::Pose pose = chassis.getPose();
    chassis.turnToHeading(pose.theta + degrees, 2500);
}
// Run the lift up (direction = 1) or down (direction = -1) and wait for it
void moveLift(int direction) {
    left_bar_motor.move_relative(400 * direction, 100);
    right_bar_motor.move_relative(400 * direction, 100);
    pros::delay(700);
}

// One full cycle: grab a pin, score it, and come back to the pin line.
// Starts and ends at the same spot, so it can run again in the loop below.
void scoreOnePin() {
    // Go up to the pin and close the claw on it
    driveStraight(DRIVE_TO_PIN);
    claw_motor.move_absolute(CLAW_CLOSED, CLAW_SPEED);
    pros::delay(400);

    // Face the goal, drive there, lift up, drop the pin
    turnDegrees(TURN_TO_GOAL);
    driveStraight(DRIVE_TO_GOAL);
    moveLift(1);
    claw_motor.move_absolute(CLAW_OPEN, CLAW_SPEED);
    pros::delay(300);

    // Back away, lower the lift, turn back to the pins
    driveStraight(-BACK_AWAY);
    moveLift(-1);
    turnDegrees(-TURN_TO_GOAL);
    driveStraight(-(DRIVE_TO_GOAL - BACK_AWAY));
}

// ---------------------------------------------------------------
// autonomous(): the program that runs by itself
// ---------------------------------------------------------------
void autonomous() {
    bool isRed = true;              // true = red side, false = blue side

    // Show the colour on the brain screen
    if (isRed) {
        pros::lcd::set_text(3, "Auton: RED");
    } else {
        pros::lcd::set_text(3, "Auton: BLUE");
    }

    chassis.setPose(0, 0, 0);       // start at x=0, y=0, facing forward

    unsigned int startTime = pros::millis();   // when auton started
    int scored = 0;                            // pins scored so far

    // Keep scoring pins until we are out of time or out of tries
    for (int i = 0; i < PINS_TO_TRY; i++) {
        // Do not start a cycle we cannot finish
        if (pros::millis() - startTime > 13000) {
            break;
        }

        scoreOnePin();
        scored = scored + 1;
        // pros::lcd::print(4, "Pins: %d", scored);
    }

    // Push the toggle with the back of the robot, then pull away
    driveStraight(-TOGGLE_NUDGE);
    driveStraight(TOGGLE_NUDGE + 4);

    // Stop anything that is still moving before driver control starts
    chassis.cancelAllMotions();
}




void liftControl(pros::Controller& master) {

    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
		left_bar_motor.move(65);
		right_bar_motor.move(65);
        // Raise DR4B
    }
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
		left_bar_motor.move(-45);
        right_bar_motor.move(-45);
        // Lower DR4B
    }  
    else {
		left_bar_motor.move(0);
		right_bar_motor.move(0);
        // Stop DR4B
    }


}


void displayBarPositions() {
    double left_position = left_bar_motor.get_position();
    double right_position = right_bar_motor.get_position();

    // pros::lcd::print(3, "Left: %.1f deg", left_position);
    // pros::lcd::print(4, "Right: %.1f deg", right_position);
}


void clawControl(pros::Controller& master) {

    // static bool clawClosed = false;

    // if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {

    //     clawClosed = !clawClosed;

    //     if (clawClosed) {
    //          claw_motor.move_absolute(100, 100);
    //     }
    //     else {
    //          claw_motor.move_absolute(100, 100);
    //     }
    // }


    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
		claw_motor.move(35);
        claw_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    }
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
		claw_motor.move(-60);
        claw_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    }  
    else {
		claw_motor.move_velocity(0);
        claw_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    }

}




void displayClawPosition() {
    double claw_position = claw_motor.get_position();

    pros::lcd::print(5, "Claw: %.1f degrees", claw_position);
}

void drivespeedcont(pros::Controller& master) {
    int slow = 2 ; //even = fast, odd = slow
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
		slow ++;
    } 

    if (slow % 2 == 0) {
        //fast
        int dir = master.get_analog(ANALOG_LEFT_Y);
        int turn = master.get_analog(ANALOG_RIGHT_X);
        int left_power = - dir - turn;
        int right_power = - dir + turn;
        left_motor_group.move(left_power);
        right_motor_group.move(right_power);
    } else {
        //slow
        int dir = master.get_analog(ANALOG_LEFT_Y);
        int turn = master.get_analog(ANALOG_RIGHT_X);
        int left_power = - dir - turn;
        int right_power = - dir + turn;
        left_motor_group.move(left_power/2);
        right_motor_group.move(right_power/2);
    }
    
}

void opcontrol() {
    // Connect to the main controller
	pros::Controller master(pros::E_CONTROLLER_MASTER);

    while (true) {
		clawControl(master);//controls the claw motor button on controller
		liftControl(master);//controls the lift motors button on controller
        


        // Calculate power for each side
        // chassis.arcade(dir, turn, false);

        ///////////////////////////////////
        // OLD STUFF IF TI WORKS
        int dir = master.get_analog(ANALOG_LEFT_Y);
        int turn = master.get_analog(ANALOG_RIGHT_X)*0.5;
        int left_power = - dir - turn;
        int right_power = - dir + turn;
        left_motor_group.move(left_power);
        right_motor_group.move(right_power);

        ////////////////////////////////////

        // int left_power = 50;
        // int right_power = 50;

        // Send commands to drivetrain      
        

        // Send commands to drivetrain      
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)){
            pros::lcd::print(1, "test");
        }

		displayClawPosition();
		displayBarPositions();	
        // Controller input diagnostic
        // pros::lcd::print(7, "Left Y: %d",
        // master.get_analog(ANALOG_LEFT_Y));

        // pros::lcd::print(6, "Right X: %d",
        // master.get_analog(ANALOG_RIGHT_X));

        // pros::lcd::print(8, "R1: %d R2: %d",
        // master.get_digital(pros::E_CONTROLLER_DIGITAL_R1),
        // master.get_digital(pros::E_CONTROLLER_DIGITAL_R2));
        // Run the loop every 20 milliseconds
        pros::delay(20);
    }
}
