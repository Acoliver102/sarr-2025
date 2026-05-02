// Written by Andrew Oliver ('27)
#include <Servo.h>


// **************************************************************************
// CONSTANTS
// **************************************************************************

// constants - receiver channels
const int CH_1_PIN = 7;
const int CH_2_PIN = 8;
const int CH_3_PIN = 9;
const int CH_4_PIN = 10;
const int CH_5_PIN = 11;
const int CH_6_PIN = 12;

// constants - motor controller channels
const int L_SERVO_PIN = 2;
const int R_SERVO_PIN = 1;

// constants - motor inversions
const bool L_MOTOR_INVERTED = true; 
const bool R_MOTOR_INVERTED = false;

// constants - motor PWM bounds
// MOTOR_PWM_AMP may be increased to change
// maximum PWM output to the motors.
const int MOTOR_PWM_CENTER = 1500;
const int MOTOR_PWM_AMP = 500;

// constants - RC Controller in bounds
const int RC_IN_CENTER = 1500;
const int RC_IN_AMP = 500;

// constant - joystick deadzone
// inputs in this zone will be ignored
const double RC_DEADZONE_PCT = 0.06;

// constants - peripheral pins
const int L_PHOTO_PIN = A0;    // Left Photoresistor
const int R_PHOTO_PIN = A1;    // Right Photoresistor
const int M_SHARP_PIN = A7;  // Sharp Sensor
const int LED = 13;       // Onboard LED location

// constants - CdS Photosensor Tuning
const int L_PHOTO_DEFAULT = 295;
const int R_PHOTO_DEFAULT = 980;
const double R_SCALE = 1.0;
const double L_TO_R_SCALE = 1.0; // empirical - tune out differences in voltage dividers

// constants for bucket navigation
const int BUCKET_START_THRESH = -600; // intensity before starting homing
const int BUCKET_SHARP_MAX = 420;
const int PHOTO_VAL_DIFF_TARGET = 0; // target sensor delta
const int PHOTO_VAL_TARGET_THRESH = 95; // min difference to start driving forward 
const double PHOTO_STEER_kP = 0.2/150; // kP for steering controller

// **************************************************************************
// HELPER FUNCTIONS
// **************************************************************************

/* Function that takes a double in and double min, max bounds. 
 *
 * If min < in < max, returns double of value in.
 * If in < min,       returns double of value min.
 * If in > max,       returns double of value max. */
double clamp(double in, double min, double max) {
    if (in < min) {
        return min;
    }
    if (in > max) {
        return max;
    }
    return in;
}

/* Returns the double value of a reading from
 * analog pin sharp_pin, averaged over 25 frames. */
double getSharpVal(int sharp_pin) {
    int total = 0.0;
    for (int i = 0; i < 25; i++) {
        total = total + analogRead(sharp_pin);
    }
    // return 5-frame rolling average
    return total / 25.0;
}

/* Returns the double value of a reading from
 * the right analog light sensor, averaged over 25 frames
 * and scaled based on the provided constants */
double getRPhotoVal() {
    double rPhotoVal = 0.0;

    for (int i = 0; i < 25; i++) {
        rPhotoVal = rPhotoVal + (analogRead(R_PHOTO_PIN) - R_PHOTO_DEFAULT)*R_SCALE;
    }

    rPhotoVal = rPhotoVal/25.0;

    return rPhotoVal;
}

/* Returns the double value of a reading from
 * the right analog light sensor, averaged over 25 frames
 * and scaled based on the provided constants */
double getLPhotoVal() {
    double lPhotoVal = 0;

    for (int i = 0; i < 25; i++) {
        lPhotoVal = lPhotoVal + L_TO_R_SCALE*(analogRead(L_PHOTO_PIN) - L_PHOTO_DEFAULT);
    }

    lPhotoVal = lPhotoVal/25.0;

    return lPhotoVal;
}

/* Convenience function that returns the difference
 * between the left and right photosensors. */
double getPhotoValDifference() {
    return (getRPhotoVal() - getLPhotoVal());
}

/* Returns the double value of the horizontal axis of
 * the right stick from -1.0 to 1.0.
 *
 * Returns 0.0 if the value is within the deadzone 
 * established by RC_DEADZONE_PCT. */
double getRStickXPct() {
    double rawValue = double(int(pulseIn(CH_1_PIN, HIGH, 21000)) - RC_IN_CENTER) / RC_IN_AMP;

    if (abs(rawValue) < RC_DEADZONE_PCT) {
        return 0.0;
    }

    return rawValue;
}

/* Returns the double value of the vertical axis of
 * the right stick from -1.0 to 1.0.
 *
 * Returns 0.0 if the value is within the deadzone 
 * established by RC_DEADZONE_PCT. */
double getRStickYPct() {
    double rawValue = double(int(pulseIn(CH_2_PIN, HIGH, 21000)) - RC_IN_CENTER) / RC_IN_AMP;

    if (abs(rawValue) < RC_DEADZONE_PCT) {
        return 0.0;
    }

    return rawValue;
}

/* Returns the double value of the horizontal axis of
 * the left stick from -1.0 to 1.0.
 *
 * Returns 0.0 if the value is within the deadzone 
 * established by RC_DEADZONE_PCT. */
double getLStickXPct() {
    double rawValue = double(int(pulseIn(CH_4_PIN, HIGH, 21000)) - RC_IN_CENTER) / RC_IN_AMP;

    if (abs(rawValue) < RC_DEADZONE_PCT) {
        return 0.0;
    }

    return rawValue;
}


/* Returns the double value of the vertical axis of
 * the left stick from -1.0 to 1.0.
 *
 * Returns 0.0 if the value is within the deadzone 
 * established by RC_DEADZONE_PCT. */
double getLStickYPct() {
    double rawValue = double(int(pulseIn(CH_3_PIN, HIGH, 21000)) - RC_IN_CENTER) / RC_IN_AMP;

    if (abs(rawValue) < RC_DEADZONE_PCT) {
        return 0.0;
    }

    return rawValue;
}

/* returns the bool corresponding to whether or
 * not the left shoulder switch is pushed in */
bool getLShoulderSwitchIn() {
    return (pulseIn(CH_6_PIN, HIGH, 21000) > 1600);
}

/* returns the bool corresponding to whether or
 * not the right shoulder switch is pushed in */
bool getRShoulderSwitchIn() {
    return (pulseIn(CH_5_PIN, HIGH, 21000) > 1600);
}

/* helper function that prints all the read values
 * from the RC pins to Serial */
void printRC()
{
    Serial.print("Value Ch1 = ");
    Serial.println(pulseIn(CH_1_PIN, HIGH, 21000));
    Serial.print("Value Ch2 = ");
    Serial.println(pulseIn(CH_2_PIN, HIGH, 21000));
    Serial.print("Value Ch3 = ");
    Serial.println(pulseIn(CH_3_PIN, HIGH, 21000));
    Serial.print("Value Ch4 = ");
    Serial.println(pulseIn(CH_4_PIN, HIGH, 21000));
    Serial.print("Value Ch5 = ");
    Serial.println(pulseIn(CH_5_PIN, HIGH, 21000));
    Serial.print("Value Ch6 = ");
    Serial.println(pulseIn(CH_6_PIN, HIGH, 21000));
    delay(400);
}

// **************************************************************************
// CLASS DEFINITIONS
// **************************************************************************

/* Enum governing main robot behavior. 
 * - DISABLED:      Disable all motors.
 * - TELEOP:        Control motors with RC controller.
 * - AUTO:          Seek light and stop when close.
 * - AUTO_SIMPLE:   Demo auto that drives forwards for 3 seconds
 * - AUTO_FINISHED: Disable all motors. 
 */
enum RobotMode {
    DISABLED = 0,
    TELEOP = 1,
    AUTO = 2,
    AUTO_SIMPLE = 3,
    AUTO_FINISHED = 99
};

// start robot DISABLED
// these are GLOBAL enums
enum RobotMode g_robotMode = DISABLED;
enum RobotMode g_lastRobotMode = DISABLED;

/* Helper function that automatically updates g_robotMode 
 * based on the state of the shoulder switches on the RC
 * controller.
 *
 * If the LEFT shoulder switch is pushed out, then the robot
 * will always be disabled. The Arduino LED is turned off to
 * indicated this.
 *
 * If the LEFT shoulder switch is pushed in, then the behavior
 * depends on the state of the RIGHT shoulder switch:
 *   - If the RIGHT shoulder swtich is pushed out, the robot
 *     state is set to TELEOP.
 *   - If the RIGHT shoulder switch is pushed in AND the robot 
 *     is either in DISABLED or TELEOP, then the robot state is
 *     set to AUTO.
 *
 * This is done so that the robot will not restart the autonomous
 * routine when in state AUTO_FINISHED.
 *
 * For more complex autonomous routines involving multiple robot 
 * states, you may change AUTO to the first autonomous state that
 * the robot will be in.
 */
void updateRobotMode() {
    // use paddles to check robot state
    if (!getLShoulderSwitchIn()) {
        g_robotMode = DISABLED;
        digitalWrite(LED, LOW);
    } else if (getRShoulderSwitchIn()) {
        // if robot state is not an auto state, go to first auto state
        if ((g_robotMode == DISABLED) || (g_robotMode == TELEOP)) {
            g_robotMode = AUTO;
        }
        digitalWrite(LED, HIGH);
    } else {
        g_robotMode = TELEOP;
        digitalWrite(LED, HIGH);
    }
}

/* Helper class representing a drive base with a left and a right
 * motor, each of which can optionally be inverted. The class
 * has several public methods to drive the motors as a group using 
 * a double input between -1.0 and 1.0 for each. */
class DifferentialDrive {
    private:
        // Servo objects corresponding to drive motors
        Servo _l_servo, _r_servo;
        // Addresses of servo pins
        int _l_servo_pin, _r_servo_pin;
        // Constants to apply to L/R mtor outputs
        int _kL_inv, _kR_inv;

    public:
        DifferentialDrive(int l_servo_pin, int r_servo_pin,
                          bool l_motor_inv, bool r_motor_inv);
        void init();
        void driveTank(double l_pct, double r_pct);
        void driveArcade(double fwd_pct, double rot_pct);
};

/* Constructor for the DifferentialDrive class. Takes the left and
 * right servo pin addresses, as well as boolean flags for whether
 * the left and right motors should have their outputs inverted. */
DifferentialDrive::DifferentialDrive(int l_servo_pin, int r_servo_pin,
                                     bool l_motor_inv, bool r_motor_inv) {
    
    _l_servo_pin = l_servo_pin;
    _r_servo_pin = r_servo_pin;

    // convert boolean flags to constant of +/- 1 
    _kL_inv = 1 - 2 * l_motor_inv;
    _kR_inv = 1 - 2 * r_motor_inv;

}

/* Helper function to attach servo pins */
void DifferentialDrive::init() {
    _l_servo.attach(_l_servo_pin);
    _r_servo.attach(_r_servo_pin);
}

/* Function that drives the left, right motors of
 * the DifferentialDrive object at percentage output 
 * equal to doubles l_pct, r_pct respectively.
 *
 * If the motor invert settings are correct, calling
 * driveTank(1.0, 1.0) would result in the robot
 * going straight forward at full speed. */
void DifferentialDrive::driveTank(double l_pct, double r_pct) {
    /// clamp input
    l_pct = clamp(l_pct, -1, 1);
    r_pct = clamp(r_pct, -1, 1);

    // write output
    _l_servo.writeMicroseconds(MOTOR_PWM_CENTER 
            + int(MOTOR_PWM_AMP * l_pct * _kL_inv));

    _r_servo.writeMicroseconds(MOTOR_PWM_CENTER 
            + int(MOTOR_PWM_AMP * r_pct * _kR_inv));
}

/* Function that drives the left, right motors of
 * the DifferentialDrive object at percentage output 
 * with average equal to fwd_pct and differences equal
 * to twice rot_pct.
 *
 * fwd_pct and rot_pct are both clamped to have a 
 * magnitude less than or equal to 1.0.
 *
 * If the motor invert settings are correct, calling
 * driveArcade(1.0, 0.0) would result in the robot
 * going straight forward at full speed.
 *
 * The function uses a counter-clockwise positive
 * standard, so calling driveArcade(0, 1.0) would
 * cause the robot to turn counter-clockwise at full 
 * speed. */
void DifferentialDrive::driveArcade(double fwd_pct, double rot_pct) {
    // clamp input
    fwd_pct = clamp(fwd_pct, -1 , 1);
    rot_pct = clamp(rot_pct, -1 , 1);

    // CCW positive standard
    double l_pct = fwd_pct - rot_pct;
    double r_pct = fwd_pct + rot_pct;

    // scale to PWM maxes
    double scale = 1/max(abs(l_pct), max(abs(r_pct), 1.0));

    // write output
    _l_servo.writeMicroseconds(MOTOR_PWM_CENTER 
            + int(MOTOR_PWM_AMP * l_pct * _kL_inv * scale));

    _r_servo.writeMicroseconds(MOTOR_PWM_CENTER 
            + int(MOTOR_PWM_AMP * r_pct * _kR_inv * scale));
}

// DifferentialDrive subsystem instance from constants
DifferentialDrive drive (L_SERVO_PIN, R_SERVO_PIN, L_MOTOR_INVERTED, R_MOTOR_INVERTED);

/* The Timer class is a helper class designed 
 * to streamline calls checking if a certain time
 * has elapsed. */
class Timer {
    private:
        // Start time of the Timer
        long _startTime;
    public:
        Timer();
        void reset();
        double secondsElapsed();
        boolean hasElapsed(double seconds);
};

/* Create a new Timer object with _startTime 
 * equal to the current time. */
Timer::Timer() {
    _startTime = millis();
}

/* Reset the _startTime of the Timer object */
void Timer::reset() {
    _startTime = millis();
}

/* Return the difference between the current
 * time and the _startTime of the Timer, in 
 * seconds as a double */
double Timer::secondsElapsed() {
    return double(millis() - _startTime)/1000.0;
}

/* Returns whether a certain number of seconds has 
 * elapsed since _startTime as a bool. */
boolean Timer::hasElapsed(double seconds) {
    return (double(millis() - _startTime)/1000.0) > seconds;
}


// **************************************************************************
// ROBOT CODE
// **************************************************************************
void setup() {
    // Set the pins that the transmitter will be connected to all to input
    pinMode(CH_1_PIN, INPUT);
    pinMode(CH_2_PIN, INPUT);
    pinMode(CH_3_PIN, INPUT);
    pinMode(CH_4_PIN, INPUT);
    pinMode(CH_5_PIN, INPUT);
    pinMode(CH_6_PIN, INPUT);
    // diagnostic LED
    pinMode(LED, OUTPUT);

    // init drive subsystem
    drive.init();

    // set sharp pins to input
    pinMode(M_SHARP_PIN, INPUT);

    //Flash the LED on and Off 10x before entering main loop
    for (int i = 0; i < 10; i++) {
        digitalWrite(LED, HIGH);
        delay(200);
        digitalWrite(LED, LOW);
        delay(200);
    }

    //Flash the LED on and Off 10x End
    Serial.begin(9600);
}

// Timers need to be global to be checked loop-to-loop
Timer g_autoTimer;

void loop() {
    updateRobotMode();
    switch (g_robotMode) {

        case DISABLED: 
            // turn off chassis
            drive.driveTank(0, 0);

            // track last robot mode for logic
            g_lastRobotMode = DISABLED;
            break;

        case TELEOP: 
            // teleop main loop
            teleop();

            // track last robot mode for logic
            g_lastRobotMode = TELEOP;
            break;

        case AUTO: 
            // COMPLEX SAMPLE: Navigating to a light (One function)
            navLight();

            // track last robot mode for logic
            g_lastRobotMode = AUTO;
            break;

        case AUTO_SIMPLE:
            // SIMPLE SAMPLE: Drive forward with a timeout
            // on init, reset timer
            if (g_lastRobotMode != AUTO_SIMPLE)
                g_autoTimer.reset();

            // drive forwards at 30% power
            drive.driveArcade(0.3, 0.0);

            // change state if timer exceed 3.0 seconds.
            if (g_autoTimer.hasElapsed(3.0))
                g_robotMode = AUTO_FINISHED;

            g_lastRobotMode = AUTO_SIMPLE;
            break;

        case AUTO_FINISHED:

            // turn off chassis and arm
            drive.driveTank(0, 0);

            // track last robot mode for logic
            g_lastRobotMode = AUTO_FINISHED;
            break;
    }


}

/* Handler function for TELEOP state.
 * Drive motors based on the left, right 
 * sticks on the RC controller. */
void teleop() {
    drive.driveArcade(getRStickYPct(), -getRStickXPct());
}

/* Helper function for tasks involving light-based
 * navigation.
 *
 * Uses parameter start_thresh to tune when to stop
 * turning around looking for light and when to start
 * moving towards the light.
 *
 * Drives towards the light at 40% speed 
 * with a proportional steering controller
 * to maintain heading. */
void goToLight(int start_thresh) {

    double turnMax = 0.325;

    if (getRPhotoVal() > start_thresh) {
        // slow turn to find target
        drive.driveArcade(0, -turnMax*1.2);
    } else {
        // drive towards target, proportional turn
        int error = getPhotoValDifference() - PHOTO_VAL_DIFF_TARGET;
        if (abs(error) > PHOTO_VAL_TARGET_THRESH) {
            drive.driveArcade(0, clamp(PHOTO_STEER_kP * error, -turnMax, turnMax));
        } else {
            drive.driveArcade(0.4, clamp(PHOTO_STEER_kP * error, -turnMax, turnMax));
        }
    }
}

/* Example handler function for navigating to a light.
 *
 * Calls goToLight() every loop, stopping when the
 * robot's Sharp sensor detects an obstacle according to 
 * the values found in the constants section.
 *
 * Automatically changes g_robotMode to AUTO_FINISHED
 * when an obstacle is detected. */
void navLight() {
    // main command: go to light
    goToLight(BUCKET_START_THRESH);

    // stop when near walls and go to next state
    if (getSharpVal(M_SHARP_PIN) > BUCKET_SHARP_MAX) {
        Serial.println("Autonomous completed!");
        drive.driveTank(0, 0);
        g_robotMode = AUTO_FINISHED;
    }
}

