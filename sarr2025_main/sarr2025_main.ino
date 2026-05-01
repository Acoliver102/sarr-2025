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

// simple clamping function
double clamp(double in, double min, double max) {
    if (in < min) {
        return min;
    }
    if (in > max) {
        return max;
    }
    return in;
}

// rolling avg sharp sensor readout - from Brian
double getSharpVal(int sharp_pin) {
    int total = 0.0;
    for (int i = 0; i < 25; i++) {
        total = total + analogRead(sharp_pin);
    }
    // return 5-frame rolling average
    return total / 25.0;
}

double getRPhotoVal() {

    double rPhotoVal = 0.0;

    for (int i = 0; i < 25; i++) {
        rPhotoVal = rPhotoVal + (analogRead(R_PHOTO_PIN) - R_PHOTO_DEFAULT)*R_SCALE;
    }

    rPhotoVal = rPhotoVal/25.0;

    return rPhotoVal;
}

double getLPhotoVal() {
    double lPhotoVal = 0;

    for (int i = 0; i < 25; i++) {
        lPhotoVal = lPhotoVal + L_TO_R_SCALE*(analogRead(L_PHOTO_PIN) - L_PHOTO_DEFAULT);
    }

    lPhotoVal = lPhotoVal/25.0;

    return lPhotoVal;
}

double getPhotoValDifference() {
    return (getRPhotoVal() - getLPhotoVal());
}

// wrappers for RC Controller input - including a deadzone
double getRStickXPct() {
    double rawValue = double(int(pulseIn(CH_1_PIN, HIGH, 21000)) - RC_IN_CENTER) / RC_IN_AMP;

    if (abs(rawValue) < RC_DEADZONE_PCT) {
        return 0.0;
    }

    return rawValue;
}

double getRStickYPct() {
    double rawValue = double(int(pulseIn(CH_2_PIN, HIGH, 21000)) - RC_IN_CENTER) / RC_IN_AMP;

    if (abs(rawValue) < RC_DEADZONE_PCT) {
        return 0.0;
    }

    return rawValue;
}

double getLStickXPct() {
    double rawValue = double(int(pulseIn(CH_4_PIN, HIGH, 21000)) - RC_IN_CENTER) / RC_IN_AMP;

    if (abs(rawValue) < RC_DEADZONE_PCT) {
        return 0.0;
    }

    return rawValue;
}


double getLStickYPct() {
    double rawValue = double(int(pulseIn(CH_3_PIN, HIGH, 21000)) - RC_IN_CENTER) / RC_IN_AMP;

    if (abs(rawValue) < RC_DEADZONE_PCT) {
        return 0.0;
    }

    return rawValue;
}

// return whether or not the shoulder switches are pushed out
bool getLShoulderSwitchIn() {
    return (pulseIn(CH_6_PIN, HIGH, 21000) > 1600);
}

bool getRShoulderSwitchIn() {
    return (pulseIn(CH_5_PIN, HIGH, 21000) > 1600);
}

// controller debug helper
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

// enum governing main robot behavior
enum RobotMode {
    DISABLED = 0,
    TELEOP = 1,
    AUTO = 2,
    AUTO_FINISHED = 99
};

enum RobotMode g_robotMode = DISABLED;
enum RobotMode g_lastRobotMode = DISABLED;

// helper to keep robotMode up to date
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

// class owning the two drivebase motor controllers
// handles math to convert from controller input -> motor output
class DifferentialDrive {
    private:
        Servo _l_servo, _r_servo;
        int _l_servo_pin, _r_servo_pin;
        int _kL_inv;
        int _kR_inv;
        
    public:
        DifferentialDrive(int l_servo_pin, int r_servo_pin);
        void init();
        void driveTank(double l_pct, double r_pct);
        void driveArcade(double fwd_pct, double rot_pct);
};

// on initialize: init PWM pins and determine which motors are inverted
DifferentialDrive::DifferentialDrive(int l_servo_pin, int r_servo_pin) {
    _l_servo_pin = l_servo_pin;
    _r_servo_pin = r_servo_pin;

    _kL_inv = 1 - 2 * L_MOTOR_INVERTED;
    _kR_inv = 1 - 2 * R_MOTOR_INVERTED;

}

// attach pins to servos
void DifferentialDrive::init() {
    _l_servo.attach(_l_servo_pin);
    _r_servo.attach(_r_servo_pin);
}

// pass L, R setpoints as percentage of max
void DifferentialDrive::driveTank(double l_pct, double r_pct) {
    l_pct = clamp(l_pct, -1, 1);
    r_pct = clamp(r_pct, -1, 1);

    _l_servo.writeMicroseconds(MOTOR_PWM_CENTER + int(MOTOR_PWM_AMP * l_pct * _kL_inv));
    _r_servo.writeMicroseconds(MOTOR_PWM_CENTER + int(MOTOR_PWM_AMP * r_pct * _kR_inv));
}

// pass FWD, ROT setpoints as a percentage. ROT uses CCW positive.
void DifferentialDrive::driveArcade(double fwd_pct, double rot_pct) {
    fwd_pct = clamp(fwd_pct, -1 , 1);
    rot_pct = clamp(rot_pct, -1 , 1);

    // CCW positive standard
    double l_pct = fwd_pct - rot_pct;
    double r_pct = fwd_pct + rot_pct;

    // scale to PWM maxes
    double scale = 1/max(abs(l_pct), max(abs(r_pct), 1.0));

    _l_servo.writeMicroseconds(MOTOR_PWM_CENTER + int(MOTOR_PWM_AMP * l_pct * _kL_inv * scale));
    _r_servo.writeMicroseconds(MOTOR_PWM_CENTER + int(MOTOR_PWM_AMP * r_pct * _kR_inv * scale));
}

// DifferentialDrive subsystem
DifferentialDrive drive (L_SERVO_PIN, R_SERVO_PIN);

// Timer helper class for auto modes
// consolidate a bunch of global variables into one 
class Timer {
    private:
        long _startTime;
    public:
        Timer();
        void reset();
        double secondsElapsed();
        boolean hasElapsed(double seconds);
};

// set start time on initialization
Timer::Timer() {
    _startTime = millis();
}

// reset _startTime
void Timer::reset() {
    _startTime = millis();
}

// return time since _startTime
double Timer::secondsElapsed() {
    return double(millis() - _startTime)/1000.0;
}

// check if certain time has elapsed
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
        digitalWrite(13, HIGH);
        delay(200);
        digitalWrite(13, LOW);
        delay(200);
    }

    //Flash the LED on and Off 10x End
    Serial.begin(9600);
}

void loop() {
    updateRobotMode();
    switch (g_robotMode) {

        case DISABLED: 
            // turn off chassis and arm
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

            navLight();

            // track last robot mode for logic
            g_lastRobotMode = AUTO;
            break;

        // AUTO_FINISHED
        case 99:

            // turn off chassis and arm
            drive.driveTank(0, 0);

            // track last robot mode for logic
            g_lastRobotMode = AUTO_FINISHED;
            break;
    }

    

}

void teleop() {
    drive.driveArcade(getRStickYPct(), -getRStickXPct());
}

// helper function to handle navigate to light tasks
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

