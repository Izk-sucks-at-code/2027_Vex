/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       isaac                                                     */
/*    Created:      11/14/2026, 8:04:57 AM                                    */
/*    Description:  V5 project (deadzones, start-up lift zero, tip protection)*/
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include <math.h> // needed for fabs() and pow()

using namespace vex;
brain Brain;

extern inertial InertialSensor;

controller Controller(primary);

// ---------------------------- DRIVETRAIN MOTORS ----------------------------
// NOTE: front/back motors are 6:1 (blue) but the middle motors are 18:1
// (green). If the cartridges physically installed are all the same, change
// these so they ALL match, or the middle wheels will fight the others.
motor LFront(PORT9, ratio6_1, true);
motor RFront(PORT15, ratio6_1, false);

motor LMid(PORT8, ratio18_1, false);
motor RMid(PORT18, ratio18_1, true);

motor LBack(PORT7, ratio6_1, false);
motor RBack(PORT19, ratio6_1, true);

// ------------------------------ LIFT AND CLAW ------------------------------
motor RLift(PORT11, ratio18_1, true);
motor LLift(PORT6, ratio18_1, false);
motor_group Lift(RLift, LLift); // both lift motors move together as one

motor Claw(PORT3, ratio18_1, false);

motor_group LDrive(LFront, LMid, LBack);
motor_group RDrive(RFront, RMid, RBack);

inertial InertialSensor = inertial(PORT10);


competition Competition;

// ------------------------------- SETTINGS ----------------------------------
// Everything you will probably want to tune is in this block.

// Deadzones (percent). Raise if the robot creeps, lower if the stick feels dead.
const float FORWARD_DEADZONE = 5; // Left stick up/down (Axis3)
const float TURN_DEADZONE = 5;    // Right stick left/right (Axis1)

// Which direction is "down" for the lift?
// L1 = fwd (slow) and R1 = reverse, so down is fwd.
const directionType LIFT_DOWN = fwd;

// Lift speed when going UP (percent). Going down is set in the lift section.
const float LIFT_UP_SPEED = 50;

// Start-up zero: when the program starts, the lift is pushed down with FULL
// torque until it can't move any more (the claw sits down in its pocket).
// That spot becomes zero (0 degrees) and the lift holds there.
// This is the same thing as holding L1: 25% speed, and the motors push
// harder on their own when something blocks them.
const double HOME_SPEED = 25;          // Percent. Same as the L1 button.
const int HOME_GRACE_MS = 300;         // Ignore "not moving" while the motors spin up
const int HOME_STALL_MS = 150;         // Must be stopped this long to count as the bottom
const int HOME_TIMEOUT_MS = 4000;      // Give up after this long no matter what
const double STALL_RPM = 15;           // Below this speed = "not moving"
const double MOVING_RPM = 25;          // Above this speed = "it is definitely moving"
const int HOME_ARM_MS = 1000;          // Stall detection can't trigger before this unless
                                       // the lift has already been seen moving

// Tip protection
const float SLOW_SPEED_START = 50;       // Top speed (percent) at full stick when the lift is only
                                         // barely up (right when slow mode turns on)
const float SLOW_SPEED_END = 15;         // Top speed (percent) at full stick when the lift is at the top
const double LIFT_TOP_DEG = 624;         // How many degrees above zero the lift is when fully
                                         // raised. Zero is the pocket spot found at start-up.
                                         // Measured with the Brain screen readout ("Lift max").
const float SLOW_CURVE_POWER = 2.0;      // How curved the stick response is while the lift is up.
                                         // 1.0 = straight line (no curve), 2.0 = gentle curve,
                                         // 3.0 = very curved (tiny movements barely move the robot)
const double LIFT_SLOW_ON_DEG = 25;      // Lift this far ABOVE zero -> slow mode ON
const double LIFT_SLOW_OFF_DEG = 15;     // Lift back within this of zero -> slow mode OFF
                                         // (two numbers so it doesn't flicker
                                         // on and off right at the line)

// ------------------------------- DEADZONE ----------------------------------
// If the stick reads less than "threshold" from center, treat it as 0.
float deadzone(float value, float threshold) {
  if (fabs(value) < threshold) {
    return 0;
  }
  return value;
}

// ------------------------- SLOW MODE STICK CURVE ----------------------------
// Used only while the lift is up. Takes a stick value (-100 to 100) and
// returns a value between -maxSpeed and +maxSpeed.
// Small stick movements give a very small output, and the output ramps up
// faster the further you push, reaching maxSpeed at full stick.
// Example with maxSpeed = 30 and power 2:
//   half stick -> 7.5%,  three-quarter stick -> ~17%,  full stick -> 30%
float slowCurve(float value, float maxSpeed) {
  float fraction = fabs(value) / 100.0; // 0.0 to 1.0
  float curved = maxSpeed * pow(fraction, SLOW_CURVE_POWER);
  return (value < 0) ? -curved : curved; // put the direction back
}

// Keeps a value between -maxAbs and +maxAbs.
float limitTo(float value, float maxAbs) {
  if (value > maxAbs) return maxAbs;
  if (value < -maxAbs) return -maxAbs;
  return value;
}

// ----------------------------- LIFT HEIGHT ---------------------------------
// How far the lift is above zero (the pocket spot found at start-up), in
// motor degrees. 0 = sitting in the pocket, bigger = higher up.
double liftHeight() {
  double avgPosition = (RLift.position(deg) + LLift.position(deg)) / 2.0;
  double downSign = (LIFT_DOWN == fwd) ? 1.0 : -1.0;
  return -downSign * avgPosition;
}

// ------------------------- HEIGHT-BASED SPEED LIMIT -------------------------
// The higher the lift, the lower the top speed. It fades exponentially from
// SLOW_SPEED_START (lift just barely up) down to SLOW_SPEED_END (lift at the
// top). Exponential means the speed drops by the same PERCENTAGE for every
// bit of height, so it eases down smoothly instead of in a straight line.
float slowSpeedLimit(double height) {
  // 0.0 = just past where slow mode turned on, 1.0 = at the top of the lift
  double t = (height - LIFT_SLOW_ON_DEG) / (LIFT_TOP_DEG - LIFT_SLOW_ON_DEG);
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  return SLOW_SPEED_START * pow(SLOW_SPEED_END / SLOW_SPEED_START, t);
}

/*---------------------------------------------------------------------------*/
/*                          Start-Up Lift Zero Routine                       */
/*---------------------------------------------------------------------------*/

// Pushes the lift down with full torque until it can't move any more, calls
// that spot zero, and holds it.
//
// IMPORTANT: this has to run from INSIDE usercontrol (or autonomous), not
// from pre_auton. Driver control starts running the moment the program
// starts, and its "no button pressed -> hold the lift" line would cancel
// the push-down command every 20 ms if both ran at the same time.
void homeLift() {
  // Give the motors a moment to wake up. Commands sent right at boot can
  // be ignored, and speed readings can be unreliable.
  wait(500, msec);

  // Make sure the robot is somewhere safe: the lift moves on its own.
  Brain.Screen.clearScreen();
  Brain.Screen.setCursor(4, 1);
  Brain.Screen.print("Finding bottom...");

  bool foundBottom = false; // stays false if we give up on the timeout

  // Full torque: the motors may use everything they have
  Lift.setMaxTorque(100, percent);

  // Same as holding L1: 25% speed. When the claw hits the pocket the
  // motors automatically push harder to keep up the speed.
  Lift.spin(LIFT_DOWN, HOME_SPEED, pct);

  // Grace period: motors read ~0 speed while spinning up, so don't check yet
  wait(HOME_GRACE_MS, msec);

  int elapsed = HOME_GRACE_MS;
  int stalledFor = 0;
  bool hasMoved = false; // becomes true once we see the lift actually moving

  while (elapsed < HOME_TIMEOUT_MS) {
    double rSpeed = fabs(RLift.velocity(rpm));
    double lSpeed = fabs(LLift.velocity(rpm));

    // Remember if the lift has been seen moving at any point
    if (rSpeed > MOVING_RPM || lSpeed > MOVING_RPM) {
      hasMoved = true;
    }

    // Only trust "it stopped" once the lift has moved, or after HOME_ARM_MS.
    // This stops false stalls from bad speed readings right at startup.
    bool armed = hasMoved || elapsed >= HOME_ARM_MS;

    // Both lift motors must be basically stopped to count as "stalled"
    bool stopped = rSpeed < STALL_RPM && lSpeed < STALL_RPM;

    if (armed && stopped) {
      stalledFor += 10;
    } else {
      stalledFor = 0; // it moved again, start counting over
    }

    if (stalledFor >= HOME_STALL_MS) {
      foundBottom = true;
      break; // found the bottom
    }

    wait(10, msec);
    elapsed += 10;
  }

  // We are at the bottom RIGHT NOW. Make this spot zero and hold it. We do
  // NOT coast, because the rubber bands would pull the lift back up.
  Lift.resetPosition();
  Lift.stop(hold);

  // Readout on the Brain screen: did it find the bottom, and how long it took
  Brain.Screen.setCursor(4, 1);
  Brain.Screen.print(foundBottom ? "Start: found bottom   " : "Start: TIMED OUT      ");
  Brain.Screen.setCursor(5, 1);
  Brain.Screen.print("Start time: %d ms   ", elapsed);
}

// Runs the routine only ONCE per program run. Whichever of autonomous or
// driver control starts first does it, and the other one skips it.
bool liftHomed = false;

void homeLiftOnce() {
  if (!liftHomed) {
    liftHomed = true;
    homeLift();
  }
}

/*---------------------------------------------------------------------------*/
/*                          Pre-Autonomous Functions                         */
/*---------------------------------------------------------------------------*/

void pre_auton(void) {
  // Calibrate the inertial sensor after the program starts.
  InertialSensor.calibrate();
  while (InertialSensor.isCalibrating()) {
    wait(20, msec);
  }

  // Display a simple cube graphic on the Brain screen.
 

  // Keep the inertial sensor heading visible on the Brain screen.
  static vex::task gyroScreenTask([]() -> int {
    // Right side of the Brain: a square that rotates with the heading.
    const float squareSize = 76.0;
    const int centerX = 365;
    const int centerY = 125;

    while (true) {
      float yaw = InertialSensor.heading(degrees) * 3.14159265f / 180.0f;
      float cy = cosf(yaw), sy = sinf(yaw);

      float vertices[4][2];
      float offsetX[4] = {-0.5f, 0.5f, 0.5f, -0.5f};
      float offsetY[4] = {-0.5f, -0.5f, 0.5f, 0.5f};

      for (int i = 0; i < 4; i++) {
        float x = offsetX[i] * squareSize;
        float y = offsetY[i] * squareSize;
        vertices[i][0] = centerX + x * cy - y * sy;
        vertices[i][1] = centerY + x * sy + y * cy;
      }

      // Clear only the square area so the lift readouts stay visible.
      Brain.Screen.setFillColor(vex::color::black);
      Brain.Screen.drawRectangle(275, 35, 205, 180);

      Brain.Screen.setPenColor(vex::color::cyan);
      Brain.Screen.setPenWidth(3);

      // Draw the four edges of the square.
      for (int i = 0; i < 4; i++) {
        int next = (i + 1) % 4;
        Brain.Screen.drawLine((int)vertices[i][0], (int)vertices[i][1],
                              (int)vertices[next][0], (int)vertices[next][1]);
      }

      // Draw a bright point to identify the front-right corner.
      Brain.Screen.setFillColor(vex::color::green);
      Brain.Screen.drawCircle((int)vertices[1][0], (int)vertices[1][1], 5);

      Brain.Screen.setPenColor(vex::color::white);
      Brain.Screen.setCursor(3, 1);
      Brain.Screen.print("Heading: %.1f deg   ",
                         InertialSensor.heading(degrees));

      wait(20, msec);
    }
  });

  Controller.rumble("..");
  // Brake = drivetrain stops fast when you let go. Swap to coast if you like.
  LDrive.setStopping(brake);
  RDrive.setStopping(brake);

  // Hold = claw stays put when nothing is pressed.
  Claw.setStopping(hold);

  // The lift zero routine is NOT here. It runs at the start of usercontrol
  // (or autonomous), see homeLiftOnce().
}

/*---------------------------------------------------------------------------*/
/*                              Autonomous Task                              */
/*---------------------------------------------------------------------------*/

void StopDrivebase(brakeType StopType){

    LBack.stop(StopType);
    LMid.stop(StopType);
    LFront.stop(StopType);
    RBack.stop(StopType);
    RMid.stop(StopType);
    RFront.stop(StopType);

}

const float WHEEL_DIAMITER = 3.25;
const float GEAR_RATIO = 5.0 / 3.0;
void forwardsreverse(float inches,double speed) {
 float target = (300 * GEAR_RATIO * inches) / (M_PI * WHEEL_DIAMITER);

  LBack.resetPosition();

  while(fabs(LBack.position(vex::rotationUnits::raw)) < target){
    LBack.spin(fwd, speed, pct);
    LMid.spin(fwd, speed, pct);
    LFront.spin(fwd, speed, pct);
    RBack.spin(fwd, speed, pct);
    RMid.spin(fwd, speed, pct);
    RFront.spin(fwd, speed, pct);

    printf("target = %.2f\n", target);
  }

StopDrivebase(brake);

  

  wait(200, msec);

}



void autonomous(void) {
  // Zero the lift as soon as the match starts (only happens once per run)
  homeLiftOnce();

// shitonomoose










forwardsreverse(4, -50);
forwardsreverse(5, 50);
forwardsreverse(4, -50);
forwardsreverse(4, 50);
forwardsreverse(3, -50);








  // Still empty. Example to un-comment and tune:
  // LDrive.spinFor(fwd, 720, deg, false);
  // RDrive.spinFor(fwd, 720, deg);
}

/*---------------------------------------------------------------------------*/
/*                              User Control Task                            */
/*---------------------------------------------------------------------------*/

void usercontrol(void) {
  // If autonomous already did this run, this does nothing. Otherwise it
  // runs right now, before the driving loop starts.
  homeLiftOnce();

  bool slowMode = false;        // true while the lift is high
  double maxHeightSeen = 0;     // highest the lift has been since the program started

  while (1) {

    // ------------------------- TIP PROTECTION ----------------------------
    // Slow mode turns on above LIFT_SLOW_ON_DEG and off below
    // LIFT_SLOW_OFF_DEG. The gap between them stops it from flickering.
    double height = liftHeight();

    // Shows the lift height on the Brain screen so you can find LIFT_TOP_DEG.
    // Row 1 = height right now. Row 2 = the highest it has reached, which
    // stays on screen after the lift comes back down.
    if (height > maxHeightSeen) {
      maxHeightSeen = height;
    }
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Lift now: %.0f deg      ", height);
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Lift max: %.0f deg      ", maxHeightSeen);

    if (!slowMode && height > LIFT_SLOW_ON_DEG) {
      slowMode = true;
    } else if (slowMode && height < LIFT_SLOW_OFF_DEG) {
      slowMode = false;
    }

    // ----------------------------- DRIVING -------------------------------
    // Sticks go through the deadzone first.
    float Ljoystick = deadzone(Controller.Axis3.position(), FORWARD_DEADZONE);
    float Rjoystick = deadzone(Controller.Axis1.position(), TURN_DEADZONE);

    // While the lift is up, run both sticks through the curve so small
    // movements are very slow. Full stick tops out at the height-based
    // limit: 50% when barely up, fading down to 15% at the top.
    float speedLimit = 100;
    if (slowMode) {
      speedLimit = slowSpeedLimit(height);
      Ljoystick = slowCurve(Ljoystick, speedLimit);
      Rjoystick = slowCurve(Rjoystick, speedLimit);
    }

    // Arcade drive: left stick = forward/back, right stick = turning (halved)
    float leftPower = Ljoystick + (Rjoystick)*0.5;
    float rightPower = Ljoystick - (Rjoystick)*0.5;

    // Forward + turn at the same time could add up past the slow mode
    // maximum, so cap it.
    if (slowMode) {
      leftPower = limitTo(leftPower, speedLimit);
      rightPower = limitTo(rightPower, speedLimit);
    }

    LDrive.spin(fwd, leftPower, pct);
    RDrive.spin(fwd, rightPower, pct);

    // ------------------------------- LIFT --------------------------------
    // L1 = down (fwd) at 25%, R1 = up (reverse) at LIFT_UP_SPEED,
    // nothing = hold position.
    if (Controller.ButtonL2.pressing()) {
      Lift.spin(fwd, 25, pct);
    } else if (Controller.ButtonR2.pressing()) {
      Lift.spin(reverse, LIFT_UP_SPEED, pct);
    } else {
      Lift.stop(hold);
    }

    // ------------------------------- CLAW --------------------------------
    if (Controller.ButtonR1.pressing()) {
      Claw.spin(fwd, 100, pct);
    } else if (Controller.ButtonL1.pressing()) {
      Claw.spin(reverse, 100, pct);
    } else {
      Claw.stop(hold);
    }

    wait(20, msec); // keep this in the loop
  }
}



int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);



  pre_auton();

  while (true) {
    wait(100, msec);
  }
}





// when the lift is going down and back up make the claw outake.
// 