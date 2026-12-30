#include "vex.h"

/**
 * Resets the constants for auton movement.
 * Modify these to change the default behavior of functions like
 * drive_distance(). For explanations of the difference between
 * drive, heading, turning, and swinging, as well as the PID and
 * exit conditions, check the docs.
 */

void default_constants(){
   // Each constant set is in the form of (maxVoltage, kP, kI, kD, startI).
  // chassis.set_drive_constants(7, 0.5, 0, 2.9, 0.5);
  ///chassis.set_heading_constants(6, 0.8, 0, 1.0, 0);
 // chassis.set_turn_constants(12, 0.3, .03, 3, 15); 
// Each constant set is in the form of (maxVoltage, kP, kI, kD, startI).
 chassis.set_drive_constants(5.5, 0.9,0.0018 , 6.8, 0.2);
  chassis.set_heading_constants(5, 0.8, 0.001, 5.4, 0);
 // chassis.set_turn_constants(12, .4, .03, 3, 15);
  chassis.set_turn_constants(12, 0.3, 0.02, 2.1, 5);
  //chassis.set_swing_constants(12, .3, .001, 2, 15


  // Each exit condition set is in the form of (settle_error, settle_time, timeout).
  chassis.set_drive_exit_conditions(1.5, 80, 1500);
  chassis.set_turn_exit_conditions(2, 80, 1000);
  chassis.set_swing_exit_conditions(1.5, 100, 3000);

   // Each constant set is in the form of (maxVoltage, kP, kI, kD, startI).
  //chassis.set_drive_constants(12, 0.45, 0.02, 2, 0.2);
 // chassis.set_heading_constants(6, 0.35, 0, 1., 0);
 // chassis.set_turn_constants(12, 0.15, 0.01, 0.8, 3);  
  // Each exit condition set is in the form of (settle_error, settle_time, timeout).
  //chassis.set_drive_exit_conditions(1.5, 50, 1500);
  //chassis.set_turn_exit_conditions(1.2, 20, 1000);
 // chassis.set_swing_exit_conditions(1, 300, 300);
}

/**
 * Sets constants to be more effective for odom movements.
 * For functions like drive_to_point(), it's often better to have
 * a slower max_voltage and greater settle_error than you would otherwise.
 */

void odom_constants(){
  default_constants();
  chassis.heading_max_voltage = 5;
  chassis.drive_max_voltage = 5.5;
  chassis.drive_settle_error = 3;
  chassis.boomerang_lead = .05;
  chassis.drive_min_voltage = 0;
}

/**
 * The expected behavior is to return to the start position.
 */

void drive_test(){
 chassis.drive_distance(36);
 
}

/**
 * The expected behavior is to return to the start angle, after making a complete turn.
 */

void turn_test(){
  chassis.set_coordinates(0, 0, 0);
 chassis.turn_to_angle(270);
}

/**
 * Should swing in a fun S shape.
 */

void swing_test(){
  chassis.left_swing_to_angle(90);
  chassis.right_swing_to_angle(0);
}

/**
 * A little of this, a little of that; it should end roughly where it started.
 */

void full_test(){
  chassis.drive_distance(24);
  chassis.turn_to_angle(-45);
  chassis.drive_distance(-36);
  chassis.right_swing_to_angle(-90);
  chassis.drive_distance(24);
  chassis.turn_to_angle(0);
}

/**
 * Doesn't drive the robot, but just prints coordinates to the Brain screen 
 * so you can check if they are accurate to life. Push the robot around and
 * see if the coordinates increase like you'd expect.
 */

void odom_test(){
  chassis.set_coordinates(0, 0, 0);
  while(1){
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(5,20, "X: %f", chassis.get_X_position());
    Brain.Screen.printAt(5,40, "Y: %f", chassis.get_Y_position());
    Brain.Screen.printAt(5,60, "Heading: %f", chassis.get_absolute_heading());
    Brain.Screen.printAt(5,80, "ForwardTracker: %f", chassis.get_ForwardTracker_position());
    Brain.Screen.printAt(5,100, "SidewaysTracker: %f", chassis.get_SidewaysTracker_position());
    task::sleep(20);
  }
}

/**
 * Should end in the same place it began, but the second movement
 * will be curved while the first is straight.
 */

void tank_odom_test(){
  odom_constants();
  chassis.set_coordinates(0, 0, 0);
  chassis.turn_to_point(24, 24);
  chassis.drive_to_point(24,24);
  chassis.drive_to_point(0,0);
  chassis.turn_to_angle(0);
}
void drive1(int speed, double time) {
    leftMotorA.spin(forward, speed, pct);
    leftMotorB.spin(forward, speed, pct);
    leftMotorC.spin(forward, speed, pct);

    rightMotorA.spin(forward, speed, pct);
    rightMotorB.spin(forward, speed, pct);
    rightMotorC.spin(forward, speed, pct);

    wait(time, seconds);

    leftMotorA.stop();
    leftMotorB.stop();
    leftMotorC.stop();

    rightMotorA.stop();
    rightMotorB.stop();
    rightMotorC.stop();
}
/**
 * Drives in a square while making a full turn in the process. Should
 * end where it started.
 */

void holonomic_odom_test(){
  odom_constants();
  chassis.set_coordinates(0, 0, 0);
  chassis.holonomic_drive_to_pose(0, 18, 90);
  chassis.holonomic_drive_to_pose(18, 0, 180);
  chassis.holonomic_drive_to_pose(0, 18, 270);
  chassis.holonomic_drive_to_pose(0, 0, 0);
}

void test(){
chassis.set_coordinates(0,0,0);
wait(0.5,sec);
chassis.turn_to_angle(90);
}
void testdrive1(){
chassis.set_coordinates(0,0,0);
wait(0.5,sec);
chassis.drive_to_point(0, 30);
wait(1,sec);
chassis.drive_to_point(0,0);
}

void point_40(){
showAutonTime = true;
  timer autonTimer;
autonTimer.reset();
odom_constants();
 gat.set(true);
 gap.set(true);    // gap pin 1
 khop.stop(hold);
 wait(0.2, sec);
 khop.spinToPosition(-48, deg,false);
 motornang.spinToPosition(-280, deg,false);
 wait(0.1,sec);
 chassis.drive_to_point(-47,0);
 chassis.turn_to_angle(0);
 chassis.drive_to_point(-47, -19,0,5.5,5);;
 chassis.drive_stop(brake);
 motornang.spinToPosition(-100, deg);
 wait(0.1, sec);
 gap.set(false);
 chassis.set_coordinates(-46.5, -18.5, 0);
 wait(0.2,sec);
 Brain.Screen.printAt(1,120,"Pin 1: %.2f s\n", autonTimer.time(sec));
 wait(0.3,sec);
 chassis.drive_to_point(-47,-7);
 motornang.spinToPosition(0,deg,false);
 chassis.turn_to_point(-70,23);
 batAutoGap();
 chassis.drive_to_point(-32.6, -17.9,3,6,5);
 chassis.drive_to_point(-26.6, -22.1,0,3,5); 
 
                                   // gap pin 2
 wait(150,msec);
 motornang.spinToPosition(-600,deg,false);
 wait(0.2, sec);
 chassis.turn_to_point(0,-16.5);
 chassis.drive_to_point(-42, -24,0,5.5,5);
 motornang.spinToPosition(-200,deg,false);
 wait(0.25, sec);
 nhaGap();
 wait(0.25, sec);
 double targetHeading = chassis.get_absolute_heading();
 Brain.Screen.printAt(1, 180, "Heading: %.2f", chassis.get_absolute_heading());
 chassis.set_coordinates(-40, -22, targetHeading);
 Brain.Screen.printAt(1,140,"Pin 2: %.2f s\n", autonTimer.time(sec));
 wait(0.15, sec);
 motornang.spinToPosition(0,deg,false);
 chassis.drive_to_point(-29,-21.4);
 chassis.turn_to_point(-15,-3);
 batAutoGap();
 chassis.drive_to_point(-40.3, -38.9,3,6,5);
 chassis.drive_to_point(-46.5, -46,0,2.6,5);                                      // gap pin 3
 wait(0.15, sec);
 motornang.spinToPosition(-750,deg,false);
 chassis.turn_to_angle(180,7); 
 chassis.drive_to_point(-46, -24.9,0,6,5);
  wait(0.1, sec);
 motornang.spinToPosition(-150,deg); 
 nhaGap();
 Brain.Screen.printAt(1, 200, "Heading: %.2f", chassis.get_absolute_heading());
 Brain.Screen.printAt(1,160,"Pin 3: %.2f s\n", autonTimer.time(sec));
 wait(0.1, sec);
 chassis.drive_to_point(-45,-62);
 motornang.spinToPosition(-50, deg,false);
 chassis.drive_max_voltage = 5.5;
 chassis.set_coordinates(-47.285, -62.216, 180);
 wait(0.1, sec);
 chassis.drive_to_pose(-63.5,-61.9,270); 
 Brain.Screen.printAt(180, 80, "X: %.2f", chassis.get_X_position());
 Brain.Screen.printAt(180, 100, "Y: %.2f", chassis.get_Y_position());
 double goc1 = chassis.get_absolute_heading();
 chassis.set_coordinates(-61.849, -59.249, goc1);
 motornang.setVelocity(60, percent);
 int gocnang = 0;
 double saiso12=0;
 int giamtocdo = 10;
 for (int i = 0; i < 3; i++) {
    gap.set(true);
     //có thể thêm code đợi nếu gắp k đc  wait(0.3, sec);
  wait(0.25, sec);
 motornang.spinToPosition(-600-gocnang,deg,false);
 chassis.drive_to_point(-47,-59.249);
 chassis.turn_to_angle(180);
 khop.spinToPosition(600, deg, false);
 chassis.drive_to_point(-48+saiso12,-28.9);
 motornang.setVelocity(100-giamtocdo, percent);
 giamtocdo +=10;
 motornang.spinToPosition(-0-gocnang,deg);
  gap.set(false);
   wait(0.3, sec);
 chassis.drive_to_point(-48,-59.249);
 motornang.spinToPosition(0,deg,false);
 gocnang+=300;
 khop.spinToPosition(-30, deg, false);
 chassis.turn_to_angle(90);
 chassis.drive_to_point(-62.5, -59.249);
 saiso12 +=0.3;
  }
 gap.set(true);      // gap pin 1 vao goal 
 chan.set(true);
 chassis.set_coordinates(-61.849, -59.249, goc1);
 wait(0.2, sec);
 motornang.setVelocity(80,percent);
 motornang.spinToPosition(-350,deg,false);
 chassis.drive_to_point(-45,-59.249);
 chassis.turn_to_point(-62,-67);
 chassis.drive_to_point(-26,-48);
 motornang.spinToPosition(-100,deg);
 gap.set(false);
 wait(0.25, sec);
 chassis.drive_to_point(-45,-59.249);
 motornang.spinToPosition(0, deg,false);
 chassis.turn_to_angle(90);
 chassis.drive_to_point(-62.5,-61);
 batAutoGap();        // gap pin 2 vao goal
 wait(0.25, sec);
 motornang.spinToPosition(-600,deg,false);
 chassis.drive_to_point(-45,-59.249);
 chassis.turn_to_point(-62,-67);
 chassis.drive_to_point(-26,-47.5);
 motornang.spinToPosition(-100,deg);
 gap.set(false);
 wait(0.25, sec);
 chassis.drive_to_point(-45,-59.249);
  motornang.spinToPosition(50, deg,false);
 chassis.turn_to_angle(90);
 chassis.drive_to_point(-62,-62);
gap.set(true);
 wait(0.25, sec); 
 gat.set(false);
 chassis.drive_to_point(3, -59.249,0,8,5,1,100,2000);
 chassis.turn_to_angle(180);
 chassis.drive_distance(5.3,180,8,1);
 Brain.Screen.printAt(180, 120, "X: %.2f", chassis.get_X_position());
 Brain.Screen.printAt(180, 140, "Y: %.2f", chassis.get_Y_position());
 gat.set(true);
 wait(0.25, sec);
 motornang.spinToPosition(-600, deg,false);
 chassis.drive_to_pose(9.623,-22.569,180,0.5,0,2);
 chassis.drive_to_point(-3, 0);
 motornang.spinToPosition(-300,deg);
 gap.set(false);

 

 
  
}

void point50(){
  //chassis.set_coordinates(-61.8,0,270);
  chassis.drive_to_point(-47.74, 0);
  motornang.spinFor(reverse,350,deg,false);
  chassis.turn_to_angle(0);
  chassis.drive_to_point(-46,-18.26);
  motornang.spinFor(fwd,200,deg,false);
  wait(0.1, sec);
  gap.set(true);
  chassis.drive_to_point(-46, 7.41);

  
}