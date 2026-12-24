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
 // chassis.set_turn_constants(12, 0.3, .03, 3, 15); 
// Each constant set is in the form of (maxVoltage, kP, kI, kD, startI).
// chassis.set_drive_constants(12, 0.8,0.018 , 6, 0.2);
  //chassis.set_heading_constants(5, 0.8, 0.0, 3.5, 0);
  //chassis.set_turn_constants(12, 0.3, 0.02, 2.05, 5);
 // chassis.set_swing_constants(12, .3, .001, 2, 15);
  chassis.set_drive_constants(12, 0.82,0.00255, 6.8, 0.2);   // khi chạy code thì nên để maxvoltage = 6-8//
  chassis.set_heading_constants(5, 0.8, 0.0, 5.6, 0);
  chassis.set_turn_constants(12, 0.3, 0.05, 2.05, 3);

  // Each exit condition set is in the form of (settle_error, settle_time, timeout).
  chassis.set_drive_exit_conditions(1.5, 80, 3000);
  chassis.set_turn_exit_conditions(1.5, 80, 3000);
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
  chassis.heading_max_voltage = 12;
  chassis.drive_max_voltage = 12;
  chassis.drive_settle_error = 3;
  chassis.boomerang_lead = .5;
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
  chassis.turn_to_angle(5);
  chassis.turn_to_angle(30);
  chassis.turn_to_angle(90);
  chassis.turn_to_angle(225);
  chassis.turn_to_angle(0);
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
void gap_test(){
  gap.set(true);
  wait(0.1,sec);
  gap.set(false);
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
  odom_constants();
chassis.set_coordinates(0,0,0);
chassis.drive_to_pose(0, 20,90,0.5,0.1,0);
}
void testdrive1(){
chassis.set_coordinates(0,0,0);
wait(0.5,sec);
chassis.drive_to_point(0, 30);
wait(1,sec);
chassis.drive_to_point(0,0);
}
void drive_to_point_and_grab(double target_x, double target_y, double max_voltage, int timeout_ms) {
  // BƯỚC 1: Lái đến gần tọa độ (target_x, target_y) bằng Odometry của JAR-Template
  chassis.drive_to_point(target_x, target_y);

  // BƯỚC 2: Tiến sát vật thể đến khi khoảng cách <= 20 mm
  const double target_mm = 40;
  const double min_voltage = 0;
  const double kp_dist = 0.035;
  const double kp_heading = 0.8;

  double start_heading = chassis.get_absolute_heading();
  int elapsed_time = 0;
  bool reached_20mm = false;

  while (elapsed_time < timeout_ms) {
    double current_dist = DistanceSensor.objectDistance(mm);
    bool detected = DistanceSensor.isObjectDetected();

    // Kiểm tra điều kiện đạt khoảng cách 20 mm
    if (detected && current_dist <= target_mm) {
      reached_20mm = true;
      break;
    }

    // Giảm tốc mượt khi tiến gần 20 mm
    double drive_voltage = max_voltage;
    if (detected) {
      double dist_error = current_dist - target_mm;
      drive_voltage = dist_error * kp_dist;

      if (drive_voltage > max_voltage) drive_voltage = max_voltage;
      if (drive_voltage < min_voltage) drive_voltage = min_voltage;
    }

    // Giữ hướng thẳng theo Gyro
    double heading_error = reduce_negative_180_to_180(start_heading - chassis.get_absolute_heading());
    double turn_voltage = heading_error * kp_heading;

    chassis.drive_with_voltage(drive_voltage + turn_voltage, drive_voltage - turn_voltage);

    wait(10, msec);
    elapsed_time += 10;
  }
  
  // Phanh giữ xe đứng yên tại vị trí 20 mm
  chassis.drive_stop(hold);

  // BƯỚC 3: Thực hiện lệnh gắp khi đã xác nhận khoảng cách <= 20 mm
  if (reached_20mm) {
    wait(50, msec); // Chờ xe ổn định hẳn 0.05s trước khi gắp
    gap.set(true);
    // --- THAY LỆNH GẮP CỦA BẠN VÀO DƯỚI ĐÂY (Chọn 1 trong 2 cách) ---
    
    // Cách A: Nếu dùng xi-lanh khí nén (DigitalOut) -> Bỏ dấu // ở dòng dưới và sửa tên biến:
    // ClampPiston.set(true);

    // Cách B: Nếu dùng Motor gắp -> Bỏ dấu // ở dòng dưới và sửa tên motor / góc quay:
    // ClawMotor.spinFor(forward, 90, degrees, true);
    
    // ---------------------------------------------------------------

    wait(150, msec); // Chờ kẹp đóng chặt vật thể trước khi chạy lệnh tiếp theo
  }
}
bool distSensorEnabled = false; // Công tắc bật/tắt cảm biến trong auton
bool autoGrabbed = false;       // Đảm bảo mỗi lần bật chỉ tự gắp 1 lần

// Task chạy ngầm song song với auton
int auton_sensor_task() {
  while (true) {
    if (distSensorEnabled && !autoGrabbed) {
      double dist = DistanceSensor.objectDistance(mm);
      if (dist > 0.0 && dist < 40.0) {
        gap.set(true);       // Tự động gắp khi < 50mm
        autoGrabbed = true;  // Khóa lại để không ép gắp đè lên lệnh mở sau đó
      }
    }
    wait(10, msec);
  }
  return 0;
}

// Hàm bật / tắt gọn nhẹ để gọi trong auton
void sensor_on() {
  autoGrabbed = false;
  distSensorEnabled = true;
}

void sensor_off() {
  distSensorEnabled = false;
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
 motornang.spinToPosition(-300, deg,false);
 wait(0.1,sec);
 chassis.drive_to_point(-48,0);
 chassis.turn_to_point(-48,10);
 chassis.drive_to_point(-48, -18);
 motornang.spinToPosition(-40, deg);
 gap.set(false);
 chassis.set_coordinates(-47, -17, 0);
 chassis.drive_to_point(-47,-10);
 chassis.turn_to_angle(60);
 chassis.drive_to_point(-61, -19.3);
 chassis.left_swing_to_angle(90);
 khop.spinToPosition(40, deg);
 gap.set(true);
 chassis.left_swing_to_angle(60);
 motornang.spinToPosition(-600,deg,false);
 chassis.drive_to_point(-47,-10);
 chassis.turn_to_angle(0);
 chassis.drive_to_point(-47,-17);
 motornang.spinToPosition(-100, deg);
 gap.set(false);
 
 
}
void gfgf(double max_voltage, int timeout_ms) {
  const double target_mm = 20.0;
  const double min_voltage = 2.2;
  const double kp_dist = 0.035;
  const double kp_heading = 0.15;

  double start_heading = chassis.get_absolute_heading();
  int elapsed_time = 0;

  while (elapsed_time < timeout_ms) {
    double current_dist = DistanceSensor.objectDistance(mm);
    bool detected = DistanceSensor.isObjectDetected();

    if (detected && current_dist <= target_mm) {
      break;
    }

    double drive_voltage = max_voltage;
    if (detected) {
      double dist_error = current_dist - target_mm;
      drive_voltage = dist_error * kp_dist;

      if (drive_voltage > max_voltage) drive_voltage = max_voltage;
      if (drive_voltage < min_voltage) drive_voltage = min_voltage;
    }

    double heading_error = reduce_negative_180_to_180(start_heading - chassis.get_absolute_heading());
    double turn_voltage = heading_error * kp_heading;

    chassis.drive_with_voltage(drive_voltage + turn_voltage, drive_voltage - turn_voltage);

    wait(10, msec);
    elapsed_time += 10;
  }

  chassis.drive_stop(hold);
}
void point50(){
 showAutonTime = true;
 timer autonTimer;
 autonTimer.reset();
 odom_constants();
 gat.set(true);
 gap.set(true);    // gap pin 1
 khop.stop(hold);
 wait(0.2, sec);
 khop.spinToPosition(-48, deg,false);
 motornang.spinToPosition(-300, deg,false);
 wait(0.1,sec);
 chassis.drive_to_point(-48,0);
 chassis.turn_to_point(-48,10);
 chassis.drive_to_point(-48, -18);
 motornang.spinToPosition(0, deg);
 gap.set(false);
 chassis.set_coordinates(-47, -17, 0);
 Brain.Screen.printAt(1,120,"Pin 1: %.2f s\n", autonTimer.time(sec));
 wait(0.08,sec);
 chassis.drive_to_point(-47,-11);

 chassis.turn_to_angle(65);
 khop.spinToPosition(100,deg);
 wait(0.15,sec);
 chassis.drive_to_point(-58, -17);
 wait(0.5,sec);
 gap.set(true);
 wait(0.3, sec);
 motornang.spinToPosition(-600,deg,false);
 chassis.drive_to_point(-47, -11);
 khop.spinToPosition(-30,deg);
 chassis.turn_to_angle(0);
 chassis.drive_to_point(-47,-17);
 motornang.spinToPosition(-100, deg);
 gap.set(false);
 chassis.drive_to_point(-47,0);
 motornang.spinToPosition(0, deg,false);
 chassis.turn_to_angle(180);
 chassis.drive_to_point(-47,17);
 chassis.set_coordinates(-47, 17,180);
 chassis.drive_to_point(-47, 11); //ddd
 chassis.turn_to_angle(180-65);
 khop.spinToPosition(105,deg);
 wait(0.15,sec);
 chassis.drive_to_point(-58.2, 17.8);
 wait(0.5,sec);
 gap.set(true);
 wait(0.2, sec);
 motornang.spinToPosition(-600,deg,false);
 chassis.drive_to_point(-47, 11);
 khop.spinToPosition(-30,deg);
 chassis.turn_to_angle(180);
 chassis.drive_to_point(-47,17);
 motornang.spinToPosition(-100, deg,false);
 gap.set(false);
 
}