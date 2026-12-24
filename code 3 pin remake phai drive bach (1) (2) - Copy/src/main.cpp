#include "vex.h"
#include <cstdio>
#include <cstdint>
#include <stdio.h>
#include <stdint.h>
#include <atomic>
using namespace vex;
competition Competition;
// chiều dài robot : 40 cm
// chiều rộng robot : 34 cm
/*---------------------------------------------------------------------------*/
/*                             VEXcode Config                                */
/*                                                                           */
/*  Before you do anything else, start by configuring your motors and        */
/*  sensors. In VEXcode Pro V5, you can do this using the graphical          */
/*  configurer port icon at the top right. In the VSCode extension, you'll   */
/*  need to go to robot-config.cpp and robot-config.h and create the         */
/*  motors yourself by following the style shown. All motors must be         */
/*  properly reversed, meaning the drive should drive forward when all       */
/*  motors spin forward.                                                     */
/*---------------------------------------------------------------------------*/

/*---------------------------------------------------------------------------*/
/*                             JAR-Template Config                           */
/*                                                                           */
/*  Where all the magic happens. Follow the instructions below to input      */
/*  all the physical constants and values for your robot. You should         */
/*  already have configured your motors.                                     */
/*---------------------------------------------------------------------------*/

Drive chassis(

//Pick your drive setup from the list below:
//ZERO_TRACKER_NO_ODOM
//ZERO_TRACKER_ODOM
//TANK_ONE_FORWARD_ENCODER
//TANK_ONE_FORWARD_ROTATION
//TANK_ONE_SIDEWAYS_ENCODER
//TANK_ONE_SIDEWAYS_ROTATION
//TANK_TWO_ENCODER
//TANK_TWO_ROTATION
//HOLONOMIC_TWO_ENCODER
//HOLONOMIC_TWO_ROTATION
//
//Write it here:
TANK_ONE_FORWARD_ROTATION,

//Add the names of your Drive motors into the motor groups below, separated by commas, i.e. motor_group(Motor1,Motor2,Motor3).
//You will input whatever motor names you chose when you configured your robot using the sidebar configurer, they don't have to be "Motor1" and "Motor2".

//Left Motors:
motor_group(leftMotorA, leftMotorB,leftMotorC),

//Right Motors:
motor_group(rightMotorA, rightMotorB,rightMotorC),

//Specify the PORT NUMBER of your inertial sensor, in PORT format (i.e. "PORT1", not simply "1"):
PORT13,

//Input your wheel diameter. (4" omnis are actually closer to 4.125"):
3.25,

//External ratio, must be in decimal, in the format of input teeth/output teeth.
//If your motor has an 84-tooth gear and your wheel has a 60-tooth gear, this value will be 1.4.
//If the motor drives the wheel directly, this value is 1:
0.75,

//Gyro scale, this is what your gyro reads when you spin the robot 360 degrees.
//For most cases 360 will do fine here, but this scale factor can be very helpful when precision is necessary.
360,

/*---------------------------------------------------------------------------*/
/*                                  PAUSE!                                   */
/*                                                                           */
/*  The rest of the drive constructor is for robots using POSITION TRACKING. */
/*  If you are not using position tracking, leave the rest of the values as  */
/*  they are.                                                                */
/*---------------------------------------------------------------------------*/

//If you are using ZERO_TRACKER_ODOM, you ONLY need to adjust the FORWARD TRACKER CENTER DISTANCE.

//FOR HOLONOMIC DRIVES ONLY: Input your drive motors by position. This is only necessary for holonomic drives, otherwise this section can be left alone.
//LF:      //RF:    
0,     0,

//LB:      //RB: 
0,     0,

//If you are using position tracking, this is the Forward Tracker port (the tracker which runs parallel to the direction of the chassis).
//If this is a rotation sensor, enter it in "PORT1" format, inputting the port below.
//If this is an encoder, enter the port as an integer. Triport A will be a "1", Triport B will be a "2", etc.
PORT12,

//Input the Forward Tracker diameter (reverse it to make the direction switch):
2,

//Input Forward Tracker center distance (a positive distance corresponds to a tracker on the right side of the robot, negative is left.)
//For a zero tracker tank drive with odom, put the positive distance from the center of the robot to the right side of the drive.
//This distance is in inches:s
-0.20,

//Input the Sideways Tracker Port, following the same steps as the Forward Tracker Port:
PORT15,

//Sideways tracker diameter (reverse to make the direction switch):
2,

//Sideways tracker center distance (positive distance is behind the center of the robot, negative is in front):
1.97

);

int current_auton_selection = 0;
bool auto_started = false;
bool showAutonTime = false;

/**
 * Function before autonomous. It prints the current auton number on the screen
 * and tapping the screen cycles the selected auton by 1. Add anything else you
 * may need, like resetting pneumatic components. You can rename these autons to
 * be more descriptive, if you like.
 */

void pre_auton() {
    
  // Initializing Robot Configuration. DO NOT REMOVE!
  vexcodeInit();
  default_constants();
  Inertial11.calibrate();
    while (Inertial11.isCalibrating()) {
    wait(100, msec);} 
  chassis.set_coordinates(-62,0,270);
  //chassis.set_coordinates(0,0,0);
  khop.setVelocity(100,percent);
  khop.setPosition(0,deg);
  motornang.setVelocity(100,percent);
  toggle2.setVelocity(100, percent);
  toggle2.setPosition(0,deg);
  khop.stop(hold);
  motornang.setPosition(0, deg);
  void hienThiCamBien(); // code hiển thị góc khớp

  while (!auto_started) {
    if (!showAutonTime){
    double cascade = motornang.position(deg);
    double goc = khop.position(deg);

    Brain.Screen.clearScreen();

    Brain.Screen.printAt(1, 20, "X: %.2f", chassis.get_X_position());

    Brain.Screen.printAt(1, 40, "Y: %.2f",
                         chassis.get_Y_position());

    Brain.Screen.printAt(1, 60, "Heading: %.2f",
                         chassis.get_absolute_heading());

    Brain.Screen.printAt(1, 80, "Cascade: %.2f", cascade);
    Brain.Screen.printAt(1,100, "Khớp: %.2f",goc);
    }
    wait(50, msec);
  }
}

/**
 * Auton function, which runs the selected auton. Case 0 is the default,
 * and will run in the brain screen goes untouched during preauton. Replace
 * drive_test(), for example, with your own auton function you created in
 * autons.cpp and declared in autons.h.
 */

// Lấy tốc độ 6 motor trong 10 giây và ghi vào thẻ SD.

// Ghi dữ liệu trong 10 giây, mỗi khoảng 50 ms.
// Tọa độ: inch; heading: độ; tốc độ motor: rpm.
// ============================================================
// GHI DU LIEU CHO MOTIONVIEW
// ============================================================

struct MauDuLieu {
  int thoiGian;
  float x;
  float y;
  float heading;

  float leftA;
  float leftB;
  float leftC;

  float rightA;
  float rightB;
  float rightC;
};

// 1200 mau x 50 ms ≈ 60 giay.
const int SO_MAU_TOI_DA = 1200;

static MauDuLieu duLieu[SO_MAU_TOI_DA];
static int soMau = 0;

static std::atomic<bool> yeuCauDung(false);
static std::atomic<bool> daGhiXong(false);
static std::atomic<bool> loiGhi(false);
static std::atomic<bool> dayBoDem(false);


// Ghi một chuỗi vào file MotionView.
// lanDau = true: tạo/ghi đè file.
// lanDau = false: nối tiếp vào cuối file.
bool ghiChuoiSD(const char* chuoi, bool lanDau) {
  int doDai = static_cast<int>(strlen(chuoi));

  int daGhi;

  if (lanDau) {
    daGhi = Brain.SDcard.savefile(
      "motionview.json",
      reinterpret_cast<uint8_t*>(const_cast<char*>(chuoi)),
      doDai
    );
  } else {
    daGhi = Brain.SDcard.appendfile(
      "motionview.json",
      reinterpret_cast<uint8_t*>(const_cast<char*>(chuoi)),
      doDai
    );
  }

  return daGhi == doDai;
}


// Chuyển dữ liệu đã thu thành JSON.
bool luuFileMotionView() {
  char dong[512];

  // Phần đầu JSON: theo cấu trúc file mẫu bạn gửi.
  if (!ghiChuoiSD(
    "{"
    "\"meta\":{"
      "\"SchemaVersion\":3,"
      "\"AppVersion\":\"1.3.0\","
      "\"Creator\":\"Robot VEXcode\","
      "\"PathName\":\"Robot Auto\","
      "\"ViewingSettings\":{"
        "\"Units\":\"in\","
        "\"PathOffsets\":{\"X\":0,\"Y\":0,\"Theta\":0},"
        "\"RobotDimensions\":{\"Width\":16.14,\"Height\":17.72},"
        "\"SpeedNorm\":{\"Minimum\":0,\"Maximum\":600}"
      "}"
    "},"
    "\"planned-path\":[],"
    "\"planned-export-template\":\"\","
    "\"planned-objects\":[],"
    "\"planned-nodes\":[],"
    "\"poses\":[",
    true
  )) {
    return false;
  }

  // Ghi tọa độ và heading.
  for (int i = 0; i < soMau; i++) {
    MauDuLieu &m = duLieu[i];

    int n = snprintf(
      dong, sizeof(dong),
      "%s{\"t\":%d,\"x\":%.3f,\"y\":%.3f,"
      "\"theta\":%.2f,\"l_vel\":0,\"r_vel\":0,\"speed\":0}",
      i == 0 ? "" : ",",
      m.thoiGian,
      static_cast<double>(m.x),
      static_cast<double>(m.y),
      static_cast<double>(m.heading)
    );

    if (n < 0 || n >= static_cast<int>(sizeof(dong))) return false;
    if (!ghiChuoiSD(dong, false)) return false;
  }

  if (!ghiChuoiSD("],\"watches\":[", false)) return false;

  // Ghi tốc độ 6 motor thành các watch.
  const char* tenMotor[6] = {
    "leftA_rpm", "leftB_rpm", "leftC_rpm",
    "rightA_rpm", "rightB_rpm", "rightC_rpm"
  };

  bool dauTien = true;

  for (int i = 0; i < soMau; i++) {
    MauDuLieu &m = duLieu[i];

    float tocDo[6] = {
      m.leftA, m.leftB, m.leftC,
      m.rightA, m.rightB, m.rightC
    };

    for (int j = 0; j < 6; j++) {
      int n = snprintf(
        dong, sizeof(dong),
        "%s{\"t\":%d,\"id\":%d,\"visible\":true,"
        "\"level\":\"INFO\",\"label\":\"%s\",\"value\":\"%.2f\"}",
        dauTien ? "" : ",",
        m.thoiGian,
        j + 1,
        tenMotor[j],
        static_cast<double>(tocDo[j])
      );

      if (n < 0 || n >= static_cast<int>(sizeof(dong))) return false;
      if (!ghiChuoiSD(dong, false)) return false;

      dauTien = false;
    }
  }

  return ghiChuoiSD(
    "],\"logs\":[],\"waypoints\":[]}",
    false
  );
}


// Task chạy song song để lấy mẫu.
int ghiDuLieuMotionView() {
  if (!Brain.SDcard.isInserted()) {
    loiGhi.store(true);
    daGhiXong.store(true);
    return 0;
  }

  vex::timer dongHo;
  dongHo.reset();

  while (!yeuCauDung.load()) {
    if (soMau >= SO_MAU_TOI_DA) {
      dayBoDem.store(true);
      break;
    }

    MauDuLieu &m = duLieu[soMau];

    m.thoiGian = static_cast<int>(dongHo.time(msec));

    m.x = chassis.get_X_position();
    m.y = chassis.get_Y_position();
    m.heading = chassis.get_absolute_heading();

    m.leftA = leftMotorA.velocity(rpm);
    m.leftB = leftMotorB.velocity(rpm);
    m.leftC = leftMotorC.velocity(rpm);

    m.rightA = rightMotorA.velocity(rpm);
    m.rightB = rightMotorB.velocity(rpm);
    m.rightC = rightMotorC.velocity(rpm);

    soMau++;

    vex::task::sleep(50);
  }

  if (!luuFileMotionView()) {
    loiGhi.store(true);
  }

  daGhiXong.store(true);
  return 0;
}


// Gọi trước khi bắt đầu bài auto.
void batDauGhiMotionView() {
  static vex::task taskGhi(ghiDuLieuMotionView);
}


// Gọi sau khi bài auto hoàn thành.
void ketThucGhiMotionView() {
  yeuCauDung.store(true);

  // Chờ task lưu xong trước khi thoát autonomous.
  while (!daGhiXong.load()) {
    vex::task::sleep(50);
  }

  if (loiGhi.load()) {
    Brain.Screen.printAt(1, 220, "MotionView: SD error");
  } else if (dayBoDem.load()) {
    Brain.Screen.printAt(1, 220, "MotionView: log full");
  } else {
    Brain.Screen.printAt(1, 220, "MotionView: saved");
  }
}


// ============================================================
// AUTONOMOUS
// ============================================================

void autonomous(void) {
  auto_started = true;

  switch (current_auton_selection) {
    case 0:

      // Toàn bộ bài auto của bạn:
      point50();

      // Chỉ lưu sau khi point_40() chạy xong.
      
      break;

    case 1:
      break;

    case 2:
      break;

    case 3:
      break;

    case 4:
      break;

    case 5:
      break;

    case 6:
      break;

    case 7:
      break;
  }
}

/*---------------------------------------------------------------------------*/
/*                                                                           */
/*                              User Control Task                            */
/*                                                                           */
/*  This task is used to control your robot during the user control phase of */
/*  a VEX Competition.                                                       */
/*                                                                           */
/*  You must modify the code to add your own robot specific commands here.   */
/*---------------------------------------------------------------------------*/

void usercontrol(void) {
int buttonCount = 0;
bool buttonPressed = false;
bool autoClosed = false;
double dist = DistanceSensor.objectDistance(mm);

// User control code here, inside the loop
while (1) {
// Tự kẹp khi cảm biến đo được < 20 mm (chỉ kích hoạt nếu đang mở ngàm)
  
  // Chỉ tự kẹp 1 lần khi vừa vào gần (< 20mm) và chưa tự kẹp trước đó
  if (dist > 0 && dist < 40 && !autoClosed) {
    gap.set(true);
    autoClosed = true;
  }

  // Cho phép mở tay gắp bằng nút bấm (ví dụ nút L1) và reset cờ
  if (Controller1.ButtonB.pressing()) {
    gap.set(false);
    autoClosed = true; // Giữ trạng thái đã mở cho tới khi ra khỏi vùng 20mm rồi vào lại
  }
  // Khi vật/pin đã rời khỏi khoảng cách < 20mm thì cho phép tự kẹp lại ở lần sau
  if (dist >= 40 || dist <= 0) {
    autoClosed = false;
  }
     if (Controller1.ButtonX.pressing()){
      if(!buttonPressed) {
        buttonCount++;
        buttonPressed = true;
        if (buttonCount == 1){
          gat.set(true);
          wait(0.5,sec);
        }
        else if (buttonCount == 2){
          gat.set(false);
          buttonCount = 0;
          wait(0.5, sec);
      }
    }
    else {
      buttonPressed = false;
    }
      }
    if (Controller1.ButtonR2.pressing()) {
      motornang.spin(forward);
    }
    else if (Controller1.ButtonR1.pressing()) {
      motornang.spin(reverse);
    }
    else {
     motornang.stop(brake);
    }
    if (Controller1.ButtonA.pressing()){
      toggle2.spin(reverse);
    }
    else {
     toggle2.stop();
    }
    if (Controller1.ButtonUp.pressing()){
      khop.spinToPosition(600, deg);
    }
    else if (Controller1.ButtonDown.pressing()){
      khop.spinToPosition(-30,deg);
    }
    else if (Controller1.ButtonY.pressing()) {
     khop.spinToPosition(115,deg);
    }
    else {
      khop.stop(hold);
    }
    
    // This is the main execution loop for the user control program.
    // Each time through the loop your program should update motor + servo
    // values based on feedback from the joysticks.

    // ........................................................................
    // Insert user code here. This is where you use the joystick values to
    // update your motors, etc.
    // ........................................................................   

    //Replace this line with chassis.control_tank(); for tank drive 
    //or chassis.control_holonomic(); for holo drive.
    chassis.control_arcade();

    wait(20, msec); // Sleep the task for a short amount of time to
                    // prevent wasted resources.
  }
}

//
// Main will set up the competition functions and callbacks.
//
int main() {
  // Set up callbacks for autonomous and driver control periods.
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  // Run the pre-autonomous function.
  pre_auton();

  // Prevent main from exiting with an infinite loop.
  while (true) {
    wait(100, msec);
  }
}
