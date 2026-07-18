#include <iostream>

#include "../bridge/bridge.h"
#include "../driving/driving.h"
#include "../proprietary/arm.h"
#include "../proprietary/robot_specs.h"
#include "robot_specs.h"

using namespace SHM_FUNCTIONS;
using namespace NEXUS_FRONTEND;
using namespace NEXUS_FRONTEND::Literals;
using namespace THREADING;
using namespace ARM;

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <iostream>
#include <thread>

char getch() {
    struct termios oldt, newt;
    char ch = 0;
    int oldf;

    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;

    newt.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);

    oldf = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, oldf | O_NONBLOCK);

    int n = read(STDIN_FILENO, &ch, 1);

    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    fcntl(STDIN_FILENO, F_SETFL, oldf);

    if (n > 0) {
        return ch;
    }
    return 0;
}

namespace PROPRIETARY {

std::thread delegate_task_1;
std::thread delegate_task_2;
std::thread delegate_task_3;

void assign_start_time() {
    auto now = std::chrono::steady_clock::now();

    auto now_ms = std::chrono::time_point_cast<std::chrono::milliseconds>(now);

    channel.command.start_time.store(now_ms, std::memory_order_relaxed);
}

void test() {
    line_follow({ Port { RIGHT }, 1500_speed, Cond { [=]() { return false; } } });

    return;
    calibrate_gyro();

    int base_pos = get_servo_position(BASE_PORT);
    int joint_pos = get_servo_position(JOINT_PORT);

    const int MIN_POS = 0;
    const int MAX_POS = 2048;
    const int STEP = 5;

    std::cout << "Control active. WASD to move, X to quit.\n";

    while (true) {
        char g = getch();

        if (g == 'x') {
            std::cout << "\nExiting control loop.\n";
            break;
        }

        if (g == 'q')
            base_pos += STEP;
        if (g == 'a')
            base_pos -= STEP;
        if (g == 'w')
            joint_pos += STEP;
        if (g == 's')
            joint_pos -= STEP;

        if (g == 'r')
            set_servo_position(CLAW_PORT, CLAW_OPEN);
        if (g == 't')
            set_servo_position(CLAW_PORT, CLAW_CLOSED_BIG_CUBE);
        if (g == 'y')
            set_servo_position(CLAW_PORT, CLAW_CLOSED);
        if (g == 'f')
            set_motor_position(BEARING_PORT, gmpc(BEARING_PORT) + 50);
        if (g == 'g')
            set_motor_position(BEARING_PORT, gmpc(BEARING_PORT) - 50);
        if (g == 'c')
            set_motor_position(BEARING_PORT, gmpc(BEARING_PORT) + 10);
        if (g == 'v')
            set_motor_position(BEARING_PORT, gmpc(BEARING_PORT) - 10);

        base_pos = clamp(base_pos, MIN_POS, MAX_POS);
        joint_pos = clamp(joint_pos, MIN_POS, MAX_POS);

        off(BEARING_PORT);
        set_servo_position(BASE_PORT, base_pos);
        set_servo_position(JOINT_PORT, joint_pos);

        std::cout << "\r[Arm Positions] Base: " << base_pos
                  << " | Joint: " << joint_pos << "        " << std::flush;

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

inline void apply_calibration(const CalibrationValues& cal) {
    LEFT_BLACK_LINE_CAL = cal.left_black_line_cal;
    RIGHT_BLACK_LINE_CAL = cal.right_black_line_cal;

    LEFT_WHITE_VALUE = cal.left_white_value;
    RIGHT_WHITE_VALUE = cal.right_white_value;

    LEFT_BLACK_LINE_THRESHOLD = LEFT_BLACK_LINE_CAL - 100;
    RIGHT_BLACK_LINE_THRESHOLD = RIGHT_BLACK_LINE_CAL - 100;

    LEFT_BLACK_LINE_THRESHOLD_STRICT = LEFT_BLACK_LINE_CAL + 50;
    RIGHT_BLACK_LINE_THRESHOLD_STRICT = RIGHT_BLACK_LINE_CAL + 50;
}

inline void wait_for_button() {
    while (!digital(EXTERNAL_BUTTON_PORT))
        msleep(5);

    while (digital(EXTERNAL_BUTTON_PORT))
        msleep(5);

    msleep(400);
}

void draw_cal_screen(CalibrationRegion region,
    CalibrationPhase phase) {
    clear_fb();

    bool upper = region == CalibrationRegion::UPPER;

    if (upper) {
        // yellow border
        fill(255, 255, 0);
        rect(400, 240, 800, 480);

        // black interior
        fill(0, 0, 0);
        rect(400, 240, 760, 440);

        fill(255, 255, 0);
        text("UPPER REGION", 400, 80, 42);
    } else {
        fill(0, 0, 0);
        rect(400, 240, 800, 480);

        fill(255, 255, 255);
        text("LOWER REGION", 400, 80, 28);
    }

    fill(255, 255, 255);

    switch (phase) {
    case CalibrationPhase::BUTTON_CHECK:
        text("Verify external button is connected", 400, 190, 28);
        text("Press the external button", 400, 260, 26);
        break;

    case CalibrationPhase::TRANSITION:
        fill(255, 255, 0);
        text("MOVE ROBOT TO", 400, 170, 34);
        text("UPPER FIELD", 400, 230, 46);
        text("Press button when ready", 400, 320, 24);
        break;

    case CalibrationPhase::TRANSITION_RAMP:
        fill(0, 255, 255);
        text("MOVE ROBOT TO", 400, 170, 34);
        text("RAMP", 400, 230, 46);
        text("Press button when ready", 400, 320, 24);
        break;

    case CalibrationPhase::LEFT_BLACK:
        text("LEFT BLACK", 400, 210, 48);
        text("Press button when ready", 400, 300, 24);
        break;

    case CalibrationPhase::RIGHT_BLACK:
        text("RIGHT BLACK", 400, 210, 48);
        text("Press button when ready", 400, 300, 24);
        break;

    case CalibrationPhase::WHITE:
        text("WHITE SURFACE", 400, 210, 48);
        text("Press button when ready", 400, 300, 24);
        break;

    case CalibrationPhase::DISTANCE:
        text("DISTANCE", 400, 210, 48);
        text("Press button when ready", 400, 300, 24);
        break;

    case CalibrationPhase::COMPLETE:
        text("CALIBRATION COMPLETE", 400, 200, 36);
        break;
    }
}

void sample_sensor(int sensor, int other, int *avg_sensor, int *avg_other) {
    int sum = 0;
    int other_cal = 0;

    drive_direct(500, 500);

    for (int i = 0; i < 1000; i++) {
        sum += analog(sensor);
        other_cal += analog(other);
        msleep(1);
    }

    drive_direct(0, 0);

    *avg_sensor = sum / 1000;
    *avg_other = other_cal / 1000;
}

void sample_white(CalibrationValues& cal) {
    int left = 0;
    int right = 0;

    drive_direct(500, 500);

    for (int i = 0; i < 1000; i++) {
        left += analog(LEFT);
        right += analog(RIGHT);
        msleep(1);
    }

    drive_direct(0, 0);

    cal.left_white_value = left / 1000;
    cal.right_white_value = right / 1000;
}

void calibrate_region(CalibrationValues& cal,
    CalibrationRegion region) {
    draw_cal_screen(region, CalibrationPhase::LEFT_BLACK);
    wait_for_button();
    int left_cal, right_white;
    sample_sensor(LEFT, RIGHT, &left_cal, &right_white);
    cal.left_black_line_cal =left_cal;
    cal.right_white_value = right_white;

    draw_cal_screen(region, CalibrationPhase::RIGHT_BLACK);
    wait_for_button();
    int right_cal, left_white;
    sample_sensor(RIGHT, LEFT, &right_cal, &left_white);
    cal.right_black_line_cal = right_cal;
    cal.left_white_value = left_white;
}

void distance_calibration() {
    while (true) {
        draw_cal_screen(CalibrationRegion::LOWER,
            CalibrationPhase::DISTANCE);

        wait_for_button();

        clear_fb();

        square_black_line();

        drive({ 0.4_kd,
            0.1_kp,
            1500_speed,
            Cond { [=]() {
                return analog(LEFT) < LEFT_BLACK_LINE_THRESHOLD;
            } } });

        clear_motor_position_counter(LEFT);
        clear_motor_position_counter(RIGHT);

        drive({ 0.4_kd,
            0.1_kp,
            1500_speed,
            Cond { [=]() {
                return analog(LEFT) > LEFT_BLACK_LINE_THRESHOLD && int(12 * (((gmpc(LEFT) + gmpc(RIGHT)) / 2) / 11)) > 500;
            } } });

        ticks_per_foot = int(12 * (((gmpc(LEFT) + gmpc(RIGHT)) / 2) / 11));

        if (ticks_per_foot <= 3000)
            break;

        clear_fb();
        fill(180, 0, 0);
        rect(400, 240, 800, 480);

        fill(255, 255, 255);
        text("DISTANCE CAL FAILED", 400, 200, 36);
        text("Press button to retry", 400, 280, 26);

        wait_for_button();
    }
}

void initialize_fender() {
    #ifdef CONE_BOT
    cmpc(FENDER_PORT);


    while (!digital(FENDER_RESET))
        mav(FENDER_PORT, -500);

    while (digital(FENDER_PORT))
        mav(FENDER_PORT, 50);

    while (!digital(FENDER_RESET))
        mav(FENDER_PORT, -50);

    off(FENDER_PORT);

    cmpc(FENDER_PORT);

    #endif

}

void cal() {
    calibrate_gyro();

#ifdef CONE_BOT

    initialize_fender();

    #endif

    draw_cal_screen(CalibrationRegion::LOWER,
        CalibrationPhase::BUTTON_CHECK);

    wait_for_button();

    calibrate_region(LOWER_REGION_CAL,
        CalibrationRegion::LOWER);

    apply_calibration(LOWER_REGION_CAL);

    distance_calibration();

    draw_cal_screen(CalibrationRegion::UPPER,
        CalibrationPhase::TRANSITION);

    wait_for_button();

    calibrate_region(UPPER_REGION_CAL,
        CalibrationRegion::UPPER);

    draw_cal_screen(CalibrationRegion::UPPER,
        CalibrationPhase::TRANSITION_RAMP);

    wait_for_button();

    calibrate_region(RAMP_REGION_CAL,
        CalibrationRegion::RAMP);

    apply_calibration(LOWER_REGION_CAL);



}

#ifdef ARM_BOT
#ifdef ARM_BOT_DOUBLE
void main() {
    int otf_cal_value;

    wait_for_light();


    calibrate_gyro();

    assign_start_time();

    // goto bleeding_edge;

#pragma region S-Curve to independant structure, push into pallet, drive back
    slow_servo(JOINT_PORT, 377);
    s_curve(-5, 3, 500);//s_curve(-5.5, 3, 500);
    turn(6);
    drive({ 8.25_dist, 500.0_speed, Mode { Type::Distance } });
    drive({ -4_dist, 1500_speed });
#pragma endregion

#pragma region Turn, perform OTF MPC/FOOT cal, turn to be on line, position arm
    turn(-90);
    // drive_until([=](){ return sensor_on_black(LEFT, BLACK_LINE_THRESHOLD) ||
    // sensor_on_black(RIGHT, BLACK_LINE_THRESHOLD); },
    // {.direction=Direction::Reverse, .speed=500});
    drive({ Dir { Direction::Reverse }, 500_speed, Mode { Type::UntilCondition },
        Cond { [=]() {
            return sensor_on_black(LEFT, BLACK_LINE_THRESHOLD) || sensor_on_black(RIGHT, BLACK_LINE_THRESHOLD);
        } } });

    drive({ -700_speed, Mode { Type::Distance }, 2.0_dist });
    square_black_line();

    cmpc(LEFT);
    cmpc(RIGHT);

    drive({ 500_speed, Mode { Type::UntilCondition },
        Cond { [=]() { return analog(LEFT) < BLACK_LINE_THRESHOLD; } } });
    drive({ 1500_speed, 5_dist });
    drive({ 1500_speed, Mode { Type::UntilCondition },
        Cond { [=]() { return analog(LEFT) > BLACK_LINE_THRESHOLD; } } });
    // drive_until_analog_above(LEFT, BLACK_LINE_THRESHOLD);

    otf_cal_value = (((gmpc(RIGHT) + gmpc(LEFT)) / 2) / 13) * 12;

    std::cout << "OTF " << ticks_per_foot << " ==> " << otf_cal_value << std::endl
              << std::flush;

    ticks_per_foot = otf_cal_value;

    // while (!a_button()) msleep(500);
    // drive(12);
    // while (!a_button()) msleep(500);
    // drive(-12);

    // return;

    drive(10);

    turn(90);

    set_arm_position(487, 1453, 395);
    set_servo_position(CLAW_PORT, 1480);

    msleep(1500);

#pragma endregion

#pragma region Drive forward until post detected. Then drive forwards to open door then reverse to position to brown cube

    /*line_follow(RIGHT, BLACK_LINE_THRESHOLD, {.invert_steering=true,
    .stop_condition=[=](){ return analog(RANGEFINDER_PORT) > 1500;

    
    }});*/

    // while (!digital(0)) msleep(100);

    // line_follow({ Port { RIGHT }, Threshold { BLACK_LINE_THRESHOLD }, Kp { 0.2 },
    //     Cond { [=]() { return analog(RANGEFINDER_PORT) > 1500; } } });

    line_follow({ Port { RIGHT }, Threshold { BLACK_LINE_THRESHOLD }, Kp { 0.2 },
        15_dist });

        // while (!digital(0)) msleep(100);

    turn(-5);
    drive(10);
    turn(-10);

#pragma endregion

#pragma region Move back, position the arm, move back more
    drive(-6);
    turn(23);
    set_arm_position(487, 849, 940); // set_arm_position(487, 1039, 725);
    msleep(1000);
    drive(-2);
#pragma endregion

#pragma region Position the arm, grab the cube
    set_servo_position(CLAW_PORT, CLAW_OPEN);
    set_arm_position(487, 734, 880); // set_arm_position(487, 929, 630);

    msleep(500);
    set_servo_position(CLAW_PORT, CLAW_CLOSED_BIG_CUBE);
    msleep(500);

#pragma endregion

#pragma region Extract the cube
    set_arm_position(487, 1074, 615);
    // set_arm_position(487, 1744,165);
    set_arm_position(100, 1744, 165);
#pragma endregion

#pragma region Drive backwards, place brown cube on pallet
    // line_follow(SMALL_SENSOR_PORT, SMALL_SENSOR_BLACK_LINE_THRESHOLD,
    // {.direction=Direction::Reverse, .invert_steering=true,
    // .stop_condition=[=](){ return digital(0) || digital(1); }, .kp=2, .kd=5});

    /*line_follow({ Port { SMALL_SENSOR_PORT },
        Threshold { SMALL_SENSOR_BLACK_LINE_THRESHOLD },
        4.0_kp,
        10.0_kd,
        Dir { Direction::Reverse },
        Cond { [=]() { return digital(0) || digital(1); } } });*/

            line_follow({ Port { SMALL_SENSOR_PORT },
        Threshold { SMALL_SENSOR_BLACK_LINE_THRESHOLD },
        4.0_kp,
        OverrideKP{true},
        OverrideKD{true},
        2.5_kd,
        Dir { Direction::Reverse },
        6.0_dist });

                    line_follow({ Port { SMALL_SENSOR_PORT },
        Threshold { SMALL_SENSOR_BLACK_LINE_THRESHOLD },
        8.0_kp,
        OverrideKP{true},
        OverrideKD{true},
        5.0_kd,
        Dir { Direction::Reverse },
        Cond { [=]() { return digital(0) || digital(1); } } });

    set_arm_position(948, 1809, 285); // 938, 958
    set_arm_position(948, 910, 905); // 958
    drive({ 3.7_dist, 500_speed });
    set_arm_position(948, 830, 905); // 938

    msleep(1000);
    slow_servo(CLAW_PORT, CLAW_OPEN);
    msleep(1000);
    set_arm_position(938, BASE_START_POS, 417);
    set_arm_position(0, BASE_START_POS, 417);
    set_servo_position(CLAW_PORT, CLAW_CLOSED);
    msleep(100);
    set_servo_position(CLAW_PORT, CLAW_CLOSED);
    msleep(100);
    set_servo_position(CLAW_PORT, CLAW_CLOSED);
#pragma endregion

#pragma region Drive forwards, grab first cube

    set_arm_position(0, BASE_START_POS, 0);
    line_follow({ Port { RIGHT }, Threshold { BLACK_LINE_THRESHOLD }, 10_dist }); // 9.5
        set_servo_position(CLAW_PORT, CLAW_OPEN);
    msleep(100);
    set_servo_position(CLAW_PORT, CLAW_OPEN);
    msleep(100);
    set_servo_position(CLAW_PORT, CLAW_OPEN);
    // RIGHT, BLACK_LINE_THRESHOLD, {.distance_in=9.5}
    set_servo_position(CLAW_PORT, 1362);
    set_arm_position(500, BASE_START_POS, 0);

    set_arm_position(500, 1378, 140);

    set_servo_position(CLAW_PORT, CLAW_CLOSED);
    msleep(500);
    set_arm_position(500, 1637, 140);

    /*
    //drive(9.5);
    line_follow({Port{RIGHT}, Threshold{BLACK_LINE_THRESHOLD}, 9_dist});
    set_arm_position(500, 1378, 140);
    msleep(500);
    set_servo_position(CLAW_PORT, 1359);
    msleep(500);
    set_arm_position(500, 1637, 140);

    drive(-3);

    msleep(500);
    set_servo_position(CLAW_PORT, 1850);
    msleep(500);

    set_arm_position(500, 1378, 140);
    msleep(500);
    set_servo_position(CLAW_PORT, CLAW_CLOSED_BIG_CUBE);
    msleep(500);

    set_arm_position(500, 1637, 140);

    set_servo_position(CLAW_PORT, 1850);*/
#pragma endregion

#pragma region Place red cube onto brown cube
    /*line_follow({ Port { SMALL_SENSOR_PORT },
        Threshold { SMALL_SENSOR_BLACK_LINE_THRESHOLD },
        Dir { Direction::Reverse },
        4.0_kp,
        10.0_kd,
        Cond { [=]() { return digital(0) || digital(1); } } });*/

            line_follow({ Port { SMALL_SENSOR_PORT },
        Threshold { SMALL_SENSOR_BLACK_LINE_THRESHOLD },
        8.0_kp,
        OverrideKP{true},
        OverrideKD{true},
        5.0_kd,
        Dir { Direction::Reverse },
        Cond { [=]() { return digital(0) || digital(1); } } });

    set_arm_position(gmpc(BEARING_PORT), 1905, 551);

    drive(4);

    set_arm_position(938, 810, 1165);

    msleep(1000);
    slow_servo(CLAW_PORT, CLAW_OPEN);
    msleep(1000);
    set_arm_position(938, BASE_START_POS, 417);
    set_arm_position(0, BASE_START_POS, 417);
#pragma endregion

bleeding_edge:

#pragma region Drive forwards and grab the steering wheel of the yellow pallet

    set_arm_position(0, BASE_START_POS, JOINT_START_POS);
    for (int i = 0; i < 500; i++) {
        set_servo_position(CLAW_PORT, CLAW_CLOSED); // freaking close you stupid
    }

    msleep(14000);

    turn(50);
    set_servo_position(CLAW_PORT, CLAW_OPEN);
    for(int i = 0; i < 4; i ++){
        set_arm_position(gmpc(BEARING_PORT), 1900, 75);
    }
    drive(10);
    
    slow_servo(CLAW_PORT, 980); // pressures claw but HOLD THE FREAKING YELLOW
                                // CUBE STACK YOU STUPID

    #ifdef _3A

    slower_servo(JOINT_PORT, get_servo_position(JOINT_PORT) + 10);
    turn(10);

    #endif
    msleep(1000);
    slower_servo(JOINT_PORT, 300);

    #ifdef _3A
    turn(-10);
    #endif

    msleep(1000);
    drive(-10);
    set_motor_position(BEARING_PORT, 776);
    turn(-45);
    set_arm_position_slow(776, 895, 1300); // 795

    cmpc(RIGHT);
    line_follow({ Port { SMALL_SENSOR_PORT },
        Threshold { SMALL_SENSOR_BLACK_LINE_THRESHOLD },
        Dir { Direction::Reverse }, Cond { [=]() {
            return digital(0) || digital(1) || (gmpc(RIGHT) / ticks_per_foot) >= 12;
        } },
        600_speed });

        msleep(1000);

        drive({1.2_dist, 500_speed});

        msleep(1000);

    // set_arm_position_slow(776, 695, 1300); //795
    slowest_servo(BASE_PORT, 695);

    msleep(2000);

    slow_servo(
        CLAW_PORT,
        CLAW_CLOSED_BIG_CUBE); // heh again this is actually the 'open' position

    // 661 1259
    // 1574 456
#pragma endregion

    std::cout << "[hide-stop-program]" << std::endl
              << std::flush;
}
#endif

#endif

#ifdef CONE_BOT

void debug() {
    std::cout << "debug point reached" << std::endl
              << std::flush;
    set_button_text('b', "Debug");
    while (!b_button())
        msleep(500);
    set_button_text('b', "HIDDEN");
}
void print_calibration(const char* name, const CalibrationValues& cal) {
    std::cout << "========== " << name << " ==========" << std::endl;

    std::cout << "Left black cal:  "
              << cal.left_black_line_cal << std::endl;

    std::cout << "Right black cal: "
              << cal.right_black_line_cal << std::endl;

    std::cout << "Left white:      "
              << cal.left_white_value << std::endl;

    std::cout << "Right white:     "
              << cal.right_white_value << std::endl;

    std::cout << "Left threshold:  "
              << cal.left_black_line_cal - 100 << std::endl;

    std::cout << "Right threshold: "
              << cal.right_black_line_cal - 100 << std::endl;

    std::cout << "Left strict:     "
              << cal.left_black_line_cal + 50 << std::endl;

    std::cout << "Right strict:    "
              << cal.right_black_line_cal + 50 << std::endl;

    std::cout << std::endl;
}

void print_all_calibrations() {
    print_calibration("LOWER REGION CAL", LOWER_REGION_CAL);
    print_calibration("UPPER REGION CAL", UPPER_REGION_CAL);
    print_calibration("RAMP REGION CAL", RAMP_REGION_CAL);

    std::cout << "===================================="
              << std::endl
              << std::flush;
}
void main() {
    set_button_text('b', "HIDDEN");
    cal();

    while (!digital(FENDER_RESET))
        mav(FENDER_PORT, -500);
    while (digital(FENDER_PORT))
        mav(FENDER_PORT, 50);
    while (!digital(FENDER_RESET))
        mav(FENDER_PORT, -50);
    off(FENDER_PORT);
    cmpc(FENDER_PORT);

    print_all_calibrations();

    wait_for_light();

    calibrate_gyro();

    assign_start_time();

    apply_calibration(UPPER_REGION_CAL);

    cmpc(LEFT);
    cmpc(RIGHT);

#pragma region Turn and exit starting box

    while (!digital(FENDER_RESET))
        mav(FENDER_PORT, -500);
    while (digital(FENDER_PORT))
        mav(FENDER_PORT, 50);
    while (!digital(FENDER_RESET))
        mav(FENDER_PORT, -50);
    off(FENDER_PORT);
    cmpc(FENDER_PORT);

    drive(5);
    freeze(FENDER_PORT);
    turn(-90);
    drive(-2);
    square_black_line();
    int temp_PID = (LEFT_BLACK_LINE_THRESHOLD_STRICT + LEFT_WHITE_VALUE) / 2;
    line_follow({ Port { LEFT }, Kp { 0.5 }, Kd { 0.5 }, Threshold { temp_PID }, 30_dist });
#pragma endregion

#pragma region Drive down ramp and turn to center line
    drive_direct(0, 0);
    turn(-4);
    drive(6);

    apply_calibration(RAMP_REGION_CAL);
    //                                                                                                                                                    wait_for_button();
    line_follow({ Port { LEFT }, Kp { 3 }, Kd { 3 },
        Threshold { LEFT_BLACK_LINE_THRESHOLD }, Cond { [=]() {
            return analog(RIGHT) > RIGHT_BLACK_LINE_THRESHOLD;
        } } });
    apply_calibration(LOWER_REGION_CAL);
    set_motor_position(FENDER_PORT, FENDER_UP_POS);
    drive({ 12_dist, 0.4_kd, 0.1_kp });
    drive({ 8_dist, 0.4_kd, 0.1_kp });
    drive({ -8_dist, 0.4_kd, 0.1_kp });

    while (!digital(FENDER_RESET))
        mav(FENDER_PORT, -500);
    while (digital(FENDER_PORT))
        mav(FENDER_PORT, 50);
    while (!digital(FENDER_RESET))
        mav(FENDER_PORT, -50);
    off(FENDER_PORT);
    cmpc(FENDER_PORT);

    turn(90);

    drive({ 0.4_kd, 0.1_kp, Cond { [=]() {
               return analog(RIGHT) > RIGHT_BLACK_LINE_THRESHOLD || analog(LEFT) > LEFT_BLACK_LINE_THRESHOLD;
           } } });

    drive(-1);
    square_black_line();
    msleep(2000);
#pragma endregion

#pragma region Drive, grab both cones, go back
    drive({ 13_dist, 0.4_kd, 0.1_kp });
    turn(90);

    // First black line

    drive({ 0.4_kd, 0.1_kp, Cond { [=]() {
               return analog(RIGHT) > RIGHT_BLACK_LINE_THRESHOLD || analog(LEFT) > LEFT_BLACK_LINE_THRESHOLD;
           } } });

    drive({ 0.4_kd, 0.1_kp, -1_dist });
    square_black_line();

    drive({ 0.4_kd, 0.1_kp, 3.2_dist });

    msleep(6700);

    set_servo_position(CONE_HOLDER_PORT, CONE_HOLDER_DOWN);
    msleep(1000);
    slow_servo(CONE_HOLDER_PORT, CONE_HOLDER_UP);

    msleep(500);

    drive({ 0.4_kd, 0.1_kp, -4_dist });
    square_black_line();

    drive({ 0.4_kd, 0.1_kp, 4_dist });

    // Second black line

    drive({ 0.4_kd, 0.1_kp, Cond { [=]() {
               return analog(RIGHT) > RIGHT_BLACK_LINE_THRESHOLD || analog(LEFT) > LEFT_BLACK_LINE_THRESHOLD;
           } } });

    drive(-1);
    square_black_line();

    drive({ 0.4_kd, 0.1_kp, 7_dist });

    msleep(1000);

    set_servo_position(CONE_HOLDER_PORT, CONE_HOLDER_DOWN);
    msleep(1000);
    slow_servo(CONE_HOLDER_PORT, CONE_HOLDER_UP);

    msleep(500);

    drive({ 0.4_kd, 0.1_kp, -7_dist });
    square_black_line();

    drive({ 0.4_kd, 0.1_kp, -7_dist });

    drive({ -1500_speed, 0.4_kd, 0.1_kp, Cond { [=]() {
               return analog(RIGHT) > RIGHT_BLACK_LINE_THRESHOLD || analog(LEFT) > LEFT_BLACK_LINE_THRESHOLD;
           } } });

    drive({ 0.4_kd, 0.1_kp, -4_dist });
    square_black_line();

    drive({ 0.4_kd, 0.1_kp, -24_dist });

    turn(90);
    set_motor_position(FENDER_PORT, FENDER_UP_POS);
    drive({ 0.4_kd, 0.1_kp, 15_dist });
    turn(90);
    drive({ 0.4_kd, 0.1_kp, 1_dist });
    drive({ 0.4_kd, 0.1_kp, -1_dist });
    turn(-180);

    while (!digital(FENDER_RESET))
        mav(FENDER_PORT, -500);
    while (digital(FENDER_PORT))
        mav(FENDER_PORT, 50);
    while (!digital(FENDER_RESET))
        mav(FENDER_PORT, -50);
    off(FENDER_PORT);
    cmpc(FENDER_PORT);

#pragma endregion

#pragma region Drive up ramp and back into box
    square_black_line();
    turn(8);
    set_motor_position(FENDER_PORT, FENDER_UP_POS);
    drive({ 0.4_kd, 0.1_kp, 16_dist });

    while (!digital(FENDER_RESET))
        mav(FENDER_PORT, -500);
    while (digital(FENDER_PORT))
        mav(FENDER_PORT, 50);
    while (!digital(FENDER_RESET))
        mav(FENDER_PORT, -50);
    off(FENDER_PORT);
    cmpc(FENDER_PORT);

    apply_calibration(RAMP_REGION_CAL);

    line_follow({ Port { RIGHT }, Threshold { RIGHT_BLACK_LINE_THRESHOLD },
        Kp { 3 }, Kd { 3 }, 38_dist, Side { RIGHT } });

        //     line_follow({ Port { LEFT }, Kp { 3 }, Kd { 3 },
        // Threshold { LEFT_BLACK_LINE_THRESHOLD }, Cond { [=]() {
        //     return analog(RIGHT) > RIGHT_BLACK_LINE_THRESHOLD;
        // } } });

    set_motor_position(FENDER_PORT, FENDER_UP_POS);
    off(FENDER_PORT);
    freeze(FENDER_PORT);

    turn(16);
    slow_servo(CONE_HOLDER_PORT, 1613);
    turn(-8);

    //3A SPECIFIC

   

    #ifdef _3A
drive(9.5);
    mav(RIGHT, 1500);
    msleep(200);
    mav(RIGHT, 0);
    drive(9.5);
    #endif

    #ifndef _3A
drive(18.5);
    #endif

    
    mav(RIGHT, 1500);
    msleep(700);
    mav(RIGHT, 0);
    slow_servo(CONE_HOLDER_PORT, CONE_HOLDER_DOWN);

    freeze(FENDER_PORT);
#pragma endregion

    std::cout << "[hide-stop-program]" << std::endl
              << std::flush;

    std::cout << "End" << std::endl
              << std::flush;
    msleep(999999);
}

#endif

} // namespace PROPRIETARY
