#ifndef NEX_ARM
#define NEX_ARM

#include <thread>

namespace ARM {
extern void slow_servo(int port, int pos);
extern void slower_servo(int port, int pos);
extern void slowest_servo(int port, int pos);
extern void set_motor_position(int port, int pos);
extern int clamp(int v, int min, int max);
}

namespace THREADING {
    extern std::thread bearing_sync;
    extern std::thread base_sync;
    extern std::thread joint_sync;
    extern void start_bearing(int goal_pos);
    extern void start_joint(int goal_pos);
    extern void start_base(int goal_pos);

    extern void wait_bearing();
    extern void wait_joint();
    extern void wait_base();

    extern void set_arm_position(int bearing, int base, int joint);
    extern void set_arm_position_slow(int bearing, int base, int joint);
    extern void start_arm_position(int bearing, int base, int joint);
    extern void wait_arm_position();
}

#endif