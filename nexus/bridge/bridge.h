#ifndef SHM_BRIDGE
#define SHM_BRIDGE

#include "../shm/shm.h"
#include "../terminal/buttons.h"

#include <chrono>
#include <thread>

namespace SHM_FUNCTIONS {

    extern ShmDevice vehicle;
    extern SharedVehicleChannel& channel;

    //extern void test();
    extern void init();
    extern void destruct();

    extern void msleep(int ms);

    extern void mav(int port, int speed);
    extern void off(int port);
    void freeze(int port);
    extern void set_servo_position(int port, int position);

    extern void enable_servo(int port);
    extern void enable_servos();

    extern int digital(int port);
    extern int analog(int port);
    extern int gyro_x();
    extern int gyro_y();
    extern int gyro_z();

    extern int gmpc(int port);
    extern int get_motor_position_counter(int port);

    extern void cmpc(int port);
    extern void clear_motor_position_counter(int port);

    extern int get_servo_position(int port);

}

#endif