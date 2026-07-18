#include "bridge.h"
#include "../shm/shm.h"

namespace SHM_FUNCTIONS {

    ShmDevice vehicle;
    SharedVehicleChannel& channel = vehicle.getChannel();

    void test(){
        vehicle.start();

        channel.commands.motor[0].speed.store(1500, std::memory_order_release);

        std::this_thread::sleep_for(std::chrono::seconds(1));

        channel.commands.motor[0].speed.store(0, std::memory_order_release);
        
        std::this_thread::sleep_for(std::chrono::milliseconds(5));

        vehicle.stop();
    }


    void init(){
        vehicle.start();
    }

    void destruct(){
        channel.commands.motor[0].speed.store(0, std::memory_order_release);
        channel.commands.motor[1].speed.store(0, std::memory_order_release);
        channel.commands.motor[2].speed.store(0, std::memory_order_release);
        channel.commands.motor[3].speed.store(0, std::memory_order_release);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        channel.commands.motor[0].stop.store(true, std::memory_order_release);
        channel.commands.motor[1].stop.store(true, std::memory_order_release);
        channel.commands.motor[2].stop.store(true, std::memory_order_release);
        channel.commands.motor[3].stop.store(true, std::memory_order_release);
        vehicle.stop();
    }

    void mav(int port, int speed){
        channel.commands.motor[port].stop.store(false, std::memory_order_release);
        channel.commands.motor[port].speed.store(speed, std::memory_order_release);
    }

    void off(int port){
        channel.commands.motor[port].stop.store(true, std::memory_order_release);
    }

    void freeze(int port){
        channel.commands.motor[port].freeze.store(true, std::memory_order_release);
    }

    void set_servo_position(int port, int pos){
        channel.commands.servo[port].position.store(pos, std::memory_order_release);
    }

    void enable_servo(int port){
        channel.commands.servo[port].enable.store(true, std::memory_order_release);
    }

    void enable_servos(){
        for(int i = 0; i < 4; i ++) channel.commands.servo[i].enable.store(true, std::memory_order_release);
    }

    int digital(int port){
        return channel.telemetry.digital.port[port].load(std::memory_order_acquire);
    }

    int analog(int port){
        return channel.telemetry.analog.value[port].load(std::memory_order_acquire);
    }

    int gyro_x(){
        return channel.telemetry.gyro.x.load(std::memory_order_acquire);
    }

    int gyro_y(){
        return channel.telemetry.gyro.y.load(std::memory_order_acquire);
    }

    int gyro_z(){
        return channel.telemetry.gyro.z.load(std::memory_order_acquire);
    }

    int gmpc(int port){
        return channel.telemetry.motor[port].position.load(std::memory_order_acquire);
    }

    int get_motor_position_counter(int port){
        return channel.telemetry.motor[port].position.load(std::memory_order_acquire);
    }

    void cmpc(int port){
        channel.commands.motor[port].clear_position.store(true, std::memory_order_release);
    }

    void clear_motor_position_counter(int port){
        channel.commands.motor[port].clear_position.store(true, std::memory_order_release);
    }

    int get_servo_position(int port){
        return channel.commands.servo[port].position.load(std::memory_order_acquire);
    }

    void msleep(int ms){
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    }
}