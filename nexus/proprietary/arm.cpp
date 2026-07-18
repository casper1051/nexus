#include "arm.h"

#include <math.h>
#include <thread>
#include "../bridge/bridge.h"
#include "robot_specs.h"

using namespace SHM_FUNCTIONS;




namespace ARM {
    void slow_servo(int port, int pos){
        if (get_servo_position(port) > pos) {
            for (int i = get_servo_position(port); i > pos; i --){
                set_servo_position(port, i);
                msleep(1);
            }
        }
        else if (pos > get_servo_position(port)){
            for (int i = get_servo_position(port); i < pos; i ++){
                set_servo_position(port, i);
                msleep(1);
            }
        }
    }

    void slowest_servo(int port, int pos){
        if (get_servo_position(port) > pos) {
            for (int i = get_servo_position(port); i > pos; i --){
                set_servo_position(port, i);
                msleep(10);
            }
        }
        else if (pos > get_servo_position(port)){
            for (int i = get_servo_position(port); i < pos; i ++){
                set_servo_position(port, i);
                msleep(10);
            }
        }
    }

    void slower_servo(int port, int pos) {
      if (get_servo_position(port) > pos) {
        for (int i = get_servo_position(port); i > pos; i--) {
          set_servo_position(port, i);
          msleep(2);
        }
      } else if (pos > get_servo_position(port)) {
        for (int i = get_servo_position(port); i < pos; i++) {
          set_servo_position(port, i);
          msleep(2);
        }
      }
    }

    int clamp(int v, int min, int max){
        return v < min ? min : (v > max ? max : v);
    }

    void set_motor_position(int port, int pos){
        int start_pos = gmpc(port);
        int total_distance = abs(pos - start_pos);
        
        if (total_distance < 10) return;

        int current_pos = gmpc(port);
        
        const double PI = 3.14159265358979323846; //bruh

        while (abs(pos - current_pos) > 5) {
            current_pos = gmpc(port);
            int distance_traveled = abs(current_pos - start_pos);
            
            double progress = (double)distance_traveled / total_distance;
            if (progress > 1.0) progress = 1.0;
            double curve = pow(sin(progress * PI), 0.25);
            
            int min_speed = 75;
            int max_speed = 500;
            int speed = min_speed + (int)((max_speed - min_speed) * curve);
            
            if (speed > max_speed) speed = max_speed;
            if (speed < min_speed) speed = min_speed;
            
            if (current_pos > pos) {
                mav(port, -speed);
            } else {
                mav(port, speed);
            }
            
            msleep(5);
        }
        
        mav(port, 0);
    }
    void set_motor_position_slow(int port, int pos) {
      int start_pos = gmpc(port);
      int total_distance = abs(pos - start_pos);

      if (total_distance < 10) return;

      int current_pos = gmpc(port);

      const double PI = 3.14159265358979323846;  // bruh

      while (abs(pos - current_pos) > 5) {
        current_pos = gmpc(port);
        int distance_traveled = abs(current_pos - start_pos);

        double progress = (double)distance_traveled / total_distance;
        if (progress > 1.0) progress = 1.0;
        double curve = pow(sin(progress * PI), 0.25);

        int min_speed = 50;
        int max_speed = 300;
        int speed = min_speed + (int)((max_speed - min_speed) * curve);

        if (speed > max_speed) speed = max_speed;
        if (speed < min_speed) speed = min_speed;

        if (current_pos > pos) {
          mav(port, -speed);
        } else {
          mav(port, speed);
        }

        msleep(2);
      }

      mav(port, 0);
    }
}

namespace THREADING {
    std::thread bearing_sync;
    std::thread base_sync;
    std::thread joint_sync;

    void start_bearing(int goal_pos){
        if (bearing_sync.joinable()) {
            bearing_sync.join();
        }
        bearing_sync = std::thread(ARM::set_motor_position, BEARING_PORT, goal_pos);
    }
    void start_bearing_slow(int goal_pos) {
      if (bearing_sync.joinable()) {
        bearing_sync.join();
      }
      bearing_sync =
          std::thread(ARM::set_motor_position_slow, BEARING_PORT, goal_pos);
    }
    void wait_bearing(){
        if (bearing_sync.joinable()) {
            bearing_sync.join();
        }
    }
    void start_joint(int goal_pos){
        if (joint_sync.joinable()) {
            joint_sync.join();
        }
        joint_sync = std::thread(ARM::slow_servo, JOINT_PORT, goal_pos);
    }
    void start_joint_slow(int goal_pos) {
      if (joint_sync.joinable()) {
        joint_sync.join();
      }
      joint_sync = std::thread(ARM::slower_servo, JOINT_PORT, goal_pos);
    }
    void wait_joint(){
        if (joint_sync.joinable()) {
            joint_sync.join();
        }
    }
    void start_base(int goal_pos){
        if (base_sync.joinable()) {
            base_sync.join();
        }
        base_sync = std::thread(ARM::slow_servo, BASE_PORT, goal_pos);
    }
    void start_base_slow(int goal_pos) {
      if (base_sync.joinable()) {
        base_sync.join();
      }
      base_sync = std::thread(ARM::slower_servo, BASE_PORT, goal_pos);
    }
    void wait_base(){
        if (base_sync.joinable()) {
            base_sync.join();
        }
    }

    void set_arm_position_slow(int bearing, int base, int joint) {
      start_bearing_slow(bearing);
      start_base_slow(base);
      start_joint_slow(joint);
      wait_bearing();
      wait_base();
      wait_joint();
    }

    void set_arm_position(int bearing, int base, int joint){
        start_bearing(bearing);
        start_base(base);
        start_joint(joint);
        wait_bearing();
        wait_base();
        wait_joint();
    }

    void start_arm_position(int bearing, int base, int joint){
        start_bearing(bearing);
        start_base(base);
        start_joint(joint);
    }

    void wait_arm_position(){
        wait_bearing();
        wait_base();
        wait_joint();
    }
}