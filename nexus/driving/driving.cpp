#include <iostream>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <sys/time.h>

#include <functional>
#include <type_traits>

#include "../bridge/bridge.h"
#include "../proprietary/robot_specs.h"

#include "driving.h"

/*holy long to-do list finally done*/

using namespace SHM_FUNCTIONS;

namespace NEXUS_FRONTEND {

    int ticks_per_foot = 2640;

    const double GYRO_SCALE = (250.0 / 512.0) / 4.0;
    const int base_speed = 1500;
    const double kp = 1.1;  

    double cur_x = 0.0;
    double cur_y = 0.0;
    double cur_theta_rad = 0.0; 

    static constexpr double HEADING_KP = 3.7;
    static constexpr double HEADING_KD = 1.5;
    
    double bias = 0.0;

    void drive_direct(int l, int r) {
        
        mav(LEFT, l);
        mav(RIGHT, r);
    }

    void drive_direct_percent(int l, int r) {
        if (l > 100) l = 100;
        if (l < -100) l = -100;
        if (r > 100) r = 100;
        if (r < -100) r = -100;

        mav(LEFT, (int)(15.0 * l));
        mav(RIGHT, (int)(15.0 * r));
    }

    void line_follow(LineFollowOptions opt){
        
        if (opt.type == Type::Distance){
            if (opt.direction == Direction::Forward){
                int port = opt.port;
                int target_threshold = opt.threshold;
                float distance = opt.distance;
                int base_speed = opt.speed;

                float Kp = opt.kp;  
                float Kd = opt.kd;

                #ifdef ARM_BOT
                    Kp = 0.3;
                    Kd = 5.0;
                #endif

                int last_left = gmpc(LEFT);
                int last_right = gmpc(RIGHT);
                
                double target_theta = cur_theta_rad; 

                double target_ticks = (std::abs(distance) / 12.0) * ticks_per_foot;
                int direction = (distance > 0) ? 1 : -1;
                
                double ticks_traveled = 0;

                int last_error = 0;

                while(ticks_traveled < target_ticks) {
                    int current_reading = analog(port);
                    
                    int error = current_reading - target_threshold;
                    
                    int derivative = error - last_error;
                    
                    int correction = (error * Kp) + (derivative * Kd);
                    
                    last_error = error;

                    int left_current;
                    int right_current;

                    if (opt.side == RIGHT) {
                        left_current = base_speed - correction;
                        right_current = base_speed + correction;
                    }
                    else {
                        left_current = base_speed + correction;
                        right_current = base_speed - correction;
                    }

                    if (left_current > 1500) left_current = 1500;
                    if (left_current < 500)  left_current = 500;
                    
                    if (right_current > 1500) right_current = 1500;
                    if (right_current < 500)  right_current = 500;
                    
                    drive_direct(right_current, left_current);

                    int cur_left = gmpc(LEFT);
                    int cur_right = gmpc(RIGHT);
                    
                    int delta_left = cur_left - last_left;
                    int delta_right = cur_right - last_right;
                    
                    last_left = cur_left;
                    last_right = cur_right;

                    double delta_ticks = (delta_left + delta_right) / 2.0;
                    ticks_traveled += std::abs(delta_ticks);
                    
                    msleep(1); 
                }
                drive_direct(0, 0);
            }
            else if (opt.direction == Direction::Reverse){
                int port = opt.port;
                int target_threshold = opt.threshold;
                float distance = opt.distance;

                int base_speed = opt.speed * -1;

                float Kp = 1.2;  
                float Kd = 5.0; 


                int last_error = 0;

                int last_left = gmpc(LEFT);
                int last_right = gmpc(RIGHT);
                
                double target_ticks = (std::abs(distance) / 12.0) * ticks_per_foot;

                double ticks_traveled = 0;

                while(ticks_traveled < target_ticks) {
                    int current_reading = analog(port);
                    
                    int error = current_reading - target_threshold;
                    
                    int derivative = error - last_error;
                    
                    int correction = (error * Kp) + (derivative * Kd);
                    
                    last_error = error;
                    
                    int left_current = base_speed - correction;
                    int right_current = base_speed + correction;
                    
                    if (left_current < -1500) left_current = -1500;
                    if (left_current > -500)  left_current = -500;
                    
                    if (right_current < -1500) right_current = -1500;
                    if (right_current > -500)  right_current = -500;
                    
                    drive_direct(right_current, left_current);
                    
                    msleep(1); 

                    int cur_left = gmpc(LEFT);
                    int cur_right = gmpc(RIGHT);
                    
                    int delta_left = cur_left - last_left;
                    int delta_right = cur_right - last_right;
                    
                    last_left = cur_left;
                    last_right = cur_right;

                    double delta_ticks = (delta_left + delta_right) / 2.0;
                    ticks_traveled += std::abs(delta_ticks);
                }
                drive_direct(0, 0);
            }
        }
        else if (opt.type == Type::UntilCondition){
            if (opt.direction == Direction::Forward){
                int port = opt.port;
                int target_threshold = opt.threshold;
                std::function<bool()> condition = opt.condition;
                int base_speed = opt.speed;

                float Kp = opt.kp;
                float Kd = opt.kd;

                #ifdef ARM_BOT
                    Kp = 0.3;
                    Kd = 5.0;
                #endif

                int last_error = 0;

                while(!condition()) {
                    int current_reading = analog(port);

                    
                    int error = current_reading - target_threshold;
                    
                    int derivative = error - last_error;
                    
                    int correction = (error * Kp) + (derivative * Kd);
                    
                    last_error = error;
                    
                    int left_current = base_speed + correction;
                    int right_current = base_speed - correction;

                    
                    if (left_current > 1500) left_current = 1500;
                    if (left_current < 500)  left_current = 500;
                    
                    if (right_current > 1500) right_current = 1500;
                    if (right_current < 500)  right_current = 500;
                    
                    drive_direct(right_current, left_current);
                    
                    msleep(1); 
                }
                drive_direct(0, 0);
            }
            else if (opt.direction == Direction::Reverse){
                int port = opt.port;
                int target_threshold = opt.threshold;
                std::function<bool()> condition = opt.condition;
                int base_speed = -opt.speed;

                
                

                float Kp = opt.kp;
                float Kd = opt.kd;

                #ifdef ARM_BOT

                    Kp = 1.2;
                    Kd = 5.0;

                    if (opt.override_kp) Kp = opt.kp;
                #endif

                int last_error = 0;

                while(!condition()) {
                    int current_reading = analog(port);
                    
                    int error = current_reading - target_threshold;
                    
                    int derivative = error - last_error;
                    
                    int correction = (error * Kp) + (derivative * Kd);
                    
                    last_error = error;
                    
                    
                    int left_current = base_speed - correction;
                    int right_current = base_speed + correction;
                    
                    if (left_current < -1500) left_current = -1500;
                    if (left_current > -500)  left_current = -500;
                    
                    if (right_current < -1500) right_current = -1500;
                    if (right_current > -500)  right_current = -500;
                    
                    drive_direct(right_current, left_current);
                    
                    msleep(1); 
                }
                drive_direct(0, 0);
            }
        }
    }

    void s_curve(double dx, double dy, double speed) {
        if (std::abs(dx) < 0.05 && std::abs(dy) < 0.05) return;

        if (std::abs(dx) < 0.05) {
            drive({Distance{(float)dy}, Speed{(int)speed}});
            return;
        }

        double execution_speed = (speed > 0) ? speed : base_speed;
        
        double linear_dist = std::sqrt(dx * dx + dy * dy);
        double total_ticks = ticks_per_foot * (linear_dist / 12);
        double total_duration_sec = (total_ticks / execution_speed) * 1.2;
        if (total_duration_sec < 0.2) total_duration_sec = 0.2; 

        const double WHEEL_BASE_INCHES = 6.5; 

        uint32_t start_time_ms = systime();
        double start_left_ticks = gmpc(LEFT);
        double start_right_ticks = gmpc(RIGHT);
        
        double start_theta = cur_theta_rad;
        double start_x = cur_x;
        double start_y = cur_y;

        double last_error_deg = 0.0;
        uint32_t last_time = start_time_ms;

        while (true) {
            uint32_t now = systime();
            double elapsed_sec = (now - start_time_ms) / 1000.0;
            double dt = (now - last_time) / 1000.0;
            
            if (dt <= 0) { 
                msleep(1); 
                continue; 
            }
            last_time = now;

            double t = elapsed_sec / total_duration_sec;
            if (t >= 1.0) t = 1.0;

            double rate_dps = (gyro_z() - bias) * GYRO_SCALE;
            cur_theta_rad += rate_dps * (M_PI / 180.0) * dt;
            cur_theta_rad = normalize_angle(cur_theta_rad);

            double cur_left = gmpc(LEFT);
            double cur_right = gmpc(RIGHT);
            double delta_ticks = ((cur_left - start_left_ticks) + (cur_right - start_right_ticks)) / 2.0;
            
            start_left_ticks = cur_left;
            start_right_ticks = cur_right;

            double delta_inches = (delta_ticks / ticks_per_foot) * 12.0;
            cur_x += delta_inches * std::cos(cur_theta_rad);
            cur_y += delta_inches * std::sin(cur_theta_rad);

            double dy_dt = dy / total_duration_sec;
            double dx_dt = (dx / total_duration_sec) * (1.0 - std::cos(2.0 * M_PI * t));
            
            double d2x_dt2 = (dx / (total_duration_sec * total_duration_sec)) * (2.0 * M_PI * std::sin(2.0 * M_PI * t));
            double d2y_dt2 = 0.0;

            double target_rel_theta = std::atan2(dx_dt, dy_dt);
            double target_global_theta = normalize_angle(start_theta + target_rel_theta);

            double v_inches_per_sec = std::sqrt(dx_dt * dx_dt + dy_dt * dy_dt);
            
            double den = (dx_dt * dx_dt + dy_dt * dy_dt);
            double w_rad_per_sec = (den > 1e-5) ? (dx_dt * d2y_dt2 - dy_dt * d2x_dt2) / den : 0.0;

            double left_inches_per_sec  = v_inches_per_sec - (w_rad_per_sec * WHEEL_BASE_INCHES / 2.0);
            double right_inches_per_sec = v_inches_per_sec + (w_rad_per_sec * WHEEL_BASE_INCHES / 2.0);

            double scale = execution_speed / std::sqrt(dy * dy + 4.0 * dx * dx) * total_duration_sec;
            int ff_left  = static_cast<int>(left_inches_per_sec * scale);
            int ff_right = static_cast<int>(right_inches_per_sec * scale);

            double error_deg = normalize_angle(cur_theta_rad - target_global_theta) * (180.0 / M_PI);
            double derivative = (error_deg - last_error_deg) / dt;
            last_error_deg = error_deg;

            int correction = (int)(error_deg * HEADING_KP + derivative * HEADING_KD);

            int l_speed = ff_left - correction;
            int r_speed = ff_right + correction;
            
            drive_direct(l_speed, r_speed);

            if (t >= 1.0) break;
        }

        drive_direct(0, 0);
    }

    void calibrate_gyro(){
        bias = 0.0;
        for(int i = 0; i < 400; i++) {
            bias += gyro_z();
            msleep(5);
        }
        bias /= 400.0;

        std::cout << "Gyroscope calibrated. Bias: " << bias << std::endl << std::flush;
    }

        void calibrate_gyro_fast(){
        bias = 0.0;
        for(int i = 0; i < 400; i++) {
            bias += gyro_z();
            if (i % 8 == 0) msleep(1);
        }
        bias /= 400.0;

        std::cout << "Gyroscope calibrated. Bias: " << bias << std::endl << std::flush;
    }

    void recenter(){
        for (int i = 0; i < 50; i ++){
            cur_x = 0.0;
            cur_y = 0.0;
            cur_theta_rad = 0.0;
            cmpc(LEFT);
            cmpc(RIGHT);
            msleep(5);
        }
    }

    double normalize_angle(double angle) {
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

#define LIGHT_SENSOR_PORT 5

void wait_for_light(){
    set_button_text('a', "HIDDEN");
    set_button_text('b', "HIDDEN");
    set_button_text('c', "HIDDEN");
    
    int cache_high = 0;
    int cache_low = 0;

    
    
    
    auto draw_calibration_ui = [&](const std::string& instruction, int sensor_val, bool wantsLightOn) {
        clear_fb();

        
        fill(22, 22, 26);
        rect(400, 285, 760, 370);

        
        fill(255, 255, 255);
        text(instruction, 400, 200, 32);

        
        fill(40, 40, 45);
        rect(400, 340, 500, 25);

        
        int raw_val = sensor_val;
        if (raw_val < 100)  raw_val = 100;
        if (raw_val > 3000) raw_val = 3000;
        
        float progress = static_cast<float>(raw_val - 100) / (3000 - 100);
        int bar_width = static_cast<int>(progress * 500);

        if (bar_width > 0) {
            
            float goal_factor = wantsLightOn ? (1.0f - progress) : progress;

            int red_start = 231, green_start = 76,  blue_start = 60;   
            int red_goal  = 46,  green_goal  = 204, blue_goal  = 113;  

            int r = static_cast<int>(red_start   + (red_goal   - red_start)   * goal_factor);
            int g = static_cast<int>(green_start + (green_goal - green_start) * goal_factor);
            int _b = static_cast<int>(blue_start  + (blue_goal  - blue_start)  * goal_factor);

            fill(r, g, _b);

            int bar_x = (400 - 250) + (bar_width / 2);
            rect(bar_x, 340, bar_width, 25);
        }

        
        std::string val_str = "Sensor Value: " + std::to_string(sensor_val);
        fill(180, 215, 200);
        text(val_str, 400, 390, 18);
        
        std::cout << std::flush;
    };

    auto draw_waiting_ui = [&](const std::string& instruction, int sensor_val, int threshold) {
        clear_fb();

        fill(0, 0, 0);
        rect(400, 240, 800, 480);

        std::cout << std::flush;

        fill(22, 22, 26);
        rect(400, 285, 760, 370);

        
        if (sensor_val > threshold) {
            fill(45, 15, 15); 
        } else {
            fill(22, 22, 26); 
        }
        rect(400, 285, 760, 370);

        
        fill(255, 255, 255);
        text(instruction, 400, 200, 32);

        
        fill(40, 40, 45);
        rect(400, 340, 500, 25);

        
        int raw_val = sensor_val;
        if (raw_val < 100)  raw_val = 100;
        if (raw_val > 3000) raw_val = 3000;
        
        float progress = static_cast<float>(raw_val - 100) / (3000 - 100);
        int bar_width = static_cast<int>(progress * 500);

        
        if (bar_width > 0) {
            
            
            float threshold_progress = 1.0f - (static_cast<float>(sensor_val - threshold) / (3000 - threshold));
            if (threshold_progress > 1.0f) threshold_progress = 1.0f;
            if (threshold_progress < 0.0f) threshold_progress = 0.0f;

            int red_start = 46,  green_start = 204, blue_start = 113;  
            int red_goal  = 231, green_goal  = 76,  blue_goal  = 60;   

            int r = static_cast<int>(red_start   + (red_goal   - red_start)   * threshold_progress);
            int g = static_cast<int>(green_start + (green_goal - green_start) * threshold_progress);
            int _b = static_cast<int>(blue_start  + (blue_goal  - blue_start)  * threshold_progress);

            fill(r, g, _b);
            int bar_x = (400 - 250) + (bar_width / 2);
            rect(bar_x, 340, bar_width, 25);
        }

        
        int clamped_thresh = threshold;
        if (clamped_thresh < 100)  clamped_thresh = 100;
        if (clamped_thresh > 3000) clamped_thresh = 3000;
        
        float thresh_progress = static_cast<float>(clamped_thresh - 100) / (3000 - 100);
        int thresh_x = (400 - 250) + static_cast<int>(thresh_progress * 500);

        fill(52, 152, 219); 
        rect(thresh_x, 340, 2, 25); 

        
        std::string val_str = "Sensor: " + std::to_string(sensor_val) + " | Target: " + std::to_string(threshold);
        fill(180, 215, 200);
        text(val_str, 400, 390, 18);
        
        std::cout << std::flush;
    };

    
    
    
    cal_begin:

    
    while (!digital(EXTERNAL_BUTTON_PORT)) {
        int current_val = analog(LIGHT_SENSOR_PORT);
        draw_calibration_ui("Turn the light on and press the button", current_val, true);
        msleep(56); 
    }
    while(digital(EXTERNAL_BUTTON_PORT)) msleep(10); 
    cache_high = analog(LIGHT_SENSOR_PORT);

    
    while (!digital(EXTERNAL_BUTTON_PORT)) {
        int current_val = analog(LIGHT_SENSOR_PORT);
        draw_calibration_ui("Turn the light off and press the button", current_val, false);
        msleep(56);
    }
    while(digital(EXTERNAL_BUTTON_PORT)) msleep(10); 
    cache_low = analog(LIGHT_SENSOR_PORT);


    
    
    if (abs(cache_high - cache_low) < 500) {
        clear_fb();
        fill(222, 60, 60); 
        rect(400, 285, 760, 370);
        fill(255, 255, 255);
        text("CALIBRATION FAILED. RETRYING...", 400, 285, 48); 
        std::cout << std::flush;
        msleep(2000);
        goto cal_begin;
    }

    
    clear_fb();
    fill(46, 204, 113); 
    rect(400, 285, 760, 370);
    fill(255, 255, 255);
    text("CALIBRATION OK", 400, 285, 64); 
    std::cout << std::flush;
    msleep(1200);

    clear_fb();
    fill(0, 0, 0);
    rect(400, 240, 800, 480);
    fill(255, 255, 0);
    text("Remove external button", 400, 240, 48);
    std::cout << std::flush;
    msleep(3000);

    
    
    int threshold = static_cast<int>((cache_low * 0.25f) + (cache_high * 0.75f));

    
    int continuous_trigger_frames = 0;
    const int REQUIRED_FRAMES = 17; 

    while (true) {
        int current_val = analog(LIGHT_SENSOR_PORT);
        
        draw_waiting_ui("Waiting for light", current_val, threshold);

        
        if (current_val <= threshold) {
            continuous_trigger_frames++; 
        } else {
            continuous_trigger_frames = 0; 
        }

        if (continuous_trigger_frames >= REQUIRED_FRAMES) {
            break; 
        }

        msleep(56); 
    }

    
    clear_fb();
    std::cout << std::flush;
    clear_fb(); 
    std::cout << "Starting system execution context matches..." << std::endl << std::flush;
}

    bool sensor_on_black(int port, int thresh) { return analog(port) > thresh; }

    void square_black_line() {
        auto move_until = [&](int speed, bool stop_on_black) {
            while (true) {
                #ifdef ARM_BOT
                bool l_cond = (analog(LEFT) > BLACK_LINE_THRESHOLD) == stop_on_black;
                bool r_cond = (analog(RIGHT) > BLACK_LINE_THRESHOLD) == stop_on_black;
                #endif
                #ifdef CONE_BOT
                bool l_cond =
                    (analog(LEFT) > LEFT_BLACK_LINE_THRESHOLD) == stop_on_black;
                bool r_cond =
                    (analog(RIGHT) > RIGHT_BLACK_LINE_THRESHOLD) == stop_on_black;
#endif

                drive_direct(l_cond ? 0 : speed, r_cond ? 0 : speed);
                
                if (l_cond && r_cond) break;
                msleep(1);
            }
            drive_direct(0, 0);
        };
        move_until(500, true);
        move_until(-300, false);
        move_until(200, true);
        move_until(-100, false);
        move_until(50, true);
        drive_direct(-100, -100);
        msleep(100);
        move_until(200, true);
        move_until(-100, false);
        move_until(50, true);
    }

    void drive_until(int speed, std::function<bool()> condition){
        uint32_t last_time = systime();
        
        int last_left = gmpc(LEFT);
        int last_right = gmpc(RIGHT);
        
        double target_theta = cur_theta_rad; 

        int direction = 1;
        
        double ticks_traveled = 0;

        while(!condition()) {
            uint32_t now = systime();
            double dt = (now - last_time) / 1000.0; 
            
            if (dt <= 0) { 
                msleep(1); 
                continue; 
            }
            last_time = now;

            double current_rate_dps = (gyro_z() - bias) * GYRO_SCALE;
            double current_rate_rad = current_rate_dps * (M_PI / 180.0);
            cur_theta_rad += current_rate_rad * dt;
            cur_theta_rad = normalize_angle(cur_theta_rad);

            int cur_left = gmpc(LEFT);
            int cur_right = gmpc(RIGHT);
            
            int delta_left = cur_left - last_left;
            int delta_right = cur_right - last_right;
            
            last_left = cur_left;
            last_right = cur_right;

            double delta_ticks = (delta_left + delta_right) / 2.0;
            ticks_traveled += std::abs(delta_ticks);

            double delta_inches = (delta_ticks / ticks_per_foot) * 12.0;

            cur_x += delta_inches * std::cos(cur_theta_rad);
            cur_y += delta_inches * std::sin(cur_theta_rad);

            const double kp = 2.5;
            const double kd = 0.15;
            double last_error_deg = 0.0;

            double error = cur_theta_rad - target_theta;
            double error_deg = normalize_angle(error) * (180.0 / M_PI);

            double derivative = (error_deg - last_error_deg) / dt;
            last_error_deg = error_deg;

            int correction = (int)((error_deg * kp) + (derivative * kd));

            int l_speed = (base_speed * direction) - correction;
            int r_speed = (base_speed * direction) + correction;

            drive_direct(l_speed, r_speed);
        }
        drive_direct(0, 0);

    }

    void drive(DriveOptions opt) {

        int speed = opt.speed;

        uint32_t last_time = systime();
        
        int last_left = gmpc(LEFT);
        int last_right = gmpc(RIGHT);
        
        double target_theta = cur_theta_rad; 

        double target_ticks = (std::abs(opt.distance) / 12.0) * ticks_per_foot;
        int direction = opt.direction == Direction::Reverse ? -1 : (opt.distance > 0) ? 1 : -1;
        
        double ticks_traveled = 0;

        std::function<bool()> condition = [=](){ return true; };

        if (opt.type == Type::Distance){
            condition = [&](){
                return ticks_traveled >= target_ticks;
            };
        }

        if (opt.type == Type::UntilCondition){
            condition = opt.condition;
        }

        while(!condition()) {
            uint32_t now = systime();
            double dt = (now - last_time) / 1000.0; 
            
            if (dt <= 0) { 
                msleep(1); 
                continue; 
            }
            last_time = now;

            double current_rate_dps = (gyro_z() - bias) * GYRO_SCALE;
            double current_rate_rad = current_rate_dps * (M_PI / 180.0);
            cur_theta_rad += current_rate_rad * dt;
            cur_theta_rad = normalize_angle(cur_theta_rad);

            int cur_left = gmpc(LEFT);
            int cur_right = gmpc(RIGHT);
            
            int delta_left = cur_left - last_left;
            int delta_right = cur_right - last_right;
            
            last_left = cur_left;
            last_right = cur_right;

            double delta_ticks = (delta_left + delta_right) / 2.0;
            ticks_traveled += std::abs(delta_ticks);

            double delta_inches = (delta_ticks / ticks_per_foot) * 12.0;

            cur_x += delta_inches * std::cos(cur_theta_rad);
            cur_y += delta_inches * std::sin(cur_theta_rad);

            
            

            double kp = opt.kp;
            double kd = opt.kd;
            
            double last_error_deg = 0.0;

            double error = cur_theta_rad - target_theta;
            double error_deg = normalize_angle(error) * (180.0 / M_PI);

            double derivative = (error_deg - last_error_deg) / dt;
            last_error_deg = error_deg;

            int correction = (int)((error_deg * kp) + (derivative * kd));

            int l_speed = (speed * direction) - correction;
            int r_speed = (speed * direction) + correction;

            drive_direct(l_speed, r_speed);
        }
        drive_direct(0, 0);
    }

    void drive(int distance) {
        uint32_t last_time = systime();
        
        cmpc(LEFT);
        cmpc(RIGHT);

        double theta = 0;

        double target_ticks = std::abs((distance / 12.0) * ticks_per_foot);

        msleep(5);

        while(gmpc(RIGHT) + gmpc(LEFT) != 0){
            cmpc(LEFT);
            cmpc(RIGHT);
        }

        while (abs((gmpc(LEFT) + gmpc(RIGHT)) / 2) < target_ticks) {
          uint32_t now = systime();
          double dt = (now - last_time) / 1000.0;
          last_time = now;

          double current_rate = gyro_z() - bias;
          theta += current_rate * dt;

          double error = theta;

          int correction = (int)(error * kp);

          if (distance > 0) drive_direct(base_speed + correction, base_speed - correction);

          if (distance < 0)
            drive_direct(-base_speed - correction, -base_speed + correction);

          msleep(1);
        }
        drive_direct(0, 0);
    }

    /*void turn(int degrees) {
        double current_angle = 0;
        uint32_t last_time = systime();
        
        const double GYRO_SCALE = (250.0 / 512.0) / 4.0; 
        
        int direction = (degrees > 0) ? 1 : -1;
        double target = abs((double)degrees);

        while (abs(current_angle) < target) {
            uint32_t now = systime();
            double dt = (now - last_time) / 1000.0;
            
            if (dt <= 0) { last_time = now; msleep(1); continue; }
            last_time = now;

            double dps = (gyro_z() - bias) * GYRO_SCALE;
            current_angle += dps * dt;
            cur_theta_rad += (dps * (M_PI / 180.0)) * dt;


            double traveled = abs(current_angle);
            double remaining = target - traveled;
            
            int speed = 1500;

            if (traveled < 15) {
                speed = (int)(traveled * 5.0 + 25) * 1500;
            } 
            
            if (remaining < 30) {
                int decelerate = (int)(remaining * 2.5 + 15) * 500;
                if (decelerate < speed) speed = decelerate;
            }
            if (speed > 1500) speed = 1500;
            if (speed < 225) speed = 225; 

            drive_direct(speed * direction, -speed * direction);
        }
        drive_direct(0, 0);
    }*/

    void unsensi_turn(int degrees) {
    double current_angle = 0;
    uint32_t last_time = systime();

    const double GYRO_SCALE = (250.0 / 512.0) / 4.0;

    int direction = (degrees > 0) ? 1 : -1;
    double target = abs((double)degrees);

    while (abs(current_angle) < target) {
        uint32_t now = systime();
        double dt = (now - last_time) / 1000.0;

        if (dt <= 0) {
            msleep(1);
            continue;
        }
        last_time = now;

        double dps = (gyro_z() - bias) * GYRO_SCALE;
        current_angle += dps * dt;

        double traveled = abs(current_angle);
        double remaining = target - traveled;

        int speed = 100; // Starts directly at 100 (no acceleration phase)

        // Deceleration check
        if (remaining < 30) {
            int decelerate = (int)(remaining * 2.5 + 15);
            
            // If deceleration speed falls below 100, stop and exit immediately
            if (decelerate < 50) {
                break; 
            }
            
            if (decelerate < speed) speed = decelerate;
        }
        
        if (speed > 100) speed = 100;
        if (speed < 15) speed = 15;

        drive_direct_percent(speed * direction, -speed * direction);
    }
    
    // Stop the motors and exit
    drive_direct(0, 0);
}

    void turn(int degrees) {
        double current_angle = 0;
        uint32_t last_time = systime();

        const double GYRO_SCALE = (250.0 / 512.0) / 4.0;

        int direction = (degrees > 0) ? 1 : -1;
        double target = abs((double)degrees);

        while (abs(current_angle) < target) {
            uint32_t now = systime();
            double dt = (now - last_time) / 1000.0;

            if (dt <= 0) {
                msleep(1);
                continue;
            }
            last_time = now;

            double dps = (gyro_z() - bias) * GYRO_SCALE;
            current_angle += dps * dt;

            double traveled = abs(current_angle);
            double remaining = target - traveled;

            int speed = 100;

            if (traveled < 15) {
                speed = (int)(traveled * 5.0 + 25);
            }

            if (remaining < 30) {
                int decelerate = (int)(remaining * 2.5 + 15);
                if (decelerate < speed) speed = decelerate;
            }
            if (speed > 100) speed = 100;
            if (speed < 15) speed = 15;

            drive_direct_percent(speed * direction, -speed * direction);
        }
        drive_direct(0, 0);
    }

#ifdef IMPLEMENT_ODOMETRY
    void goTo(double target_x, double target_y, double target_theta_deg) {
        double dx = target_x - cur_x;
        double dy = target_y - cur_y;
        
        double distance = std::sqrt(dx * dx + dy * dy);
        std::cout << dx << " " << dy << " " << distance << std::endl << std::flush;
        
        if (distance > 0.001) {
            double angle_to_target = std::atan2(dy, dx);
            
            double first_turn_rad = normalize_angle(angle_to_target - cur_theta_rad);
            double first_turn_deg = -1.0 * (first_turn_rad * 180.0 / M_PI);
            
            if (std::abs(first_turn_deg) > 1.0) {
                turn(first_turn_deg);
            }
            
            drive(distance);
        }
        
        double target_theta_rad = target_theta_deg * (M_PI / 180.0);
        double final_turn_rad = normalize_angle(target_theta_rad - cur_theta_rad);
        double final_turn_deg = -1.0 * (final_turn_rad * 180.0 / M_PI);
        
        if (std::abs(final_turn_deg) > 1.0) {
            turn(final_turn_deg);
        }
    }

    double normalize_angleOther(double angle) {
        double short_angle = angle;
        while (short_angle > M_PI) short_angle -= 2.0 * M_PI;
        while (short_angle < -M_PI) short_angle += 2.0 * M_PI;
        
        if (short_angle > 0) {
            return short_angle - 2.0 * M_PI;
        } else if (short_angle < 0) {
            return short_angle + 2.0 * M_PI;
        }
        
        return 0; 
    }

    void turnOther(int degrees) {
    int other_degrees = (degrees > 0) ? (degrees - 360) : (degrees + 360);
    
    if (degrees % 360 == 0) return; 

    double current_angle = 0;
    uint32_t last_time = systime();
    
    const double GYRO_SCALE = (250.0 / 512.0) / 4.0; 
    
    int direction = (other_degrees > 0) ? -1 : 1;
    double target = std::abs((double)other_degrees);

    while (std::abs(current_angle) < target) {
        uint32_t now = systime();
        double dt = (now - last_time) / 1000.0;
        
        if (dt <= 0) { last_time = now; msleep(1); continue; }
        last_time = now;

        double dps = (gyro_z() - bias) * GYRO_SCALE;
        current_angle += dps * dt;
        cur_theta_rad += (dps * (M_PI / 180.0)) * dt;

        double traveled = std::abs(current_angle);
        double remaining = target - traveled;
        
        int speed = 100;

        if (traveled < 15) {
            speed = (int)(traveled * 5.0 + 25);
        } 
        
        if (remaining < 30) {
            int decelerate = (int)(remaining * 2.5 + 15);
            if (decelerate < speed) speed = decelerate;
        }
        if (speed > 100) speed = 100;
        if (speed < 15) speed = 15; 

        drive_direct(speed * direction, -speed * direction);
    }
    drive_direct(0, 0);
}

    void goToOther(double target_x, double target_y, double target_theta_deg) {
    double dx = target_x - cur_x;
    double dy = target_y - cur_y;
    
    double distance = std::sqrt(dx * dx + dy * dy);
    
    if (distance > 0.001) {
        double angle_to_target = std::atan2(dy, dx);
        
        double first_turn_rad = normalize_angle(angle_to_target - cur_theta_rad);
        double first_turn_deg = -1.0 * (first_turn_rad * 180.0 / M_PI);
        
        if (std::abs(first_turn_deg) > 1.0) {
            turnOther((int)first_turn_deg);
        }
        
        drive(distance);
    }
     
    double target_theta_rad = target_theta_deg * (M_PI / 180.0);
    double final_turn_rad = normalize_angle(target_theta_rad - cur_theta_rad);
    double final_turn_deg = -1.0 * (final_turn_rad * 180.0 / M_PI);
    
    if (std::abs(final_turn_deg) > 1.0) {
        turnOther((int)final_turn_deg);
    }
}
    #endif
}