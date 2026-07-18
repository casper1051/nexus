#include "shm.h"
#include <iostream>
#include <chrono>
#include <thread>
#include <pthread.h>
#include <kipr/wombat.h>

ShmDevice::ShmDevice() {}

ShmDevice::~ShmDevice() {
    stop();
}

void ShmDevice::start() {
    if (!m_running.load()) {
        m_running.store(true);
        m_workerThread = std::thread(&ShmDevice::brokerLoop, this);
    }
}

void ShmDevice::stop() {
    if (m_running.load()) {
        m_running.store(false);
        if (m_workerThread.joinable()) {
            m_workerThread.join();
        }
    }
}

void ShmDevice::brokerLoop() {

    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(2, &cpuset);
    pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);

    struct sched_param param;
    param.sched_priority = 99;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);

    while (m_running.load(std::memory_order_relaxed)) {

        std::atomic<bool> motor_stop_states[4] = {false, false, false, false};

        auto now = std::chrono::time_point_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now());

        auto start_time = m_channel.command.start_time.load(std::memory_order_acquire);

        if (start_time != ImperativeCommand::FarFuture) {
            
            if (now - start_time >= std::chrono::seconds(118)) {
                
                for (int i = 0; i < 4; i++) {
                    off(i);
                    freeze(i);
                }
                break;
            }
        }
        
        for (int i = 0; i < 4; ++i) {
            if (m_channel.commands.motor[i].clear_position.exchange(false, std::memory_order_acq_rel)) {
                clear_motor_position_counter(i);
            }
            if (m_channel.commands.motor[i].stop.load(std::memory_order_acquire)) {
                motor_stop_states[i] = true;
                off(i);
            }
            else {
                motor_stop_states[i] = false;
            }
            if (m_channel.commands.motor[i].freeze.load(std::memory_order_acquire)) {
                freeze(i);
            }
            if (m_channel.commands.servo[i].enable.exchange(false, std::memory_order_acq_rel)) {
                enable_servo(i);
            }
        }

        for (int i = 0; i < 4; ++i) {
            if (!motor_stop_states[i]) move_at_velocity(i, m_channel.commands.motor[i].speed.load(std::memory_order_acquire));
            
            set_servo_position(i, m_channel.commands.servo[i].position.load(std::memory_order_acquire));
        }

        for (int i = 0; i < 4; ++i) {
            m_channel.telemetry.motor[i].position.store(get_motor_position_counter(i), std::memory_order_release);
        }

        m_channel.telemetry.gyro.x.store(gyro_x(), std::memory_order_release);
        m_channel.telemetry.gyro.y.store(gyro_y(), std::memory_order_release);
        m_channel.telemetry.gyro.z.store(gyro_z(), std::memory_order_release);

        for (int i = 0; i < 6; ++i) {
            m_channel.telemetry.analog.value[i].store(static_cast<uint16_t>(analog(i)), std::memory_order_release);
        }

        for (int i = 0; i < 10; ++i) {
            m_channel.telemetry.digital.port[i].store(digital(i), std::memory_order_release);
        }

        m_channel.impl_telemetry.tick.fetch_add(1, std::memory_order_release);
    }
}

int mainSample() {
    ShmDevice vehicle;
    
    vehicle.start();

    vehicle.getChannel().commands.motor[0].speed.store(1500, std::memory_order_release);

    msleep(1000);

    vehicle.stop();
    return 0;
}