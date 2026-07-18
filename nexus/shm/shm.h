#ifndef SHM_H
#define SHM_H

#include <atomic>
#include <cstdint>
#include <new>
#include <thread>
#include <chrono>

constexpr size_t CACHE_LINE = 64;

struct alignas(CACHE_LINE) MotorCommand {
    std::atomic<int16_t> speed{0};
    std::atomic<bool> clear_position{false};
    std::atomic<bool> stop{false};
    std::atomic<bool> freeze{false};
};

struct alignas(CACHE_LINE) ServoCommand {
    std::atomic<uint16_t> position{0};
    std::atomic<bool> enable{false};
};

struct alignas(CACHE_LINE) DriverCommands {
    alignas(CACHE_LINE) MotorCommand motor[4];
    alignas(CACHE_LINE) ServoCommand servo[4];
};

struct alignas(CACHE_LINE) MotorTelemetry {
    std::atomic<int32_t> position{0};
};

struct alignas(CACHE_LINE) ImuTelemetry {
    std::atomic<int32_t> x{0};
    std::atomic<int32_t> y{0};
    std::atomic<int32_t> z{0};
};

struct alignas(CACHE_LINE) ImplTelemetry {
    std::atomic<uint64_t> tick{0};
};

struct alignas(CACHE_LINE) AnalogTelemetry {
    std::atomic<uint16_t> value[6]{0, 0, 0, 0, 0, 0};
};

struct alignas(CACHE_LINE) DigitalTelemetry {
    std::atomic<bool> port[10]{false, false, false, false, false, false, false, false, false, false};
};

struct alignas(CACHE_LINE) SensorTelemetry {
    alignas(CACHE_LINE) MotorTelemetry motor[4];
    alignas(CACHE_LINE) ImuTelemetry gyro;
    alignas(CACHE_LINE) AnalogTelemetry analog;
    alignas(CACHE_LINE) DigitalTelemetry digital;
};

struct alignas(CACHE_LINE) ImperativeCommand {
    using MilliTime = std::chrono::time_point<std::chrono::steady_clock, std::chrono::milliseconds>;
    static constexpr MilliTime FarFuture = MilliTime::max();
    std::atomic<MilliTime> start_time{FarFuture};
};

struct SharedVehicleChannel {
    alignas(CACHE_LINE) DriverCommands commands;
    alignas(CACHE_LINE) SensorTelemetry telemetry;
    alignas(CACHE_LINE) ImperativeCommand command;
    alignas(CACHE_LINE) ImplTelemetry impl_telemetry;
};

class ShmDevice {
public:
    ShmDevice();
    ~ShmDevice();

    ShmDevice(const ShmDevice&) = delete;
    ShmDevice& operator=(const ShmDevice&) = delete;

    void start();
    void stop();
    
    SharedVehicleChannel& getChannel() { return m_channel; }
    void runLatencyTest();

private:
    void brokerLoop();

    SharedVehicleChannel m_channel;
    std::atomic<bool> m_running{false};
    std::thread m_workerThread;
};

#endif