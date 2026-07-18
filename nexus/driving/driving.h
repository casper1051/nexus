#ifndef NEXUS_DRIVING
#define NEXUS_DRIVING

#include <chrono>
#include <cstdint>
#include <functional>

#include "../proprietary/robot_specs.h"

namespace NEXUS_FRONTEND {

    extern int ticks_per_foot;

    enum class Direction { Forward, Reverse };
    enum class Type { UntilCondition, Distance };

    struct Speed {
        int value;
        constexpr Speed operator-() const {
            return Speed{-value};
        }
    };
    struct Distance {
        float value;
        constexpr Distance operator-() const {
            return Distance{-value};
        }
    };
    struct Dir { Direction value; };
    struct Side { int value; };
    struct Mode { Type value; };
    struct Cond { std::function<bool()> value; };
    struct Threshold { int value; };
    struct Kp { float value; };
    struct Kd { float value; };
    struct Port { int port; };
    struct OverrideKP { bool value; };
    struct OverrideKD { bool value; };

    namespace Literals {

        constexpr Speed operator"" _speed(long double val) {
            return Speed{static_cast<int>(val)};
        }

        constexpr Speed operator"" _speed(unsigned long long val) {
            return Speed{static_cast<int>(val)};
        }

        inline constexpr Distance operator"" _dist(long double val) {
            return Distance{static_cast<float>(val)};
        }
        inline constexpr Distance operator"" _dist(unsigned long long val) {
            return Distance{static_cast<float>(val)};
        }
        inline constexpr Threshold operator"" _thresh(unsigned long long val) {
            return Threshold{static_cast<int>(val)};
        }
        inline constexpr Kp operator"" _kp(long double val) {
            return Kp{ static_cast<float>(val) };
        }
        inline constexpr Kd operator"" _kd(long double val) {
            return Kd{ static_cast<float>(val) };
        }
        inline constexpr Port operator"" _p(unsigned long long val) {
            return Port{ static_cast<int>(val) };
        }

    }

    struct DriveOptions {
        int speed = 1500;
        float distance = 5;
        float kp = 2.5;
        float kd = 0.15;
        Direction direction = Direction::Forward;
        Type type = Type::Distance;
        std::function<bool()> condition = [] { return true; };

        DriveOptions() = default;

        template<typename... Args>
        DriveOptions(Args&&... args) {
            bool modeSpecified = false;
            bool conditionSpecified = false;

            ([&](auto&& arg) {
                using T = std::decay_t<decltype(arg)>;

                if constexpr (std::is_same_v<T, Speed>) {
                    speed = std::abs(arg.value);
                    if (arg.value < 0) direction = Direction::Reverse;
                }
                else if constexpr (std::is_same_v<T, Distance>) {
                    distance = std::abs(arg.value);
                    if (arg.value < 0) direction = Direction::Reverse;
                }
                else if constexpr (std::is_same_v<T, Dir>) {
                    direction = arg.value;
                }
                else if constexpr (std::is_same_v<T, Kp>) {
                    kp = arg.value;
                }
                else if constexpr (std::is_same_v<T, Kd>) {
                    kd = arg.value;
                }
                else if constexpr (std::is_same_v<T, Mode>) {
                    type = arg.value;
                    modeSpecified = true;
                }
                else if constexpr (std::is_same_v<T, Cond>) {
                    condition = std::move(arg.value);
                    conditionSpecified = true;
                }
            } (std::forward<Args>(args)), ...);

            if (!modeSpecified && conditionSpecified) type = Type::UntilCondition;
        }
    };

    struct LineFollowOptions {
    int speed = 1500;
    int threshold = 1800;
    float kp = 0.6;
    int port = 0;
    bool override_kp = false;
    bool override_kd = false;
    float kd = 5.0;
    Type type = Type::Distance;
    float distance = 5;
    Direction direction = Direction::Forward;
    std::function<bool()> condition = [] { return true; };
    int side = LEFT;

    LineFollowOptions() = default;

    template<typename... Args>
    LineFollowOptions(Args... args) {
        bool hasMode = false;
        bool hasDistance = false;
        bool hasCondition = false;

        ([&](auto arg) {
            using T = std::decay_t<decltype(arg)>;

            if constexpr (std::is_same_v<T, Speed>) speed = arg.value;
            else if constexpr (std::is_same_v<T, Threshold>) threshold = arg.value;
            else if constexpr (std::is_same_v<T, Kp>) kp = arg.value;
            else if constexpr (std::is_same_v<T, Kd>) kd = arg.value;
            else if constexpr (std::is_same_v<T, Side>) side = arg.value;
            else if constexpr (std::is_same_v<T, OverrideKP>) override_kp = arg.value;
            else if constexpr (std::is_same_v<T, OverrideKD>) override_kd = arg.value;
            else if constexpr (std::is_same_v<T, Mode>) {
                type = arg.value;
                hasMode = true;
            }
            else if constexpr (std::is_same_v<T, Distance>) {
                distance = arg.value;
                hasDistance = true;
            }

            else if constexpr (std::is_same_v<T, Dir>) direction = arg.value;
            else if constexpr (std::is_same_v<T, Cond>) {
                condition = arg.value;
                hasCondition = true;
            }
            else if constexpr (std::is_same_v<T, Port>) port = arg.port;
        } (args), ...);

        if (!hasMode) {
            if (hasDistance)
            type = Type::Distance;
            else if (hasCondition)
            type = Type::UntilCondition;
        }

    }
    };

    void calibrate_gyro();
    void calibrate_gyro_fast();
    void start_driving();
    void drive_direct(int l, int r);

    void recalibrate_tick_distance();
    void turn(int degrees);
    void unsensi_turn(int degrees);
    void drive(DriveOptions opt);
    void drive(int distance);

    void recenter();
    void drive_to_point(double x, double y);
    void goTo(double x, double y, double t);
    void goToOther(double x, double y, double t);

    bool sensor_on_black(int port, int thresh);
    void square_black_line();

    void s_curve(double dx, double dy, double speed);

    void wait_for_light();

    void line_follow(LineFollowOptions opt);

    double normalize_angle(double angle);

    inline uint32_t systime(){
        using namespace std::chrono;
        return static_cast<uint32_t>(duration_cast<milliseconds>(
        steady_clock::now().time_since_epoch()
        ).count());
    }
}

#endif
