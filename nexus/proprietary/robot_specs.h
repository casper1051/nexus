#ifndef PROP_SPECS
#define PROP_SPECS

#define ARM_BOT

// #define CONE_BOT

 #define _3A

#ifdef ARM_BOT
// #define ARM_BOT_SAFE
#define ARM_BOT_DOUBLE
#endif

#ifdef CONE_BOT

#define EXTERNAL_BUTTON_PORT 1

#define SMALL_SIDE_SENSOR_PORT 2
#define SMALL_SIDE_SENSOR_BLACK_THRESHOLD 3985
#define CONE_HOLDER_UP 629
#define CONE_HOLDER_PORT 0
#define CONE_HOLDER_DOWN 1779
#define FENDER_PORT 2
#define FENDER_RESET 0
#define FENDER_UP_POS 530
#define FENDER_DOWN_POS 0


//Stubs
#define RANGEFINDER_PORT 6
#define CLAW_PORT 8
#define BASE_PORT 8
#define JOINT_PORT 8
#define BEARING_PORT 8
#define BASE_START_POS 0
#define JOINT_START_POS 0
#define CLAW_OPEN 0
#define CLAW_CLOSED 0
#define CLAW_CLOSED_BIG_CUBE 0
#endif

#ifdef ARM_BOT

#define EXTERNAL_BUTTON_PORT 0

#define CLAW_PORT 2
#define BASE_PORT 3
#define JOINT_PORT 1
#define BEARING_PORT 2

#define ARM_START_POS 707

#define CLAW_OPEN 1500
#define CLAW_CLOSED 1145
#define CLAW_CLOSED_BIG_CUBE 1236

#define BASE_START_POS 1964
#define JOINT_START_POS 0

#define RANGEFINDER_PORT 2

#define BLACK_LINE_THRESHOLD 700
#define SMALL_SENSOR_BLACK_LINE_THRESHOLD 3800//4000

#define SMALL_SENSOR_PORT 4

#endif


#define RIGHT 1
#define LEFT 0

/// @brief The loose threshold - use for line squaring or drive-until
inline int LEFT_BLACK_LINE_THRESHOLD = 4000;

/// @brief The loose threshold - use for line squaring or drive-until
inline int RIGHT_BLACK_LINE_THRESHOLD = 4000;

/// @brief THe struct threshold - use for PID driving
inline int LEFT_BLACK_LINE_THRESHOLD_STRICT = 4000;

/// @brief THe struct threshold - use for PID driving
inline int RIGHT_BLACK_LINE_THRESHOLD_STRICT = 4000;

/// @brief The raw cal value
inline int RIGHT_BLACK_LINE_CAL = 4000;

/// @brief The raw cal value
inline int LEFT_BLACK_LINE_CAL = 4000;

/// @brief The raw white value
inline int LEFT_WHITE_VALUE = 3000;

/// @brief The raw white value
inline int RIGHT_WHITE_VALUE = 3000;

struct CalibrationValues
{
    int left_black_line_cal;
    int right_black_line_cal;

    int left_white_value;
    int right_white_value;
};

enum class CalibrationRegion {
    LOWER,
    UPPER,
    RAMP
};

enum class CalibrationPhase {
    BUTTON_CHECK,
    TRANSITION,
    LEFT_BLACK,
    RIGHT_BLACK,
    WHITE,
    DISTANCE,
    COMPLETE,
    TRANSITION_RAMP
};

inline CalibrationValues LOWER_REGION_CAL;
inline CalibrationValues UPPER_REGION_CAL;
inline CalibrationValues RAMP_REGION_CAL;



#include <iostream>
#include "../bridge/bridge.h"
#include "../driving/driving.h"
#include "../proprietary/robot_specs.h"

namespace PROPRIETARY {
    extern void test();
    extern void main();
    extern void cal();
}


#endif