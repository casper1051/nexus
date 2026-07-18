#include "bridge/bridge.h"
#include "driving/driving.h"
#include "proprietary/robot_specs.h"
#include <iostream>

#define a 'a'
#define b 'b'
#define c 'c'

using namespace SHM_FUNCTIONS;
using namespace NEXUS_FRONTEND;
using namespace PROPRIETARY;

int main() {

    clear_fb();
    
    init();

    enable_servos();
    #ifdef ARM_BOT
    set_servo_position(CLAW_PORT, CLAW_CLOSED);
    set_servo_position(BASE_PORT, BASE_START_POS);
    set_servo_position(JOINT_PORT, JOINT_START_POS);
    #endif
    #ifdef CONE_BOT
    set_servo_position(CONE_HOLDER_PORT, CONE_HOLDER_UP);
    #endif

    for (int i = 0; i < 4; i ++) { cmpc(i); off(i); }



    while (true) {
        std::cout << "Program Menu" << std::endl << std::flush;
        set_button_text(a, "HIDDEN");
        set_button_text(c, "HIDDEN");
        set_button_text(b, "Run Program");

        while (!isInputAvailable()) msleep(50);


        if (b_button()) {
            std::cout << "Running main program" << std::endl;
            PROPRIETARY::main();
        }
    }


    mav(0, 0);
    mav(1, 0);
    msleep(50);
    destruct();
    return 0;
}