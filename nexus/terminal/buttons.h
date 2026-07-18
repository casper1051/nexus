#ifndef NEX_BTN
#define NEX_BTN

#include <iostream>
#include <unistd.h>
#include <string>
#include <sys/select.h>
#include <cctype>

inline bool g_a_pressed = false;
inline bool g_b_pressed = false;
inline bool g_c_pressed = false;

inline bool isInputAvailable() {
    fd_set readfds;
    FD_ZERO(&readfds);
    FD_SET(0, &readfds);

    struct timeval timeout;
    timeout.tv_sec = 0;
    timeout.tv_usec = 0;

    return select(1, &readfds, NULL, NULL, &timeout) > 0;
}

inline void flushInputToState() {
    while (isInputAvailable()) {
        char incomingChar = 0;
        if (read(0, &incomingChar, 1) > 0) {
            if (incomingChar == 'A') g_a_pressed = true;
            else if (incomingChar == 'B') g_b_pressed = true;
            else if (incomingChar == 'C') g_c_pressed = true;
        } else {
            break;
        }
    }
}

inline void set_button_text(char button, const std::string& text) {
    char upperButton = std::toupper(static_cast<unsigned char>(button));
    if (upperButton == 'A') {
        std::cout << "[BUTTON A=" + text + "]\n" << std::flush;
    } 
    else if (upperButton == 'B') {
        std::cout << "[BUTTON B=" + text + "]\n" << std::flush;
    } 
    else if (upperButton == 'C') {
        std::cout << "[BUTTON C=" + text + "]\n" << std::flush;
    }
}

inline void clear_fb(){
    std::cout << "[queue-clear]" << std::endl << std::flush;
}

inline void fill(int r, int g, int _b){
    std::cout << "[fill r=" << r << " g=" << g << " b=" << _b << "]" << std::endl << std::flush;
}

inline void rect(int x, int y, int w, int h){
    std::cout << "[rect x=" << x<< " y=" << y << " w=" << w << " h=" << h << "]" << std::endl << std::flush;
}

inline void text(std::string text, int x, int y, int fontsize){
    std::cout << "[text x=" << x << " y=" << y << " fontsize=" << fontsize << " text=" << text << "]" << std::endl << std::flush;
}

inline bool a_button() {
    flushInputToState();
    if (g_a_pressed) {
        g_a_pressed = false;
        return true;
    }
    return false;
}

inline bool b_button() {
    flushInputToState();
    if (g_b_pressed) {
        g_b_pressed = false;
        return true;
    }
    return false;
}

inline bool c_button() {
    flushInputToState();
    if (g_c_pressed) {
        g_c_pressed = false;
        return true;
    }
    return false;
}

#endif