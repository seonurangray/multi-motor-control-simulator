#pragma once

#include "control_loop.hpp"
#include "stm32g4xx_hal.h"

namespace motor::firmware::board {

void initialize();
void start_sampling();
void start_watchdog();
void feed_watchdog();
bool arm_pressed();
Sample sample(unsigned buffer_offset);
void complete_sample(const Output& output);
void disable_drive();
void clear_break();
[[noreturn]] void fatal();

struct Received {
    Transport link;
    Command command;
};

std::optional<Received> receive();
void acknowledge(const Received& received);
extern const Config control_config;

}  // namespace motor::firmware::board
