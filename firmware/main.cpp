#include "board/board.hpp"
#include "board/communication.hpp"
#include "FreeRTOS.h"
#include "task.h"

namespace {
using namespace motor;
using namespace motor::firmware;
using namespace motor::firmware::board;

Controller controller(control_config);
std::optional<Received> pending;
std::optional<Received> acknowledged;
std::optional<Transport> active_link;
volatile bool local_action_requested = false;
volatile std::uint32_t samples = 0;
StaticTask_t service_control;
StackType_t service_stack[512];
StaticTask_t idle_control;
StackType_t idle_stack[configMINIMAL_STACK_SIZE];

void process_sample(unsigned offset) {
    static bool first_scan = true;
    if (first_scan) {
        // ES0431: the first conversion after calibration may be incorrect.
        first_scan = false;
        complete_sample(Output{});
        return;
    }
    if (local_action_requested) clear_break();
    const Sample input = sample(offset);
    if (local_action_requested) {
        local_action_requested = false;
        pending.reset();
        acknowledged.reset();
        active_link.reset();
        controller.local_action(input);
    } else if (pending) {
        if (!active_link || *active_link == pending->link) {
            if (controller.accept(pending->command)) {
                active_link = pending->link;
                acknowledged = pending;
            }
        }
        pending.reset();
    }
    complete_sample(controller.tick(input));
    ++samples;
}

void service(void*) {
    board::start_watchdog();
    board::start_sampling();
    auto last_switch_change = xTaskGetTickCount();
    std::uint32_t previous_samples = 0;
    auto previous_progress = last_switch_change;
    bool last_reading = board::arm_pressed();
    bool flush_after_action = false;
    bool stable_state = true;  // A held switch at power-up must be released before arming.
    for (;;) {
        const bool reading = board::arm_pressed();
        const auto switch_tick = xTaskGetTickCount();
        if (reading != last_reading) {
            last_switch_change = switch_tick;
            last_reading = reading;
        }
        const bool stable = switch_tick - last_switch_change >= pdMS_TO_TICKS(25);
        const bool press = stable && reading && !stable_state;
        if (stable) stable_state = reading;

        std::optional<Received> frame;
        if (press) {
            taskENTER_CRITICAL();
            local_action_requested = true;
            pending.reset();
            taskEXIT_CRITICAL();
            flush_after_action = true;
        } else if (flush_after_action) {
            if (!local_action_requested) {
                board::discard_received();
                flush_after_action = false;
            }
        } else {
            frame = board::receive();
        }
        taskENTER_CRITICAL();
        if (frame && !pending) pending = frame;
        const auto reply = acknowledged;
        acknowledged.reset();
        taskEXIT_CRITICAL();
        if (reply) board::acknowledge(*reply);

        const auto current = samples;
        const auto now = xTaskGetTickCount();
        if (current != previous_samples) {
            board::feed_watchdog();
            previous_samples = current;
            previous_progress = now;
        } else if (now - previous_progress >= pdMS_TO_TICKS(3)) {
            taskENTER_CRITICAL();
            controller.trip(StopReason::sensor);
            board::disable_drive();
            taskEXIT_CRITICAL();
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

}  // namespace

extern "C" void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef*) { process_sample(0); }
extern "C" void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef*) { process_sample(6); }
extern "C" void HAL_ADC_ErrorCallback(ADC_HandleTypeDef*) { motor::firmware::board::fatal(); }
extern "C" void xPortSysTickHandler();

extern "C" void SysTick_Handler() {
    HAL_IncTick();
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) xPortSysTickHandler();
}

extern "C" void vApplicationGetIdleTaskMemory(StaticTask_t** control, StackType_t** stack, uint32_t* size) {
    *control = &idle_control;
    *stack = idle_stack;
    *size = configMINIMAL_STACK_SIZE;
}

extern "C" void vApplicationStackOverflowHook(TaskHandle_t, char*) { motor::firmware::board::fatal(); }
extern "C" void firmware_assert_failed() { motor::firmware::board::fatal(); }
extern "C" void NMI_Handler() { motor::firmware::board::fatal(); }
extern "C" void HardFault_Handler() { motor::firmware::board::fatal(); }
extern "C" void MemManage_Handler() { motor::firmware::board::fatal(); }
extern "C" void BusFault_Handler() { motor::firmware::board::fatal(); }
extern "C" void UsageFault_Handler() { motor::firmware::board::fatal(); }

int main() {
    motor::firmware::board::initialize();
    motor::firmware::board::initialize_communication();
    xTaskCreateStatic(service, "motor-io", 512, nullptr, 2, service_stack, &service_control);
    vTaskStartScheduler();
    motor::firmware::board::fatal();
}
