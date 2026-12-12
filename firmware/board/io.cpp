#include "board.hpp"
#include "profile.hpp"

#include <cmath>
#include <limits>

namespace motor::firmware::board {
namespace {

constexpr unsigned clock_hz = 160000000;
constexpr unsigned pwm_counts = clock_hz / sample_hz;
constexpr unsigned channels = 6;
constexpr auto dc_enable = GPIO_PIN_0;
constexpr auto step_enable = GPIO_PIN_1;
constexpr auto bldc_enable = GPIO_PIN_12;
constexpr auto dc_dir = GPIO_PIN_4;
constexpr auto step_dir = GPIO_PIN_5;
constexpr auto fault_pin = GPIO_PIN_12;

ADC_HandleTypeDef adc{};
DMA_HandleTypeDef dma{};
TIM_HandleTypeDef pwm{}, step{}, encoder{};
volatile std::uint16_t conversion[channels * 2]{};
std::uint16_t previous_encoder = 0;
unsigned encoder_interval = 0;
float dc_rpm = 0, previous_angle = 0, angle_rpm = 0;
bool have_angle = false, dc_forward = true;
unsigned dc_blanking = 0;
bool pwm_primed = false;
bool sample_completed = false;
bool sample_deadline_missed = false;
bool driver_trip = false;
std::optional<Mode> output_mode;

bool current_calibration_valid(float zero, float scale) {
    return zero >= 5.0F && zero <= 4090.0F && std::abs(scale) > 0.0F && std::abs(scale) <= 1.0F;
}

bool calibration_valid() {
    return calibration.bus_v_per_count > 0.0F && calibration.bus_v_per_count <= 1.0F
        && calibration.encoder_counts > 0 && calibration.encoder_counts <= 1000000
        && calibration.pole_pairs > 0 && calibration.pole_pairs <= 64
        && (calibration.encoder_sign == 1 || calibration.encoder_sign == -1)
        && (calibration.angle_sign == 1 || calibration.angle_sign == -1)
        && calibration.angle_min >= 5 && calibration.angle_max <= 4090
        && calibration.angle_max > calibration.angle_min
        && std::isfinite(calibration.electrical_zero)
        && current_calibration_valid(calibration.dc_zero, calibration.dc_a_per_count)
        && current_calibration_valid(calibration.step_zero, calibration.step_a_per_count)
        && current_calibration_valid(calibration.a_zero, calibration.a_a_per_count)
        && current_calibration_valid(calibration.b_zero, calibration.b_a_per_count);
}

bool duty_valid(float duty) { return duty >= 0.0F && duty <= 1.0F; }

float calibrated(std::uint16_t reading, float zero, float scale) {
    if (reading < 5 || reading > 4090 || scale == 0.0F) return std::numeric_limits<float>::quiet_NaN();
    return (static_cast<float>(reading) - zero) * scale;
}

void check(HAL_StatusTypeDef status) {
    if (status != HAL_OK) fatal();
}

void gpio(GPIO_TypeDef* port, std::uint32_t pins, std::uint32_t mode,
          std::uint32_t pull = GPIO_NOPULL, std::uint32_t af = 0) {
    GPIO_InitTypeDef init{};
    init.Pin = pins;
    init.Mode = mode;
    init.Pull = pull;
    init.Speed = GPIO_SPEED_FREQ_HIGH;
    init.Alternate = af;
    HAL_GPIO_Init(port, &init);
}

void clock_init() {
    check(HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST));
    RCC_OscInitTypeDef osc{};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_HSI;
    osc.HSEState = RCC_HSE_ON;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = RCC_PLLM_DIV6;
    osc.PLL.PLLN = 80;  // 24 MHz / 6 * 80 / 2 = 160 MHz.
    osc.PLL.PLLR = RCC_PLLR_DIV2;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = RCC_PLLQ_DIV4;
    check(HAL_RCC_OscConfig(&osc));
    RCC_ClkInitTypeDef clocks{};
    clocks.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK
                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clocks.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clocks.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clocks.APB1CLKDivider = RCC_HCLK_DIV1;
    clocks.APB2CLKDivider = RCC_HCLK_DIV1;
    check(HAL_RCC_ClockConfig(&clocks, FLASH_LATENCY_4));
    HAL_RCC_EnableCSS();
}

void init_pwm() {
    __HAL_RCC_TIM1_CLK_ENABLE();
    gpio(GPIOA, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_AF6_TIM1);
    gpio(GPIOB, fault_pin, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_AF6_TIM1);
    pwm.Instance = TIM1;
    pwm.Init.Period = pwm_counts - 1;
    pwm.Init.CounterMode = TIM_COUNTERMODE_UP;
    pwm.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    pwm.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    check(HAL_TIM_PWM_Init(&pwm));
    TIM_MasterConfigTypeDef trigger{};
    trigger.MasterOutputTrigger = TIM_TRGO_OC4REF;
    trigger.MasterOutputTrigger2 = TIM_TRGO2_RESET;
    trigger.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    check(HAL_TIMEx_MasterConfigSynchronization(&pwm, &trigger));
    TIM_OC_InitTypeDef channel{};
    channel.OCMode = TIM_OCMODE_PWM1;
    channel.OCPolarity = TIM_OCPOLARITY_HIGH;
    channel.OCIdleState = TIM_OCIDLESTATE_RESET;
    for (auto number : {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3}) {
        check(HAL_TIM_PWM_ConfigChannel(&pwm, &channel, number));
    }
    channel.OCMode = TIM_OCMODE_PWM2;
    channel.Pulse = pwm_counts / 2;
    check(HAL_TIM_PWM_ConfigChannel(&pwm, &channel, TIM_CHANNEL_4));

    TIMEx_BreakInputConfigTypeDef route{};
    route.Source = TIM_BREAKINPUTSOURCE_BKIN;
    route.Enable = TIM_BREAKINPUTSOURCE_ENABLE;
    route.Polarity = TIM_BREAKINPUTSOURCE_POLARITY_HIGH;
    check(HAL_TIMEx_ConfigBreakInput(&pwm, TIM_BREAKINPUT_BRK, &route));
    TIM_BreakDeadTimeConfigTypeDef protection{};
    protection.OffStateRunMode = TIM_OSSR_ENABLE;
    protection.OffStateIDLEMode = TIM_OSSI_ENABLE;
    protection.BreakState = TIM_BREAK_ENABLE;
    protection.BreakPolarity = TIM_BREAKPOLARITY_LOW;
    protection.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
    protection.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
    protection.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
    protection.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
    check(HAL_TIMEx_ConfigBreakDeadTime(&pwm, &protection));

    // Enable the channel comparators. MOE remains off until the controller permits drive.
    TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;
    // Keep break, update and ADC handling serialized at the same IRQ priority.
    HAL_NVIC_SetPriority(TIM1_BRK_TIM15_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(TIM1_BRK_TIM15_IRQn);
    HAL_NVIC_SetPriority(TIM1_UP_TIM16_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(TIM1_UP_TIM16_IRQn);
}

void init_step() {
    __HAL_RCC_TIM2_CLK_ENABLE();
    gpio(GPIOA, GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_AF1_TIM2);
    step.Instance = TIM2;
    step.Init.Prescaler = clock_hz / 1000000 - 1;
    step.Init.Period = 11;
    step.Init.CounterMode = TIM_COUNTERMODE_UP;
    check(HAL_TIM_PWM_Init(&step));
    TIM_OC_InitTypeDef channel{};
    channel.OCMode = TIM_OCMODE_PWM2;
    channel.OCPolarity = TIM_OCPOLARITY_HIGH;
    channel.Pulse = 5;  // Five microseconds of DIR setup, then a seven-microsecond STEP high pulse.
    check(HAL_TIM_PWM_ConfigChannel(&step, &channel, TIM_CHANNEL_1));
    TIM2->CR1 |= TIM_CR1_OPM;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CCER |= TIM_CCER_CC1E;
}

void init_encoder() {
    __HAL_RCC_TIM3_CLK_ENABLE();
    gpio(GPIOC, GPIO_PIN_6 | GPIO_PIN_7, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF2_TIM3);
    encoder.Instance = TIM3;
    encoder.Init.Period = 65535;
    encoder.Init.CounterMode = TIM_COUNTERMODE_UP;
    TIM_Encoder_InitTypeDef quadrature{};
    quadrature.EncoderMode = TIM_ENCODERMODE_TI12;
    quadrature.IC1Polarity = TIM_ICPOLARITY_RISING;
    quadrature.IC2Polarity = TIM_ICPOLARITY_RISING;
    quadrature.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    quadrature.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    quadrature.IC1Prescaler = TIM_ICPSC_DIV1;
    quadrature.IC2Prescaler = TIM_ICPSC_DIV1;
    quadrature.IC1Filter = quadrature.IC2Filter = 4;
    check(HAL_TIM_Encoder_Init(&encoder, &quadrature));
    check(HAL_TIM_Encoder_Start(&encoder, TIM_CHANNEL_ALL));
}

void init_adc() {
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_ADC12_CLK_ENABLE();
    gpio(GPIOC, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3, GPIO_MODE_ANALOG);
    gpio(GPIOA, GPIO_PIN_0 | GPIO_PIN_1, GPIO_MODE_ANALOG);

    dma.Instance = DMA1_Channel1;
    dma.Init.Request = DMA_REQUEST_ADC1;
    dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
    dma.Init.PeriphInc = DMA_PINC_DISABLE;
    dma.Init.MemInc = DMA_MINC_ENABLE;
    dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    dma.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    dma.Init.Mode = DMA_CIRCULAR;
    dma.Init.Priority = DMA_PRIORITY_HIGH;
    check(HAL_DMA_Init(&dma));
    adc.Instance = ADC1;
    __HAL_LINKDMA(&adc, DMA_Handle, dma);
    adc.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    adc.Init.Resolution = ADC_RESOLUTION_12B;
    adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    adc.Init.ScanConvMode = ADC_SCAN_ENABLE;
    adc.Init.EOCSelection = ADC_EOC_SEQ_CONV;
    adc.Init.NbrOfConversion = channels;
    adc.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T1_TRGO;
    adc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    adc.Init.DMAContinuousRequests = ENABLE;
    adc.Init.Overrun = ADC_OVR_DATA_PRESERVED;
    check(HAL_ADC_Init(&adc));

    const std::uint32_t inputs[]{ADC_CHANNEL_6, ADC_CHANNEL_7, ADC_CHANNEL_8,
                                 ADC_CHANNEL_9, ADC_CHANNEL_1, ADC_CHANNEL_2};
    const std::uint32_t ranks[]{ADC_REGULAR_RANK_1, ADC_REGULAR_RANK_2, ADC_REGULAR_RANK_3,
                                ADC_REGULAR_RANK_4, ADC_REGULAR_RANK_5, ADC_REGULAR_RANK_6};
    for (unsigned i = 0; i < channels; ++i) {
        ADC_ChannelConfTypeDef setting{};
        setting.Channel = inputs[i];
        setting.Rank = ranks[i];
        setting.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
        setting.SingleDiff = ADC_SINGLE_ENDED;
        setting.OffsetNumber = ADC_OFFSET_NONE;
        check(HAL_ADC_ConfigChannel(&adc, &setting));
    }
    check(HAL_ADCEx_Calibration_Start(&adc, ADC_SINGLE_ENDED));
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    HAL_NVIC_SetPriority(ADC1_2_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
}

void select_output(Mode mode) {
    if (output_mode == mode) return;
    disable_drive();
    output_mode = mode;
}

}  // namespace

const Config control_config = configured_control;

void initialize() {
    HAL_Init();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIOB->BSRR = (dc_enable | step_enable) << 16;
    GPIOC->BSRR = ((bldc_enable | step_dir) << 16) | dc_dir;
    gpio(GPIOB, dc_enable | step_enable, GPIO_MODE_OUTPUT_PP);
    gpio(GPIOC, bldc_enable | dc_dir | step_dir, GPIO_MODE_OUTPUT_PP);
    gpio(GPIOC, GPIO_PIN_8, GPIO_MODE_INPUT, GPIO_PULLUP);
    clock_init();
    init_pwm();
    init_step();
    init_encoder();
    init_adc();
}

void start_sampling() {
    check(HAL_ADC_Start_DMA(&adc, reinterpret_cast<std::uint32_t*>(
        const_cast<std::uint16_t*>(conversion)), channels * 2));
    __HAL_TIM_CLEAR_FLAG(&pwm, TIM_FLAG_UPDATE);
    __HAL_TIM_ENABLE_IT(&pwm, TIM_IT_UPDATE | TIM_IT_BREAK);
    __HAL_TIM_ENABLE(&pwm);
}

void start_watchdog() {
    IWDG->KR = 0xCCCC;
    IWDG->KR = 0x5555;
    IWDG->PR = IWDG_PRESCALER_16;
    IWDG->RLR = 199;  // Approximately 100 ms at 32 kHz LSI.
    while (IWDG->SR != 0) {}
    feed_watchdog();
}

void feed_watchdog() { IWDG->KR = 0xAAAA; }

bool arm_pressed() { return (GPIOC->IDR & GPIO_PIN_8) == 0; }

Sample sample(unsigned buffer_offset) {
    const auto* raw = conversion + buffer_offset;
    Sample result;
    result.bus_v = calibrated(raw[0], 0, calibration.bus_v_per_count);
    result.valid = calibration_valid() && std::isfinite(result.bus_v) && !sample_deadline_missed;
    result.driver_fault = driver_trip || (GPIOB->IDR & fault_pin) == 0
                       || (TIM1->SR & TIM_SR_BIF) != 0;
    result.dc_current = calibrated(raw[1], calibration.dc_zero, calibration.dc_a_per_count);
    result.step_current = calibrated(raw[5], calibration.step_zero, calibration.step_a_per_count);
    const auto a = calibrated(raw[2], calibration.a_zero, calibration.a_a_per_count);
    const auto b = calibrated(raw[3], calibration.b_zero, calibration.b_a_per_count);
    result.phase_current = {a, b, -a - b};

    if (++encoder_interval == 10) {
        encoder_interval = 0;
        const auto count = static_cast<std::uint16_t>(TIM3->CNT);
        const auto delta = static_cast<std::uint16_t>(count - previous_encoder);
        const int signed_delta = delta < 32768 ? delta : static_cast<int>(delta) - 65536;
        previous_encoder = count;
        if (calibration.encoder_counts > 0) {
            const float measured = (static_cast<float>(signed_delta * calibration.encoder_sign) * 60000.0F)
                                 / static_cast<float>(calibration.encoder_counts);
            dc_rpm += 0.20F * (measured - dc_rpm);
        }
    }
    const auto invalid = std::numeric_limits<float>::quiet_NaN();
    result.dc_rpm = calibration.encoder_counts > 0 ? dc_rpm : invalid;
    result.electrical_angle = result.bldc_rpm = invalid;
    constexpr float turn = static_cast<float>(2.0 * pi);
    if (calibration.angle_max > calibration.angle_min && calibration.pole_pairs > 0
        && raw[4] >= calibration.angle_min && raw[4] <= calibration.angle_max) {
        const float angle = static_cast<float>(calibration.angle_sign) * turn
                          * static_cast<float>(raw[4] - calibration.angle_min)
                          / static_cast<float>(calibration.angle_max - calibration.angle_min);
        if (have_angle) {
            float delta = angle - previous_angle;
            if (delta > turn * 0.5F) delta -= turn;
            if (delta < -turn * 0.5F) delta += turn;
            angle_rpm += 0.025F * (delta * (60.0F * sample_hz / turn) - angle_rpm);
        }
        have_angle = true;
        previous_angle = angle;
        result.electrical_angle = std::remainder(angle * static_cast<float>(calibration.pole_pairs)
                                              - calibration.electrical_zero, turn);
        result.bldc_rpm = angle_rpm;
    } else {
        have_angle = false;
        angle_rpm = 0;
    }
    return result;
}

void disable_drive() {
    GPIOB->BSRR = (dc_enable | step_enable) << 16;
    GPIOC->BSRR = bldc_enable << 16;
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = 0;
    TIM2->CR1 &= ~TIM_CR1_CEN;
    TIM2->CNT = 0;
    output_mode.reset();
    pwm_primed = false;
    dc_blanking = 0;
}

void clear_break() {
    sample_deadline_missed = false;
    if ((GPIOB->IDR & fault_pin) != 0) {
        __HAL_TIM_CLEAR_FLAG(&pwm, TIM_FLAG_BREAK);
        driver_trip = false;
        __HAL_TIM_ENABLE_IT(&pwm, TIM_IT_BREAK);
    }
}

void complete_sample(const Output& output) {
    sample_completed = true;
    if ((TIM1->SR & TIM_SR_UIF) != 0) sample_deadline_missed = true;
    if (sample_deadline_missed || driver_trip) {
        disable_drive();
        return;
    }
    if (!output.enabled || (GPIOB->IDR & fault_pin) == 0 || (TIM1->SR & TIM_SR_BIF) != 0) {
        disable_drive();
        return;
    }
    if ((output.mode == Mode::dc && !duty_valid(output.dc_duty))
        || (output.mode == Mode::bldc && !std::all_of(output.phase_duty.begin(), output.phase_duty.end(), duty_valid))) {
        sample_deadline_missed = true;
        disable_drive();
        return;
    }
    select_output(output.mode);
    switch (output.mode) {
        case Mode::dc:
            if (dc_forward != output.dc_forward) {
                GPIOB->BSRR = dc_enable << 16;
                TIM1->CCR1 = 0;
                dc_forward = output.dc_forward;
                HAL_GPIO_WritePin(GPIOC, dc_dir, dc_forward ? GPIO_PIN_SET : GPIO_PIN_RESET);
                dc_blanking = 2;
            }
            if (dc_blanking > 0) {
                --dc_blanking;
                return;
            }
            TIM1->CCR1 = static_cast<std::uint32_t>(output.dc_duty * pwm_counts);
            TIM1->BDTR |= TIM_BDTR_MOE;
            GPIOB->BSRR = dc_enable;
            break;
        case Mode::stepper:
            GPIOB->BSRR = step_enable;
            if (output.step_pulse) {
                HAL_GPIO_WritePin(GPIOC, step_dir, output.step_forward ? GPIO_PIN_SET : GPIO_PIN_RESET);
                TIM2->CNT = 0;
                TIM2->CR1 |= TIM_CR1_CEN;
            }
            break;
        case Mode::bldc:
            TIM1->CCR1 = static_cast<std::uint32_t>(output.phase_duty[0] * pwm_counts);
            TIM1->CCR2 = static_cast<std::uint32_t>(output.phase_duty[1] * pwm_counts);
            TIM1->CCR3 = static_cast<std::uint32_t>(output.phase_duty[2] * pwm_counts);
            if (!pwm_primed) {
                pwm_primed = true;
                return;
            }
            TIM1->BDTR |= TIM_BDTR_MOE;
            GPIOC->BSRR = bldc_enable;
            break;
    }
}

[[noreturn]] void fatal() {
    __disable_irq();
    disable_drive();
    while (true) __WFI();
}

extern "C" void DMA1_Channel1_IRQHandler() { HAL_DMA_IRQHandler(&dma); }
extern "C" void ADC1_2_IRQHandler() { HAL_ADC_IRQHandler(&adc); }

extern "C" void TIM1_UP_TIM16_IRQHandler() {
    __HAL_TIM_CLEAR_FLAG(&pwm, TIM_FLAG_UPDATE);
    if (!sample_completed) {
        sample_deadline_missed = true;
        disable_drive();
    }
    sample_completed = false;
}

extern "C" void TIM1_BRK_TIM15_IRQHandler() {
    __HAL_TIM_DISABLE_IT(&pwm, TIM_IT_BREAK);
    __HAL_TIM_CLEAR_FLAG(&pwm, TIM_FLAG_BREAK);
    driver_trip = true;
    disable_drive();
}

}  // namespace motor::firmware::board
