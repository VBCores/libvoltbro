#include "six_step_controller.h"
#if defined(HAL_TIM_MODULE_ENABLED) && defined(HAL_ADC_MODULE_ENABLED)

#define USE_CONTROL

void SixStepController::update() {
    if (!_is_on) {
        return;
    }
    inverter.update();

    // No valid Hall code selects the same phase twice. 000 and 111 have no mapping.
    DrivePhase first = DrivePhase::PHASE_A, second = DrivePhase::PHASE_A;
    step_to_phases(hall_sensor.get_step(), first, second);

    const float bus_voltage = inverter.get_busV();
    if (first == second || bus_voltage == 0.0F || !std::isfinite(bus_voltage) || full_pwm < 0) {
        stop();
        return;
    }

    // Keep the original truncation and clipping for every representable PWM value.
    const float requested = full_pwm / bus_voltage * target;
    if (!(requested > INT16_MIN - 1.0F && requested < INT16_MAX + 1.0F)) {
        stop();
        return;
    }
    auto new_pwm = static_cast<int16_t>(requested);

    const uint32_t MAX_PWM = full_pwm * 0.95F;
    if (((uint16_t)abs(new_pwm)) > MAX_PWM) {
        new_pwm = copysign(MAX_PWM, new_pwm);
    }

#ifndef USE_CONTROL
    local_pwm = 300;
#endif

    if (hall_sensor.is_inverted) {
        new_pwm = -new_pwm;
    }
    flow_direction(first, second, new_pwm);

    set_pwm();
}

void step_to_phases(EncoderStep step, DrivePhase& first, DrivePhase& second) {
    switch (step) {
        case EncoderStep::AB:
            first = DrivePhase::PHASE_A;
            second = DrivePhase::PHASE_B;
            break;
        case EncoderStep::AC:
            first = DrivePhase::PHASE_A;
            second = DrivePhase::PHASE_C;
            break;
        case EncoderStep::BC:
            first = DrivePhase::PHASE_B;
            second = DrivePhase::PHASE_C;
            break;
        case EncoderStep::BA:
            first = DrivePhase::PHASE_B;
            second = DrivePhase::PHASE_A;
            break;
        case EncoderStep::CA:
            first = DrivePhase::PHASE_C;
            second = DrivePhase::PHASE_A;
            break;
        case EncoderStep::CB:
            first = DrivePhase::PHASE_C;
            second = DrivePhase::PHASE_B;
            break;
    }
}

#endif
