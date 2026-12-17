#if defined(STM32G4) || defined(STM32_G)
#include "stm32g4xx_hal.h"
#if defined(HAL_TIM_MODULE_ENABLED) && defined(HAL_ADC_MODULE_ENABLED) && \
    defined(HAL_CORDIC_MODULE_ENABLED)

#include "foc.hpp"

#include <memory>
#include <new>
#include <span>
#include "arm_math.h"
#include "main.h"

#include "voltbro/math/transform.hpp"

#ifdef DEBUG
static volatile float current_target_angle = 0;
static volatile encoder_data current_encoder_value = 0;
#endif

void FOC::set_windings_calibration(float target_angle) {
#ifdef DEBUG
    current_target_angle = target_angle;
#endif
    float s = arm_sin_f32(target_angle);
    float c = arm_cos_f32(target_angle);

    float DVA, DVB, DVC;

    // inverse dq0 transform on voltages
    abc(s, c, -drive_info.calibration_voltage, 0, &DVA, &DVB, &DVC);

    DQs[0] = 1000 + (int16_t)(1000.0F * DVA);
    DQs[1] = 1000 + (int16_t)(1000.0F * DVB);
    DQs[2] = 1000 + (int16_t)(1000.0F * DVC);

    set_pwm();
}

template <class Container, size_t N>
class CircularArray {
private:
    Container* container_ptr;

    size_t normalize_index(int idx) const {
        int normalized = idx % static_cast<int>(N);
        if (normalized < 0) {
            normalized += N;
        }
        return static_cast<size_t>(normalized);
    }

public:
    CircularArray(Container* container_ptr) : container_ptr(container_ptr) {}

    typename Container::value_type& operator[](int idx) {
        return (*container_ptr)[normalize_index(idx)];
    }

    const typename Container::value_type& operator[](int idx) const {
        return (*container_ptr)[normalize_index(idx)];
    }

    const Container* get_container() const { return container_ptr; }
};

// NOTE: caller has to GUARANTEE that calculations_buffer is AT LEAST (CALIBRATION_BUFF_SIZE + 1) *
// sizeof(int) bytes long
[[gnu::optimize("Os")]] bool FOC::calibrate(
    CalibrationData& calibration_data,
    std::byte* additional_buffer,
    size_t buffer_size,
    void (*progress)(int done, int total),
    bool (*can_continue)()
) {
    int completed = 0;
    constexpr int total = 10;
    auto stage_done = [&]() {
        if (progress) {
            progress(++completed, total);
        }
    };
    (void)set_voltage_point(0.0F);
    volatile struct CalibrationStats {
        int soft_gaps_n = 0;
        int hard_gaps_n = 0;
        float average_fwd_bwd_discrepancy = 0;
        float max_fwd_bwd_discrepancy = 0;
        float average_electric_discrepancy = 0;
    } processing_stats{};

    auto zero_pwm = [this]() {
        DQs[0] = 0;
        DQs[1] = 0;
        DQs[2] = 0;
        set_pwm();
    };
    const int ppairs = drive_info.common.ppairs;
    const int samples_count = ppairs * 2;
    void* scratch = additional_buffer;
    size_t available = buffer_size;
    if (ppairs == 0 || encoder.CPR == 0 || !scratch ||
        !std::align(
            alignof(mutable_calibration_array_t),
            sizeof(mutable_calibration_array_t),
            scratch,
            available
        )) {
        zero_pwm();
        return false;
    }

    // Check `can_continue` before each energized step and at most every 10 ms during its wait.
    auto set_electric_angle = [this, can_continue](float angle, uint32_t delay = 20) {
        if (can_continue && !can_continue()) {
            stop();
            return false;
        }
        set_windings_calibration(angle);
        while (delay > 0) {
            const uint32_t interval = std::min<uint32_t>(delay, 10U);
            HAL_Delay(interval);
            delay -= interval;
            if (can_continue && !can_continue()) {
                stop();
                return false;
            }
        }
        for (int i = 0; i < 5; i++) {
            update_angle();
        }
        return true;
    };

    // Sanity check: quarter mechanical turn forward (open-loop)
    {
        const float elec_step = 0.5F;
        const float end_angle =
            TWO_PI * (float)drive_info.common.ppairs * drive_info.common.gear_ratio / 4;
        float ang = 0.0F;
        while (ang < end_angle) {
            if (!set_electric_angle(ang, 10)) {
                return false;
            }
            ang += elec_step;
        }
    }
    stage_done();

    // #pragma region Electrical Offset
    // Two samples per pole pair in each pass. The reverse sweep reuses this storage later.
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory) -- Storage belongs to the caller.
    auto* bwd_calibration_array = new (scratch) mutable_calibration_array_t;
    static_assert(4 * UINT8_MAX <= CALIBRATION_BUFF_SIZE);
    const auto samples = std::span(*bwd_calibration_array);
    auto offset_samples = samples.first(samples_count);
    auto verification_samples = samples.subspan(samples_count, samples_count);

    auto get_circular_error = [](int meas, int expected, int cycle_len) {
        int diff = meas - expected;
        while (diff > (cycle_len / 2)) {
            diff -= cycle_len;
        }
        while (diff < (-cycle_len / 2)) {
            diff += cycle_len;
        }
        return diff;
    };
    auto return_to_zero = [this, &ppairs, &set_electric_angle, &get_circular_error, &zero_pwm]() {
        float angle = 0.0F;
        if (!set_electric_angle(angle, 100)) {
            return false;
        }

        float step = ppairs * TWO_PI / 4000.0F;
        if (raw_rotor_angle < (encoder.CPR / 2.0F)) {
            step = -step;
        }
        int attempts = 0;
        while (abs(get_circular_error(encoder.get_value(), 0, encoder.CPR)) > (encoder.CPR / 1000)
        ) {
            if (++attempts > 8000) {
                zero_pwm();
                Error_Handler();
            }
            angle += step;
            if (!set_electric_angle(angle, 5)) {
                return false;
            }
        }
        if (!set_electric_angle(0.0F, 100)) {
            return false;
        }

        return true;
    };

    const int ppair_step_counts = 50;
    const int encoder_steps_per_pair = encoder.CPR / ppairs;
    const float ppair_step = TWO_PI / ppair_step_counts;
    const int overshoot_steps = 4;

    auto offset_calibration_pass = [&](std::span<int> offset_array,
                                       int offset) -> std::optional<int> {
        // Undershoot at the start to avoid hysteresis then roll forward a bit
        for (int j = 1; j < overshoot_steps; j++) {
            if (!set_electric_angle(0 - ppair_step * j)) {
                return std::nullopt;
            }
        }
        for (int j = overshoot_steps; j >= 1; j--) {
            if (!set_electric_angle(0 - ppair_step * j)) {
                return std::nullopt;
            }
        }

        for (int i = 0; i < ppairs; i++) {
            const float local_zero_point = TWO_PI * i;
            if (!set_electric_angle(local_zero_point)) {
                return std::nullopt;
            }

            int expected_value = encoder_steps_per_pair * i;
            int current_value = int(encoder.get_value()) - offset;
            int current_offset = get_circular_error(current_value, expected_value, encoder.CPR);
            offset_array[i] = current_offset;

            for (int j = 0; j < ppair_step_counts; j++) {
                if (!set_electric_angle(local_zero_point + ppair_step * (j + 1))) {
                    return std::nullopt;
                }
            }
        }
        stage_done();

        // Overshoot at the end to avoid hysteresis then roll back a bit
        for (int j = 1; j < overshoot_steps; j++) {
            if (!set_electric_angle(TWO_PI * ppairs + ppair_step * j)) {
                return std::nullopt;
            }
        }
        for (int j = overshoot_steps; j >= 1; j--) {
            if (!set_electric_angle(TWO_PI * ppairs + ppair_step * j)) {
                return std::nullopt;
            }
        }

        for (int i = ppairs - 1; i >= 0; i--) {
            const float local_zero_point = TWO_PI * (i + 1);
            if (!set_electric_angle(local_zero_point)) {
                return std::nullopt;
            }

            int expected_value = encoder_steps_per_pair * (i + 1);
            int current_value = int(encoder.get_value()) - offset;
            int current_offset = get_circular_error(current_value, expected_value, encoder.CPR);
            offset_array[samples_count - i - 1] = current_offset;

            for (int j = 0; j < ppair_step_counts; j++) {
                if (!set_electric_angle(local_zero_point - ppair_step * (j + 1))) {
                    return std::nullopt;
                }
            }
        }
        stage_done();

        int offset_sum = 0;
        for (auto& sample : offset_samples) {
            offset_sum += sample;
        }
        return offset_sum / samples_count;
    };

    if (!return_to_zero()) {
        return false;
    }
    stage_done();
    const auto offset = offset_calibration_pass(offset_samples, 0);
    if (!offset) {
        return false;
    }
    const int average_offset = *offset;
    calibration_data.meas_elec_offset = average_offset;

    if (!return_to_zero()) {
        return false;
    }
    stage_done();
    const auto discrepancy = offset_calibration_pass(verification_samples, average_offset);
    if (!discrepancy) {
        return false;
    }
    processing_stats.average_electric_discrepancy = *discrepancy;
    for (auto sample : verification_samples) {
        if (abs(sample) > (encoder_steps_per_pair / 10)) {
            zero_pwm();
            Error_Handler();  // Calibration failed
        }
    }
    // #pragma endregion

    if (!return_to_zero()) {
        return false;
    }
    stage_done();

    // #pragma region Curve Sampling
    auto* fwd_calibration_array = &calibration_data.calibration_array;
    const int SENTINEL_EMPTY = 0x7FFFFFFF;
    for (auto& array : {fwd_calibration_array, bwd_calibration_array}) {
        array->fill(SENTINEL_EMPTY);
    }

    const float electrical_span = (float)ppairs * TWO_PI;
    const float electric_angle_delta =
        electrical_span / (float)calibration_data.calibration_array.size();
    float encoder_steps_in_electrical_radian = (float)encoder.CPR / (ppairs * TWO_PI);

    auto sample_point = [&](std::array<int, CALIBRATION_BUFF_SIZE>* arr, float angle_target) {
        if (!set_electric_angle(angle_target, 5)) {
            return false;
        }

        int expected_value = (int)roundf(angle_target * encoder_steps_in_electrical_radian);
        int offset_encoder_value = static_cast<int>(encoder.get_value()) - average_offset;
        while (offset_encoder_value < 0) {
            offset_encoder_value += encoder.CPR;
        }
        while (offset_encoder_value >= encoder.CPR) {
            offset_encoder_value -= encoder.CPR;
        }

        auto idx = static_cast<size_t>(offset_encoder_value >> 3);
        if (idx >= arr->size()) {
            Error_Handler();  // Should never happen if buffer size is correct
        }

        (*arr)[idx] = get_circular_error(offset_encoder_value, expected_value, encoder.CPR);
        return true;
    };

    // Undershoot at the start to avoid hysteresis then roll forward a bit
    for (int j = 1; j < overshoot_steps; j++) {
        if (!set_electric_angle(0 - ppair_step * j)) {
            return false;
        }
    }
    for (int j = overshoot_steps; j >= 1; j--) {
        if (!set_electric_angle(0 - ppair_step * j)) {
            return false;
        }
    }
    float electric_angle = 0;
    while (electric_angle < electrical_span) {
        if (!sample_point(fwd_calibration_array, electric_angle)) {
            return false;
        }
        electric_angle += electric_angle_delta;
    }
    stage_done();

    // Overshoot at the end to avoid hysteresis then roll back a bit
    for (int j = 1; j < overshoot_steps; j++) {
        if (!set_electric_angle(electrical_span + ppair_step * j)) {
            return false;
        }
    }
    for (int j = overshoot_steps; j >= 1; j--) {
        if (!set_electric_angle(electrical_span + ppair_step * j)) {
            return false;
        }
    }
    electric_angle = electrical_span;
    while (electric_angle > 0) {
        if (!sample_point(bwd_calibration_array, electric_angle)) {
            return false;
        }
        electric_angle -= electric_angle_delta;
    }
    stage_done();

    zero_pwm();

    // Start post-processing
    CircularArray<mutable_calibration_array_t, CALIBRATION_BUFF_SIZE> final_array(
        fwd_calibration_array
    );

    // 1. Merge arrays
    // NOTE: fwd_calibration_array and final_array is the same underlying memory, so be careful!
    //       BUT final_array is CircularArray wrapper, so for calculations we will use it
    int total_discrepancy = 0;
    int discrepancy_counter = 0;
    for (size_t i = 0; i < fwd_calibration_array->size(); i++) {
        int fwd = (*fwd_calibration_array)[i];
        int bwd = (*bwd_calibration_array)[i];

        if (fwd != SENTINEL_EMPTY && bwd != SENTINEL_EMPTY) {
            final_array[i] = (fwd + bwd) / 2;
            discrepancy_counter += 1;
            int current_discrepancy = abs(fwd - bwd);
            total_discrepancy += current_discrepancy;
            if (current_discrepancy > processing_stats.max_fwd_bwd_discrepancy) {
                processing_stats.max_fwd_bwd_discrepancy = current_discrepancy;
            }
        } else if (fwd != SENTINEL_EMPTY) {
            final_array[i] = fwd;
            // Here and further: <'++'/'+='/... expression of 'volatile'-qualified type is
            // deprecated> - C++20
            processing_stats.soft_gaps_n = processing_stats.soft_gaps_n + 1;
        } else if (bwd != SENTINEL_EMPTY) {
            final_array[i] = bwd;
            processing_stats.soft_gaps_n = processing_stats.soft_gaps_n + 1;
        } else {
            final_array[i] = SENTINEL_EMPTY;  // Still a gap, mark for later
            processing_stats.hard_gaps_n = processing_stats.hard_gaps_n + 1;
        }
    }
    processing_stats.average_fwd_bwd_discrepancy =
        discrepancy_counter ? (float)total_discrepancy / discrepancy_counter : 0.0F;

    // 2. Combined gap filling and smoothing
    // Copy raw merged array to temp source buffer
    (*bwd_calibration_array) = *final_array.get_container();
    const CircularArray<calibration_array_t, CALIBRATION_BUFF_SIZE> src(bwd_calibration_array);

    constexpr int TAPS = 9;
    constexpr int BLOCK = 16;
    constexpr int DELAY = (TAPS - 1) / 2;

    static const float32_t FIR_COEFFS[TAPS] =
        {0.04F, 0.09F, 0.15F, 0.22F, 0.25F, 0.22F, 0.15F, 0.09F, 0.04F};

    static float32_t fir_state_sig[TAPS + BLOCK - 1];
    static float32_t fir_state_mask[TAPS + BLOCK - 1];

    static float32_t block_in_sig[BLOCK];
    static float32_t block_in_mask[BLOCK];
    static float32_t block_out_sig[BLOCK];
    static float32_t block_out_mask[BLOCK];

    arm_fir_instance_f32 fir_sig;
    arm_fir_instance_f32 fir_mask;

    arm_fir_init_f32(&fir_sig, TAPS, (float32_t*)FIR_COEFFS, fir_state_sig, BLOCK);
    arm_fir_init_f32(&fir_mask, TAPS, (float32_t*)FIR_COEFFS, fir_state_mask, BLOCK);

    // Prime FIR state with circular pre-roll
    for (int i = 0; i < TAPS - 1; i++) {
        int idx = -((TAPS - 1) - i) + DELAY;
        float v = (src[idx] == SENTINEL_EMPTY) ? 0.0F : (float32_t)src[idx];
        float m = (src[idx] == SENTINEL_EMPTY) ? 0.0F : 1.0F;
        fir_state_sig[i] = v;
        fir_state_mask[i] = m;
    }

    for (size_t b = 0; b < CALIBRATION_BUFF_SIZE; b += BLOCK) {
        for (size_t i = 0; i < BLOCK; i++) {
            size_t idx = b + i + DELAY;

            float32_t v = (src[idx] == SENTINEL_EMPTY) ? 0.0F : (float32_t)src[idx];
            float32_t m = (src[idx] == SENTINEL_EMPTY) ? 0.0F : 1.0F;

            block_in_sig[i] = v;
            block_in_mask[i] = m;
        }

        arm_fir_f32(&fir_sig, block_in_sig, block_out_sig, BLOCK);
        arm_fir_f32(&fir_mask, block_in_mask, block_out_mask, BLOCK);

        for (size_t i = 0; i < BLOCK; i++) {
            size_t idx = b + i;
            if (idx >= CALIBRATION_BUFF_SIZE) {
                break;
            }

            float norm = block_out_mask[i];

            if (norm > 0.001F) {
                final_array[idx] = (int)roundf(block_out_sig[i] / norm);
            } else {
                // fallback (should not happen)
                final_array[idx] = 0;
                Error_Handler();
            }
        }
    }

    // #pragma endregion

    memset(additional_buffer, 0, buffer_size);
    // NOLINTNEXTLINE(hicpp-no-assembler) -- Breakpoint after clearing the scratch buffer.
    asm volatile("nop");
    if (can_continue && !can_continue()) {
        stop();
        return false;
    }
    return true;
}

#endif
#endif
