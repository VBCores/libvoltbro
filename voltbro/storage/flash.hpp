#pragma once

#if defined(STM32G4) || defined(STM32_G)

#include "stm32g4xx_hal.h"

#ifdef HAL_FLASH_MODULE_ENABLED

#include <cstdint>
#include <cstring>

class FlashStorage {
    const uint32_t bank;
    const std::uintptr_t bank_end;
    const uint32_t pages_per_bank;
    const uint32_t page_size;

    uint32_t pages_for(size_t size) const { return size / page_size + (size % page_size != 0U); }

    const void* record_start(uint32_t pages) const {
        // NOLINTNEXTLINE(performance-no-int-to-ptr) -- Flash is memory-mapped at this address.
        return reinterpret_cast<const void*>(bank_end - pages * page_size);
    }

public:
    // bank_end is the end-exclusive address of the bank as mapped by the application.
    // The linker must keep the trailing pages used here clear of the firmware.
    FlashStorage(
        uint32_t bank,
        std::uintptr_t bank_end,
        uint32_t pages_per_bank,
        uint32_t page_size = FLASH_PAGE_SIZE
    )
        : bank(bank), bank_end(bank_end), pages_per_bank(pages_per_bank), page_size(page_size) {}

    // The configuration record starts at logical address zero, at the end of internal Flash.
    template <class T>
    HAL_StatusTypeDef read(T* value, uint16_t address) {
        if (address != 0U || page_size == 0U) {
            return HAL_ERROR;
        }
        const auto pages = pages_for(sizeof(T));
        if (pages > pages_per_bank) {
            return HAL_ERROR;
        }
        std::memcpy(value, record_start(pages), sizeof(T));
        return HAL_OK;
    }

    template <class T>
    HAL_StatusTypeDef write(T* value, uint16_t address) {
        if (address != 0U || page_size == 0U) {
            return HAL_ERROR;
        }
        const auto pages = pages_for(sizeof(T));
        if (pages > pages_per_bank) {
            return HAL_ERROR;
        }
        const auto* start = record_start(pages);
        if (std::memcmp(start, value, sizeof(T)) == 0) {
            return HAL_OK;
        }
        if (HAL_FLASH_Unlock() != HAL_OK) {
            return HAL_ERROR;
        }

        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
        FLASH_EraseInitTypeDef erase{};
        erase.TypeErase = FLASH_TYPEERASE_PAGES;
        erase.Banks = bank;
        erase.Page = pages_per_bank - pages;
        erase.NbPages = pages;
        uint32_t page_error = 0;
        auto result = HAL_FLASHEx_Erase(&erase, &page_error);

        // Put the first double word last so a record with its validity marker there
        // is not accepted if programming is interrupted.
        static_assert(sizeof(T) % sizeof(uint64_t) == 0);
        const auto* bytes = reinterpret_cast<const uint8_t*>(value);
        for (size_t remaining = sizeof(T); remaining != 0 && result == HAL_OK;
             remaining -= sizeof(uint64_t)) {
            const size_t offset = remaining - sizeof(uint64_t);
            uint64_t word{};
            // The offset stays within the object representation.
            // NOLINTNEXTLINE(cppcoreguidelines-pro-bounds-pointer-arithmetic)
            std::memcpy(&word, bytes + offset, sizeof(word));
            result = HAL_FLASH_Program(
                FLASH_TYPEPROGRAM_DOUBLEWORD,
                reinterpret_cast<std::uintptr_t>(start) + offset,
                word
            );
        }
        const auto lock_result = HAL_FLASH_Lock();
        return result == HAL_OK && lock_result == HAL_OK &&
                       std::memcmp(start, value, sizeof(T)) == 0
                   ? HAL_OK
                   : HAL_ERROR;
    }
};

#endif  // HAL_FLASH_MODULE_ENABLED
#endif  // STM32G4 || STM32_G
