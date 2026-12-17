ifeq ($(shell uname -s),Darwin)
LLVM ?= $(shell brew --prefix llvm@18)
FORMAT ?= $(LLVM)/bin/clang-format
TIDY ?= $(LLVM)/bin/clang-tidy
endif
FORMAT ?= clang-format-18
TIDY ?= clang-tidy-18

# VBDrive provides the ARM toolchain file, HAL configuration and CMSIS.
STM32_PROJECT ?= ../..
# VBDrive recursively includes all .c and .cpp files under Drivers/libvoltbro.
BUILD_DIR ?= $(STM32_PROJECT)/build/libvoltbro
SOURCES := $(shell find voltbro -type f -name '*.cpp' | sort)
HEADERS := $(shell find voltbro -type f \( -name '*.h' -o -name '*.hpp' -o -name '*.tpp' \) | sort)
PROJECT_FILES := $(SOURCES) $(HEADERS)

# Use the target's libstdc++ and newlib, leaving compiler builtins to Clang.
ARM_INCLUDES = $(shell arm-none-eabi-g++ -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
	-E -x c++ -v /dev/null 2>&1 | awk '/^ .*\/arm-none-eabi\/include/ {print "--extra-arg=-isystem" $$1}')
TIDY_FLAGS := --config-file=.clang-tidy --warnings-as-errors='*' --header-filter='(^|/)voltbro/'

.PHONY: help format format-check lint validate docs host-docs build

help:  ## Показать список команд
	@awk -F ':.*## ' '/^[a-z-]+:.*## / {printf "%-16s %s\n", $$1, $$2}' $(MAKEFILE_LIST)

format:  ## Отформатировать код
	$(FORMAT) -i $(PROJECT_FILES)

format-check:  ## Проверить форматирование без изменения файлов
	$(FORMAT) --dry-run --Werror $(PROJECT_FILES)

lint: build  ## Проверить исходники и заголовки с clang-tidy
	printf '#include "%s"\n' $(HEADERS) > "$(BUILD_DIR)/headers.cpp"
	$(TIDY) $(TIDY_FLAGS) --extra-arg=--target=arm-none-eabi $(ARM_INCLUDES) \
		-p "$(BUILD_DIR)" $(SOURCES) "$(BUILD_DIR)/headers.cpp"

validate: format-check lint  ## Проверить форматирование и код

docs: export SPHINXBUILD ?= $(if $(shell command -v sphinx-build),sphinx-build,uv run --with-requirements requirements.txt sphinx-build)
docs:  ## Собрать документацию
	$(MAKE) -C docs html

host-docs: docs  ## Открыть локальный сервер документации на порту 8000
	python3 -m http.server 8000 --bind 127.0.0.1 --directory docs/_build/html

build:  ## Собрать библиотеку для STM32G431 и создать compile_commands.json
	cmake -S . -B "$(BUILD_DIR)" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
		-DCMAKE_TOOLCHAIN_FILE="$(abspath $(STM32_PROJECT))/cmake/gcc-arm-none-eabi.cmake" \
		-DSTM32_PROJECT="$(abspath $(STM32_PROJECT))"
	cmake --build "$(BUILD_DIR)"
