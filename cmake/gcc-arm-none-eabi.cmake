# ARM Cortex-M3 工具链文件 (STM32F103C8T6)
set(CMAKE_SYSTEM_NAME               Generic)
set(CMAKE_SYSTEM_PROCESSOR          arm)

set(CMAKE_C_COMPILER                arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER              arm-none-eabi-g++)
set(CMAKE_ASM_COMPILER              arm-none-eabi-gcc)
set(CMAKE_AR                        arm-none-eabi-ar)
set(CMAKE_OBJCOPY                   arm-none-eabi-objcopy)
set(CMAKE_OBJDUMP                   arm-none-eabi-objdump)
set(CMAKE_SIZE                      arm-none-eabi-size)

set(CMAKE_EXECUTABLE_SUFFIX_ASM     ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_C       ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_CXX     ".elf")

set(CMAKE_TRY_COMPILE_TARGET_TYPE   STATIC_LIBRARY)

# STM32F103C8T6: Cortex-M3
set(CPU_FLAGS    "-mcpu=cortex-m3 -mthumb")
set(FPU_FLAGS    "-mfloat-abi=soft")

set(COMMON_FLAGS "${CPU_FLAGS} ${FPU_FLAGS} -ffunction-sections -fdata-sections -fno-common -Wall")

set(CMAKE_C_FLAGS_INIT              "${COMMON_FLAGS}")
set(CMAKE_CXX_FLAGS_INIT            "${COMMON_FLAGS} -fno-exceptions -fno-rtti")
set(CMAKE_ASM_FLAGS_INIT            "${CPU_FLAGS} ${FPU_FLAGS}")
set(CMAKE_EXE_LINKER_FLAGS_INIT     "${CPU_FLAGS} ${FPU_FLAGS} -specs=nosys.specs -specs=nano.specs -Wl,--gc-sections -Wl,-Map=${CMAKE_PROJECT_NAME}.map")
