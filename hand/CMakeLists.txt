cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#





# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME hand)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})





# 1. 强制指定内核和硬件双精度 FPU 编译选项
add_compile_options(
    -mcpu=cortex-m7
    -mthumb
    -mfpu=fpv5-d16   
    -mfloat-abi=hard    # 启用硬浮点传递参数（直接使用FPU寄存器s0-s15/d0-d7）
    -Ofast              # 开启最高速度优化，并允许激进的代数优化（如自动生成显式MAC指令）
    -fno-common
    -ffunction-sections
    -fdata-sections
)








# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/master_processing.c
    Core/Src/cartesian_interpolation.c
    Core/Src/kinematics_v4.c
    Core/Src/safety_check.c
    Core/Src/joint_space_filter.c
    Core/Src/motor_comm_drive.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)




# ------------------------------------------------------------------------
# USER CONFIG: 针对 STM32H743 的硬件 FPU 与编译优化配置
# ------------------------------------------------------------------------



# 2. 链接选项（至关重要！链接时必须带上同样的FPU参数，否则会报 VFP register arguments 冲突错误）
add_link_options(
    -mcpu=cortex-m7
    -mthumb
    -mfpu=fpv5-d16
    -mfloat-abi=hard
    -specs=nano.specs
    -Wl,--gc-sections   # 自动移除未使用的函数，进一步压缩固件体积
)