# cmake_minimum_required：指定本工程要求的CMake最低版本
# 3.16是比较稳妥基线，支持C++17、FetchContent、交叉编译相关特性
cmake_minimum_required(VERSION 3.16)

# project：定义项目名称、支持的编程语言
# LANGUAGES CXX：本项目只使用C++，不启用C语言编译器
# 项目名：Robot_FOC，用于后续变量、工程文件名
# 本工程双目标：①PC本机编译单元测试 ②交叉编译STM32F4嵌入式固件
project(Robot_FOC LANGUAGES CXX)

# 设置C++语言标准：使用C++17
set(CMAKE_CXX_STANDARD 17)
# CMAKE_CXX_STANDARD_REQUIRED ON：强制要求C++17，不自动回退到更低C++版本
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# CMAKE_CXX_EXTENSIONS OFF：关闭编译器扩展语法，使用标准C++17，提升跨编译器兼容性
set(CMAKE_CXX_EXTENSIONS OFF)

# Visual Studio生成器默认通过CMAKE_CXX_FLAGS注入/EHsc。
# 先移除全局异常选项，再由各目标分别选择异常模型，避免/EHsc与/EHs-c-互相覆盖。
if(MSVC)
    string(REGEX REPLACE "(^| )[/-]EH[^ ]*" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
endif()

##############################################################################
# robot_hal_core：生产核心静态库，HAL抽象层 + COMMON，全平台构建
# 不含Mock模拟驱动；STM32固件、PC测试均依赖此库
##############################################################################
add_library(robot_hal_core STATIC
    # Src/HAL：HAL抽象层实现文件
    Src/HAL/peripheral.cpp
    Src/HAL/gpio.cpp
    # Src/HAL 后续新增HAL cpp写在这里

    # Src/COMMON 公共组件实现
    # Src/COMMON/xxx.cpp

    #ALGORITHM算法实现
    Src/ALGORITHM/pid.cpp
    Src/ALGORITHM/encoder_speed.cpp
    Src/ALGORITHM/foc_transform.cpp
    Src/ALGORITHM/voltage_limit.cpp
    Src/ALGORITHM/svpwm.cpp
    Src/ALGORITHM/current_loop.cpp
    Src/ALGORITHM/speed_loop.cpp
    Src/ALGORITHM/differential_kinematics.cpp
    Src/ALGORITHM/velocity_ramp.cpp

    #CONTROL控制实现
    Src/CONTROL/motion_state_machine.cpp
)

## robot_hal_core编译选项：生产库关闭异常、RTTI，适配STM32嵌入式
if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
    target_compile_options(robot_hal_core PRIVATE
        /utf-8
        /W4
        /permissive-
        /EHs-c-
        /GR-
    )
else()
    target_compile_options(robot_hal_core PRIVATE
        -Wall -Wextra -Wpedantic
        -fno-exceptions
        -fno-rtti
    )
endif()

target_include_directories(robot_hal_core
    PUBLIC
        ${PROJECT_SOURCE_DIR}/Inc
        ${PROJECT_SOURCE_DIR}/Common
)

##############################################################################
# robot_hal_mock：PC仿真驱动库【仅本机PC编译，交叉编译跳过】
# MockGpio / MockUart 模拟外设实现，仅供单元测试使用，禁止固件链接
##############################################################################
if(NOT CMAKE_CROSSCOMPILING)
    add_library(robot_hal_mock STATIC
        Src/DRIVERS/mock_gpio.cpp
        # 后续新增Mock实现全部放这里
    )

    ## Mock库编译选项：同core，关闭异常RTTI，行为对齐生产库
    if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
        target_compile_options(robot_hal_mock PRIVATE
            /utf-8
            /W4
            /permissive-
            /EHs-c-
            /GR-
        )
    else()
        target_compile_options(robot_hal_mock PRIVATE
            -Wall -Wextra -Wpedantic
            -fno-exceptions
            -fno-rtti
        )
    endif()

    target_link_libraries(robot_hal_mock PUBLIC robot_hal_core)
endif()

##############################################################################
# robot_test_utils：PC测试辅助工具库【仅PC本机编译，交叉编译跳过】
# 存放：算法仿真模型（mock_plant、后续二阶模型、信号生成工具等）
# 和外设mock(robot_hal_mock)做区分，不混入硬件模拟代码
##############################################################################
if(NOT CMAKE_CROSSCOMPILING)
    add_library(robot_test_utils STATIC
        # 一阶惯性仿真模型
        Test/mock/Src/mock_plant.cpp
        # 测速编码器仿真模型
        Test/mock/Src/mock_encoder_counter.cpp
        # 新增仿真模型放在这里
    )

    # 私有编译选项，对齐项目风格
    if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
        target_compile_options(robot_test_utils PRIVATE
            /utf-8
            /W4
            /permissive-
            /EHs-c-
            /GR-
        )
    else()
        target_compile_options(robot_test_utils PRIVATE
            -Wall -Wextra -Wpedantic
            -fno-exceptions
            -fno-rtti
        )
    endif()

    # robot_test_utils内部读取mock头文件，PRIVATE不向外传播
    target_include_directories(robot_test_utils
        PRIVATE
            ${PROJECT_SOURCE_DIR}/Test/mock/Inc
    )

    # 测试工具库依赖核心业务库
    target_link_libraries(robot_test_utils PUBLIC robot_hal_core)
    
endif()


##############################################################################
# pc_unit_test：PC平台单元测试可执行程序
# @brief 仅PC本机编译时构建；交叉编译STM32固件时跳过，不编译PC测试代码
# @details
#  测试程序包含main函数、控制台std输出，不可编译进单片机固件镜像。
#  依赖robot_hal_core + robot_hal_mock，加载HAL抽象层与Mock模拟驱动用于单元验证。
# @note
#  PRIVATE头文件路径仅作用于当前测试目标，不会向外传递到其它依赖目标；
#  生产代码无法访问Test下测试专用头文件，实现测试与业务代码隔离。
##############################################################################
if(NOT CMAKE_CROSSCOMPILING)
    add_executable(pc_unit_test
        # 测试程序入口main
        Test/pc_test_main.cpp
        # 虚拟外设基础测试
        Test/Src/test_dummy_periph.cpp
        # MockGpio单元测试
        Test/Src/test_mock_gpio.cpp
        # 环形缓冲区单元测试
        Test/Src/test_byte_ring_buffer.cpp
        # 串口单元测试
        Test/Src/test_mock_uart.cpp
        # 错误码单元测试
        Test/Src/test_error_code.cpp
        # 位置式PID单元测试
        Test/Src/test_positional_pid.cpp
        # 增量式PID单元测试
        Test/Src/test_incremental_pid.cpp
        # PI单元测试
        Test/Src/test_pi_controller.cpp
        # 滑动滤波单元测试
        Test/Src/test_sliding_average.cpp
        # 测速编码器单元测试
        Test/Src/test_encoder_speed.cpp
        # FOC Clarke变换与逆变换、Park变换与逆变换单元测试
        Test/Src/test_foc_transform.cpp
        # 电压限幅单元测试
        Test/Src/test_voltage_limit.cpp
        # SVPWM单元测试
        Test/Src/test_svpwm.cpp
        # 电流环单元测试
        Test/Src/test_current_loop.cpp
        # 速度环单元测试
        Test/Src/test_speed_loop.cpp
        # 差速底盘运动学单元测试
        Test/Src/test_differential_kinematics.cpp
    )

    ## @brief 链接核心库 + mock仿真库
    target_link_libraries(pc_unit_test
        PRIVATE
            robot_hal_core
            robot_hal_mock
            robot_test_utils
    )

    # pc_unit_test 需要同时访问：Test/Inc(test_helper.hpp) 和 Test/mock/Inc(mock_plant.hpp)
    target_include_directories(pc_unit_test
        PRIVATE
            ${PROJECT_SOURCE_DIR}/Test/Inc
            ${PROJECT_SOURCE_DIR}/Test/mock/Inc
    )

    ## @brief 设置可执行产物输出目录
    ## @details 编译生成的pc_unit_test.exe放置于 build/bin，方便统一管理二进制
    set_target_properties(pc_unit_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
    )

    ## @brief PC测试程序：MSVC开启异常，支持std::cout控制台输出
    if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
        target_compile_options(pc_unit_test PRIVATE
            /utf-8
            /W4
            /permissive-
            /EHsc
        )
    else()
        target_compile_options(pc_unit_test PRIVATE
            -Wall -Wextra -Wpedantic
        )
    endif()
endif()
