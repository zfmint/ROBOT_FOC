/**
 * @file test_speed_loop.cpp
 * @brief SpeedLoop FOC速度外环 PC单元测试
 *
 * @details
 * 被测模块：@ref robot_foc::algorithm::SpeedLoop
 * 测试目标：验证速度外环接口契约、PI运算、Iq输出限幅、双层抗饱和、复位、异常输入保护。
 * SpeedLoop内部基于 @ref robot_foc::algorithm::PiController 两阶段PI，具备两类抗饱和路径：
 * - 路径A：自身Iq输出限幅，limit_flag触发条件积分冻结；
 * - 路径B：下层电流环上报电压饱和标志，根据误差与输出同向性执行外部积分冻结。
 *
 * 测试范围清单
 *  - 01：未配置状态调用 calculate，返回 ErrorNotReady，输出保留脏值不被篡改
 *  - 02：正常configure；重复configure返回 ErrorAlreadyInit
 *  - 03：非法配置参数（Iq限幅范围非法、非有限数值）返回 ErrorInvalidParam
 *  - 04：正向速度误差，校验PI输出Iq输出正向，符合PI控制趋势
 *  - 05：负向速度误差，校验PI输出Iq输出负向，符合PI控制趋势
 *  - 06：Iq请求超出iq_max，触发正向输出限幅
 *  - 07：Iq请求低于iq_min，触发负向输出限幅
 *  - 08：Iq请求恰好等于iq_max / iq_min边界，限幅逻辑不干预输出
 *  - 09：下层CurrentLoop电压限幅标志置位；速度误差与PI请求Iq同向，触发外部积分冻结
 *  - 10：下层CurrentLoop电压限幅标志置位；速度误差与PI请求Iq反向，**不冻结积分，允许正常积分累积**
 *  - 11：SpeedLoop自身Iq输出限幅，limit_flag生效，执行条件积分冻结抗饱和
 *  - 12：reset() 仅清除PI积分状态；保留全部配置、Iq限幅参数不变；复位后输出等价全新实例
 *  - 13：运行时 set_current_limit 动态更新限幅；未就绪调用返回ErrorNotReady；非法限幅返回ErrorInvalidParam
 *  - 14：speed_reference_ / speed_feedback_ 传入 NaN / Inf，返回 ErrorInvalidParam，输出保留脏值
 *  - 15：calculate流水线任意环节发生错误：输出iq_reference_out保持原值，PI积分状态不提交、无半更新状态
 *
 * @attention
 *  - 本文件仅用于PC单元测试工程，**禁止编译进MCU固件**；业务代码不得 #include 本文件。
 *  - 浮点数比较统一使用 test_helper::nearly_equal，禁止直接 == / != 浮点比较。
 *  - “流水线冒烟”仅代表代码路径无报错返回Ok，不等于算法数值行为正确；必须增加数值断言完成验收。
 *  - SpeedLoop采样周期必须与实际调用周期严格保持一致，否则PI动态与积分会偏离设计预期。
 */
#include <cmath>
#include <limits>
#include "ALGORITHM/speed_loop.hpp"
#include "ALGORITHM/pid.hpp"
#include "mock_plant.hpp"
#include "test_helper.hpp"
#include "error_code.hpp"
#include "control_type.hpp"
#include "units.hpp"

void test_speed_loop()
{
    using namespace robot_foc::algorithm;
    using namespace robot_foc::common;
    using namespace robot_foc::test::mock;
    {
        SpeedLoop loop {};
        SpeedLoopInput input {};
        robot_foc::common::Amperes iq_reference {123.0F};
        const auto ret = loop.calculate(input, iq_reference);
        ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::ErrorNotReady, "speed_loop configure not ready ");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(iq_reference, 123.0F),"speed_loop output unchanged before configure");    
    }

    {
        SpeedLoop speed {};
        SpeedLoopConfig speed_cfg {};
        speed_cfg.pi_config_.ki_ = 1.0F;
        speed_cfg.pi_config_.kp_ = 0.5F;
        speed_cfg.pi_config_.sample_time_ = 0.01F;
        speed_cfg.pi_config_.integral_max_ = 2.0F;
        speed_cfg.pi_config_.integral_min_ = -2.0F;
        speed_cfg.iq_max_ = 5.0F;
        speed_cfg.iq_min_ = -5.0F;
        const auto ret1 = speed.configure(speed_cfg);
        ROBOT_FOC_TEST_EXPECT(ret1 == ErrorCode::Ok, "speed_loop first configure ok");
        SpeedLoopConfig second_cfg {};
        second_cfg.pi_config_.kp_ = 2.0F;
        second_cfg.pi_config_.ki_ = 1.0F;
        second_cfg.pi_config_.sample_time_ = 0.01F;
        second_cfg.pi_config_.integral_min_ = -3.0F;
        second_cfg.pi_config_.integral_max_ = 3.0F;
        second_cfg.iq_min_ = -10.0F;
        second_cfg.iq_max_ = 10.0F;
        const auto ret2 = speed.configure(second_cfg); 
        ROBOT_FOC_TEST_EXPECT(ret2 == ErrorCode::ErrorAlreadyInit, "speed_loop configure repeat");
        const auto ret3 = speed.set_current_limit(-10.0F, 10.0F);
        ROBOT_FOC_TEST_EXPECT(ret3 == ErrorCode::Ok, "speed_loop limit change success");
    }

    {
        SpeedLoop loop {};
        SpeedLoopConfig speed_cfg {};
        speed_cfg.pi_config_.ki_ = 1.0F;
        speed_cfg.pi_config_.kp_ = 0.5F;
        speed_cfg.pi_config_.sample_time_ = 0.01F;
        speed_cfg.pi_config_.integral_max_ = 2.0F;
        speed_cfg.pi_config_.integral_min_ = -2.0F;
        speed_cfg.iq_max_ = -5.0F;
        speed_cfg.iq_min_ = 5.0F;
        const auto ret = loop.configure(speed_cfg);
        ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::ErrorInvalidParam, "speed_loop invalid configure");
    }

}

