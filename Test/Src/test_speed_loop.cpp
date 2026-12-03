/**
 * @file test_speed_loop.cpp
 * @brief SpeedLoop FOC速度外环单元测试
 * @details
 * 黑盒测试SpeedLoop对外公开API；底层依赖PiController两阶段PI架构。
 * 内部流水线真实执行顺序：
 * 1. preview：速度PI预计算原始Iq请求输出
 * 2. 根据速度误差、请求 Iq 与内环电压限幅标志判断外部积分冻结
 * 3. prepare_bounded_update 限制本拍 Iq，并按输出裕量生成候选积分
 * 4. commit 成功后写入本拍 Iq。
 *
 * 测试覆盖项：
 * 01. 未configure调用calculate返回ErrorNotReady，输出缓冲区不篡改脏值
 * 02. configure正常配置；重复configure返回ErrorAlreadyInit，PI与限幅配置不被覆盖，原有运行状态保留
 * 03. 非法配置参数：Iq限幅非法、PI底层参数(kp<0、sample_time=0)返回ErrorInvalidParam；非法配置后支持重试configure
 * 04. 正向速度误差，校验PI输出Iq正向，符合PI趋势
 * 05. 负向速度误差，校验PI输出Iq负向，符合PI趋势
 * 06. Iq请求超出iq_max，触发Iq正向输出限幅
 * 07. Iq请求低于iq_min，触发Iq负向输出限幅
 * 08. Iq请求恰好等于iq_max / iq_min边界，限幅逻辑不干预输出
 * 09. 下层CurrentLoop电压限幅标志置位；速度误差与PI请求Iq同向，触发外部积分冻结；验证单拍积分增量被抑制的时序
 * 10. 下层CurrentLoop电压限幅标志置位；速度误差与PI请求Iq反向，不冻结积分，允许正常积分累积；每步返回值完整断言
 * 11. SpeedLoop自身Iq输出限幅，limit_flag生效，执行条件积分冻结抗饱和；放大PI内部积分限幅，排除integral_min/max干扰
 * 12. reset复位有效性校验：对比全新同配置对象首次输出，验证PI积分真正清零，保留配置与限幅
 * 13. 运行时set_current_limit动态修改限幅；未就绪调用返回ErrorNotReady；非法限幅返回ErrorInvalidParam；验证修改后限幅实际生效
 * 14. speed_reference_ / speed_feedback_传入NaN/Inf多组合输入保护，输出缓冲区保留脏值
 * 15. calculate事务保护：preview阶段失败 + prepare_update阶段失败两种场景；输出iq_reference_out保持脏值，PI积分状态不提交，无半更新状态
 *
 * @note
 * 1. SpeedLoop内部使用PiController preview-prepare_update-commit事务语义；本文件黑盒验证。
 * 2. 本文件仅属于PC-test测试工程，禁止加入业务库；业务代码禁止include本测试文件。
 * 3. 浮点数比较统一使用 test_helper::nearly_equal。
 * 4. 抗饱和测试隔离干扰：09/10测试外部积分冻结时，放大Iq输出限幅，避免自身limit_flag介入；11测试自身限幅时放大PI积分上下限，避免PI内部截断干扰。
 */

#include <cmath>
#include <limits>

#include "ALGORITHM/speed_loop.hpp"
#include "test_helper.hpp"
#include "error_code.hpp"
#include "units.hpp"

void test_speed_loop()
{
    using namespace robot_foc::algorithm;
    using namespace robot_foc::common;
    constexpr float tol {0.05F};

    // -------- 01：未配置调用 calculate，返回ErrorNotReady，输出保留脏值 --------
    {
        SpeedLoop sl{};
        SpeedLoopInput input{};
        Amperes iq_ref{123.0F};

        auto ret = sl.calculate(input, iq_ref);
        ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::ErrorNotReady, "speed_loop 01: unconfigured calculate return ErrorNotReady");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(iq_ref), 123.0F), "speed_loop 01: output preserve dirty value");
    }

    // -------- 02：正常配置与重复配置保护，校验PI配置、限幅不被覆盖，原有运行状态保留 --------
    {
        SpeedLoop sl{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 0.5F;
        cfg.pi_config_.ki_          = 1.0F;
        cfg.pi_config_.sample_time_ = Seconds{0.01F};
        cfg.pi_config_.integral_min_= -5.0F;
        cfg.pi_config_.integral_max_= 5.0F;
        cfg.iq_min_ = Amperes{-4.0F};
        cfg.iq_max_ = Amperes{4.0F};

        SpeedLoop baseline{};
        ROBOT_FOC_TEST_ASSERT(sl.configure(cfg) == ErrorCode::Ok, "speed_loop 02: first configure ok");
        ROBOT_FOC_TEST_ASSERT(baseline.configure(cfg) == ErrorCode::Ok, "speed_loop 02: baseline configure ok");

        SpeedLoopInput input{};
        input.speed_reference_ = MechanicalRadPerSec{2.0F};
        input.speed_feedback_  = MechanicalRadPerSec{0.0F};
        input.current_loop_voltage_limited_ = false;
        Amperes actual{};
        Amperes expected{};
        for(int i=0;i<10;i++)
        {
            ROBOT_FOC_TEST_ASSERT(sl.calculate(input, actual) == ErrorCode::Ok, "speed_loop 02: seed");
            ROBOT_FOC_TEST_ASSERT(baseline.calculate(input, expected) == ErrorCode::Ok, "speed_loop 02: seed baseline");
        }

        // 尝试重复配置，传入一套不同参数
        SpeedLoopConfig cfg_second = cfg;
        cfg_second.pi_config_.kp_ = 10.0F;
        cfg_second.pi_config_.ki_ = 20.0F;
        cfg_second.iq_min_ = Amperes{-6.0F};
        cfg_second.iq_max_ = Amperes{6.0F};
        auto ret_cfg2 = sl.configure(cfg_second);
        ROBOT_FOC_TEST_EXPECT(ret_cfg2 == ErrorCode::ErrorAlreadyInit, "speed_loop 02: duplicate configure reject");

        // 第 11 拍可观察已有积分，第 12 拍还包含拒绝配置后的第一笔积分增量。
        for (int step = 0; step < 2; ++step)
        {
            ROBOT_FOC_TEST_ASSERT(sl.calculate(input, actual) == ErrorCode::Ok, "speed_loop 02: step after rejection");
            ROBOT_FOC_TEST_ASSERT(baseline.calculate(input, expected) == ErrorCode::Ok, "speed_loop 02: baseline step");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(actual, expected), "speed_loop 02: same-step PI output");
        }
        for (const float sign : {1.0F, -1.0F})
        {
            input.speed_reference_ = sign * 20.0F;
            ROBOT_FOC_TEST_ASSERT(sl.calculate(input, actual) == ErrorCode::Ok, "speed_loop 02: probe original limit");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(actual, sign * 4.0F), "speed_loop 02: rejection preserves Iq limit");
        }
    }

    // -------- 03：非法配置参数，覆盖iq限幅非法、PI底层参数非法；验证非法配置后可重试configure --------
    {
        // case1 iq_max < 0
        SpeedLoop sl1{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 0.5F;
        cfg.pi_config_.ki_          = 1.0F;
        cfg.pi_config_.sample_time_ = Seconds{0.01F};
        cfg.pi_config_.integral_min_= -5.0F;
        cfg.pi_config_.integral_max_= 5.0F;
        cfg.iq_max_ = Amperes{-2.0F};
        cfg.iq_min_ = Amperes{-5.0F};
        auto ret_bad1 = sl1.configure(cfg);
        ROBOT_FOC_TEST_EXPECT(ret_bad1 == ErrorCode::ErrorInvalidParam, "speed_loop 03: iq_max less than zero reject");

        // case2 iq_min > 0
        cfg.iq_max_ = Amperes{5.0F};
        cfg.iq_min_ = Amperes{1.0F};
        auto ret_bad2 = sl1.configure(cfg);
        ROBOT_FOC_TEST_EXPECT(ret_bad2 == ErrorCode::ErrorInvalidParam, "speed_loop 03: iq_min greater than zero reject");

        // case3 pi kp < 0
        SpeedLoop sl2{};
        SpeedLoopConfig cfg_bad_pi = cfg;
        cfg_bad_pi.pi_config_.kp_ = -1.0F;
        cfg_bad_pi.iq_min_ = Amperes{-5.0F};
        cfg_bad_pi.iq_max_ = Amperes{5.0F};
        auto ret_bad_kp = sl2.configure(cfg_bad_pi);
        ROBOT_FOC_TEST_EXPECT(ret_bad_kp == ErrorCode::ErrorInvalidParam, "speed_loop 03: pi kp negative reject");

        // case4 sample_time == 0
        SpeedLoop sl3{};
        SpeedLoopConfig cfg_bad_ts = cfg;
        cfg_bad_ts.pi_config_.sample_time_ = Seconds{0.0F};
        cfg_bad_ts.iq_min_ = Amperes{-5.0F};
        cfg_bad_ts.iq_max_ = Amperes{5.0F};
        auto ret_bad_ts = sl3.configure(cfg_bad_ts);
        ROBOT_FOC_TEST_EXPECT(ret_bad_ts == ErrorCode::ErrorInvalidParam, "speed_loop 03: pi sample-time zero reject");

        // case5：非法配置之后，使用合法配置重试，可以配置成功
        SpeedLoopConfig cfg_retry{};
        cfg_retry.pi_config_.kp_          = 1.0F;
        cfg_retry.pi_config_.ki_          = 1.0F;
        cfg_retry.pi_config_.sample_time_ = Seconds{0.01F};
        cfg_retry.pi_config_.integral_min_= -10.0F;
        cfg_retry.pi_config_.integral_max_= 10.0F;
        cfg_retry.iq_min_ = Amperes{-5.0F};
        cfg_retry.iq_max_ = Amperes{5.0F};
        auto ret_retry = sl3.configure(cfg_retry);
        ROBOT_FOC_TEST_EXPECT(ret_retry == ErrorCode::Ok, "speed_loop 03: after bad config retry valid config success");
    }

    // -------- 04：正向速度误差计算，输出Iq正向 --------
    {
        SpeedLoop sl{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 2.0F;
        cfg.pi_config_.ki_          = 0.0F;
        cfg.pi_config_.sample_time_ = Seconds{0.01F};
        cfg.pi_config_.integral_min_= -10.0F;
        cfg.pi_config_.integral_max_= 10.0F;
        cfg.iq_min_ = Amperes{-10.0F};
        cfg.iq_max_ = Amperes{10.0F};
        ROBOT_FOC_TEST_EXPECT(sl.configure(cfg) == ErrorCode::Ok, "speed_loop 04: configure ok");

        SpeedLoopInput input{};
        input.speed_reference_ = MechanicalRadPerSec{2.0F};
        input.speed_feedback_  = MechanicalRadPerSec{0.0F};
        input.current_loop_voltage_limited_ = false;
        Amperes iq_out{0.0F};

        auto ret = sl.calculate(input, iq_out);
        ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::Ok, "speed_loop 04: calculate ok");
        ROBOT_FOC_TEST_EXPECT(static_cast<float>(iq_out) > 0.0F, "speed_loop 04: positive error produce positive iq");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(iq_out), 4.0F, tol), "speed_loop 04: kp gain check");
    }

    // -------- 05：负向速度误差计算，输出Iq负向 --------
    {
        SpeedLoop sl{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 2.0F;
        cfg.pi_config_.ki_          = 0.0F;
        cfg.pi_config_.sample_time_ = Seconds{0.01F};
        cfg.pi_config_.integral_min_= -10.0F;
        cfg.pi_config_.integral_max_= 10.0F;
        cfg.iq_min_ = Amperes{-10.0F};
        cfg.iq_max_ = Amperes{10.0F};
        ROBOT_FOC_TEST_EXPECT(sl.configure(cfg) == ErrorCode::Ok, "speed_loop 05: configure ok");

        SpeedLoopInput input{};
        input.speed_reference_ = MechanicalRadPerSec{0.0F};
        input.speed_feedback_  = MechanicalRadPerSec{2.0F};
        input.current_loop_voltage_limited_ = false;
        Amperes iq_out{0.0F};

        auto ret = sl.calculate(input, iq_out);
        ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::Ok, "speed_loop 05: calculate ok");
        ROBOT_FOC_TEST_EXPECT(static_cast<float>(iq_out) < 0.0F, "speed_loop 05: negative error produce negative iq");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(iq_out), -4.0F, tol), "speed_loop 05: kp gain check");
    }

    // -------- 06：Iq正向限幅：请求超过iq_max，输出被钳位 --------
    {
        SpeedLoop sl{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 10.0F;
        cfg.pi_config_.ki_          = 0.0F;
        cfg.pi_config_.sample_time_ = Seconds{0.01F};
        cfg.pi_config_.integral_min_= -20.0F;
        cfg.pi_config_.integral_max_= 20.0F;
        cfg.iq_min_ = Amperes{-3.0F};
        cfg.iq_max_ = Amperes{3.0F};
        ROBOT_FOC_TEST_EXPECT(sl.configure(cfg) == ErrorCode::Ok, "speed_loop 06: configure ok");

        SpeedLoopInput input{};
        input.speed_reference_ = MechanicalRadPerSec{2.0F};
        input.speed_feedback_  = MechanicalRadPerSec{0.0F};
        input.current_loop_voltage_limited_ = false;
        Amperes iq_out{0.0F};

        auto ret = sl.calculate(input, iq_out);
        ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::Ok, "speed_loop 06: calculate ok");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(iq_out), 3.0F, tol), "speed_loop 06: positive iq clamp to iq_max");
    }

    // -------- 07：Iq负向限幅：请求低于iq_min，输出被钳位 --------
    {
        SpeedLoop sl{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 10.0F;
        cfg.pi_config_.ki_          = 0.0F;
        cfg.pi_config_.sample_time_ = Seconds{0.01F};
        cfg.pi_config_.integral_min_= -20.0F;
        cfg.pi_config_.integral_max_= 20.0F;
        cfg.iq_min_ = Amperes{-3.0F};
        cfg.iq_max_ = Amperes{3.0F};
        ROBOT_FOC_TEST_EXPECT(sl.configure(cfg) == ErrorCode::Ok, "speed_loop 07: configure ok");

        SpeedLoopInput input{};
        input.speed_reference_ = MechanicalRadPerSec{0.0F};
        input.speed_feedback_  = MechanicalRadPerSec{2.0F};
        input.current_loop_voltage_limited_ = false;
        Amperes iq_out{0.0F};

        auto ret = sl.calculate(input, iq_out);
        ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::Ok, "speed_loop 07: calculate ok");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(iq_out), -3.0F, tol), "speed_loop 07: negative iq clamp to iq_min");
    }

    // -------- 08：Iq请求恰好等于上下限边界，限幅不干预输出 --------
    {
        SpeedLoop sl{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 3.0F;
        cfg.pi_config_.ki_          = 0.0F;
        cfg.pi_config_.sample_time_ = Seconds{0.01F};
        cfg.pi_config_.integral_min_= -10.0F;
        cfg.pi_config_.integral_max_= 10.0F;
        cfg.iq_min_ = Amperes{-3.0F};
        cfg.iq_max_ = Amperes{3.0F};
        ROBOT_FOC_TEST_EXPECT(sl.configure(cfg) == ErrorCode::Ok, "speed_loop 08: configure ok");

        SpeedLoopInput input_pos{};
        input_pos.speed_reference_ = MechanicalRadPerSec{1.0F};
        input_pos.speed_feedback_  = MechanicalRadPerSec{0.0F};
        input_pos.current_loop_voltage_limited_ = false;
        Amperes out_pos{0.0F};
        auto ret_pos = sl.calculate(input_pos, out_pos);
        ROBOT_FOC_TEST_EXPECT(ret_pos == ErrorCode::Ok, "speed_loop 08-pos calculate ok");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(out_pos), 3.0F, tol), "speed_loop 08: hit iq_max boundary");

        SpeedLoopInput input_neg{};
        input_neg.speed_reference_ = MechanicalRadPerSec{0.0F};
        input_neg.speed_feedback_  = MechanicalRadPerSec{1.0F};
        input_neg.current_loop_voltage_limited_ = false;
        Amperes out_neg{0.0F};
        auto ret_neg = sl.calculate(input_neg, out_neg);
        ROBOT_FOC_TEST_EXPECT(ret_neg == ErrorCode::Ok, "speed_loop 08-neg calculate ok");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(out_neg), -3.0F, tol), "speed_loop 08: hit iq_min boundary");
    }

    // -------- 09：下层电压限幅标志置位；误差与请求Iq同向，触发外部积分冻结【明确冻结时序，隔离自身Iq限幅】 --------
    {
        SpeedLoop sl_test{};
        SpeedLoop sl_ctrl{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 0.0F;
        cfg.pi_config_.ki_          = 80.0F;
        cfg.pi_config_.sample_time_ = Seconds{0.01F};
        cfg.pi_config_.integral_min_= -50.0F;
        cfg.pi_config_.integral_max_= 50.0F;
        cfg.iq_min_ = Amperes{-100.0F};
        cfg.iq_max_ = Amperes{100.0F};

        ROBOT_FOC_TEST_EXPECT(sl_test.configure(cfg) == ErrorCode::Ok, "speed_loop 09: test configure ok");
        ROBOT_FOC_TEST_EXPECT(sl_ctrl.configure(cfg) == ErrorCode::Ok, "speed_loop 09: ctrl configure ok");

        // 时序步骤1：预处理，制造正向积分，建立同向条件
        {
            SpeedLoopInput pre_input{};
            pre_input.current_loop_voltage_limited_ = false;
            Amperes dummy{};
            for(int i=0;i<3;i++)
            {
                pre_input.speed_reference_ = MechanicalRadPerSec{4.0F};
                pre_input.speed_feedback_  = MechanicalRadPerSec{0.0F};
                auto ret1 = sl_test.calculate(pre_input, dummy);
                auto ret2 = sl_ctrl.calculate(pre_input, dummy);
                ROBOT_FOC_TEST_EXPECT(ret1 == ErrorCode::Ok, "speed_loop 09 pre-step test ok");
                ROBOT_FOC_TEST_EXPECT(ret2 == ErrorCode::Ok, "speed_loop 09 pre-step ctrl ok");
            }
        }

        // 时序步骤2：正式测试，同向条件 + 下层电压饱和标志=true
        SpeedLoopInput input_test{};
        input_test.speed_reference_ = MechanicalRadPerSec{4.0F};
        input_test.speed_feedback_  = MechanicalRadPerSec{0.0F};
        input_test.current_loop_voltage_limited_ = true;

        SpeedLoopInput input_ctrl = input_test;
        input_ctrl.current_loop_voltage_limited_ = false;

        Amperes out_test_before{};
        Amperes out_ctrl_before{};
        auto ret_t1 = sl_test.calculate(input_test, out_test_before);
        auto ret_c1 = sl_ctrl.calculate(input_ctrl, out_ctrl_before);
        ROBOT_FOC_TEST_EXPECT(ret_t1 == ErrorCode::Ok, "speed_loop 09 test-before ok");
        ROBOT_FOC_TEST_EXPECT(ret_c1 == ErrorCode::Ok, "speed_loop 09 ctrl-before ok");

        Amperes out_test_after{};
        Amperes out_ctrl_after{};
        auto ret_t2 = sl_test.calculate(input_test, out_test_after);
        auto ret_c2 = sl_ctrl.calculate(input_ctrl, out_ctrl_after);
        ROBOT_FOC_TEST_EXPECT(ret_t2 == ErrorCode::Ok, "speed_loop 09 test-after ok");
        ROBOT_FOC_TEST_EXPECT(ret_c2 == ErrorCode::Ok, "speed_loop 09 ctrl-after ok");

        float delta_test = std::fabs(static_cast<float>(out_test_after) - static_cast<float>(out_test_before));
        float delta_ctrl = std::fabs(static_cast<float>(out_ctrl_after) - static_cast<float>(out_ctrl_before));

        // 测试组触发外部冻结，单拍增量应当远小于对照组
        ROBOT_FOC_TEST_EXPECT(delta_test < (delta_ctrl * 0.25F),
            "speed_loop 09: same-direction external freeze, delta much smaller than control");
    }

    // -------- 10：下层CurrentLoop电压限幅标志置位；误差与请求Iq反向，不冻结，允许积分累积【每一步返回值全部断言】 --------
    {
        SpeedLoop sl_test{};
        SpeedLoop sl_ctrl{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 0.0F;
        cfg.pi_config_.ki_          = 80.0F;
        cfg.pi_config_.sample_time_ = Seconds{0.01F};
        cfg.pi_config_.integral_min_= -50.0F;
        cfg.pi_config_.integral_max_= 50.0F;
        cfg.iq_min_ = Amperes{-100.0F};
        cfg.iq_max_ = Amperes{100.0F};

        ROBOT_FOC_TEST_EXPECT(sl_test.configure(cfg) == ErrorCode::Ok, "speed_loop 10: test configure ok");
        ROBOT_FOC_TEST_EXPECT(sl_ctrl.configure(cfg) == ErrorCode::Ok, "speed_loop 10: ctrl configure ok");

        {
            SpeedLoopInput pre_input{};
            pre_input.current_loop_voltage_limited_ = false;
            Amperes dummy{};
            for(int i=0;i<3;i++)
            {
                pre_input.speed_reference_ = MechanicalRadPerSec{0.0F};
                pre_input.speed_feedback_  = MechanicalRadPerSec{4.0F};
                auto ret_t = sl_test.calculate(pre_input, dummy);
                auto ret_c = sl_ctrl.calculate(pre_input, dummy);
                ROBOT_FOC_TEST_EXPECT(ret_t == ErrorCode::Ok, "speed_loop 10 pre-step test ok");
                ROBOT_FOC_TEST_EXPECT(ret_c == ErrorCode::Ok, "speed_loop 10 pre-step ctrl ok");
            }
        }

        SpeedLoopInput input_test{};
        input_test.speed_reference_ = MechanicalRadPerSec{4.0F};
        input_test.speed_feedback_  = MechanicalRadPerSec{0.0F};
        input_test.current_loop_voltage_limited_ = true;

        SpeedLoopInput input_ctrl = input_test;
        input_ctrl.current_loop_voltage_limited_ = false;

        Amperes out_test_before{};
        Amperes out_ctrl_before{};
        auto ret_t1 = sl_test.calculate(input_test, out_test_before);
        auto ret_c1 = sl_ctrl.calculate(input_ctrl, out_ctrl_before);
        ROBOT_FOC_TEST_EXPECT(ret_t1 == ErrorCode::Ok, "speed_loop 10 test-before ok");
        ROBOT_FOC_TEST_EXPECT(ret_c1 == ErrorCode::Ok, "speed_loop 10 ctrl-before ok");

        Amperes out_test_after{};
        Amperes out_ctrl_after{};
        auto ret_t2 = sl_test.calculate(input_test, out_test_after);
        auto ret_c2 = sl_ctrl.calculate(input_ctrl, out_ctrl_after);
        ROBOT_FOC_TEST_EXPECT(ret_t2 == ErrorCode::Ok, "speed_loop 10 test-after ok");
        ROBOT_FOC_TEST_EXPECT(ret_c2 == ErrorCode::Ok, "speed_loop 10 ctrl-after ok");

        float delta_test = std::fabs(static_cast<float>(out_test_after) - static_cast<float>(out_test_before));
        float delta_ctrl = std::fabs(static_cast<float>(out_ctrl_after) - static_cast<float>(out_ctrl_before));
        constexpr float delta_tol {0.15F};

        ROBOT_FOC_TEST_EXPECT(nearly_equal(delta_test, delta_ctrl, delta_tol),
            "speed_loop 10: reverse-direction no freeze, delta matches control");
    }

    // 11：连续限流后放宽上下限，用零误差观察已提交的积分。
    for (const float sign : {1.0F, -1.0F})
    {
        SpeedLoop sl{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 0.1F;
        cfg.pi_config_.ki_          = 300.0F;
        cfg.pi_config_.sample_time_ = Seconds{0.01F};
        // PI内部积分上下限设置极大，保证永远不会触发PI自身积分截断，只测试Iq输出限幅带来limit_flag抗饱和
        cfg.pi_config_.integral_min_= -1000.0F;
        cfg.pi_config_.integral_max_= 1000.0F;
        cfg.iq_min_ = Amperes{-2.0F};
        cfg.iq_max_ = Amperes{2.0F};
        ROBOT_FOC_TEST_EXPECT(sl.configure(cfg) == ErrorCode::Ok, "speed_loop 11: configure ok");

        SpeedLoopInput input{};
        input.speed_reference_ = sign * 10.0F;
        input.speed_feedback_  = MechanicalRadPerSec{0.0F};
        input.current_loop_voltage_limited_ = false;
        Amperes iq_out{0.0F};

        for(int i=0;i<20;i++)
        {
            ROBOT_FOC_TEST_ASSERT(sl.calculate(input, iq_out) == ErrorCode::Ok, "speed_loop 11: step");
            const float expected = (i == 0) ? sign : sign * 2.0F;
            ROBOT_FOC_TEST_EXPECT(nearly_equal(iq_out, expected), "speed_loop 11: bounded output");
        }
        ROBOT_FOC_TEST_ASSERT(sl.set_current_limit(-1000.0F, 1000.0F) == ErrorCode::Ok,
            "speed_loop 11: widen limits");
        input.speed_reference_ = 0.0F;
        ROBOT_FOC_TEST_ASSERT(sl.calculate(input, iq_out) == ErrorCode::Ok, "speed_loop 11: probe");
        // 2 A 上限中比例项已占 1 A，积分仅能占用剩余的 1 A。
        ROBOT_FOC_TEST_EXPECT(nearly_equal(iq_out, sign), "speed_loop 11: integral uses remaining headroom");
        input.speed_reference_ = -sign * 0.25F;
        ROBOT_FOC_TEST_ASSERT(sl.calculate(input, iq_out) == ErrorCode::Ok, "speed_loop 11: reverse");
        input.speed_reference_ = 0.0F;
        ROBOT_FOC_TEST_ASSERT(sl.calculate(input, iq_out) == ErrorCode::Ok, "speed_loop 11: probe after reverse");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(iq_out, sign * 0.25F), "speed_loop 11: integral unwinds by 0.75 A");
    }

    // -------- 12：reset复位有效性校验，保留配置与限幅 --------
    {
        SpeedLoop loop_a{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 1.0F;
        cfg.pi_config_.ki_          = 100.0F;
        cfg.pi_config_.sample_time_ = Seconds{0.01F};
        cfg.pi_config_.integral_min_= -10.0F;
        cfg.pi_config_.integral_max_= 10.0F;
        cfg.iq_min_ = Amperes{-4.0F};
        cfg.iq_max_ = Amperes{4.0F};
        ROBOT_FOC_TEST_EXPECT(loop_a.configure(cfg) == ErrorCode::Ok, "speed_loop 12: A configure ok");

        SpeedLoopInput input{};
        input.speed_reference_ = MechanicalRadPerSec{3.0F};
        input.speed_feedback_  = MechanicalRadPerSec{0.0F};
        input.current_loop_voltage_limited_ = false;
        Amperes dummy{};
        bool accumulate_ok {true};
        for(int i=0;i<25;i++)
        {
            auto ret = loop_a.calculate(input, dummy);
            accumulate_ok = accumulate_ok && (ret == ErrorCode::Ok);
        }
        ROBOT_FOC_TEST_EXPECT(accumulate_ok, "speed_loop 12: accumulate integral ok");

        loop_a.reset();
        Amperes out_after_reset{};
        auto ret_a = loop_a.calculate(input, out_after_reset);
        ROBOT_FOC_TEST_EXPECT(ret_a == ErrorCode::Ok, "speed_loop 12: after-reset calculate ok");

        SpeedLoop loop_b{};
        ROBOT_FOC_TEST_EXPECT(loop_b.configure(cfg) == ErrorCode::Ok, "speed_loop 12: B new-instance configure ok");
        Amperes out_new_obj{};
        auto ret_b = loop_b.calculate(input, out_new_obj);
        ROBOT_FOC_TEST_EXPECT(ret_b == ErrorCode::Ok, "speed_loop 12: new-obj calculate ok");

        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(out_after_reset), static_cast<float>(out_new_obj), tol),
            "speed_loop 12: reset clear integral match fresh instance");

        for (const float sign : {1.0F, -1.0F})
        {
            input.speed_reference_ = sign * 20.0F;
            ROBOT_FOC_TEST_ASSERT(loop_a.calculate(input, out_after_reset) == ErrorCode::Ok,
                "speed_loop 12: probe original limit after reset");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(out_after_reset, sign * 4.0F),
                "speed_loop 12: reset preserves configured Iq limit");
        }

        auto ret_limit = loop_a.set_current_limit(Amperes{-3.0F}, Amperes{3.0F});
        ROBOT_FOC_TEST_EXPECT(ret_limit == ErrorCode::Ok, "speed_loop 12: after-reset can still set limit");
    }

    // -------- 13：动态修改电流限幅 set_current_limit，完整验证动态限幅实际生效 --------
    {
        SpeedLoop sl{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 10.0F;
        cfg.pi_config_.ki_          = 0.0F;
        cfg.pi_config_.sample_time_ = Seconds{0.01F};
        cfg.pi_config_.integral_min_= -10.0F;
        cfg.pi_config_.integral_max_= 10.0F;
        cfg.iq_min_ = Amperes{-2.0F};
        cfg.iq_max_ = Amperes{2.0F};

        auto ret_not_ready = sl.set_current_limit(Amperes{-5}, Amperes{5});
        ROBOT_FOC_TEST_EXPECT(ret_not_ready == ErrorCode::ErrorNotReady, "speed_loop 13: set_limit before configure return NotReady");

        ROBOT_FOC_TEST_ASSERT(sl.configure(cfg) == ErrorCode::Ok, "speed_loop 13: configure ok");

        SpeedLoopInput input{};
        Amperes iq_out{};
        for (const float sign : {1.0F, -1.0F})
        {
            input.speed_reference_ = sign * 10.0F;
            ROBOT_FOC_TEST_ASSERT(sl.calculate(input, iq_out) == ErrorCode::Ok, "speed_loop 13: probe initial limit");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(iq_out, sign * 2.0F), "speed_loop 13: initial Iq limit");
        }

        auto ret_bad = sl.set_current_limit(Amperes{1.0F}, Amperes{5.0F});
        ROBOT_FOC_TEST_EXPECT(ret_bad == ErrorCode::ErrorInvalidParam, "speed_loop 13: bad iq_min>0 reject");

        // 修改第一组限幅 [-6,6]
        auto ret_ok1 = sl.set_current_limit(Amperes{-6.0F}, Amperes{6.0F});
        ROBOT_FOC_TEST_EXPECT(ret_ok1 == ErrorCode::Ok, "speed_loop 13: dynamic set limit-1 ok");

        input.speed_reference_ = MechanicalRadPerSec{10.0F};
        auto ret_calc1 = sl.calculate(input, iq_out);
        ROBOT_FOC_TEST_EXPECT(ret_calc1 == ErrorCode::Ok, "speed_loop 13: calculate after set-limit-1 ok");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(iq_out),6.0F,tol),
            "speed_loop 13: dynamic-limit-1 take effect, output clamped");

        // 再次动态修改限幅 [-4,4]，验证输出跟随新限幅
        auto ret_ok2 = sl.set_current_limit(Amperes{-4.0F}, Amperes{4.0F});
        ROBOT_FOC_TEST_EXPECT(ret_ok2 == ErrorCode::Ok, "speed_loop 13: dynamic set limit-2 ok");
        auto ret_calc2 = sl.calculate(input, iq_out);
        ROBOT_FOC_TEST_EXPECT(ret_calc2 == ErrorCode::Ok, "speed_loop 13: calculate after set-limit-2 ok");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(iq_out),4.0F,tol),
            "speed_loop 13: dynamic-limit-2 take effect, output clamped");
    }

    // -------- 14：NaN、Inf输入保护，补齐全部组合 --------
    {
        SpeedLoop sl{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 1.0F;
        cfg.pi_config_.ki_          = 1.0F;
        cfg.pi_config_.sample_time_ = Seconds{0.01F};
        cfg.pi_config_.integral_min_= -10.0F;
        cfg.pi_config_.integral_max_= 10.0F;
        cfg.iq_min_ = Amperes{-5.0F};
        cfg.iq_max_ = Amperes{5.0F};
        ROBOT_FOC_TEST_EXPECT(sl.configure(cfg) == ErrorCode::Ok, "speed_loop 14: configure ok");

        // case1 speed_reference NaN
        {
            Amperes iq_ref{77.0F};
            SpeedLoopInput input{};
            input.speed_reference_ = MechanicalRadPerSec{NAN};
            input.speed_feedback_  = MechanicalRadPerSec{1.0F};
            auto ret_nan = sl.calculate(input, iq_ref);
            ROBOT_FOC_TEST_EXPECT(ret_nan == ErrorCode::ErrorInvalidParam, "speed_loop 14: ref-nan reject");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(iq_ref),77.0F), "speed_loop 14: ref-nan preserve dirty");
        }
        // case2 speed_feedback NaN
        {
            Amperes iq_ref{88.0F};
            SpeedLoopInput input{};
            input.speed_reference_ = MechanicalRadPerSec{1.0F};
            input.speed_feedback_  = MechanicalRadPerSec{NAN};
            auto ret_nan = sl.calculate(input, iq_ref);
            ROBOT_FOC_TEST_EXPECT(ret_nan == ErrorCode::ErrorInvalidParam, "speed_loop 14: fb-nan reject");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(iq_ref),88.0F), "speed_loop 14: fb-nan preserve dirty");
        }
        // case3 speed_reference Inf
        {
            Amperes iq_ref{99.0F};
            SpeedLoopInput input{};
            input.speed_reference_ = MechanicalRadPerSec{INFINITY};
            input.speed_feedback_  = MechanicalRadPerSec{1.0F};
            auto ret_inf = sl.calculate(input, iq_ref);
            ROBOT_FOC_TEST_EXPECT(ret_inf == ErrorCode::ErrorInvalidParam, "speed_loop 14: ref-inf reject");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(iq_ref),99.0F), "speed_loop 14: ref-inf preserve dirty");
        }
        // case4 speed_feedback Inf
        {
            Amperes iq_ref{66.0F};
            SpeedLoopInput input{};
            input.speed_reference_ = MechanicalRadPerSec{1.0F};
            input.speed_feedback_  = MechanicalRadPerSec{INFINITY};
            auto ret_inf = sl.calculate(input, iq_ref);
            ROBOT_FOC_TEST_EXPECT(ret_inf == ErrorCode::ErrorInvalidParam, "speed_loop 14: fb-inf reject");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(iq_ref),66.0F), "speed_loop 14: fb-inf preserve dirty");
        }
        // case5 ref + fb 同时NaN
        {
            Amperes iq_ref{55.0F};
            SpeedLoopInput input{};
            input.speed_reference_ = MechanicalRadPerSec{NAN};
            input.speed_feedback_  = MechanicalRadPerSec{NAN};
            auto ret_nan = sl.calculate(input, iq_ref);
            ROBOT_FOC_TEST_EXPECT(ret_nan == ErrorCode::ErrorInvalidParam, "speed_loop 14: ref+fb nan reject");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(iq_ref),55.0F), "speed_loop 14: ref+fb nan preserve dirty");
        }
        // case6 ref + fb 同时Inf
        {
            Amperes iq_ref{44.0F};
            SpeedLoopInput input{};
            input.speed_reference_ = MechanicalRadPerSec{INFINITY};
            input.speed_feedback_  = MechanicalRadPerSec{INFINITY};
            auto ret_inf = sl.calculate(input, iq_ref);
            ROBOT_FOC_TEST_EXPECT(ret_inf == ErrorCode::ErrorInvalidParam, "speed_loop 14: ref+fb inf reject");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(iq_ref),44.0F), "speed_loop 14: ref+fb inf preserve dirty");
        }
    }

    // 15：以有限输入分别触发 preview 与 prepare_update 溢出，检查输出和积分。
    {
        SpeedLoop sl{};
        SpeedLoopConfig cfg{};
        cfg.pi_config_.kp_          = 0.0F;
        cfg.pi_config_.ki_          = 2.0F;
        cfg.pi_config_.sample_time_ = Seconds{1.0F};
        cfg.pi_config_.integral_min_= -100.0F;
        cfg.pi_config_.integral_max_= 100.0F;
        cfg.iq_min_ = Amperes{-10.0F};
        cfg.iq_max_ = Amperes{10.0F};

        ROBOT_FOC_TEST_ASSERT(sl.configure(cfg) == ErrorCode::Ok, "speed_loop 15: configure ok");

        // 预先累积一部分积分
        SpeedLoopInput acc_input{};
        acc_input.speed_reference_ = MechanicalRadPerSec{1.0F};
        acc_input.speed_feedback_  = MechanicalRadPerSec{0.0F};
        acc_input.current_loop_voltage_limited_ = false;
        Amperes dummy{};
        ROBOT_FOC_TEST_ASSERT(sl.calculate(acc_input, dummy) == ErrorCode::Ok, "speed_loop 15: seed 2 A");

        const float maximum = std::numeric_limits<float>::max();
        // 场景A：有限的给定和反馈通过输入检查，在 preview 中相减溢出。
        {
            Amperes out_fail{99.0F};
            SpeedLoopInput bad_input{};
            bad_input.speed_reference_ = maximum;
            bad_input.speed_feedback_  = -maximum;
            auto ret_fail = sl.calculate(bad_input, out_fail);
            ROBOT_FOC_TEST_EXPECT(ret_fail == ErrorCode::ErrorInvalidParam, "speed_loop 15-A: preview-stage fail return error");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(out_fail),99.0F), "speed_loop 15-A: preserve output dirty");
        }

        // 零误差时输出直接反映已提交的积分。
        Amperes out_sl{};
        SpeedLoopInput zero_input{};
        zero_input.speed_reference_ = MechanicalRadPerSec{0.0F};
        zero_input.speed_feedback_  = MechanicalRadPerSec{0.0F};
        zero_input.current_loop_voltage_limited_ = false;

        auto ret_sl = sl.calculate(zero_input, out_sl);
        ROBOT_FOC_TEST_ASSERT(ret_sl == ErrorCode::Ok, "speed_loop 15: post-fail calculate ok");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(out_sl, 2.0F),
            "speed_loop 15-A: no partial-commit after preview-fail");

        // 场景B：误差有限、Kp 为零，请求保持 2 A；计算积分增量 2 * maximum 时溢出。
        SpeedLoopInput bad_input{};
        bad_input.speed_reference_ = maximum;
        Amperes out_fail{99.0F};
        ROBOT_FOC_TEST_EXPECT(sl.calculate(bad_input, out_fail) == ErrorCode::ErrorInvalidParam,
            "speed_loop 15-B: prepare rejects integral overflow");
        ROBOT_FOC_TEST_EXPECT(out_fail == 99.0F, "speed_loop 15-B: preserves output");
        ROBOT_FOC_TEST_ASSERT(sl.calculate(zero_input, out_sl) == ErrorCode::Ok, "speed_loop 15-B: probe");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(out_sl, 2.0F), "speed_loop 15-B: preserves integral");
    }
}
