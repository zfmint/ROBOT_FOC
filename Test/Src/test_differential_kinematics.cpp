/**
 * @file test_differential_kinematics.cpp
 * @brief DifferentialKinematics 差速运动学 PC单元测试
 *
 * @details
 * 黑盒测试 @ref robot_foc::algorithm::DifferentialKinematics 公开API。
 * 被测模块实现两轮差速底盘几何正/逆运动学；仅纯数学解算，不含动力学、打滑、惯性模型。
 *
 * 内部契约校验点：
 * 1. 合法配置覆盖原参数，非法配置保留最近一次有效参数
 * 2. forward() 正运动学：轮角速度 → 机器人本体线速度、角速度
 * 3. inverse() 逆运动学：本体期望速度 → 左右轮目标轮角速度
 * 4. 未就绪状态调用接口返回 ErrorNotReady，输出缓冲区保留脏值不篡改
 * 5. NaN / Inf 非法输入拦截，计算失败不修改输出
 *
 * 测试覆盖清单：
 * 01. 未configure调用 forward / inverse，返回ErrorNotReady，输出保留脏值
 * 02. 合法重配生效，非法重配后仍按最近一次有效配置解算
 * 03. 非法配置：轮半径、轮距 <=0 / NaN/Inf；非法配置后实例支持重新配置成功
 * 04. 正运动学-直行工况：左右轮角速度相等，本体角速度接近0
 * 05. 正运动学-原地旋转工况：两轮角速度等大反向，本体线速度接近0
 * 06. 逆运动学-直行指令：本体仅线速度，输出两轮角速度相等
 * 07. 逆运动学-原地旋转指令：本体仅角速度，输出两轮角速度等大反向
 * 08. 正逆运动学合成工况：同时存在线速度+角速度，与理论手工计算比对
 * 09. 输入NaN / Inf 多组非法输入，返回ErrorInvalidParam，输出保留脏值
 * 10. 逆解右轮溢出，左右轮输出均保留原值
 *
 * @note
 * 1. 本文件仅属于PC-test测试工程，**禁止编译进MCU固件**；业务代码禁止include本测试文件。
 * 2. 全部为黑盒测试，仅调用公开接口，不访问类私有成员。
 * 3. 浮点数比较统一使用 test_helper::nearly_equal；禁止直接 == / != 比较浮点数值。
 * 4. 集成闭环冒烟（可选）：使用两个 MockSpeedPlant 模拟左右电机，链路验证；
 *    集成测试仅做链路连通性验收，算法正确性完全依赖上面独立数学用例。
 */

#include <cmath>
#include <limits>

#include "ALGORITHM/diff_kinematics.hpp"
#include "test_helper.hpp"
#include "error_code.hpp"
#include "units.hpp"

void test_differential_kinematics()
{
    using namespace robot_foc::algorithm;
    using namespace robot_foc::common;

    // -------- 01：未配置调用 forward / inverse，返回ErrorNotReady，输出保留脏值 --------
    {
        DifferentialKinematics kin{};
        WheelAngularVelocity wheel_in{};
        RobotVelocity body_out{};
        body_out.linear_ = MetersPerSec{99.0F};
        body_out.angular_ = RadiansPerSec{88.0F};

        auto ret_fwd = kin.forward(wheel_in, body_out);
        ROBOT_FOC_TEST_EXPECT(ret_fwd == ErrorCode::ErrorNotReady, "diff_kin 01: forward not ready");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(body_out.linear_),99.0F), "diff_kin 01: preserve linear dirty");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(body_out.angular_),88.0F), "diff_kin 01: preserve angular dirty");

        RobotVelocity body_in{};
        WheelAngularVelocity wheel_out{};
        wheel_out.left_ = MechanicalRadPerSec{77.0F};
        wheel_out.right_ = MechanicalRadPerSec{66.0F};
        auto ret_inv = kin.inverse(body_in, wheel_out);
        ROBOT_FOC_TEST_EXPECT(ret_inv == ErrorCode::ErrorNotReady, "diff_kin 01: inverse not ready");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(wheel_out.left_),77.0F), "diff_kin 01: preserve left wheel dirty");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(wheel_out.right_),66.0F), "diff_kin 01: preserve right wheel dirty");
    }

    // -------- 02：合法重配覆盖原参数，非法重配保留有效参数 --------
    {
        DifferentialKinematics kin{};
        DifferentialKinematicsConfig cfg{};
        cfg.cfg_wheel_radius_ = Meters{0.05F};
        cfg.cfg_track_width_ = Meters{0.20F};

        auto ret_cfg1 = kin.configure(cfg);
        ROBOT_FOC_TEST_EXPECT(ret_cfg1 == ErrorCode::Ok, "diff_kin 02: first configure ok");

        // 重复传入不同参数，应当覆盖配置
        DifferentialKinematicsConfig cfg_second = cfg;
        cfg_second.cfg_wheel_radius_ = Meters{0.1F};
        cfg_second.cfg_track_width_ = Meters{0.3F};
        auto ret_cfg2 = kin.configure(cfg_second);
        ROBOT_FOC_TEST_EXPECT(ret_cfg2 == ErrorCode::Ok, "diff_kin 02: second configure ok");

        const WheelAngularVelocity wheels{MechanicalRadPerSec{0.0F}, MechanicalRadPerSec{6.0F}};
        RobotVelocity body{};
        ROBOT_FOC_TEST_ASSERT(kin.forward(wheels, body) == ErrorCode::Ok, "diff_kin 02: forward after reconfigure");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(body.linear_, 0.30F), "diff_kin 02: updated radius");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(body.angular_, 2.0F), "diff_kin 02: updated track width");

        const DifferentialKinematicsConfig invalid{Meters{0.20F}, Meters{0.0F}};
        ROBOT_FOC_TEST_EXPECT(kin.configure(invalid) == ErrorCode::ErrorInvalidParam, "diff_kin 02: reject invalid reconfigure");
        RobotVelocity after_rejection{};
        ROBOT_FOC_TEST_ASSERT(kin.forward(wheels, after_rejection) == ErrorCode::Ok, "diff_kin 02: forward after rejection");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(after_rejection.linear_, 0.30F), "diff_kin 02: preserve radius");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(after_rejection.angular_, 2.0F), "diff_kin 02: preserve track width");
    }

    // -------- 03：非法配置；非法配置后实例支持重新配置成功 --------
    {
        // case1 轮半径 <= 0
        DifferentialKinematics kin1{};
        DifferentialKinematicsConfig cfg_bad1{};
        cfg_bad1.cfg_wheel_radius_ = Meters{0.0F};
        cfg_bad1.cfg_track_width_ = Meters{0.2F};
        auto ret_bad1 = kin1.configure(cfg_bad1);
        ROBOT_FOC_TEST_EXPECT(ret_bad1 == ErrorCode::ErrorInvalidParam, "diff_kin 03: wheel radius zero reject");

        // case2 轮距 <=0
        DifferentialKinematics kin2{};
        DifferentialKinematicsConfig cfg_bad2{};
        cfg_bad2.cfg_wheel_radius_ = Meters{0.05F};
        cfg_bad2.cfg_track_width_ = Meters{-0.1F};
        auto ret_bad2 = kin2.configure(cfg_bad2);
        ROBOT_FOC_TEST_EXPECT(ret_bad2 == ErrorCode::ErrorInvalidParam, "diff_kin 03: track width negative reject");

        // case3 NaN配置
        DifferentialKinematics kin3{};
        DifferentialKinematicsConfig cfg_bad3{};
        cfg_bad3.cfg_wheel_radius_ = Meters{NAN};
        cfg_bad3.cfg_track_width_ = Meters{0.2F};
        auto ret_bad3 = kin3.configure(cfg_bad3);
        ROBOT_FOC_TEST_EXPECT(ret_bad3 == ErrorCode::ErrorInvalidParam, "diff_kin 03: config NaN reject");

        // case4 非法配置之后，重试合法配置成功
        DifferentialKinematicsConfig cfg_retry{};
        cfg_retry.cfg_wheel_radius_ = Meters{0.05F};
        cfg_retry.cfg_track_width_ = Meters{0.20F};
        auto ret_retry = kin3.configure(cfg_retry);
        ROBOT_FOC_TEST_EXPECT(ret_retry == ErrorCode::Ok, "diff_kin 03: bad config then retry valid ok");
    }

    // -------- 04：正运动学-直行工况：左右轮角速度相等，本体角速度接近0 --------
    {
        DifferentialKinematics kin{};
        DifferentialKinematicsConfig cfg{};
        cfg.cfg_wheel_radius_ = Meters{0.05F};
        cfg.cfg_track_width_ = Meters{0.20F};
        ROBOT_FOC_TEST_EXPECT(kin.configure(cfg) == ErrorCode::Ok, "diff_kin 04: configure ok");

        WheelAngularVelocity wheel_in{};
        wheel_in.left_ = MechanicalRadPerSec{4.0F};
        wheel_in.right_ = MechanicalRadPerSec{4.0F};
        RobotVelocity body_out{};
        auto ret = kin.forward(wheel_in, body_out);
        ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::Ok, "diff_kin 04: forward ok");

        // v =0.05/2*(4+4)=0.2 m/s ; omega=0
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(body_out.linear_), 0.2F), "diff_kin 04: straight linear velocity");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(body_out.angular_), 0.0F), "diff_kin 04: straight angular near zero");
    }

    // -------- 05：正运动学-原地旋转工况：两轮角速度等大反向，本体线速度接近0 --------
    {
        DifferentialKinematics kin{};
        DifferentialKinematicsConfig cfg{};
        cfg.cfg_wheel_radius_ = Meters{0.05F};
        cfg.cfg_track_width_ = Meters{0.20F};
        ROBOT_FOC_TEST_EXPECT(kin.configure(cfg) == ErrorCode::Ok, "diff_kin 05: configure ok");

        WheelAngularVelocity wheel_in{};
        wheel_in.left_ = MechanicalRadPerSec{-2.0F};
        wheel_in.right_ = MechanicalRadPerSec{2.0F};
        RobotVelocity body_out{};
        auto ret = kin.forward(wheel_in, body_out);
        ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::Ok, "diff_kin 05: forward ok");

        // v=0； omega = r/L*(wr-wl) =0.05/0.2*(2 - (-2)) = 1.0 rad/s
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(body_out.linear_), 0.0F), "diff_kin 05: pivot-turn linear near zero");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(body_out.angular_), 1.0F), "diff_kin 05: pivot-turn angular velocity");
    }

    // -------- 06：逆运动学-直行指令：本体仅线速度，输出两轮角速度相等 --------
    {
        DifferentialKinematics kin{};
        DifferentialKinematicsConfig cfg{};
        cfg.cfg_wheel_radius_ = Meters{0.05F};
        cfg.cfg_track_width_ = Meters{0.20F};
        ROBOT_FOC_TEST_EXPECT(kin.configure(cfg) == ErrorCode::Ok, "diff_kin 06: configure ok");

        RobotVelocity body_in{};
        body_in.linear_ = MetersPerSec{0.3F};
        body_in.angular_ = RadiansPerSec{0.0F};
        WheelAngularVelocity wheel_out{};
        auto ret = kin.inverse(body_in, wheel_out);
        ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::Ok, "diff_kin 06: inverse ok");

        // wl = wr = v/r =0.3 /0.05 =6.0 rad/s
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(wheel_out.left_),6.0F), "diff_kin 06: straight left wheel");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(wheel_out.right_),6.0F), "diff_kin 06: straight right wheel");
    }

    // -------- 07：逆运动学-原地旋转指令：本体仅角速度，输出两轮角速度等大反向 --------
    {
        DifferentialKinematics kin{};
        DifferentialKinematicsConfig cfg{};
        cfg.cfg_wheel_radius_ = Meters{0.05F};
        cfg.cfg_track_width_ = Meters{0.20F};
        ROBOT_FOC_TEST_EXPECT(kin.configure(cfg) == ErrorCode::Ok, "diff_kin 07: configure ok");

        RobotVelocity body_in{};
        body_in.linear_ = MetersPerSec{0.0F};
        body_in.angular_ = RadiansPerSec{2.0F};
        WheelAngularVelocity wheel_out{};
        auto ret = kin.inverse(body_in, wheel_out);
        ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::Ok, "diff_kin 07: inverse ok");

        // wl = -(L*omega/2)/r = -(0.2*2/2)/0.05 = -4.0
        // wr = +(L*omega/2)/r = +4.0
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(wheel_out.left_),-4.0F), "diff_kin 07: pivot-turn left wheel");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(wheel_out.right_),4.0F), "diff_kin 07: pivot-turn right wheel");
    }

    // -------- 08：合成工况：同时存在线速度+角速度，正逆解比对理论 --------
    {
        DifferentialKinematics kin{};
        DifferentialKinematicsConfig cfg{};
        cfg.cfg_wheel_radius_ = Meters{0.05F};
        cfg.cfg_track_width_ = Meters{0.20F};
        ROBOT_FOC_TEST_EXPECT(kin.configure(cfg) == ErrorCode::Ok, "diff_kin 08: configure ok");

        // 输入本体 v=0.2 m/s , omega=1.0 rad/s
        RobotVelocity body_in{};
        body_in.linear_ = MetersPerSec{0.2F};
        body_in.angular_ = RadiansPerSec{1.0F};
        WheelAngularVelocity wheel_out{};
        auto ret_inv = kin.inverse(body_in, wheel_out);
        ROBOT_FOC_TEST_EXPECT(ret_inv == ErrorCode::Ok, "diff_kin 08: inverse ok");

        // 理论：wl=(v-0.5*L*omega)/r = (0.2 -0.1*1)/0.05 =2.0 ; wr=(0.2+0.1*1)/0.05=6.0
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(wheel_out.left_), 2.0F), "diff_kin 08: composite left wheel");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(wheel_out.right_),6.0F), "diff_kin 08: composite right wheel");

        // 再正解回去，应当还原本体速度
        RobotVelocity body_out{};
        auto ret_fwd = kin.forward(wheel_out, body_out);
        ROBOT_FOC_TEST_EXPECT(ret_fwd == ErrorCode::Ok, "diff_kin 08: forward-roundtrip ok");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(body_out.linear_),0.2F), "diff_kin 08: round-trip linear");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(body_out.angular_),1.0F), "diff_kin 08: round-trip angular");
    }

    // -------- 09：输入NaN / Inf，返回ErrorInvalidParam，输出保留脏值 --------
    {
        DifferentialKinematics kin{};
        DifferentialKinematicsConfig cfg{};
        cfg.cfg_wheel_radius_ = Meters{0.05F};
        cfg.cfg_track_width_ = Meters{0.20F};
        ROBOT_FOC_TEST_EXPECT(kin.configure(cfg) == ErrorCode::Ok, "diff_kin 09: configure ok");

        // case1 forward: left wheel NaN
        {
            WheelAngularVelocity wheel_in{};
            wheel_in.left_ = MechanicalRadPerSec{NAN};
            wheel_in.right_ = MechanicalRadPerSec{2.0F};
            RobotVelocity body_out{};
            body_out.linear_ = MetersPerSec{11.0F};
            body_out.angular_ = RadiansPerSec{22.0F};
            auto ret = kin.forward(wheel_in, body_out);
            ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::ErrorInvalidParam, "diff_kin 09: forward left NaN reject");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(body_out.linear_),11.0F), "diff_kin 09: forward preserve linear dirty");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(body_out.angular_),22.0F), "diff_kin 09: forward preserve angular dirty");
        }
        // case2 forward: right wheel Inf
        {
            WheelAngularVelocity wheel_in{};
            wheel_in.left_ = MechanicalRadPerSec{1.0F};
            wheel_in.right_ = MechanicalRadPerSec{INFINITY};
            RobotVelocity body_out{};
            body_out.linear_ = MetersPerSec{33.0F};
            body_out.angular_ = RadiansPerSec{44.0F};
            auto ret = kin.forward(wheel_in, body_out);
            ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::ErrorInvalidParam, "diff_kin 09: forward right Inf reject");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(body_out.linear_),33.0F), "diff_kin 09: forward preserve linear dirty2");
        }
        // case3 inverse: linear NaN
        {
            RobotVelocity body_in{};
            body_in.linear_ = MetersPerSec{NAN};
            body_in.angular_ = RadiansPerSec{1.0F};
            WheelAngularVelocity wheel_out{};
            wheel_out.left_ = MechanicalRadPerSec{55.0F};
            wheel_out.right_ = MechanicalRadPerSec{66.0F};
            auto ret = kin.inverse(body_in, wheel_out);
            ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::ErrorInvalidParam, "diff_kin 09: inverse linear NaN reject");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(wheel_out.left_),55.0F), "diff_kin 09: inverse preserve left dirty");
        }
        // case4 inverse: angular Inf
        {
            RobotVelocity body_in{};
            body_in.linear_ = MetersPerSec{0.5F};
            body_in.angular_ = RadiansPerSec{INFINITY};
            WheelAngularVelocity wheel_out{};
            wheel_out.left_ = MechanicalRadPerSec{77.0F};
            wheel_out.right_ = MechanicalRadPerSec{88.0F};
            auto ret = kin.inverse(body_in, wheel_out);
            ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::ErrorInvalidParam, "diff_kin 09: inverse angular Inf reject");
            ROBOT_FOC_TEST_EXPECT(nearly_equal(static_cast<float>(wheel_out.right_),88.0F), "diff_kin 09: inverse preserve right dirty");
        }
    }

    // -------- 10：左轮结果为零，右轮求和溢出，调用方的两个输出均应保留 --------
    {
        DifferentialKinematics kin{};
        const DifferentialKinematicsConfig cfg{Meters{1.0F}, Meters{2.0F}};
        ROBOT_FOC_TEST_ASSERT(kin.configure(cfg) == ErrorCode::Ok, "diff_kin 10: configure ok");

        constexpr float max_value{std::numeric_limits<float>::max()};
        const RobotVelocity body{MetersPerSec{max_value}, RadiansPerSec{max_value}};
        WheelAngularVelocity wheels{MechanicalRadPerSec{11.0F}, MechanicalRadPerSec{22.0F}};
        const auto ret = kin.inverse(body, wheels);
        ROBOT_FOC_TEST_EXPECT(ret == ErrorCode::ErrorInvalidParam, "diff_kin 10: reject right wheel overflow");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(wheels.left_, 11.0F), "diff_kin 10: preserve left output");
        ROBOT_FOC_TEST_EXPECT(nearly_equal(wheels.right_, 22.0F), "diff_kin 10: preserve right output");
    }
}
