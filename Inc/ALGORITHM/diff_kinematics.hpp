/**
 * @file differential_kinematics.hpp
 * @brief 两轮差速机器人运动学求解器
 * @details
 * 实现标准差速底盘正、逆运动学几何解算。
 * 正运动学：左右轮机械角速度 → 机器人本体线速度、角速度；
 * 逆运动学：期望本体速度 → 左右轮目标机械角速度。
 * 使用流程：
 *  1. 填充 DifferentialKinematicsConfig，调用 configure() 完成配置；
 *  2. 调用 forward() 由轮速计算本体反馈速度；
 *  3. 调用 inverse() 由期望本体速度下发目标轮速。
 * @author Robot_FOC Project
 * @note
 *  - cfg_wheel_radius_、cfg_track_width_ 必须大于 0；
 *  - 未配置时调用 forward / inverse 返回 ErrorNotReady；
 *  - 配置成功后重复 configure 覆盖参数；
 *  - 计算失败时输出参数不会被修改；
 *  - 单元测试：Test/Src/test_differential_kinematics.cpp
 * @warning 本模块不做速度限幅，限幅逻辑交由上层速度控制器处理
 */

#ifndef ROBOT_FOC_ALGORITHM_DIFF_KINEMATICS_HPP
#define ROBOT_FOC_ALGORITHM_DIFF_KINEMATICS_HPP

#include "units.hpp"
#include "error_code.hpp"

namespace robot_foc::algorithm
{
    /**
     * @brief 左右轮机械角速度
     * @var left_ 左轮机械角速度
     * @var right_ 右轮机械角速度
     */    struct WheelAngularVelocity
    {
        common::MechanicalRadPerSec left_ {0.0F};
        common::MechanicalRadPerSec right_ {0.0F};
    };

    /**
     * @brief 机器人本体速度
     * @var linear_ 本体线速度
     * @var angular_ 本体角速度
     */
    struct RobotVelocity
    {
        common::MetersPerSec linear_ {0.0F};
        common::RadiansPerSec angular_ {0.0F};
    };

    /**
     * @brief 差速运动学配置参数
     * @var cfg_wheel_radius_ 轮子半径
     * @var cfg_track_width_ 轮距（左右轮中心间距）
     */
    struct DifferentialKinematicsConfig
    {
        common::Meters cfg_wheel_radius_ {0.0F};
        common::Meters cfg_track_width_ {0.0F};
    };
    
    class DifferentialKinematics
    {
    private:
        // 轮子半径
        common::Meters wheel_radius_ {0.0F};
        // 轮距
        common::Meters track_width_ {0.0F};
        // 配置完成标志
        bool configured_ {false};

    public:
        DifferentialKinematics() noexcept = default;
        ~DifferentialKinematics() noexcept = default;

        // 禁止拷贝、禁止移动，防止无意复制控制器状态
        DifferentialKinematics(const DifferentialKinematics&) = delete;
        DifferentialKinematics& operator=(const DifferentialKinematics&) = delete;
        DifferentialKinematics(DifferentialKinematics&&) = delete;
        DifferentialKinematics& operator=(DifferentialKinematics&&) = delete;

        /**
         * @brief 配置差速运动学参数
         * @param[in] config 配置：轮半径、轮距
         * @return
         * - Ok：配置成功
         * - ErrorInvalidParam：半径或轮距不大于 0
         */
        [[nodiscard]] common::ErrorCode configure(const DifferentialKinematicsConfig& config) noexcept;

        /**
         * @brief 正运动学：轮角速度解算本体速度
         * @param[in] input 左右轮角速度
         * @param[out] output 输出本体线速度、角速度
         * @return
         * - Ok：计算正常
         * - ErrorNotReady：尚未配置
         */
        [[nodiscard]] common::ErrorCode forward(const WheelAngularVelocity& input, RobotVelocity& output)const noexcept;

        /**
         * @brief 逆运动学：本体期望速度解算目标轮角速度
         * @param[in] input 期望本体速度
         * @param[out] output 输出左右轮目标角速度
         * @return
         * - Ok：计算正常
         * - ErrorNotReady：尚未配置
         */
        [[nodiscard]] common::ErrorCode inverse(const RobotVelocity& input, WheelAngularVelocity& output)const noexcept;
    };

} // namespace robot_foc::algorithm

#endif
