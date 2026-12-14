/**
 * @file differential_kinematics.cpp
 * @brief 两轮差速机器人运动学求解器实现
 * @details
 * 实现 DifferentialKinematics 的正运动学、逆运动学与参数配置。
 * 公式：
 *  轮边线速度：v = Ω * r
 *  正运动学：
 *  v = r/2(ωR + ωL)
 *  Ω = r/L(ωR - ωL)
 *  逆运动学：
 *  ωL = (v - (L/2)Ω)/r
 *  ωR = (v + (L/2)Ω)/r
 *  再转回轮角速度：Ω = v / r
 *
 * 校验规则：
 *  - configure：轮半径、轮距必须 > 0；已配置时覆盖旧参数
 *  - forward / inverse：未配置返回 ErrorNotReady；计算异常时不修改输出
 * @author Robot_FOC Project
 * @note 纯几何运动学，无动力学、打滑、惯性；MCU 与 PC 测试共用
 */

#include "ALGORITHM/diff_kinematics.hpp"

#include <cmath>

namespace robot_foc::algorithm
{
    common::ErrorCode DifferentialKinematics::configure(
        const DifferentialKinematicsConfig& config
    ) noexcept
    {
        if (!std::isfinite(config.cfg_track_width_) 
         || (config.cfg_track_width_ <= 0.0F)
         || !std::isfinite(config.cfg_wheel_radius_)
         || (config.cfg_wheel_radius_ <= 0.0F)
        )
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        wheel_radius_ = config.cfg_wheel_radius_;
        track_width_ = config.cfg_track_width_;
        configured_ = true;
        return common::ErrorCode::Ok;
    }

    [[nodiscard]] common::ErrorCode DifferentialKinematics::forward(
        const WheelAngularVelocity& input, 
        RobotVelocity& output
    )const noexcept
    {
        RobotVelocity result {};
        if (!configured_)
        {
            return common::ErrorCode::ErrorNotReady;
        }
        if (!std::isfinite(input.left_)
         || !std::isfinite(input.right_)
        )
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        result.linear_ = 0.5F * wheel_radius_ * (input.right_ + input.left_);
        if (!std::isfinite(result.linear_))
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        result.angular_ = (wheel_radius_/track_width_) * (input.right_ - input.left_);
        if (!std::isfinite(result.angular_))
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        output = result;
        return common::ErrorCode::Ok;
    }

    [[nodiscard]] common::ErrorCode DifferentialKinematics::inverse(
        const RobotVelocity& input, 
        WheelAngularVelocity& output
    )const noexcept
    {
        WheelAngularVelocity result {};
        if (!configured_)
        {
            return common::ErrorCode::ErrorNotReady;
        }
        if (!std::isfinite(input.angular_)
         || !std::isfinite(input.linear_)
        )
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        result.left_ = (input.linear_ - (0.5F * track_width_ * input.angular_))/wheel_radius_;
        if (!std::isfinite(result.left_))
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        result.right_ = (input.linear_ + (0.5F * track_width_ * input.angular_))/wheel_radius_;
        if (!std::isfinite(result.right_))
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        output = result;
        return common::ErrorCode::Ok;
    }

} // namespace robot_foc::algorithm


