
#include "ALGORITHM/velocity_ramp.hpp"

#include <cmath>

#include "error_code.hpp"
#include "units.hpp"
#include "ALGORITHM/diff_kinematics.hpp"

namespace robot_foc::algorithm
{
    [[nodiscard]] common::ErrorCode VelocityRamp::calculate_axis(
        const float current_velocity,
        const float target_velocity,
        const float max_acceleration,
        const float max_deceleration,
        const common::Seconds dt,
        float& output
    ) noexcept
    {
        float start = current_velocity;
        float goal = target_velocity;
        float use_time = dt;
        float result {0.0F};
        // 判断目标速度与当前速度是否反向
        const bool is_reversing = {((start > 0.0F) && (goal < 0.0F)) 
                          || ((start < 0.0F) && (goal > 0.0F))};
        if (is_reversing)
        {
            // 如果反向，计算当前速度回零的时间
            const float brake_time = std::abs(start)/max_deceleration;
            if (!std::isfinite(brake_time))
            {
                return common::ErrorCode::ErrorInvalidParam;
            }
            if (use_time <= brake_time)
            {
                // 若当前采样时间小于回零时间，目标设置为0
                goal = 0.0F;
            }
            else
            {
                start = 0.0F;
                use_time = dt - brake_time;
            }
        }
        // 判断是否需要使用加速度
        const bool is_accelerating = std::abs(goal) > std::abs(start);
        // 选择加减速限制
        const float rate_limit = is_accelerating ? max_acceleration : max_deceleration;
        // 本周期最大允许速度变化量
        const float max_delta = rate_limit * use_time;
        // 当前阶段剩余速度差
        const float error = goal - start;
        if (!std::isfinite(max_delta) || !std::isfinite(error))
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        if (std::abs(error) <= max_delta)
        {
            result = goal;
        }
        else
        {
            result = start + std::copysign(max_delta, error);
        }
        if (!std::isfinite(result))
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        output = result;
        return common::ErrorCode::Ok;
    }

    void VelocityRamp::reset() noexcept
    {
        current_velocity_.angular_ = 0.0F;
        current_velocity_.linear_ = 0.0F;
    }

    [[nodiscard]] common::ErrorCode VelocityRamp::configure(
        const VelocityRampConfig& config
    ) noexcept
    {
        if (configured_)
        {
            return common::ErrorCode::ErrorAlreadyInit;
        }
        if (!(std::isfinite(config.max_angular_acceleration_))
         || (config.max_angular_acceleration_ <= 0)
         || !(std::isfinite(config.max_angular_deceleration_))
         || (config.max_angular_deceleration_ <= 0)
         || !(std::isfinite(config.max_linear_acceleration_))
         || (config.max_linear_acceleration_ <= 0)
         || !(std::isfinite(config.max_linear_deceleration_))
         || (config.max_linear_deceleration_ <= 0)
         || !(std::isfinite(config.max_dt_))
         || (config.max_dt_ <= 0)
        )
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        reset();
        config_ = config;
        configured_ = true;
        return common::ErrorCode::Ok;
    }

    [[nodiscard]] common::ErrorCode VelocityRamp::synchronize(
        const RobotVelocity& actual_velocity
    ) noexcept
    {
        if (!configured_)
        {
            return common::ErrorCode::ErrorNotReady;
        }
        if (!std::isfinite(actual_velocity.angular_)
         ||(!std::isfinite(actual_velocity.linear_))
        )
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        current_velocity_ = actual_velocity;
        return common::ErrorCode::Ok;
    }

    [[nodiscard]] common::ErrorCode VelocityRamp::update(
        const RobotVelocity& target,
        common::Seconds dt,
        RobotVelocity& output
    ) noexcept
    {
        RobotVelocity result {};
        if (!configured_)
        {
            return common::ErrorCode::ErrorNotReady;
        }
        if (!std::isfinite(target.angular_)
         || !std::isfinite(target.linear_)
         || !std::isfinite(dt)
         || (dt <= 0.0F)
         || (dt > config_.max_dt_)
        )
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        auto ret_linear = calculate_axis(
            current_velocity_.linear_,
            target.linear_,
            config_.max_linear_acceleration_,
            config_.max_linear_deceleration_,
            dt,
            result.linear_);
        if (ret_linear != common::ErrorCode::Ok)
        {
            return ret_linear;
        }
        auto ret_angular = calculate_axis(
            current_velocity_.angular_,
            target.angular_,
            config_.max_angular_acceleration_,
            config_.max_angular_deceleration_,
            dt,
            result.angular_);
        if (ret_angular != common::ErrorCode::Ok)
        {
            return ret_angular;
        }
        current_velocity_ = result;
        output = result;
        return common::ErrorCode::Ok;
    }
} // namespace robot_foc::algorithm
