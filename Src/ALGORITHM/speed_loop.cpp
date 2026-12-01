/**
 * @file speed_loop.cpp
 * @brief FOC速度外环控制器实现
 * @details
 * 速度环作为FOC控制外环，基于PiController两阶段PI架构实现速度闭环；
 * 接收机械角速度给定与反馈，下层电流环电压饱和标志用于外部积分冻结抗饱和；
 * PI输出经过Iq限幅后，输出Iq参考值给到内层CurrentLoop。
 *
 * 调用顺序契约：
 * 1. configure() 仅允许在未配置状态调用；重复配置返回错误
 * 2. 每次控制周期调用 calculate()，传入速度输入，得到Iq给定
 * 3. 故障/启停时调用 reset()，清除PI积分，避免积分残留
 * 4. set_current_limit() 支持运行时动态修改Iq限幅边界
 *
 * @note 采样时间由内部PiConfig统一管理，采样周期低于电流环采样周期、与编码器采样周期一致
 */

#include "ALGORITHM/speed_loop.hpp"

#include <cmath>

#include "error_code.hpp"
#include "ALGORITHM/pid.hpp"

namespace robot_foc::algorithm
{
    [[nodiscard]] common::ErrorCode SpeedLoop::configure(
        const SpeedLoopConfig& config
    ) noexcept
    {
        if (configured_)
        {
            return common::ErrorCode::ErrorAlreadyInit;
        }
        if ((!std::isfinite(config.iq_max_))
         || (config.iq_max_ < 0.0F) 
         || (!std::isfinite(config.iq_min_))
         || ((config.iq_min_ > 0.0F))
        )
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        const auto ret_pi = speed_pi_.configure(config.pi_config_);
        if (ret_pi != common::ErrorCode::Ok)
        {
            return ret_pi;
        }
        iq_max_ = config.iq_max_;
        iq_min_ = config.iq_min_;
        configured_ = true;
        return common::ErrorCode::Ok;
    }

    void SpeedLoop::reset() noexcept
    {
        speed_pi_.reset();
    }

    [[nodiscard]] common::ErrorCode SpeedLoop::set_current_limit(
        const common::Amperes& iq_min,
        const common::Amperes& iq_max
    ) noexcept
    {
        if (!configured_)
        {
            return common::ErrorCode::ErrorNotReady;
        }
        if ((!std::isfinite(iq_max))
         || (iq_max < 0.0F) 
         || (!std::isfinite(iq_min))
         || ((iq_min > 0.0F))
        )
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        iq_min_ = iq_min;
        iq_max_ = iq_max;
        return common::ErrorCode::Ok;
    }

    [[nodiscard]] common::ErrorCode SpeedLoop::calculate(
        const SpeedLoopInput& speed_input,
        common::Amperes& iq_reference_out
    ) noexcept
    {
        PiController::PiPreview iq_pre {};
        common::MechanicalRadPerSec speed_error {0.0F};
        common::Amperes request_iq {0.0F};
        common::Amperes iq_result {0.0F};
        bool limit_flag {false};
        bool external_integral_freeze {false};
        PiController::PreparedState iq_next {};
        const SpeedLoopInput& input = speed_input;
        if (!configured_)
        {
            return common::ErrorCode::ErrorNotReady;
        }

        if ((!std::isfinite(input.speed_reference_))
         ||(!std::isfinite(input.speed_feedback_))
        )
        {
            return common::ErrorCode::ErrorInvalidParam;
        }
        speed_error = input.speed_reference_ - input.speed_feedback_;

        const auto ret_pipre = speed_pi_.preview(
            input.speed_reference_,
            input.speed_feedback_,
            iq_pre
        );
        if (ret_pipre != common::ErrorCode::Ok)
        {
            return ret_pipre;
        }

        request_iq = iq_pre.get_request_output();
        if (request_iq > iq_max_)
        {
            iq_result = iq_max_;
            limit_flag = true;
        }
        else if (request_iq < iq_min_)
        {
            iq_result = iq_min_;
            limit_flag = true;
        }
        else
        {
            iq_result = request_iq;
        }
        
        external_integral_freeze =(
            input.current_loop_voltage_limited_
            &&((speed_error > 0.0F && request_iq > 0.0F)
                ||(speed_error < 0.0F && request_iq < 0.0F))
            );

        const auto ret_iqnext = speed_pi_.prepare_update(
            iq_pre,
            iq_result,
            limit_flag,
            iq_next,
            external_integral_freeze
        );
        if (ret_iqnext != common::ErrorCode::Ok)
        {
            return ret_iqnext;
        }

        const auto ret_result = speed_pi_.commit(iq_next);
        if (ret_result != common::ErrorCode::Ok)
        {
            return ret_result;
        }
        iq_reference_out = iq_result;
        return common::ErrorCode::Ok;
    }




} // namespace robot_foc::algorithm

