/**
 * @file velocity_ramp.hpp
 * @brief 底盘速度斜坡生成器，支持独立加、减速度限制
 * @details
 * 对底盘目标速度 RobotVelocity 做平滑斜坡处理
 * 加速与减速度可以配置不同值，满足启动柔和、快速制动的需求。
 *
 * 核心逻辑：
 *  1. 每帧调用 update，传入目标速度与采样时间 dt；
 *  2. 内部函数 calculate_axis 对线速度、角速度单轴分别限变化率；
 *  3. 提供 synchronize 同步接口，把斜坡内部状态对齐实际反馈速度；
 *  4. reset 将斜坡状态清零；configure 校验参数，一次性锁定配置。
 * 
 * 使用流程：
 *  1. 填充 VelocityRampConfig，调用 configure() 完成配置；
 *  2. 控制周期内调用 update(target, dt, out) 获取斜坡平滑后的速度；
 *  3. 需要对齐真实反馈时调用 synchronize(actual_velocity)；
 *  4. reset() 重置内部速度状态为 0。
 * @author Robot_FOC Project
 * @note
 *  - 速度绝对值增大时使用加速度限制，减小时使用减速度限制。
 *    方向切换时先减速至零，再利用剩余时间反向加速。
 *  - 输入 dt 由外部提供，模块会校验是否超过 max_dt_；
 *  - 不自动滤波，仅做变化率钳位；浮点运算使用 float。
 */

#ifndef ROBOT_FOC_VELOCITY_RAMP_HPP
#define ROBOT_FOC_VELOCITY_RAMP_HPP

#include "units.hpp"
#include "error_code.hpp"
#include "ALGORITHM/diff_kinematics.hpp"

namespace robot_foc::algorithm
{
    /**
     * @brief 速度斜坡配置
     * @var max_linear_acceleration_ 最大线加速度
     * @var max_linear_deceleration_ 最大线减速度
     * @var max_angular_acceleration_ 最大角加速度
     * @var max_angular_deceleration_ 最大角减速度
     * @var max_dt_ 最大允许控制周期
     */
    struct VelocityRampConfig
    {
        common::MetersPerSecondSquared max_linear_acceleration_ {0.0F};
        common::MetersPerSecondSquared max_linear_deceleration_ {0.0F};
        common::RadiansPerSecondSquared max_angular_acceleration_ {0.0F};
        common::RadiansPerSecondSquared max_angular_deceleration_ {0.0F};
        common::Seconds max_dt_ {0.0F};
    };

    class VelocityRamp
    {
    private:
        // 当前斜坡输出速度
        RobotVelocity current_velocity_ {};

        // 静态配置
        VelocityRampConfig config_ {};

        // 配置完成标志
        bool configured_ {false};
    
        /**
         * @brief 单轴速度斜坡计算辅助函数
         * @param current_velocity 当前斜坡状态值
         * @param target_velocity 该轴目标值
         * @param max_acceleration 最大允许加速度（正值）
         * @param max_deceleration 最大允许减速度（正值）
         * @param dt 本次采样时间
         * @param[out] output 输出钳位后的速度
         * @return Ok / ErrorInvalidParam
         */
        [[nodiscard]] static common::ErrorCode calculate_axis(
            const float current_velocity,
            const float target_velocity,
            const float max_acceleration,
            const float max_deceleration,
            const common::Seconds dt,
            float& output
        ) noexcept;

    public:
        VelocityRamp() noexcept = default;
        ~VelocityRamp() noexcept = default;
        
        VelocityRamp(const VelocityRamp&) = delete;
        VelocityRamp& operator=(const VelocityRamp&) = delete;
        VelocityRamp(VelocityRamp&&) = delete;
        VelocityRamp& operator=(VelocityRamp&&) = delete;
        
        /**
         * @brief 配置斜坡参数并校验
         * @param[in] config 配置结构体
         * @return Ok：配置成功；ErrorInvalidParam：参数非法；ErrorAlreadyInit：已配置
         */
        [[nodiscard]] common::ErrorCode configure(
            const VelocityRampConfig& config
        ) noexcept;
        
        /**
         * @brief 周期更新，输出斜坡平滑后的底盘速度
         * @param[in] target 底盘期望目标速度
         * @param[in] dt 本次更新间隔，单位为秒，要求 0 < dt <= max_dt_
         * @param[out] output 斜坡输出速度
         * @note 计算失败时，内部状态及输出参数保持不变
         * @return Ok / ErrorNotReady / ErrorInvalidParam
         */
        [[nodiscard]] common::ErrorCode update(
            const RobotVelocity& target,
            common::Seconds dt,
            RobotVelocity& output
        ) noexcept;
        
        /**
         * @brief 同步斜坡内部状态到实际反馈速度
         * @param[in] actual_velocity 底盘真实反馈速度
         * @return Ok / ErrorNotReady / ErrorInvalidParam
         * @note 仅在初始化同步或上层允许的状态转换时调用
         * @note 同步失败时，内部状态保持不变
         */
        [[nodiscard]] common::ErrorCode synchronize(
            const RobotVelocity& actual_velocity
        ) noexcept;
        
        /**
         * @brief 重置斜坡内部速度状态为 0
         */
        void reset() noexcept;

    };
} // namespace robot_foc::algorithm
#endif
