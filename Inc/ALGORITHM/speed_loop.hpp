/**
 * @file speed_loop.hpp
 * @brief FOC速度外环控制器，输出Iq电流给定，作为电流环的输入参考
 * @details
 * 速度环为FOC控制外环，采用PiController实现速度PI调节；
 * 控制目标：速度误差经过PI运算后输出Iq给定，同时对Iq输出做限幅保护。
 * 支持电压饱和标志传入，用于PI积分抗饱和（外部积分冻结）。
 * 层级关系：速度环 → 输出Iq_ref → 送入电流环CurrentLoop。
 * 核心契约：
 * 1. 必须先调用 configure() 配置成功，calculate 才允许正常运行；
 * 2. 电流环上报电压限幅且速度误差与请求 Iq 同号时冻结积分，反向时允许退饱和；
 * 3. 输出限幅：Iq 输出被约束在 [iq_min_, iq_max_] 区间；
 * 4. 控制器禁止拷贝、移动，防止积分状态意外复制；
 * 5. reset() 会清空PI内部积分状态，用于启停、故障复位场景
 * @note pi_config_.sample_time_ 应等于相邻两次速度环 calculate() 的实际调用周期。
 * 机械角速度单位：MechanicalRadPerSec（机械角速度 rad/s）。
 */

#ifndef ROBOT_FOC_ALGORITHM_SPEED_LOOP_HPP
#define ROBOT_FOC_ALGORITHM_SPEED_LOOP_HPP

#include "error_code.hpp"
#include "control_type.hpp"
#include "ALGORITHM/pid.hpp"

namespace robot_foc::algorithm
{
    /**
     * @brief 速度环配置参数
     * @var pi_config_ 速度PI控制器参数（kp、ki、采样时间、积分上下限）
     * @var iq_min_ 输出Iq下限
     * @var iq_max_ 输出Iq上限
     */
    struct SpeedLoopConfig
    {
        PiConfig pi_config_ {};
        common::Amperes iq_min_ {0.0F};
        common::Amperes iq_max_ {0.0F};
    };

    /**
     * @brief 速度环单次计算输入结构体
     * @var speed_reference_ 机械角速度给定值
     * @var speed_feedback_ 机械角速度反馈值（编码器换算得到）
     * @var current_loop_voltage_limited_ 下层电流环电压限幅标志，为 true 时按误差和请求 Iq 的方向决定是否冻结积分
     */
    struct SpeedLoopInput
    {
        common::MechanicalRadPerSec speed_reference_ {0.0F};
        common::MechanicalRadPerSec speed_feedback_ {0.0F};
        bool current_loop_voltage_limited_ {false};
    };

    /**
     * @brief FOC速度外环控制器
     * @details
     * 输入：速度给定、速度反馈、电流环饱和标志
     * 输出：Iq电流参考值，供给内层电流环
     * 内部复用PiController两阶段PI架构，支持外部积分冻结抗饱和。
     */
    class SpeedLoop final
    {
    private:
        PiController speed_pi_;
        common::Amperes iq_min_ {0.0F};
        common::Amperes iq_max_ {0.0F};
        bool configured_ {false};
    public:
        SpeedLoop() noexcept = default;
        ~SpeedLoop() noexcept = default;

        /// 禁止拷贝与移动，避免控制器状态被无意复制导致的逻辑异常
        SpeedLoop(const SpeedLoop&) = delete;
        SpeedLoop& operator=(const SpeedLoop&) = delete;
        SpeedLoop(SpeedLoop&&) = delete;
        SpeedLoop& operator=(SpeedLoop&&) = delete;

        /**
         * @brief 配置速度环参数，初始化内部PI
         * @param config 速度环配置结构体
         * @return ErrorCode::Ok 配置成功；其他错误码代表PI参数非法或重复配置
         */
        [[nodiscard]] common::ErrorCode configure(const SpeedLoopConfig& config) noexcept;

        /**
         * @brief 速度环控制计算，执行速度PI，输出Iq给定
         * @param speed_input 本次计算输入（速度给定、反馈、饱和标志）
         * @param[out] iq_reference_out 本拍限幅后的 Iq，失败时保持调用前的值。
         * @return Ok 正常计算；ErrorNotReady 未配置；ErrorInvalidParam 参数非法
         */
        [[nodiscard]] common::ErrorCode calculate(
            const SpeedLoopInput& speed_input,
            common::Amperes& iq_reference_out
        ) noexcept;

        /**
         * @brief 动态更新Iq输出限幅
         * @param iq_min Iq下限
         * @param iq_max Iq上限
         * @return ErrorCode::Ok 更新成功
         */
        [[nodiscard]] common::ErrorCode set_current_limit(
            const common::Amperes& iq_min,
            const common::Amperes& iq_max
        ) noexcept;

        /**
         * @brief 复位速度环，清空PI积分状态
         */
        void reset() noexcept;
    };
} // namespace robot_foc::algorithm
#endif
