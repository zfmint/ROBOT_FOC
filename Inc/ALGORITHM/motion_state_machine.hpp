/**
 * @file motion_state_machine.hpp
 * @brief 底盘运动状态机
 *
 * @details
 * 采用事件驱动方式管理底盘运动状态。
 * 通过状态处理函数表完成事件分发，
 * 并在状态校验通过后统一提交候选状态。
 *
 * 支持状态：
 * - Uninitialized：未初始化
 * - Idle：待机
 * - Running：运行
 * - Braking：制动
 * - FaultLocked：故障锁止
 *
 * @note
 * - 初始状态为 Uninitialized。
 * - 任意有效状态均允许进入故障锁止。
 * - 故障复位后重新进入 Uninitialized。
 * - 本模块不负责故障检测、速度计算及驱动输出。
 * - 调用方负责保证状态机访问的串行化。
 */

#ifndef ROBOT_FOC_MOTION_STATE_MACHINE_HPP
#define ROBOT_FOC_MOTION_STATE_MACHINE_HPP

#include <cstddef>
#include <cstdint>
#include <iterator>

#include "error_code.hpp"

namespace robot_foc::algorithm
{
    /**
     * @brief 底盘运动状态
     * @details 描述底盘运动控制过程中的顶层状态。
     *          状态机只负责状态迁移，不负责电机电流环、速度环或故障诊断。
     */
    enum class MotionState : std::uint8_t
    {
        // 未初始化状态
        Uninitialized,
        // 初始化完成，等待启动请求
        Idle,
        // 正常运行
        Running,
        // 执行制动或停止流程
        Braking,
        // 故障锁止状态
        FaultLocked,
        // 状态计数
        Count
    };

    /**
     * @brief 底盘运动状态机输入事件
     * @details 事件表示上层发生的请求或状态变化。
     *          状态机根据当前状态和事件决定是否迁移。
     */
    enum class MotionEvent : std::uint8_t
    {
        // 初始化完成
        InitCompleted,
        // 请求启动
        StartRequested,
        // 请求停止
        StopRequested,
        // 停止流程完成
        StopCompleted,
        // 检测到故障
        FaultDetected,
        // 故障复位已授权
        ResetAuthorized,
        // 事件计数
        Count
    };

    class MotionStateMachine
    {
    private:
        /// @brief 当前状态
        MotionState state_ {MotionState::Uninitialized};

        /**
         * @brief 状态处理函数类型
         * @param[in] event 当前输入事件
         * @param[in,out] next_state 候选下一状态，
         *                         调用前初始化为当前状态
         * @return Ok 表示事件处理成功
         * @note
         * - 保持当前状态时无需修改 next_state。
         * - 返回错误时不提交候选状态。
         * - Count 为非法状态，不允许作为候选状态。
         * - 状态统一由 handle_event() 提交。
         */
        using StateHandler = common::ErrorCode(*)(MotionEvent event, MotionState& next_state) noexcept;

        [[nodiscard]] static common::ErrorCode handle_uninitialized(
            MotionEvent event,
            MotionState& next_state
        ) noexcept;
        [[nodiscard]] static common::ErrorCode handle_idle(
            MotionEvent event,
            MotionState& next_state
        ) noexcept;
        [[nodiscard]] static common::ErrorCode handle_running(
            MotionEvent event,
            MotionState& next_state
        ) noexcept;
        [[nodiscard]] static common::ErrorCode handle_braking(
            MotionEvent event,
            MotionState& next_state
        ) noexcept;
        [[nodiscard]] static common::ErrorCode handle_fault_locked(
            MotionEvent event,
            MotionState& next_state
        ) noexcept;

        static constexpr StateHandler handlers_[] =
        {
            &handle_uninitialized,
            &handle_idle,
            &handle_running,
            &handle_braking,
            &handle_fault_locked
        };

        static_assert(
            std::size(handlers_) == static_cast<std::size_t>(MotionState::Count),
            "Motion state handler count mismatch"
        );

    public:
        MotionStateMachine() noexcept = default;
        ~MotionStateMachine() noexcept = default;

        MotionStateMachine(const MotionStateMachine&) = delete;
        MotionStateMachine& operator=(const MotionStateMachine&) = delete;
        MotionStateMachine(MotionStateMachine&&) = delete;
        MotionStateMachine& operator=(MotionStateMachine&&) = delete;

        [[nodiscard]] common::ErrorCode handle_event(MotionEvent event) noexcept;

        [[nodiscard]] MotionState get_state() const noexcept;

    };
} // namespace robot_foc::algorithm

#endif
