/**
 * @file motion_state_machine.cpp
 * @brief 运动控制状态机实现
 * @details
 * 实现底盘运动有限状态机，采用状态表+状态处理函数分发架构。
 * 状态集合：Uninitialized / Idle / Running / Braking / FaultLocked
 *
 * 公共规则：
 *  - 收到 FaultDetected 事件，无条件切入 FaultLocked；
 *  - 非法状态索引、空状态处理器、越界下一状态，自动锁入 FaultLocked 并返回错误码；
 *  - 事件越界直接返回 ErrorInvalidParam，不改变状态；
 *  - 各状态 handler 只负责校验迁移合法性、填写 next_state；返回非 Ok 则本次状态不提交；
 *  - 正常状态迁移在 handle_event() 末尾统一提交。
 *
 * 迁移概要：
 *  - Uninitialized + InitCompleted  -> Idle
 *  - Idle + StartRequested          -> Running
 *  - Braking + StartRequested       -> Running
 *  - Running + StopRequested        -> Braking
 *  - Braking + StopCompleted        -> Idle
 *  - FaultLocked + ResetAuthorized  -> Uninitialized
 *  - 任意状态收到 FaultDetected 直接进入 FaultLocked
 *
 * 允许无状态变更的事件：如 Running 收到 StartRequested、FaultLocked 收到 StopRequested，返回 Ok，状态保持不变。
 *
 * @author Robot_FOC Project
 * @note
 *  - 所有接口 noexcept，适合实时控制链路；
 *  - 状态迁移不附带动作回调；如需进入/退出动作，在调用方或 handler 外部扩展；
 *  - 故障锁状态下仅 ResetAuthorized 可以恢复。
 */

#include "CONTROL/motion_state_machine.hpp"

#include <cstddef>
#include <cstdint>
#include <iterator>

#include "error_code.hpp"

namespace robot_foc::control
{
    [[nodiscard]] common::ErrorCode MotionStateMachine::handle_event(
        MotionEvent event
    ) noexcept
    {
        // 1. 获取当前状态索引
        const auto index = static_cast<std::size_t>(state_);

        // 2. 检查内部状态是否合法
        if (index >= std::size(handlers_))
        {
            state_ = MotionState::FaultLocked;
            return common::ErrorCode::ErrorInvalidState;
        }
        
        // 3. 检查输入事件是否合法
        if (event >= MotionEvent::Count)
        {
            return common::ErrorCode::ErrorInvalidParam;
        }

        // 4. 创建候选下一状态
        MotionState next_state = state_;

        // 5. 公共故障事件处理
        if (event == MotionEvent::FaultDetected)
        {
            next_state = MotionState::FaultLocked;
        }
        else
        {

            // 6. 普通事件通过函数指针分发
            const auto handler = handlers_[index];
            if (handler == nullptr)
            {
                state_ = MotionState::FaultLocked;
                return common::ErrorCode::ErrorInvalidState;
            }

            // 7. 检查处理函数返回值
            const auto ret = handler(event, next_state);
            if (ret != common::ErrorCode::Ok)
            {
                return ret;
            }
        }

        // 8. 检查候选状态合法性
        if (next_state >= MotionState::Count)
        {
            state_ = MotionState::FaultLocked;
            return common::ErrorCode::ErrorInvalidState;
        }
        
        // 9. 统一提交状态
        state_ = next_state;
        return common::ErrorCode::Ok;
    }

    [[nodiscard]] common::ErrorCode MotionStateMachine::handle_uninitialized(
        MotionEvent event,
        MotionState& next_state
    ) noexcept
    {
        if (event == MotionEvent::InitCompleted)
        {
            next_state = MotionState::Idle;
            return common::ErrorCode::Ok;
        }
        return common::ErrorCode::ErrorNotReady;
    }

    [[nodiscard]] common::ErrorCode MotionStateMachine::handle_idle(
        MotionEvent event,
        MotionState& next_state
    ) noexcept
    {
        switch (event)
        {
            case MotionEvent::InitCompleted:
                return common::ErrorCode::ErrorAlreadyInit;

            case MotionEvent::StartRequested:
                next_state = MotionState::Running;
                return common::ErrorCode::Ok;

            case MotionEvent::StopRequested:
                return common::ErrorCode::Ok;

            default:
                return common::ErrorCode::ErrorInvalidTransition;
        }
    }
    
    [[nodiscard]] common::ErrorCode MotionStateMachine::handle_running(
        MotionEvent event,
        MotionState& next_state
    ) noexcept
    {
        switch (event)
        {
        case MotionEvent::StartRequested:
            return common::ErrorCode::Ok;

        case MotionEvent::StopRequested:
            next_state = MotionState::Braking;
            return common::ErrorCode::Ok;

        case MotionEvent::InitCompleted:
            return common::ErrorCode::ErrorAlreadyInit;

        default:
            return common::ErrorCode::ErrorInvalidTransition;
        }
    }

    [[nodiscard]] common::ErrorCode MotionStateMachine::handle_braking(
        MotionEvent event,
        MotionState& next_state
    ) noexcept
    {
        switch (event)
        {
        case MotionEvent::InitCompleted:
            return common::ErrorCode::ErrorAlreadyInit;

        case MotionEvent::StartRequested:
            next_state = MotionState::Running;
            return common::ErrorCode::Ok;

        case MotionEvent::StopRequested:
            return common::ErrorCode::Ok;

        case MotionEvent::StopCompleted:
            next_state = MotionState::Idle;
            return common::ErrorCode::Ok;

        default:
            return common::ErrorCode::ErrorInvalidTransition;
        }
    }

    [[nodiscard]] common::ErrorCode
    MotionStateMachine::handle_fault_locked(
        MotionEvent event,
        MotionState& next_state
    ) noexcept
    {
        switch (event)
        {
            case MotionEvent::ResetAuthorized:
                next_state = MotionState::Uninitialized;
                return common::ErrorCode::Ok;

            case MotionEvent::StopRequested:
                return common::ErrorCode::Ok;

            default:
                return common::ErrorCode::ErrorInvalidTransition;
        }
    }

    [[nodiscard]] MotionState MotionStateMachine::get_state() const noexcept
    {
        return state_;
    }

} // namespace robot_foc::control

