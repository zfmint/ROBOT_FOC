#ifndef ROBOT_FOC_MOTION_STATE_MACHINE_HPP
#define ROBOT_FOC_MOTION_STATE_MACHINE_HPP

#include <cstddef>
#include <cstdint>
#include <iterator>

#include "error_code.hpp"

namespace robot_foc::algorithm
{
    enum class MotionState : std::uint8_t
    {
        Uninitialized,
        Idle,
        Running,
        Braking,
        FaultLocked,
        Count
    };

    enum class MotionEvent : std::uint8_t
    {
        InitCompleted,
        StartRequested,
        StopRequested,
        StopCompleted,
        FaultDetected,
        ResetAuthorized,
        Count
    };

    class MotionStateMachine
    {
    private:
        using StateHandler = common::ErrorCode(*)(MotionEvent event, MotionState& next_state) noexcept;

        MotionState state_ {MotionState::Uninitialized};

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
