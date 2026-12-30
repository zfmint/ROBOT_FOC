#include "CONTROL/fault.hpp"

#include <cstdint>

namespace robot_foc::control
{
    [[nodiscard]] FaultStatus FaultManager::status() const noexcept
    {
        return status_;
    }

    [[nodiscard]] bool FaultManager::has_active_fault() const noexcept
    {
        return status_.active_faults_ != 0U;
    }

    [[nodiscard]] bool FaultManager::has_latched_fault() const noexcept
    {
        return status_.latched_faults_ != 0U;
    }

    [[nodiscard]] bool FaultManager::is_active(
        FaultCode fault
    ) const noexcept
    {
        const std::uint32_t mask = to_mask(fault);
        if (mask == 0U)
        {
            return false;
        }
        if ((mask & (mask - 1U)) != 0U)
        {
            return false;
        }
        
        if ((mask & ~kAllFaultMask) != 0U)
        {
            return false;
        }
        return (status_.active_faults_ & mask) != 0U;
    }

    [[nodiscard]] bool FaultManager::can_reset() const noexcept
    {
        if (has_active_fault())
        {
            return false;
        }
        if ((valid_mask_ & kAllFaultMask) != kAllFaultMask)
        {
            return false;
        }
        return true;
    }

    [[nodiscard]] common::ErrorCode FaultManager::reset() noexcept
    {
        if (!can_reset())
        {
            return common::ErrorCode::ErrorNotReady;
        }

        status_ = {};

        return common::ErrorCode::Ok;
    }

    [[nodiscard]] common::ErrorCode FaultManager::update(
        const FaultSnapshot& input
    ) noexcept
    {
        // 检查活动故障是否包含未定义位
        if ((input.active_faults_ & ~kAllFaultMask) != 0U)
        {
            return common::ErrorCode::ErrorInvalidParam;
        }

        // 检查检测有效性掩码是否包含未定义位
        if ((input.valid_mask_ & ~kAllFaultMask) != 0U)
        {
            return common::ErrorCode::ErrorInvalidParam;
        }

        // 检查无效检测项是否报告了活动故障
        if ((input.active_faults_ & ~input.valid_mask_) != 0U)
        {
            return common::ErrorCode::ErrorInvalidParam;
        }

        FaultStatus next_status = status_;
        // 更新当前活动故障
        const std::uint32_t preserved_faults =
            status_.active_faults_ & ~input.valid_mask_;

        next_status.active_faults_ =
            preserved_faults | input.active_faults_;
        
        // 更新锁存故障
        next_status.latched_faults_ |=
            next_status.active_faults_;

        // 更新首次故障
        if (next_status.first_faults_ == 0U
            && next_status.active_faults_ != 0U)
        {
            next_status.first_faults_ =
                next_status.active_faults_;
        }
        if (input.valid_mask_ == kAllFaultMask)
        {
            valid_mask_ = input.valid_mask_;
        }
        status_ = next_status;
        return common::ErrorCode::Ok;
    }
} // namespace robot_foc::control
