/**
 * @file fault.hpp
 * @brief 运动故障管理模块，故障码定义与故障锁存管理器
 * @details
 * 提供底盘运动相关故障位定义，实现故障实时状态、锁存故障、首报故障的管理逻辑。
 * - active_faults_：当前实时存在的故障；
 * - latched_faults_：已经发生过，需要手动复位才能清除的锁存故障；
 * - first_faults_：本次故障组中最先触发的故障；
 *
 * 工作流程：
 *  1. 外部采集故障源，组装 FaultSnapshot 输入快照；
 *  2. 调用 update() 更新故障管理器内部状态；
 *  3. 通过 status() 获取完整故障状态；
 *  4. can_reset() 判断是否允许执行故障复位；
 *  5. reset() 执行故障复位，清除锁存与首报故障；
 *
 * @author Robot_FOC Project
 * @note
 *  - 使用位掩码方式管理多故障，同一时刻可存在多个故障；
 *  - valid_mask_ 用于过滤未启用的故障源；不在掩码内的故障位会被直接忽略；
 *  - 纯算法逻辑，无硬件依赖，PC单元测试与MCU固件共用；
 *  - 本模块只做故障状态记录，不直接驱动状态机，输出故障事件交由上层运动状态机处理。
 */

#ifndef ROBOT_FOC_MOTION_FAULT_HPP
#define ROBOT_FOC_MOTION_FAULT_HPP

#include <cstdint>

#include "error_code.hpp"

namespace robot_foc::control
{
    enum class FaultCode : std::uint32_t
    {
        None              = 0U,        ///< 无故障
        OverCurrent       = 1U << 0U,  ///< 过流故障
        Stall             = 1U << 1U,  ///< 堵转故障
        OverTemperature   = 1U << 2U,  ///< 过热故障
        EncoderFault      = 1U << 3U,  ///< 编码器异常故障
        SensorDataFalut   = 1U << 4U   ///< 传感器数据异常故障
    };

    /**
     * @brief 将单个FaultCode枚举转换为对应的bit‑mask无符号整数
     * @param fault 输入故障枚举
     * @return 对应的32位掩码位值
     */
    [[nodiscard]] constexpr std::uint32_t to_mask(
        FaultCode fault
    ) noexcept
    {
        return static_cast<uint32_t>(fault);
    }

    /**
     * @brief 全部支持故障的组合掩码
     * @details 把所有定义的故障位做按位或，用于快速赋值valid_mask_，启用全部故障检测
     */
    inline constexpr std::uint32_t kAllFaultMask =
          to_mask(FaultCode::OverCurrent)
        | to_mask(FaultCode::Stall)
        | to_mask(FaultCode::OverTemperature)
        | to_mask(FaultCode::EncoderFault)
        | to_mask(FaultCode::SensorDataFalut);

    /**
     * @brief 故障输入快照，外部周期采集后传入FaultManager::update
     * @var active_faults_ 当前检测到的实时故障位掩码
     * @var valid_mask_ 故障有效掩码，掩码bit为0的故障位会被过滤丢弃
     */
    struct FaultSnapshot
    {
        std::uint32_t active_faults_ {};
        std::uint32_t valid_mask_ {};
    };

    /**
     * @brief 故障管理器输出状态结构体
     * @var active_faults_ 当前实时生效故障掩码
     * @var latched_faults_ 锁存故障掩码，故障消失后仍然保持，必须手动复位清除
     * @var first_faults_ 本轮故障最先触发的故障掩码，用于定位根因
     */
    struct FaultStatus
    {
        std::uint32_t active_faults_ {};
        std::uint32_t latched_faults_ {};
        std::uint32_t first_faults_ {};
    };
    
    class FaultManager
    {
    private:
        // 内部故障状态
        FaultStatus status_ {};
        // 故障有效掩码
        std::uint32_t valid_mask_ {};
    public:
        FaultManager() noexcept = default;
        ~FaultManager() noexcept = default;

        /**
         * @brief 周期更新故障状态
         * @param[in] input 外部采集得到的故障快照
         * @return Ok
         */
        [[nodiscard]] common::ErrorCode update(const FaultSnapshot& input) noexcept;
        
        /**
         * @brief 复位锁存故障与首报故障
         * @return Ok / ErrorInvalidState：当前仍存在活跃故障，不允许复位
         */
        [[nodiscard]] common::ErrorCode reset() noexcept;
        
        /**
         * @brief 查询是否允许执行故障复位
         * @return true：无活跃故障，可以复位；false：存在活跃故障，禁止复位
         */
        [[nodiscard]] bool can_reset() const noexcept;
        
        /**
         * @brief 获取完整故障状态副本
         * @return FaultStatus 当前全部故障状态
         */
        [[nodiscard]] FaultStatus status() const noexcept;

        /**
         * @brief 判断是否存在任意活跃故障
         * @return true 存在活跃故障
         */
        [[nodiscard]] bool has_active_fault() const noexcept;

        /**
         * @brief 判断是否存在锁存故障
         * @return true 存在锁存未清除故障
         */
        [[nodiscard]] bool has_latched_fault() const noexcept;

        /**
         * @brief 判断指定故障是否处于活跃状态
         * @param[in] fault 需要查询的故障码
         * @return true 指定故障当前活跃
         */
        [[nodiscard]] bool is_active(FaultCode fault) const noexcept;
    };
} // namespace robot_foc::control
#endif
