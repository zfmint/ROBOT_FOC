/**
 * @file speed_loop.hpp
 * @brief FOC速度外环控制器
 * @details
 * 速度环作为FOC系统的外环控制器，接收转速给定与转速反馈，输出q轴电流参考值，交由内层CurrentLoop电流环执行。
 * 控制链路：转速给定 → 速度PI控制器 → 输出Iq参考 → CurrentLoop电流内环。
 *
 * 主要特性：
 * - 使用PiController作为速度外环算法；
 * - 支持速度前馈；
 * - 输出Iq电流限幅，限制给到内环的最大电流；
 * - 完整生命周期：configure配置 → 周期调用calculate → reset复位状态；
 * - 禁止拷贝/移动，防止控制器状态意外复制；
 * - 纯算法模块，无硬件、无RTOS依赖，支持PC单元测试与嵌入式运行。
 *
 * @note
 * 1. 调用周期必须与configure设置的采样时间严格保持一致，否则PI动态与积分会偏离设计；
 * 2. 速度环只产生dq电流参考，不直接输出PWM占空比，实际PWM由内层CurrentLoop完成；
 * 3. 内层CurrentLoop需要保证及时执行，内外环采样周期允许不同，典型：速度环100Hz，电流环1000Hz。
 * @warning 禁止ISR上下文执行calculate，放在FOC业务任务中周期调用。
 */
#ifndef ROBOT_FOC_ALGORITHM_SPEED_LOOP_HPP
#define ROBOT_FOC_ALGORITHM_SPEED_LOOP_HPP





#endif
