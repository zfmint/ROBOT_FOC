/**
 * @file error_code.hpp
 * @brief 驱动层、业务层通用错误码定义
 * @details 跨模块统一返回状态；多种失败场景禁止使用裸bool；
 *          调试辅助函数 error_code_to_str 为inline，可直接在头文件。
 */

#ifndef ROBOT_FOC_COMMON_ERROR_CODE_HPP
#define ROBOT_FOC_COMMON_ERROR_CODE_HPP

namespace robot_foc::common
{
    /**
     * @brief 全局通用错误码
     * @note Ok代表成功，其余为各类失败状态
     */
    enum class ErrorCode
    {
        Ok,                     ///< 操作成功

        ErrorInvalidParam,      ///< 输入参数或配置参数非法
        ErrorNotReady,          ///< 模块未初始化或尚未就绪
        ErrorAlreadyInit,       ///< 模块重复初始化

        ErrorBufferFull,        ///< 缓冲区已满
        ErrorBufferEmpty,       ///< 缓冲区为空

        ErrorTimeout,           ///< 操作超时
        ErrorHardwareFault,     ///< 硬件故障
        ErrorBusy,              ///< 设备或资源忙
        ErrorUnsupported,       ///< 不支持的操作或功能

        ErrorInvalidState,      ///< 模块内部状态异常
        ErrorInvalidTransition, ///< 当前状态不允许该事件
        ErrorNumericFault       ///< 数值计算异常或溢出
    };
    /**
     * @brief 将ErrorCode转换为可读字符串，用于日志/单元测试打印
     * @param ec 输入错误码
     * @return 静态字符串指针，生命周期全局
     */
    inline const char* error_code_to_str(ErrorCode ec) noexcept
    {
        switch (ec)
        {
        case ErrorCode::Ok:
            return "Ok";
        case ErrorCode::ErrorInvalidParam:
            return "ErrorInvalidParam";
        case ErrorCode::ErrorNotReady:
            return "ErrorNotReady";
        case ErrorCode::ErrorAlreadyInit:
            return "ErrorAlreadyInit";
        case ErrorCode::ErrorBufferFull:
            return "ErrorBufferFull";
        case ErrorCode::ErrorBufferEmpty:
            return "ErrorBufferEmpty";
        case ErrorCode::ErrorTimeout:
            return "ErrorTimeout";
        case ErrorCode::ErrorHardwareFault:
            return "ErrorHardwareFault";
        case ErrorCode::ErrorBusy:
            return "ErrorBusy";
        case ErrorCode::ErrorUnsupported:
            return "ErrorUnsupported";
        case ErrorCode::ErrorInvalidState:
            return "ErrorInvalidState";
        case ErrorCode::ErrorInvalidTransition:
            return "ErrorInvalidTransition";
        case ErrorCode::ErrorNumericFault:
            return "ErrorNumericFault";
        default:
            return "UnknownErrorCode";
        }
    }
} // namespace robot_foc::common


#endif // ROBOT_FOC_COMMON_ERROR_CODE_HPP
