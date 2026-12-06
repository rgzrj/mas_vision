#ifndef _SERIAL_THREAD_H_
#define _SERIAL_THREAD_H_

#include <atomic>

extern std::atomic<bool> g_shutdown; // 应用入口持有的退出标志；本线程读取，按通知结束收发。

class UserSerial;

namespace runtime
{
class VisionCommand;

/**
 * @brief 接收串口状态与姿态样本，按周期发送验收后的视觉指令。
 * @param serial 已配置的串口实例，须存活至线程退出。
 * @param commands 与视觉线程共享的模式和指令箱。
 * @note 持续运行至 g_shutdown；不消费供视觉使用的姿态队列。
 * @note 发送按 4ms 栅格调度，错过周期后跳过；实际间隔受串口阻塞和系统调度影响。
 */
void serial_worker_func(UserSerial &serial, VisionCommand &commands);

} // namespace runtime

#endif // _SERIAL_THREAD_H_
