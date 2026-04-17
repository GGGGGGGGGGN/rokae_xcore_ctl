// 运行的时候一直报实时的错，先不管了
#include <iostream>
#include <cmath>
#include <thread>
#include <chrono>
#include <array>
#include "rokae/robot.h"

using namespace rokae;

void testMoveJBlocking(xMateErProRobot &robot) {
    using namespace RtSupportedFields;
    error_code ec;
    
    // 获取实时控制器
    auto rtCon = robot.getRtMotionController().lock();
    if (!rtCon) {
        std::cerr << "获取控制器失败！" << std::endl;
        return;
    }

    // 1. 获取当前状态作为起点
    std::array<double, 7> q_start;
    robot.getStateData(jointPos_m, q_start);

    // 2. 设定目标：只让 J2 轴正向移动 20 度 (20 * PI / 180)
    std::array<double, 7> q_target = q_start;
    double move_rad = 20.0 * M_PI / 180.0;
    q_target[1] += move_rad;

    std::cout << "\n==========================================================" << std::endl;
    std::cout << ">>> [测试准备] 当前 J2 角度: " << q_start[1] * 180.0 / M_PI << " 度" << std::endl;
    std::cout << ">>> [测试准备] 目标 J2 角度: " << q_target[1] * 180.0 / M_PI << " 度" << std::endl;
    std::cout << ">>> 准备发送 MoveJ 命令，请确保机械臂 J2 轴前方无障碍物！" << std::endl;
    // std::cout << ">>> 3秒后开始..." << std::endl;
    // std::this_thread::sleep_for(std::chrono::seconds(3));

    // ==========================================
    // 👑 核心测试段落开始
    // ==========================================
    std::cout << ">>> [发送指令] 调用 rtCon->MoveJ(...) ..." << std::endl;
    
    // 记录指令发出前的时刻
    auto time_before = std::chrono::high_resolution_clock::now();

    // 以 10% (0.1) 的速度移动
    rtCon->MoveJ(0.1, q_start, q_target); 

    // 记录指令返回后的时刻
    auto time_after = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = time_after - time_before;

    std::cout << ">>> [代码放行] MoveJ 函数已返回 (执行完毕)！" << std::endl;
    std::cout << ">>> ⏱️ MoveJ 代码底层耗时: " << elapsed.count() << " 秒" << std::endl;

    // 按照你的逻辑：发完命令后，死等 1 秒钟
    std::cout << ">>> [等待中] 代码正在 sleep 1 秒钟..." << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 1秒后，立刻读取当前真实角度
    std::array<double, 7> q_now;
    robot.getStateData(jointPos_m, q_now);

    double moved_deg = (q_now[1] - q_start[1]) * 180.0 / M_PI;
    
    std::cout << ">>> [位置核查] 1秒后，当前 J2 真实角度为: " << q_now[1] * 180.0 / M_PI << " 度" << std::endl;
    std::cout << ">>> [位置核查] J2 实际走过的距离: " << moved_deg << " 度 (目标是 20 度)" << std::endl;
    std::cout << "==========================================================\n" << std::endl;

    // ==========================================
    // 🧠 终极判决逻辑打印
    // ==========================================
    if (elapsed.count() < 0.5) {
        std::cout << "🚨 【终极结论：非阻塞 (Async)！】" << std::endl;
        std::cout << "原因：MoveJ 瞬间就返回了 (" << elapsed.count() << "s)，"
                  << "而且 1 秒后它才走了 " << moved_deg << " 度，还在半路上！" << std::endl;
        std::cout << "这意味着你必须自己写 while 循环来等待它到位。" << std::endl;
    } else {
        std::cout << "✅ 【终极结论：阻塞 (Blocking)！】" << std::endl;
        std::cout << "原因：MoveJ 把代码死死卡住了 " << elapsed.count() << " 秒，"
                  << "而且代码放行后，机械臂已经走完了 " << moved_deg << " 度！" << std::endl;
        std::cout << "这意味着你不需要写任何 while 循环等待。" << std::endl;
    }
}

int main() {
    try {
        std::error_code ec;
        // 注意替换为你自己的 IP
        rokae::xMateErProRobot robot("192.168.0.160", "192.168.0.22"); 
        robot.setOperateMode(rokae::OperateMode::automatic, ec);
        // 重要：MoveJ 通常在 NrtCommand(非实时) 模式下调用，也可以在 Rt 模式下。
        // 为了安全起见，这里切到 RtCommand 测试。
        robot.setMotionControlMode(MotionControlMode::RtCommand, ec);
        
        robot.setPowerState(true, ec);
        // std::this_thread::sleep_for(std::chrono::seconds(2));
        testMoveJBlocking(robot); 
        
        robot.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
        robot.setOperateMode(rokae::OperateMode::manual, ec);
    } catch (const std::exception &e) {
        std::cerr << "Init exception: " << e.what() << std::endl;
    }
    return 0;
}