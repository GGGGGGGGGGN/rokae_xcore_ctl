#include <iostream>
#include <chrono>
#include <thread>
#include "rokae/robot.h"
#include "print_helper.hpp"

using namespace std;
using namespace rokae;
std::ostream &os = std::cout;

int main() {
  try {
    std::string remoteIP = "192.168.0.160";
    std::string localIP = "192.168.0.22"; 
    
    std::error_code ec;
    xMateErProRobot robot(remoteIP, localIP);

    print(os, "清除伺服报警...");
    robot.clearServoAlarm(ec);

    print(os, "上电...");
    robot.setOperateMode(OperateMode::automatic, ec);
    robot.setPowerState(true, ec);
    if (ec) {
      print(os, "上电失败:", ec);
      return 1;
    }

    print(os, "进入实时控制模式...");
    robot.setMotionControlMode(MotionControlMode::RtCommand, ec);
    if (ec) {
      print(os, "实时模式失败:", ec);
      return 1;
    }

    auto rtCon = robot.getRtMotionController().lock();
    if (!rtCon) {
      print(os, "获取RT控制器失败.");
      return 1;
    }

    robot.startReceiveRobotState(std::chrono::milliseconds(1), { rokae::RtSupportedFields::jointPos_m });

    std::array<double, 7> init {};
    robot.updateRobotState(std::chrono::milliseconds(10));
    robot.getStateData(rokae::RtSupportedFields::jointPos_m, init);

    print(os, "开始RT恢复运动, 当前关节4角度:", init[3] * 180.0 / M_PI);
    std::array<double, 7> target = init;
    
    // 我们强制将第4关节设置为100度 或者 -100度？
    // Wait, 从输出来看：
    // [ 19.6553, 11.4577, 37.6675, 120.267, -30.1424, 23.0444, 16.1033 ]
    // 第四关节目前是正的120.26度。我们让它回到115度试试看，逐步回到范围内。
    target[3] = 115.0 * M_PI / 180.0;
    
    rtCon->MoveJ(0.05, init, target); // 速度比例0.05即很缓慢

    print(os, "RT运动结束, 恢复完成.");

    robot.setPowerState(false, ec);
    robot.disconnectFromRobot(ec);

  } catch (const std::exception &e) {
    print(std::cerr, e.what());
    return 1;
  }
  return 0;
}
