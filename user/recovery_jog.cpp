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
    std::string ip = "192.168.0.160";
    std::error_code ec;
    xMateErProRobot robot(ip);

    print(os, "切换到手动操作模式...");
    robot.setOperateMode(OperateMode::manual, ec);
    if (ec) {
      print(os, "设置手动模式失败:", ec);
      return 1;
    }

    print(os, "上电...");
    robot.setPowerState(true, ec);
    if (ec) {
      print(os, "上电失败:", ec);
      return 1;
    }

    auto joint_pos = robot.jointPos(ec);
    print(os, "开始 jogging 前的当前关节 4 角度(deg):", joint_pos[3] * 180.0 / M_PI);

    print(os, "开始 jog 恢复...");
    // 轴空间，速率0.1，移动20度，关节3(即第四关节)，方向负向
    robot.startJog(JogOpt::jointSpace, 0.1, 20.0, 3, false, ec);
    if (ec) {
      print(os, "Jog启动失败:", ec.message());
    } else {
      // 循环读取直到关节4回到100度左右，或超时
      for (int i = 0; i < 50; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        auto pos = robot.jointPos(ec);
        double angle_deg = pos[3] * 180.0 / M_PI;
        print(os, "当前关节 4 角度(deg):", angle_deg);
        if (angle_deg <= 105.0) {
           break;
        }
      }
      
      print(os, "停止 jog!!");
      robot.stop(ec);
      if (ec) {
        print(os, "Jog停止失败:", ec.message());
      }
    }
    
    // 切换回自动模式并恢复原来的状态
    robot.setOperateMode(OperateMode::automatic, ec);
    robot.setPowerState(false, ec);
    robot.disconnectFromRobot(ec);

  } catch (const std::exception &e) {
    print(std::cerr, e.what());
    return 1;
  }
  return 0;
}
