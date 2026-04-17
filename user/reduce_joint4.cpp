#include <iostream>
#include <cmath>
#include <chrono>
#include <vector>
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

    // 自动模式 + 上电
    robot.setOperateMode(OperateMode::automatic, ec);
    if (ec) {
      print(os, "设置自动模式失败:", ec);
      return 1;
    }

    robot.setPowerState(true, ec);
    if (ec) {
      print(os, "上电失败:", ec);
      return 1;
    }

    robot.setMotionControlMode(MotionControlMode::NrtCommand, ec);
    if (ec) {
      print(os, "设置运动控制模式失败:", ec);
      return 1;
    }

    robot.moveReset(ec);
    if (ec) {
      print(os, "复位运动失败:", ec);
      return 1;
    }

    // 读取当前关节角度
    auto joint_pos = robot.jointPos(ec);
    if (ec) {
      print(os, "读取当前关节角度失败:", ec);
      return 1;
    }

    std::array<double, 7> joint_deg{};
    for (size_t i = 0; i < joint_pos.size(); ++i) {
      joint_deg[i] = joint_pos[i] * 180.0 / M_PI;
    }

    print(os, "当前关节角度(rad):", joint_pos);
    print(os, "当前关节角度(deg):", joint_deg);

    // 关节4减小20度
    joint_pos[3] -= 20.0 * M_PI / 180.0;
    print(os, "调整后的第4关节(rad):", joint_pos[3], "deg:", joint_pos[3] * 180.0 / M_PI);

    std::vector<double> target_joints(joint_pos.begin(), joint_pos.end());
    MoveAbsJCommand cmd(JointPosition(std::move(target_joints)), 150, 20);
    std::string id;
    robot.moveAppend({cmd}, id, ec);
    if (ec) {
      print(os, "发送运动命令失败:", ec);
      return 1;
    }

    robot.moveStart(ec);
    if (ec) {
      print(os, "启动运动失败:", ec);
      return 1;
    }

    // 等待运动结束
    bool running = true;
    while (running) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      auto st = robot.operationState(ec);
      if (ec) {
        print(os, "查询运动状态失败:", ec);
        break;
      }
      if (st == OperationState::idle || st == OperationState::unknown) {
        running = false;
      }
    }

    print(os, "第4关节已减小20度，运动完成。");

    robot.setPowerState(false, ec);
    robot.disconnectFromRobot(ec);
  } catch (const std::exception &e) {
    print(std::cerr, e.what());
    return 1;
  }

  return 0;
}
