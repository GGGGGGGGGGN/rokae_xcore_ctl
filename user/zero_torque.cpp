#include <iostream>
#include <cmath>
#include <thread>
#include <vector>
#include <fstream>
#include <iomanip>
#include "rokae/robot.h"

using namespace rokae;

// 1. 扩充结构体：把能拿的核心状态都放进来
struct LogRecord {
    double time_s;
    std::array<double, 7> q;      // 测量关节位置 (rad)
    std::array<double, 7> dq;     // 测量关节速度 (rad/s)
    std::array<double, 7> tau_m;  // 测量关节力矩 (Nm) - 极其关键！
};

void zeroTorqueTest(xMateErProRobot &robot) {
  using namespace RtSupportedFields;
  auto rtCon = robot.getRtMotionController().lock();
  error_code ec;

  // 运动到一个安全的观察姿态
  std::array<double,7> q_safe = {0, M_PI/6, 0, M_PI/3, 0, M_PI/2, 0 };
  std::cout << ">>> 正在移动至安全观测点..." << std::endl;
  rtCon->MoveJ(0.2, robot.jointPos(ec), q_safe);

  // 预分配内存：因为结构体变大了，这一步更加重要！避免实时环因内存扩容而崩溃
  std::vector<LogRecord> data_logger;
  data_logger.reserve(10500); 

  // 2. 注册需要高频接收的字段：加上 tau_m
  robot.stopReceiveRobotState();
  robot.startReceiveRobotState(std::chrono::milliseconds(1), 
                               {jointPos_m, jointVel_m, tau_m});

  std::cout << ">>> 准备进入力矩模式！请手握急停！3秒后开始..." << std::endl;
  std::this_thread::sleep_for(std::chrono::seconds(3));
  rtCon->startMove(RtControllerMode::torque);

  // 1000Hz 实时回调函数
  std::function<Torque(void)> callback = [&]() {
    static int tick = 0;
    LogRecord current_record;
    current_record.time_s = tick * 0.001; 

    // [读取] 获取当前周期的所有状态
    robot.getStateData(jointPos_m, current_record.q);
    robot.getStateData(jointVel_m, current_record.dq);
    robot.getStateData(tau_m, current_record.tau_m); // 提取测量力矩

    // [记录] 推入内存
    data_logger.push_back(current_record);

    // [计算] 构造全零力矩指令
    Torque cmd(7);
    for(int i = 0; i < 7; i++) {
        cmd.tau[i] = 0.0; 
    }

    // 降频打印观测数据：这次我们打印最吃力的 2 轴位置和力矩
    if (tick % 1000 == 0) {
        printf("[RT Loop] Time: %ds | J2 Pos: %7.3f rad | J2 Tau_m: %7.3f Nm\n", 
               tick/1000, current_record.q[1], current_record.tau_m[1]);
    }

    tick++;

    // 运行 10 秒后自动退出力矩控制
    if(tick >= 10000){ 
      cmd.setFinished();
    }
    return cmd;
  };

  rtCon->setControlLoop(callback, 0, true);
  rtCon->startLoop(true); 
  
  std::cout << ">>> 零力矩测试结束，机械臂已恢复。" << std::endl;

  // ==========================================
  // 3. 将包含力矩的庞大数据集写入 CSV
  // ==========================================
  std::cout << ">>> 正在将采集到的数据保存至本地 robot_data.csv ..." << std::endl;
  std::ofstream outfile("robot_data.csv");
  if (outfile.is_open()) {
      // 写入超宽表头
      outfile << "time,"
              << "q1,q2,q3,q4,q5,q6,q7,"
              << "dq1,dq2,dq3,dq4,dq5,dq6,dq7,"
              << "tau_m1,tau_m2,tau_m3,tau_m4,tau_m5,tau_m6,tau_m7\n";
              
      // 写入数据
      for (const auto& log : data_logger) {
          outfile << std::fixed << std::setprecision(6) << log.time_s << ",";
          for (int i=0; i<7; i++) outfile << log.q[i] << ",";
          for (int i=0; i<7; i++) outfile << log.dq[i] << ",";
          for (int i=0; i<6; i++) outfile << log.tau_m[i] << ",";
          outfile << log.tau_m[6] << "\n"; // 最后一个不用逗号
      }
      outfile.close();
      std::cout << ">>> 保存成功！现在去画图吧！" << std::endl;
  } else {
      std::cerr << ">>> [错误] 无法创建文件" << std::endl;
  }
}

int main() {
  // ... (保持和之前一样的 main 函数逻辑)
  try {
    std::error_code ec;
    rokae::xMateErProRobot robot("192.168.0.160", "192.168.0.22"); 
    robot.setOperateMode(rokae::OperateMode::automatic, ec);
    robot.setMotionControlMode(MotionControlMode::RtCommand, ec);
    robot.setPowerState(true, ec);
    
    try {
      zeroTorqueTest(robot);
    } catch (const rokae::RealtimeMotionException &e) {
      std::cerr << "实时环异常断开: " << e.what() << std::endl;
    }
    robot.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
    robot.setOperateMode(rokae::OperateMode::manual, ec);
  } catch (const std::exception &e) {
    std::cerr << "致命错误: " << e.what() << std::endl;
  }
  return 0;
}