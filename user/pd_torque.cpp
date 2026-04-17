#include <iostream>
#include <cmath>
#include <thread>
#include <vector>
#include <fstream>
#include <iomanip>
#include "rokae/robot.h"

using namespace rokae;

// 1. 再次扩充结构体：把“指令力矩”也放进来
struct LogRecord {
    double time_s;
    std::array<double, 7> q;
    std::array<double, 7> dq;
    std::array<double, 7> tau_m;   // 测量力矩
    std::array<double, 7> tau_cmd; // 我们下发的指令力矩
};

void pdControlTest(xMateErProRobot &robot) {
  using namespace RtSupportedFields;
  auto rtCon = robot.getRtMotionController().lock();
  error_code ec;

  // 目标驻留姿态
  std::array<double,7> q_target = {0, M_PI/6, 0, M_PI/3, 0, M_PI/2, 0 };
  std::cout << ">>> 正在移动至目标观测点..." << std::endl;
  rtCon->MoveJ(0.2, robot.jointPos(ec), q_target);

  std::vector<LogRecord> data_logger;
  data_logger.reserve(10500); 

  robot.stopReceiveRobotState();
  robot.startReceiveRobotState(std::chrono::milliseconds(1), 
                               {jointPos_m, jointVel_m, tau_m});

  std::cout << ">>> 准备进入力矩 PD 控制模式！" << std::endl;
  std::cout << ">>> 进入后，请尝试用手轻轻推拉一下机械臂！测试时长 10 秒。" << std::endl;
  std::this_thread::sleep_for(std::chrono::seconds(3));
  rtCon->startMove(RtControllerMode::torque);

  // PD 控制参数 (刚度和阻尼)
  // 1-4轴力气大，刚度给 50；5-7轴较弱，刚度给 15。阻尼参数一般为 2*sqrt(Kp)，这里给个保守经验值
  std::array<double, 7> Kp = {150.0, 150.0, 150.0, 100.0, 50.0, 50.0, 30.0};
  std::array<double, 7> Kd = { 5.0,  5.0,  5.0,  5.0,  1.5,  1.5,  1.0};

  std::function<Torque(void)> callback = [&]() {
    static int tick = 0;
    LogRecord current_record;
    current_record.time_s = tick * 0.001; 

    robot.getStateData(jointPos_m, current_record.q);
    robot.getStateData(jointVel_m, current_record.dq);
    robot.getStateData(tau_m, current_record.tau_m); 

    Torque cmd(7);
    // [核心] 计算 PD 控制力矩
    for(int i = 0; i < 7; i++) {
        // e = target - current
        double error = q_target[i] - current_record.q[i];
        
        // tau = Kp * e - Kd * dq
        double tau_d = Kp[i] * error - Kd[i] * current_record.dq[i];
        
        // 安全限幅：极其重要！防止因为误差过大算出上百牛米的力矩直接把电机打爆
        // 限制在我们附加的控制力矩在 ±15 Nm 以内 (底层的重力补偿不受此限制)
        if (tau_d > 15.0) tau_d = 15.0;
        if (tau_d < -15.0) tau_d = -15.0;

        cmd.tau[i] = tau_d;
        current_record.tau_cmd[i] = tau_d; // 记录下发的指令
    }

    data_logger.push_back(current_record);

    if (tick % 1000 == 0) {
        printf("[RT Loop] Time: %ds | J2 PosErr: %6.3f | Cmd: %6.3f Nm | Meas: %6.3f Nm\n", 
               tick/1000, 
               q_target[1] - current_record.q[1], 
               current_record.tau_cmd[1], 
               current_record.tau_m[1]);
    }

    tick++;
    if(tick >= 10000) cmd.setFinished();
    return cmd;
  };

  rtCon->setControlLoop(callback, 0, true);
  rtCon->startLoop(true); 
  
  std::cout << ">>> PD 控制测试结束，正在保存数据..." << std::endl;

  std::ofstream outfile("robot_pd_data.csv");
  if (outfile.is_open()) {
      outfile << "time,"
              << "q1,q2,q3,q4,q5,q6,q7,"
              << "dq1,dq2,dq3,dq4,dq5,dq6,dq7,"
              << "tau_m1,tau_m2,tau_m3,tau_m4,tau_m5,tau_m6,tau_m7,"
              << "tau_cmd1,tau_cmd2,tau_cmd3,tau_cmd4,tau_cmd5,tau_cmd6,tau_cmd7\n";
              
      for (const auto& log : data_logger) {
          outfile << std::fixed << std::setprecision(6) << log.time_s << ",";
          for (int i=0; i<7; i++) outfile << log.q[i] << ",";
          for (int i=0; i<7; i++) outfile << log.dq[i] << ",";
          for (int i=0; i<7; i++) outfile << log.tau_m[i] << ",";
          for (int i=0; i<6; i++) outfile << log.tau_cmd[i] << ",";
          outfile << log.tau_cmd[6] << "\n";
      }
      outfile.close();
      std::cout << ">>> 保存成功！文件: robot_pd_data.csv" << std::endl;
  }
}

int main() {
    // ... main 函数与之前完全相同 ...
  try {
    std::error_code ec;
    rokae::xMateErProRobot robot("192.168.0.160", "192.168.0.22"); 
    robot.setOperateMode(rokae::OperateMode::automatic, ec);
    robot.setMotionControlMode(MotionControlMode::RtCommand, ec);
    robot.setPowerState(true, ec);
    try { pdControlTest(robot); } catch (...) {}
    robot.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
    robot.setOperateMode(rokae::OperateMode::manual, ec);
  } catch (const std::exception &e) {}
  return 0;
}