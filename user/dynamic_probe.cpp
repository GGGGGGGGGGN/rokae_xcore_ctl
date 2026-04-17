#include <iostream>
#include <cmath>
#include <thread>
#include <vector>
#include <fstream>
#include <iomanip>
#include "rokae/robot.h"

using namespace rokae;

// 1. 终极结构体：把官方算出来的重力和摩擦力也记下来
struct LogRecord {
    double time_s;
    std::array<double, 7> q;
    std::array<double, 7> dq;
    std::array<double, 7> tau_m;    // 真实测量力矩
    std::array<double, 7> tau_cmd;  // 我们下发的指令力矩
    std::array<double, 7> tau_g;    // 官方模型算出的重力前馈
    std::array<double, 7> tau_fric; // 官方模型算出的摩擦力
};

void dynamicProbeTest(xMateErProRobot &robot) {
  using namespace RtSupportedFields;
  auto rtCon = robot.getRtMotionController().lock();
  
  // 极度关键：获取机器人动力学模型实例！
  auto model = robot.model(); 
  error_code ec;

  // 目标驻留姿态
  std::array<double,7> q_target = {0, M_PI/6, 0, M_PI/3, 0, M_PI/2, 0 };
  std::cout << ">>> 正在移动至目标观测点..." << std::endl;
  rtCon->MoveJ(0.1, robot.jointPos(ec), q_target); // 降速到0.1防止报错

  std::vector<LogRecord> data_logger;
  data_logger.reserve(15000); 

  robot.stopReceiveRobotState();
  // 注意：调用 getTorque 需要加速度参数，所以把 jointAcc_c 也加上
  robot.startReceiveRobotState(std::chrono::milliseconds(1), 
                               {jointPos_m, jointVel_m, jointAcc_c, tau_m});

  std::cout << ">>> 准备进入动力学探测模式！" << std::endl;
  std::cout << ">>> 进入后，请轻轻推拉机械臂（推荐推第2或第4轴）。测试时长 10 秒。" << std::endl;
  std::this_thread::sleep_for(std::chrono::seconds(3));
  rtCon->startMove(RtControllerMode::torque);

  // PD 控制参数
  std::array<double, 7> Kp = {150.0, 150.0, 150.0, 100.0, 50.0, 50.0, 30.0};
  std::array<double, 7> Kd = { 5.0,  5.0,  5.0,  5.0,  1.5,  1.5,  1.0};

  std::function<Torque(void)> callback = [&]() {
    static int tick = 0;
    LogRecord rec;
    rec.time_s = tick * 0.001; 

    std::array<double, 7> ddq_c{}; // 存放加速度

    // [读取真实状态]
    robot.getStateData(jointPos_m, rec.q);
    robot.getStateData(jointVel_m, rec.dq);
    robot.getStateData(jointAcc_c, ddq_c); // 读取加速度，为模型计算做准备
    robot.getStateData(tau_m, rec.tau_m); 

    // [核心探测：调用官方模型计算重力和摩擦力]
    rec.tau_g = model.getTorque(rec.q, rec.dq, ddq_c, TorqueType::gravity);
    rec.tau_fric = model.getTorque(rec.q, rec.dq, ddq_c, TorqueType::friction);

    Torque cmd(7);
    for(int i = 0; i < 7; i++) {
        // PD 控制
        double error = q_target[i] - rec.q[i];
        double tau_d = Kp[i] * error - Kd[i] * rec.dq[i];
        
        // 安全限幅
        if (tau_d > 15.0) tau_d = 15.0;
        if (tau_d < -15.0) tau_d = -15.0;

        cmd.tau[i] = tau_d;
        rec.tau_cmd[i] = tau_d; 
    }

    data_logger.push_back(rec);

    // 降频打印观测数据 (监控 4 轴：我们想看 测量值 和 理论总和 差了多少)
    if (tick % 1000 == 0) {
        double theoretical_total = rec.tau_cmd[3] + rec.tau_g[3];
        printf("[RT] 4轴 | 测量: %6.2f Nm | 理论(Cmd+G): %6.2f Nm | 官方G: %6.2f Nm\n", 
               rec.tau_m[3], theoretical_total, rec.tau_g[3]);
    }

    tick++;
    if(tick >= 10000) cmd.setFinished();
    return cmd;
  };

  rtCon->setControlLoop(callback, 0, true);
  rtCon->startLoop(true); 
  
  std::cout << ">>> 测试结束，正在保存数据..." << std::endl;

  std::ofstream outfile("robot_probe_data.csv");
  if (outfile.is_open()) {
      // 超长表头
      outfile << "time,"
              << "q1,q2,q3,q4,q5,q6,q7,"
              << "dq1,dq2,dq3,dq4,dq5,dq6,dq7,"
              << "tau_m1,tau_m2,tau_m3,tau_m4,tau_m5,tau_m6,tau_m7,"
              << "tau_cmd1,tau_cmd2,tau_cmd3,tau_cmd4,tau_cmd5,tau_cmd6,tau_cmd7,"
              << "tau_g1,tau_g2,tau_g3,tau_g4,tau_g5,tau_g6,tau_g7,"
              << "tau_fric1,tau_fric2,tau_fric3,tau_fric4,tau_fric5,tau_fric6,tau_fric7\n";
              
      for (const auto& log : data_logger) {
          outfile << std::fixed << std::setprecision(6) << log.time_s << ",";
          for (int i=0; i<7; i++) outfile << log.q[i] << ",";
          for (int i=0; i<7; i++) outfile << log.dq[i] << ",";
          for (int i=0; i<7; i++) outfile << log.tau_m[i] << ",";
          for (int i=0; i<7; i++) outfile << log.tau_cmd[i] << ",";
          for (int i=0; i<7; i++) outfile << log.tau_g[i] << ",";
          for (int i=0; i<6; i++) outfile << log.tau_fric[i] << ",";
          outfile << log.tau_fric[6] << "\n";
      }
      outfile.close();
      std::cout << ">>> 保存成功！文件: robot_probe_data.csv" << std::endl;
  }
}

int main() {
  try {
    std::error_code ec;
    rokae::xMateErProRobot robot("192.168.0.160", "192.168.0.22"); 
    robot.setOperateMode(rokae::OperateMode::automatic, ec);
    robot.setMotionControlMode(MotionControlMode::RtCommand, ec);
    robot.setPowerState(true, ec);
    try { dynamicProbeTest(robot); } catch (const std::exception& e) { std::cerr<<e.what()<<std::endl;}
    robot.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
    robot.setOperateMode(rokae::OperateMode::manual, ec);
  } catch (const std::exception &e) {}
  return 0;
}