#include <iostream>
#include <cmath>
#include <thread>
#include <vector>
#include <fstream>
#include <iomanip>
#include <array>
#include "rokae/robot.h"

using namespace rokae;

// =========================================================
// 1. 数据记录结构体（包含控制指令、测量值和离线补算的理论值）
// =========================================================
struct LogRecord {
    double time_s;
    std::array<double, 7> q;
    std::array<double, 7> dq;
    std::array<double, 7> tau_m;    // 底层传感器真实测量的力矩
    std::array<double, 7> tau_cmd;  // PID 输出的补偿指令力矩
    std::array<double, 7> tau_g;    // 离线计算：SDK图纸重力
    std::array<double, 7> tau_fric; // 离线计算：SDK摩擦力
};

void dynamicProbeTest(xMateErProRobot &robot) {
    using namespace RtSupportedFields;
    auto rtCon = robot.getRtMotionController().lock();
    auto model = robot.model(); 
    error_code ec;

    // =========================================================
    // 2. 移动到观测姿态
    // =========================================================
    std::array<double,7> q_target = {0, M_PI/6, 0, M_PI/3, 0, M_PI/2, 0 };
    std::cout << ">>> [1/4] 正在移动至目标观测点..." << std::endl;
    rtCon->MoveJ(0.1, robot.jointPos(ec), q_target); 

    std::vector<LogRecord> data_logger;
    data_logger.reserve(15000); // 准备 10~15 秒的高频数据空间

    robot.stopReceiveRobotState();
    // 实时循环里，只拿必须的轻量级状态，减轻通讯负担
    robot.startReceiveRobotState(std::chrono::milliseconds(1), 
                                 {jointPos_m, jointVel_m, tau_m});

    std::cout << ">>> [2/4] 准备进入高刚度 PID 悬停模式！" << std::endl;
    std::cout << ">>> 提示：机械臂将自动发力托住自己，请勿用手干预！" << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(3));
    rtCon->startMove(RtControllerMode::torque);

    // =========================================================
    // 3. 终极工业级 PID 参数与安全锁
    // =========================================================
    std::array<double, 7> Kp = {500.0, 600.0, 500.0, 300.0, 100.0, 100.0, 50.0};
    std::array<double, 7> Ki = { 50.0,  80.0,  50.0,  40.0,  20.0,  20.0, 10.0}; 
    std::array<double, 7> Kd = { 30.0,  40.0,  30.0,  20.0,  10.0,  10.0,  5.0};

    // 解除封印！给工业臂真实的力矩发力上限
    std::array<double, 7> max_tau = {100.0, 100.0, 100.0, 50.0, 20.0, 20.0, 10.0};
    // 积分限幅 (Anti-windup)，防止持续误差积攒出恐怖的力量
    std::array<double, 7> max_i   = { 50.0,  50.0,  50.0, 25.0, 10.0, 10.0,  5.0};
    
    // 静态变量用于累加积分
    std::array<double, 7> err_sum = {0, 0, 0, 0, 0, 0, 0};
    const double dt = 0.001; // 1000Hz 循环

    // =========================================================
    // 4. [极速实时循环]：只做 PID 控制，保证严格 < 1ms
    // =========================================================
    std::function<Torque(void)> callback = [&]() {
        static int tick = 0;
        LogRecord rec;
        rec.time_s = tick * dt; 

        robot.getStateData(jointPos_m, rec.q);
        robot.getStateData(jointVel_m, rec.dq);
        robot.getStateData(tau_m, rec.tau_m); 

        Torque cmd(7);
        for(int i = 0; i < 7; i++) {
            // A. 计算误差与积分
            double err = q_target[i] - rec.q[i];
            err_sum[i] += err * dt;

            // B. 计算 PID 各项输出
            double tau_p = Kp[i] * err;
            double tau_d = -Kd[i] * rec.dq[i]; // 目标速度恒定为0
            double tau_i = Ki[i] * err_sum[i];

            // C. 积分抗饱和限幅 (Anti-windup)
            if (tau_i > max_i[i]) {
                tau_i = max_i[i];
                err_sum[i] = max_i[i] / Ki[i]; 
            } else if (tau_i < -max_i[i]) {
                tau_i = -max_i[i];
                err_sum[i] = -max_i[i] / Ki[i]; 
            }

            // D. 总指令力矩合成与终极限幅
            double tau_total = tau_p + tau_i + tau_d;

            if (tau_total > max_tau[i]) tau_total = max_tau[i];
            if (tau_total < -max_tau[i]) tau_total = -max_tau[i];

            cmd.tau[i] = tau_total;
            rec.tau_cmd[i] = tau_total; 
        }

        data_logger.push_back(rec);

        // 每秒打印一次 J2 的状态，让你放心
        if (tick % 1000 == 0) {
            printf("[RT PID] Time: %5.1f s | J2 Error: %7.4f rad | J2 Cmd: %6.2f Nm\n", 
                   rec.time_s, q_target[1] - rec.q[1], cmd.tau[1]);
        }

        tick++;
        if(tick >= 10000) cmd.setFinished(); // 运行 10 秒后停止
        return cmd;
    };

    rtCon->setControlLoop(callback, 0, true);
    rtCon->startLoop(true); 
    
    // =========================================================
    // 5. [安全离线补算]：机器停稳后，无压力调用 SDK 重型运算
    // =========================================================
    std::cout << "\n>>> [3/4] 悬停结束！正在离线补算 SDK 官方重力模型数据..." << std::endl;
    std::array<double, 7> zero_ddq = {0,0,0,0,0,0,0}; // 稳态下假定加速度为 0
    for (auto& log : data_logger) {
        log.tau_g = model.getTorque(log.q, log.dq, zero_ddq, TorqueType::gravity);
        log.tau_fric = model.getTorque(log.q, log.dq, zero_ddq, TorqueType::friction);
    }

    // =========================================================
    // 6. 写入 CSV 报告
    // =========================================================
    std::cout << ">>> [4/4] 补算完成，正在保存数据至 robot_probe_data.csv ..." << std::endl;
    std::ofstream outfile("robot_probe_data.csv");
    if (outfile.is_open()) {
        outfile << "time,q1,q2,q3,q4,q5,q6,q7,dq1,dq2,dq3,dq4,dq5,dq6,dq7,"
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
        std::cout << ">>> 成功！" << std::endl;
    }
}

int main() {
    try {
        std::error_code ec;
        rokae::xMateErProRobot robot("192.168.0.160", "192.168.0.22"); 
        robot.setOperateMode(rokae::OperateMode::automatic, ec);
        robot.setMotionControlMode(MotionControlMode::RtCommand, ec);
        robot.setPowerState(true, ec);
        
        try { 
            dynamicProbeTest(robot); 
        } catch (const std::exception &e) {
            std::cerr << "Test exception: " << e.what() << std::endl;
        }
        
        robot.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
        robot.setOperateMode(rokae::OperateMode::manual, ec);
    } catch (const std::exception &e) {
        std::cerr << "Init exception: " << e.what() << std::endl;
    }
    return 0;
}