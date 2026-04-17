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
// 数据记录结构体
// =========================================================
struct LogRecord {
    double time_s;
    std::array<double, 7> q_ref;   // 参考轨迹角度
    std::array<double, 7> q;       // 实际角度
    std::array<double, 7> dq_ref;  // 参考轨迹速度
    std::array<double, 7> dq;      // 实际速度
    std::array<double, 7> tau_m;   // 传感器测量力矩
    std::array<double, 7> tau_cmd; // PD输出的控制力矩
    std::array<double, 7> tau_g;   // 离线计算: 重力力矩
    std::array<double, 7> tau_fric;// 离线计算: 摩擦力力矩
};

// =========================================================
// 五次多项式轨迹规划 (minimum-jerk 风格)
// s(t) = 10*(t/T)^3 - 15*(t/T)^4 + 6*(t/T)^5
// s(0)=0, s(T)=1, s'(0)=s'(T)=0, s''(0)=s''(T)=0
// =========================================================
struct QuinticTrajectory {
    double T;          // 总时间
    double amplitude;  // 幅值 (rad)

    // 返回 [position_offset, velocity]
    void evaluate(double t, double &pos, double &vel) const {
        if (t <= 0.0) { pos = 0.0; vel = 0.0; return; }
        if (t >= T)   { pos = amplitude; vel = 0.0; return; }
        double s = t / T;
        double s2 = s * s;
        double s3 = s2 * s;
        double s4 = s3 * s;
        double s5 = s4 * s;
        // 五次多项式
        double alpha = 10.0*s3 - 15.0*s4 + 6.0*s5;
        double dalpha = (30.0*s2 - 60.0*s3 + 30.0*s4) / T;
        pos = amplitude * alpha;
        vel = amplitude * dalpha;
    }
};

void dataCollectTest(xMateErProRobot &robot) {
    using namespace RtSupportedFields;
    auto rtCon = robot.getRtMotionController().lock();
    auto model = robot.model(); 
    error_code ec;

    // =========================================================
    // 1. 定义舒适的初始姿态 (和 dynamic_probe2 一样)
    // =========================================================
    std::array<double,7> q_home = {0, M_PI/6, 0, M_PI/3, 0, M_PI/2, 0};

    std::cout << ">>> [1/5] 正在移动至初始位置..." << std::endl;
    rtCon->MoveJ(0.1, robot.jointPos(ec), q_home); 
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // =========================================================
    // 2. 定义轨迹：在 J2 和 J4 上各做一个 15° 的来回运动
    //    阶段1: q_home -> q_home + offset  (前进)
    //    阶段2: q_home + offset -> q_home  (返回)
    // =========================================================
    const double deg2rad = M_PI / 180.0;
    // 每个关节的运动幅度 (rad), 0表示那个关节不动
    std::array<double, 7> move_amp = {
        0.0,              // J1 不动
        15.0 * deg2rad,   // J2 移动 +15°
        0.0,              // J3 不动
        15.0 * deg2rad,   // J4 移动 +15°
        0.0,              // J5 不动
        0.0,              // J6 不动
        0.0               // J7 不动
    };

    const double phase_time = 3.0;    // 每个阶段 3 秒
    const double hold_time  = 1.0;    // 到达后保持 1 秒
    // 总时间 = 前进3s + 保持1s + 返回3s + 保持1s = 8s
    const double total_time = phase_time + hold_time + phase_time + hold_time;
    const int total_ticks = static_cast<int>(total_time * 1000); // 1kHz

    // 创建轨迹规划器 (前进阶段)
    std::array<QuinticTrajectory, 7> traj_fwd;
    for (int i = 0; i < 7; i++) {
        traj_fwd[i].T = phase_time;
        traj_fwd[i].amplitude = move_amp[i];
    }
    // 返回阶段: 幅度取反
    std::array<QuinticTrajectory, 7> traj_ret;
    for (int i = 0; i < 7; i++) {
        traj_ret[i].T = phase_time;
        traj_ret[i].amplitude = -move_amp[i];
    }

    // =========================================================
    // 3. 数据Logger & 实时状态订阅
    // =========================================================
    std::vector<LogRecord> data_logger;
    data_logger.reserve(static_cast<size_t>(total_ticks + 1000));

    robot.stopReceiveRobotState();
    robot.startReceiveRobotState(std::chrono::milliseconds(1), 
                                 {jointPos_m, jointVel_m, tau_m});

    // =========================================================
    // 4. PD控制器参数 (纯PD，不加积分项，轨迹跟踪用)
    // =========================================================
    // Kp 适中，Kd 提供阻尼
    std::array<double, 7> Kp = {400.0, 500.0, 400.0, 250.0, 80.0, 80.0, 40.0};
    std::array<double, 7> Kd = { 40.0,  50.0,  40.0,  25.0, 10.0, 10.0,  5.0};

    // 力矩限幅 (安全)
    std::array<double, 7> max_tau = {80.0, 80.0, 80.0, 40.0, 15.0, 15.0, 8.0};

    const double dt = 0.001; // 1kHz

    std::cout << ">>> [2/5] 准备开始轨迹跟踪 PD 控制!" << std::endl;
    std::cout << ">>> 轨迹: J2, J4 各做 ±15° 的五次多项式运动" << std::endl;
    std::cout << ">>> 总时长: " << total_time << " 秒" << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(2));

    rtCon->startMove(RtControllerMode::torque);

    // =========================================================
    // 5. 实时控制回调
    // =========================================================
    std::function<Torque(void)> callback = [&]() {
        static int tick = 0;
        double t = tick * dt;
        LogRecord rec;
        rec.time_s = t;

        // 读取当前状态
        robot.getStateData(jointPos_m, rec.q);
        robot.getStateData(jointVel_m, rec.dq);
        robot.getStateData(tau_m, rec.tau_m);

        // 计算参考轨迹: 分段
        //   [0, phase_time):              前进
        //   [phase_time, phase_time+hold): 保持 (在 q_home+offset)
        //   [phase_time+hold, 2*phase_time+hold): 返回
        //   [2*phase_time+hold, end):     保持 (在 q_home)
        for (int i = 0; i < 7; i++) {
            double pos_offset = 0.0;
            double vel_ref = 0.0;

            if (t < phase_time) {
                // 前进阶段
                traj_fwd[i].evaluate(t, pos_offset, vel_ref);
            } else if (t < phase_time + hold_time) {
                // 前进后保持
                pos_offset = move_amp[i];
                vel_ref = 0.0;
            } else if (t < 2.0 * phase_time + hold_time) {
                // 返回阶段
                double t_ret = t - (phase_time + hold_time);
                double ret_offset, ret_vel;
                traj_ret[i].evaluate(t_ret, ret_offset, ret_vel);
                pos_offset = move_amp[i] + ret_offset; // offset从+amp回到0
                vel_ref = ret_vel;
            } else {
                // 返回后保持
                pos_offset = 0.0;
                vel_ref = 0.0;
            }

            rec.q_ref[i] = q_home[i] + pos_offset;
            rec.dq_ref[i] = vel_ref;
        }

        // PD 控制
        Torque cmd(7);
        for (int i = 0; i < 7; i++) {
            double err_q  = rec.q_ref[i] - rec.q[i];
            double err_dq = rec.dq_ref[i] - rec.dq[i];

            double tau_total = Kp[i] * err_q + Kd[i] * err_dq;

            // 限幅
            if (tau_total >  max_tau[i]) tau_total =  max_tau[i];
            if (tau_total < -max_tau[i]) tau_total = -max_tau[i];

            cmd.tau[i] = tau_total;
            rec.tau_cmd[i] = tau_total;
        }

        data_logger.push_back(rec);

        // 每秒打印一次状态
        if (tick % 1000 == 0) {
            printf("[PD Track] t=%5.1fs | J2 ref=%7.2f° act=%7.2f° err=%6.3f° | J4 ref=%7.2f° act=%7.2f°\n",
                   t,
                   rec.q_ref[1] / deg2rad, rec.q[1] / deg2rad, 
                   (rec.q_ref[1] - rec.q[1]) / deg2rad,
                   rec.q_ref[3] / deg2rad, rec.q[3] / deg2rad);
        }

        tick++;
        if (tick >= total_ticks) cmd.setFinished();
        return cmd;
    };

    rtCon->setControlLoop(callback, 0, true);
    rtCon->startLoop(true); 

    // =========================================================
    // 6. 离线补算: 重力和摩擦力
    // =========================================================
    std::cout << "\n>>> [3/5] 控制结束！正在离线补算重力和摩擦力模型..." << std::endl;
    std::array<double, 7> zero_ddq = {0,0,0,0,0,0,0};
    for (auto& log : data_logger) {
        log.tau_g    = model.getTorque(log.q, log.dq, zero_ddq, TorqueType::gravity);
        log.tau_fric = model.getTorque(log.q, log.dq, zero_ddq, TorqueType::friction);
    }

    // =========================================================
    // 7. 保存数据到 CSV
    // =========================================================
    std::string filename = "pd_tracking_data.csv";
    std::cout << ">>> [4/5] 补算完成，正在保存数据至 " << filename << " ..." << std::endl;
    std::ofstream outfile(filename);
    if (outfile.is_open()) {
        // 写表头
        outfile << "time";
        for (int j = 1; j <= 7; j++) outfile << ",q_ref" << j;
        for (int j = 1; j <= 7; j++) outfile << ",q" << j;
        for (int j = 1; j <= 7; j++) outfile << ",dq_ref" << j;
        for (int j = 1; j <= 7; j++) outfile << ",dq" << j;
        for (int j = 1; j <= 7; j++) outfile << ",tau_m" << j;
        for (int j = 1; j <= 7; j++) outfile << ",tau_cmd" << j;
        for (int j = 1; j <= 7; j++) outfile << ",tau_g" << j;
        for (int j = 1; j <= 7; j++) outfile << ",tau_fric" << j;
        outfile << "\n";

        // 写数据
        for (const auto& log : data_logger) {
            outfile << std::fixed << std::setprecision(6) << log.time_s;
            for (int i = 0; i < 7; i++) outfile << "," << log.q_ref[i];
            for (int i = 0; i < 7; i++) outfile << "," << log.q[i];
            for (int i = 0; i < 7; i++) outfile << "," << log.dq_ref[i];
            for (int i = 0; i < 7; i++) outfile << "," << log.dq[i];
            for (int i = 0; i < 7; i++) outfile << "," << log.tau_m[i];
            for (int i = 0; i < 7; i++) outfile << "," << log.tau_cmd[i];
            for (int i = 0; i < 7; i++) outfile << "," << log.tau_g[i];
            for (int i = 0; i < 7; i++) outfile << "," << log.tau_fric[i];
            outfile << "\n";
        }
        outfile.close();
        std::cout << ">>> [5/5] 成功！共保存 " << data_logger.size() << " 条数据" << std::endl;
    } else {
        std::cerr << ">>> 错误: 无法打开文件 " << filename << std::endl;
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
            dataCollectTest(robot); 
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
