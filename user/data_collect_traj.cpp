#include <iostream>
#include <cmath>
#include <thread>
#include <vector>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <array>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <algorithm>

#include "rokae/robot.h"

using namespace rokae;

// =========================================================
// 数据记录结构体与轨迹点结构体
// =========================================================
struct LogRecord {
    double time_s;
    std::array<double, 7> q_ref;
    std::array<double, 7> q;
    std::array<double, 7> dq_ref;
    std::array<double, 7> dq;
    std::array<double, 7> tau_m;
    std::array<double, 7> tau_cmd;
    std::array<double, 7> tau_g;
    std::array<double, 7> tau_fric;
};

struct TrajPoint {
    double t;
    std::array<double, 7> q;
    std::array<double, 7> dq;
    std::array<double, 7> ddq;
};

// =========================================================
// 辅助函数
// =========================================================
void createDirIfNotExist(const std::string& path) {
    struct stat info;
    if (stat(path.c_str(), &info) != 0) {
        mkdir(path.c_str(), 0777);
    }
}

std::string getFilename(const std::string& path) {
    size_t last_slash = path.find_last_of("/\\");
    std::string filename = (last_slash == std::string::npos) ? path : path.substr(last_slash + 1);
    size_t last_dot = filename.find_last_of('.');
    if (last_dot != std::string::npos) {
        filename = filename.substr(0, last_dot);
    }
    return filename;
}

bool readTrajCSV(const std::string& filepath, std::vector<TrajPoint>& traj_data) {
    std::ifstream file(filepath);
    if (!file.is_open()) {
        std::cerr << "无法打开文件: " << filepath << std::endl;
        return false;
    }
    std::string line;
    std::getline(file, line); // 忽略表头
    while (std::getline(file, line)) {
        if (line.empty()) continue;
        std::stringstream ss(line);
        std::string token;
        TrajPoint pt;
        try {
            std::getline(ss, token, ','); pt.t = std::stod(token);
            for (int i=0; i<7; ++i) { std::getline(ss, token, ','); pt.q[i] = std::stod(token); }
            for (int i=0; i<7; ++i) { std::getline(ss, token, ','); pt.dq[i] = std::stod(token); }
            for (int i=0; i<7; ++i) { std::getline(ss, token, ','); pt.ddq[i] = std::stod(token); }
            traj_data.push_back(pt);
        } catch (const std::exception& e) {
            std::cerr << "解析CSV行出错: " << e.what() << std::endl;
        }
    }
    return !traj_data.empty();
}

// =========================================================
// 核心轨迹跟踪与数据采集函数
// =========================================================
void dataCollectTrajTest(xMateErProRobot &robot, const std::string& traj_file, double speed_rate) {
    using namespace RtSupportedFields;
    auto rtCon = robot.getRtMotionController().lock();
    auto model = robot.model(); 
    error_code ec;

    // 1. 读取参考轨迹
    std::vector<TrajPoint> reference_traj;
    std::cout << ">>> 正在加载轨迹文件: " << traj_file << std::endl;
    if (!readTrajCSV(traj_file, reference_traj)) return;
    std::cout << ">>> 成功加载 " << reference_traj.size() << " 个轨迹点!" << std::endl;

    double csv_dt = 0.001; 
    if (reference_traj.size() > 1) csv_dt = reference_traj[1].t - reference_traj[0].t;

    // 2. 移动到轨迹起始点
    std::array<double, 7> q_start = reference_traj[0].q;
    std::cout << ">>> [1/5] 正在平滑移动至轨迹起始点..." << std::endl;
    rtCon->MoveJ(0.1, robot.jointPos(ec), q_start); 
    std::this_thread::sleep_for(std::chrono::seconds(2));

    // 3. 数据Logger初始化 (预留内存，防止RT循环内malloc崩溃)
    std::vector<LogRecord> data_logger;
    double total_csv_time = reference_traj.back().t;
    double actual_time_s = total_csv_time / speed_rate;
    int total_ticks = static_cast<int>(actual_time_s * 1000);
    data_logger.reserve(total_ticks + 1000);

    robot.stopReceiveRobotState();
    robot.startReceiveRobotState(std::chrono::milliseconds(1), {jointPos_m, jointVel_m, tau_m});

    // 4. 极软的 PD 参数设置 (彻底消除 Kd 噪声抖动)
    std::array<double, 7> Kp = {100.0, 100.0, 100.0, 80.0, 30.0, 30.0, 10.0}; 
    std::array<double, 7> Kd = {  5.0,   5.0,   5.0,  3.0,  1.0,  1.0,  0.5}; 
    std::array<double, 7> max_tau = {80.0, 80.0, 80.0, 40.0, 20.0, 20.0, 10.0};
    const double dt = 0.001; 

    // =========================================================
    // 👑 终极无扰切换：捕获未建模物理偏置
    // =========================================================
    std::array<double, 7> init_q, tau_m_init, tau_g_init;
    std::array<double, 7> zero_vel = {0}, zero_acc = {0};
    std::array<double, 7> dummy1, dummy2, dummy3;  // 展位，只需要返回重力就行了

    robot.getStateData(jointPos_m, init_q);
    robot.getStateData(tau_m, tau_m_init); // 获取此时真实的抗重力矩 (例如 -80Nm)
    
    // 获取 SDK 理论模型算出的重力 (例如 -60Nm)
    model.getTorqueNoFriction(init_q, zero_vel, zero_acc, dummy1, dummy2, dummy3, tau_g_init);

    std::array<double, 7> tau_offset_diff;
    for(int i = 0; i < 7; i++) {
        // 算出由于20度倾角带来的恒定重力差 (-80 - (-60) = -20Nm)
        tau_offset_diff[i] = tau_m_init[i] - tau_g_init[i]; 
    }

    std::cout << ">>> [2/5] 准备开始轨迹跟踪 (计算力矩前馈 + 静态偏置 + 极软PD)!" << std::endl;
    std::cout << ">>> [安全保障] 倾角偏置补偿已捕获，系统如黄油般起飞！" << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(1));

    rtCon->startMove(RtControllerMode::torque);

    // 5. 实时控制回调 (严格 1ms 周期)
    std::function<Torque(void)> callback = [&]() {
        static int tick = 0;
        double t = tick * dt;            
        double csv_time = t * speed_rate; 
        
        LogRecord rec;
        rec.time_s = t;

        robot.getStateData(jointPos_m, rec.q);
        robot.getStateData(jointVel_m, rec.dq);
        robot.getStateData(tau_m, rec.tau_m);

        Torque cmd(7);
        std::array<double, 7> rec_ddq_ref = {0};

        // --- 轨迹插值与超界处理 ---
        if (csv_time >= total_csv_time) {
            rec.q_ref = reference_traj.back().q;
            for (int i=0; i<7; i++) rec.dq_ref[i] = 0.0;
            for (int i=0; i<7; i++) rec_ddq_ref[i] = 0.0;
            if (csv_time > total_csv_time + 1.0 * speed_rate) cmd.setFinished(); // 延时1秒结束
        } else {
            int idx = static_cast<int>(csv_time / csv_dt);
            if (idx >= reference_traj.size() - 1) idx = reference_traj.size() - 2;
            double alpha = (csv_time - reference_traj[idx].t) / csv_dt;
            if (alpha < 0.0) alpha = 0.0;
            if (alpha > 1.0) alpha = 1.0;

            for (int i = 0; i < 7; i++) {
                rec.q_ref[i] = (1.0 - alpha) * reference_traj[idx].q[i] + alpha * reference_traj[idx+1].q[i];
                double interp_dq = (1.0 - alpha) * reference_traj[idx].dq[i] + alpha * reference_traj[idx+1].dq[i];
                rec.dq_ref[i] = interp_dq * speed_rate;
                double interp_ddq = (1.0 - alpha) * reference_traj[idx].ddq[i] + alpha * reference_traj[idx+1].ddq[i];
                rec_ddq_ref[i] = interp_ddq * speed_rate * speed_rate;
            }
        }

        // --- 核心控制算法计算 ---
        std::array<double, 7> trq_full, t_i, t_c, t_g;
        // 1. 获取名义模型的全动力学前馈 (重力 + 科氏力 + 惯性力)
        model.getTorqueNoFriction(rec.q, rec.dq, rec_ddq_ref, trq_full, t_i, t_c, t_g);

        for (int i = 0; i < 7; i++) {
            double err_q  = rec.q_ref[i] - rec.q[i];
            double err_dq = rec.dq_ref[i] - rec.dq[i];
            
            // 2. 极软的 PD 纠偏
            double tau_p = Kp[i] * err_q;
            double tau_d = Kd[i] * err_dq;

            // 3. 总指令 = 官方前馈 + 初始倾角偏置 + 软PD
            double tau_total = trq_full[i] + tau_offset_diff[i] + tau_p + tau_d;

            // 4. 终极限幅保护
            if (tau_total >  max_tau[i]) tau_total =  max_tau[i];
            if (tau_total < -max_tau[i]) tau_total = -max_tau[i];

            cmd.tau[i] = tau_total;
            rec.tau_cmd[i] = tau_total;
        }

        data_logger.push_back(rec);
        
        // 绝对禁止在实时循环中 printf，以防看门狗超时！
        
        tick++;
        return cmd;
    };

    rtCon->setControlLoop(callback, 0, true);
    rtCon->startLoop(true); 

    // 6. 离线补算官方数据 (作为参照组，喂给DiffRNEA的数据不需要它)
    std::cout << "\n>>> [3/5] 控制运行结束！正在离线补算动力学参照数据..." << std::endl;
    std::array<double, 7> zero_ddq = {0,0,0,0,0,0,0};
    for (auto& log : data_logger) {
        log.tau_g    = model.getTorque(log.q, log.dq, zero_ddq, TorqueType::gravity);
        log.tau_fric = model.getTorque(log.q, log.dq, zero_ddq, TorqueType::friction);
    }

    // 7. 保存纯净数据集
    createDirIfNotExist("../data"); 
    std::string base_name = getFilename(traj_file);
    std::ostringstream oss;
    oss << "../data/recorded_" << base_name << "_spd" << std::fixed << std::setprecision(1) << speed_rate << ".csv";
    std::string out_file = oss.str();

    std::cout << ">>> [4/5] 补算完成，正在保存数据至: " << out_file << std::endl;
    std::ofstream outfile(out_file);
    if (outfile.is_open()) {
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
        std::cout << ">>> [5/5] 成功！共保存 " << data_logger.size() << " 条高纯净度辨识数据！" << std::endl;
    } else {
        std::cerr << ">>> 错误: 无法打开文件 " << out_file << " 进行写入" << std::endl;
    }
}

int main(int argc, char** argv) {
    std::string traj_path = "";
    double speed_rate = 1.0;

    if (argc >= 2) {
        traj_path = argv[1];
    } else {
        std::cout << "请输入CSV轨迹文件的路径: ";
        std::cin >> traj_path;
    }

    if (argc >= 3) {
        speed_rate = std::stod(argv[2]);
    } else {
        std::cout << "请输入播放速率 (建议初始设为0.5进行安全测试): ";
        std::cin >> speed_rate;
    }

    if (speed_rate <= 0.0) return -1;

    if (!traj_path.empty() && (traj_path.front() == '\'' || traj_path.front() == '\"')) traj_path.erase(0, 1);
    if (!traj_path.empty() && (traj_path.back() == '\'' || traj_path.back() == '\"')) traj_path.pop_back();

    try {
        std::error_code ec;
        // 替换为你的真实 IP
        rokae::xMateErProRobot robot("192.168.0.160", "192.168.0.22"); 
        robot.setOperateMode(rokae::OperateMode::automatic, ec);
        robot.setMotionControlMode(MotionControlMode::RtCommand, ec);
        robot.setPowerState(true, ec);
        
        try { 
            dataCollectTrajTest(robot, traj_path, speed_rate); 
        } catch (const std::exception &e) {
            std::cerr << "测试发生异常: " << e.what() << std::endl;
        }
        
        robot.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
        robot.setOperateMode(rokae::OperateMode::manual, ec);
    } catch (const std::exception &e) {
        std::cerr << "机器人初始化异常: " << e.what() << std::endl;
    }
    return 0;
}