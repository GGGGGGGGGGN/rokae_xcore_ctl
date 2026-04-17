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
// 1. 数据记录结构体与轨迹点结构体
// =========================================================
struct LogRecord {
    double time_s;
    std::array<double, 7> q_ref;    // 插值后的目标位置
    std::array<double, 7> q;        // 真实位置
    std::array<double, 7> dq_ref;   // 目标速度 (仅记录备用，不参与控制)
    std::array<double, 7> dq;       // 真实速度
    std::array<double, 7> tau_m;    // 💥 纯净的底层力矩传感器数据 (无摩擦力污染)
};

struct TrajPoint {
    double t;
    std::array<double, 7> q;
    std::array<double, 7> dq;
    std::array<double, 7> ddq;
};

// =========================================================
// 辅助函数 (创建目录、读CSV等)
// =========================================================
void createDirIfNotExist(const std::string& path) {
    struct stat info;
    if (stat(path.c_str(), &info) != 0) mkdir(path.c_str(), 0777);
}

std::string getFilename(const std::string& path) {
    size_t last_slash = path.find_last_of("/\\");
    std::string filename = (last_slash == std::string::npos) ? path : path.substr(last_slash + 1);
    size_t last_dot = filename.find_last_of('.');
    if (last_dot != std::string::npos) filename = filename.substr(0, last_dot);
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
// 👑 核心：位置控制轨迹跟踪与数据采集函数
// =========================================================
void dataCollectPositionControl(xMateErProRobot &robot, const std::string& traj_file, double speed_rate) {
    using namespace RtSupportedFields;
    auto rtCon = robot.getRtMotionController().lock();
    error_code ec;

    // 1. 读取参考轨迹
    std::vector<TrajPoint> reference_traj;
    std::cout << ">>> 正在加载轨迹文件: " << traj_file << std::endl;
    if (!readTrajCSV(traj_file, reference_traj)) return;
    
    double csv_dt = 0.001; 
    if (reference_traj.size() > 1) csv_dt = reference_traj[1].t - reference_traj[0].t;

    // 2. 使用原厂 MoveJ 移动到轨迹起始点 (阻塞等待到位)
    std::array<double, 7> q_start = reference_traj[0].q;
    std::cout << ">>> [1/4] 正在平滑移动至轨迹起始点..." << std::endl;
    rtCon->MoveJ(0.1, robot.jointPos(ec), q_start); 
    

    std::cout << ">>> ✅ 物理位置已完全到位！" << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(1)); // 稳一下残余晃动

    // 3. 数据 Logger 初始化 
    std::vector<LogRecord> data_logger;
    double total_csv_time = reference_traj.back().t;
    double actual_time_s = total_csv_time / speed_rate;
    int total_ticks = static_cast<int>(actual_time_s * 1000);
    data_logger.reserve(total_ticks + 1000); // 预留内存，防 RT 循环炸裂

    // 🌟 开启状态窃取订阅：1ms 取一次数据，重点关注 tau_m
    robot.stopReceiveRobotState();
    robot.startReceiveRobotState(std::chrono::milliseconds(1), {jointPos_m, jointVel_m, tau_m});

    std::cout << ">>> [2/4] 准备切入【实时轴空间位置控制模式 (JointPosition)】!" << std::endl;
    std::cout << ">>> 播放速率 (speed_rate): " << speed_rate << "x" << std::endl;
    
    // 🌟 关键修改点 1：启动 JointPosition 模式
    rtCon->startMove(RtControllerMode::jointPosition);

    const double dt = 0.001; 

    // 🌟 关键修改点 2：回调函数返回的是 JointPosition 类型
    std::function<JointPosition(void)> callback = [&]() {
        static int tick = 0;
        double t = tick * dt;            
        double csv_time = t * speed_rate; 
        
        LogRecord rec;
        rec.time_s = t;

        // 窃取底层状态数据
        robot.getStateData(jointPos_m, rec.q);
        robot.getStateData(jointVel_m, rec.dq);
        robot.getStateData(tau_m, rec.tau_m);

        JointPosition cmd(7); // 位置指令载体

        // --- 轨迹插值与超界处理 ---
        if (csv_time >= total_csv_time) {
            rec.q_ref = reference_traj.back().q;
            for (int i=0; i<7; i++) rec.dq_ref[i] = 0.0;
            // 延时1秒结束，让底层稳稳停下
            if (csv_time > total_csv_time + 1.0 * speed_rate) cmd.setFinished(); 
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
            }
        }

        // 🌟 关键修改点 3：抛弃所有 PD 与前馈运算！
        // 直接把目标位置发给黑盒，剩下的交给 ROKAE 厂家的摩擦力补偿！
        for (int i = 0; i < 7; i++) {
            cmd.joints[i] = rec.q_ref[i]; 
        }

        data_logger.push_back(rec);
        tick++;
        return cmd;
    };

    rtCon->setControlLoop(callback, 0, true);
    rtCon->startLoop(true); 

    // =========================================================
    // 保存数据
    // =========================================================
    createDirIfNotExist("../data"); 
    std::string base_name = getFilename(traj_file);
    std::ostringstream oss;
    oss << "../data/recorded_posCtrl_" << base_name << "_spd" << std::fixed << std::setprecision(1) << speed_rate << ".csv";
    std::string out_file = oss.str();

    std::cout << "\n>>> [3/4] 轨迹执行结束！" << std::endl;
    std::cout << ">>> [4/4] 正在保存高频纯净力矩数据至: " << out_file << std::endl;
    
    std::ofstream outfile(out_file);
    if (outfile.is_open()) {
        outfile << "time";
        for (int j = 1; j <= 7; j++) outfile << ",q_ref" << j;
        for (int j = 1; j <= 7; j++) outfile << ",q" << j;
        for (int j = 1; j <= 7; j++) outfile << ",dq_ref" << j;
        for (int j = 1; j <= 7; j++) outfile << ",dq" << j;
        for (int j = 1; j <= 7; j++) outfile << ",tau_m" << j;
        outfile << "\n";

        for (const auto& log : data_logger) {
            outfile << std::fixed << std::setprecision(6) << log.time_s;
            for (int i = 0; i < 7; i++) outfile << "," << log.q_ref[i];
            for (int i = 0; i < 7; i++) outfile << "," << log.q[i];
            for (int i = 0; i < 7; i++) outfile << "," << log.dq_ref[i];
            for (int i = 0; i < 7; i++) outfile << "," << log.dq[i];
            for (int i = 0; i < 7; i++) outfile << "," << log.tau_m[i];
            outfile << "\n";
        }
        outfile.close();
        std::cout << ">>> [5/5] 成功！共保存 " << data_logger.size() << " 条辨识数据！" << std::endl;
    } else {
        std::cerr << ">>> 错误: 无法打开文件 " << out_file << " 进行写入" << std::endl;
    }
}

int main(int argc, char** argv) {
    std::string traj_path = "";
    double speed_rate = 1.0;

    if (argc >= 2) traj_path = argv[1];
    else {
        std::cout << "请输入CSV轨迹文件的路径: ";
        std::cin >> traj_path;
    }

    if (argc >= 3) speed_rate = std::stod(argv[2]);
    else {
        std::cout << "请输入播放速率 (建议 1.0 或更高): ";
        std::cin >> speed_rate;
    }

    if (speed_rate <= 0.0) return -1;
    if (!traj_path.empty() && (traj_path.front() == '\'' || traj_path.front() == '\"')) traj_path.erase(0, 1);
    if (!traj_path.empty() && (traj_path.back() == '\'' || traj_path.back() == '\"')) traj_path.pop_back();

    try {
        std::error_code ec;
        rokae::xMateErProRobot robot("192.168.0.160", "192.168.0.22"); 
        robot.setOperateMode(rokae::OperateMode::automatic, ec);
        robot.setMotionControlMode(MotionControlMode::RtCommand, ec);
        robot.setPowerState(true, ec);
        
        try { 
            dataCollectPositionControl(robot, traj_path, speed_rate); 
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