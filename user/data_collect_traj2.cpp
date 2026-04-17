#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <system_error>
#include <thread>
#include <vector>

#include "rokae/robot.h"

using namespace rokae;

struct LogRecord {
    double time_s = 0.0;
    std::array<double, 7> q_ref{};
    std::array<double, 7> q{};
    std::array<double, 7> dq_ref{};
    std::array<double, 7> dq{};
    std::array<double, 7> tau_m{};
    std::array<double, 7> tau_cmd{};
    std::array<double, 7> tau_cmd_prev{};
    std::array<double, 7> tau_residual{};
    std::array<double, 7> tau_ff{};
    std::array<double, 7> tau_i{};
    std::array<double, 7> tau_c{};
    std::array<double, 7> tau_g{};
    std::array<double, 7> tau_bias{};
    std::array<double, 7> tau_fric{};
};

struct TrajPoint {
    double t = 0.0;
    std::array<double, 7> q{};
    std::array<double, 7> dq{};
    std::array<double, 7> ddq{};
};

struct ControllerConfig {
    // Compared with your original code:
    // 1) raise J2/J6/J7 gains moderately
    // 2) do NOT keep the switch bias forever, only use it during torque-mode handover
    // 3) gravity FF is switchable because the robot may already do hidden compensation
    std::array<double, 7> kp{140.0, 160.0, 120.0, 120.0, 50.0, 50.0, 30.0};
    std::array<double, 7> kd{6.0, 7.0, 6.0, 4.0, 1.5, 2.0, 1.0};
    std::array<double, 7> max_tau{100.0, 100.0, 100.0, 60.0, 40.0, 40.0, 20.0};

    bool use_inertia_ff = true;
    bool use_coriolis_ff = true;
    bool use_gravity_ff = false;

    bool use_switch_bias = true;
    double switch_bias_hold_s = 0.05;
    double switch_bias_decay_s = 0.30;
    double switch_bias_stop_s = 0.80;
    double finish_hold_s = 1.0;
};

void createDirIfNotExist(const std::string &path) {
    struct stat info;
    if (stat(path.c_str(), &info) != 0) {
        mkdir(path.c_str(), 0777);
    }
}

std::string getFilename(const std::string &path) {
    size_t last_slash = path.find_last_of("/\\");
    std::string filename =
        (last_slash == std::string::npos) ? path : path.substr(last_slash + 1);
    size_t last_dot = filename.find_last_of('.');
    if (last_dot != std::string::npos) {
        filename = filename.substr(0, last_dot);
    }
    return filename;
}

std::string trimQuotesAndSpaces(std::string text) {
    auto is_space = [](unsigned char ch) { return std::isspace(ch) != 0; };

    text.erase(text.begin(),
               std::find_if(text.begin(), text.end(),
                            [&](unsigned char ch) { return !is_space(ch); }));
    text.erase(
        std::find_if(text.rbegin(), text.rend(),
                     [&](unsigned char ch) { return !is_space(ch); })
            .base(),
        text.end());

    if (!text.empty() && (text.front() == '\'' || text.front() == '"')) {
        text.erase(text.begin());
    }
    if (!text.empty() && (text.back() == '\'' || text.back() == '"')) {
        text.pop_back();
    }
    return text;
}

bool readTrajCSV(const std::string &filepath, std::vector<TrajPoint> &traj_data) {
    std::ifstream file(filepath);
    if (!file.is_open()) {
        std::cerr << "无法打开文件: " << filepath << std::endl;
        return false;
    }

    std::string line;
    std::getline(file, line);

    while (std::getline(file, line)) {
        if (line.empty()) {
            continue;
        }

        std::stringstream ss(line);
        std::string token;
        TrajPoint pt;

        try {
            std::getline(ss, token, ',');
            pt.t = std::stod(token);
            for (int i = 0; i < 7; ++i) {
                std::getline(ss, token, ',');
                pt.q[i] = std::stod(token);
            }
            for (int i = 0; i < 7; ++i) {
                std::getline(ss, token, ',');
                pt.dq[i] = std::stod(token);
            }
            for (int i = 0; i < 7; ++i) {
                std::getline(ss, token, ',');
                pt.ddq[i] = std::stod(token);
            }
            traj_data.push_back(pt);
        } catch (const std::exception &e) {
            std::cerr << "解析 CSV 行出错: " << e.what() << std::endl;
        }
    }
    return !traj_data.empty();
}

double computeSwitchBiasBlend(double t, const ControllerConfig &cfg) {
    if (!cfg.use_switch_bias) {
        return 0.0;
    }
    if (t <= cfg.switch_bias_hold_s) {
        return 1.0;
    }
    if (t >= cfg.switch_bias_stop_s) {
        return 0.0;
    }

    double t_decay = t - cfg.switch_bias_hold_s;
    return std::exp(-t_decay / cfg.switch_bias_decay_s);
}

void printConfig(const ControllerConfig &cfg) {
    std::cout << ">>> 控制配置:" << std::endl;
    std::cout << "    use_inertia_ff  = " << cfg.use_inertia_ff << std::endl;
    std::cout << "    use_coriolis_ff = " << cfg.use_coriolis_ff << std::endl;
    std::cout << "    use_gravity_ff  = " << cfg.use_gravity_ff << std::endl;
    std::cout << "    use_switch_bias = " << cfg.use_switch_bias << std::endl;
    std::cout << "    switch_bias_hold_s  = " << cfg.switch_bias_hold_s << std::endl;
    std::cout << "    switch_bias_decay_s = " << cfg.switch_bias_decay_s << std::endl;
    std::cout << "    switch_bias_stop_s  = " << cfg.switch_bias_stop_s << std::endl;
}

void dataCollectTrajTest(xMateErProRobot &robot, const std::string &traj_file,
                         double speed_rate) {
    using namespace RtSupportedFields;

    ControllerConfig cfg;
    auto rtCon = robot.getRtMotionController().lock();
    auto model = robot.model();
    error_code ec;

    std::vector<TrajPoint> reference_traj;
    std::cout << ">>> 正在加载轨迹文件: " << traj_file << std::endl;
    if (!readTrajCSV(traj_file, reference_traj)) {
        return;
    }
    std::cout << ">>> 成功加载 " << reference_traj.size() << " 个轨迹点!" << std::endl;
    printConfig(cfg);

    double csv_dt = 0.001;
    if (reference_traj.size() > 1) {
        csv_dt = reference_traj[1].t - reference_traj[0].t;
    }

    std::array<double, 7> q_start = reference_traj.front().q;
    std::cout << ">>> [1/6] 正在平滑移动至轨迹起始点..." << std::endl;
    rtCon->MoveJ(0.1, robot.jointPos(ec), q_start);
    std::this_thread::sleep_for(std::chrono::seconds(2));

    double total_csv_time = reference_traj.back().t;
    double actual_time_s = total_csv_time / speed_rate;
    int total_ticks =
        static_cast<int>((actual_time_s + cfg.finish_hold_s + 0.5) * 1000.0);

    std::vector<LogRecord> data_logger(total_ticks + 1000);
    size_t log_count = 0;

    robot.stopReceiveRobotState();
    robot.startReceiveRobotState(std::chrono::milliseconds(1),
                                 {jointPos_m, jointVel_m, tau_m});

    const double dt = 0.001;

    std::array<double, 7> init_q{}, init_dq{}, tau_m_init{};
    std::array<double, 7> zero_acc{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::array<double, 7> trq_init_full{}, t_i_init{}, t_c_init{}, t_g_init{};

    robot.getStateData(jointPos_m, init_q);
    robot.getStateData(jointVel_m, init_dq);
    robot.getStateData(tau_m, tau_m_init);
    model.getTorqueNoFriction(init_q, init_dq, zero_acc, trq_init_full, t_i_init,
                              t_c_init, t_g_init);

    std::array<double, 7> tau_switch_bias{};
    for (int i = 0; i < 7; ++i) {
        // This is only used for bumpless transfer. It should not stay forever.
        tau_switch_bias[i] = tau_m_init[i] - trq_init_full[i];
    }

    std::cout << ">>> [2/6] 已捕获切换偏置，准备进入 torque 模式..." << std::endl;
    std::cout << ">>> [说明] 本版本不会把偏置永久加在整条轨迹上，而是只在切换期衰减使用。"
              << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(1));

    rtCon->startMove(RtControllerMode::torque);

    std::array<double, 7> prev_tau_cmd = tau_m_init;

    std::function<Torque(void)> callback = [&]() {
        static int tick = 0;
        double t = tick * dt;
        double csv_time = t * speed_rate;

        LogRecord rec;
        rec.time_s = t;

        robot.getStateData(jointPos_m, rec.q);
        robot.getStateData(jointVel_m, rec.dq);
        robot.getStateData(tau_m, rec.tau_m);

        rec.tau_cmd_prev = prev_tau_cmd;
        for (int i = 0; i < 7; ++i) {
            rec.tau_residual[i] = rec.tau_m[i] - prev_tau_cmd[i];
        }

        Torque cmd(7);
        std::array<double, 7> rec_ddq_ref{};

        if (csv_time >= total_csv_time) {
            rec.q_ref = reference_traj.back().q;
            for (int i = 0; i < 7; ++i) {
                rec.dq_ref[i] = 0.0;
                rec_ddq_ref[i] = 0.0;
            }
            if (csv_time > total_csv_time + cfg.finish_hold_s * speed_rate) {
                cmd.setFinished();
            }
        } else {
            int idx = static_cast<int>(csv_time / csv_dt);
            if (idx >= static_cast<int>(reference_traj.size()) - 1) {
                idx = static_cast<int>(reference_traj.size()) - 2;
            }
            double alpha = (csv_time - reference_traj[idx].t) / csv_dt;
            alpha = std::clamp(alpha, 0.0, 1.0);

            for (int i = 0; i < 7; ++i) {
                rec.q_ref[i] = (1.0 - alpha) * reference_traj[idx].q[i] +
                               alpha * reference_traj[idx + 1].q[i];

                double interp_dq =
                    (1.0 - alpha) * reference_traj[idx].dq[i] +
                    alpha * reference_traj[idx + 1].dq[i];
                rec.dq_ref[i] = interp_dq * speed_rate;

                double interp_ddq =
                    (1.0 - alpha) * reference_traj[idx].ddq[i] +
                    alpha * reference_traj[idx + 1].ddq[i];
                rec_ddq_ref[i] = interp_ddq * speed_rate * speed_rate;
            }
        }

        std::array<double, 7> trq_full{}, t_i{}, t_c{}, t_g{};
        model.getTorqueNoFriction(rec.q, rec.dq, rec_ddq_ref, trq_full, t_i, t_c,
                                  t_g);

        double bias_blend = computeSwitchBiasBlend(t, cfg);

        for (int i = 0; i < 7; ++i) {
            double err_q = rec.q_ref[i] - rec.q[i];
            double err_dq = rec.dq_ref[i] - rec.dq[i];

            double tau_ff = 0.0;
            if (cfg.use_inertia_ff) {
                tau_ff += t_i[i];
            }
            if (cfg.use_coriolis_ff) {
                tau_ff += t_c[i];
            }
            if (cfg.use_gravity_ff) {
                tau_ff += t_g[i];
            }

            double tau_p = cfg.kp[i] * err_q;
            double tau_d = cfg.kd[i] * err_dq;
            double tau_bias = bias_blend * tau_switch_bias[i];
            double tau_total = tau_ff + tau_bias + tau_p + tau_d;

            tau_total = std::clamp(tau_total, -cfg.max_tau[i], cfg.max_tau[i]);

            cmd.tau[i] = tau_total;
            rec.tau_cmd[i] = tau_total;
            rec.tau_ff[i] = tau_ff;
            rec.tau_i[i] = t_i[i];
            rec.tau_c[i] = t_c[i];
            rec.tau_g[i] = t_g[i];
            rec.tau_bias[i] = tau_bias;
        }

        if (log_count < data_logger.size()) {
            data_logger[log_count++] = rec;
        }

        prev_tau_cmd = rec.tau_cmd;
        ++tick;
        return cmd;
    };

    rtCon->setControlLoop(callback, 0, true);
    rtCon->startLoop(true);

    std::cout << "\n>>> [3/6] 控制运行结束，正在离线补算 SDK friction 参考..." << std::endl;
    std::array<double, 7> zero_ddq{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    for (size_t k = 0; k < log_count; ++k) {
        data_logger[k].tau_fric =
            model.getTorque(data_logger[k].q, data_logger[k].dq, zero_ddq,
                            TorqueType::friction);
    }

    createDirIfNotExist("../data");
    std::string base_name = getFilename(traj_file);
    std::ostringstream oss;
    oss << "../data/recorded_probe_" << base_name << "_spd" << std::fixed
        << std::setprecision(1) << speed_rate << ".csv";
    std::string out_file = oss.str();

    std::cout << ">>> [4/6] 正在保存数据至: " << out_file << std::endl;
    std::ofstream outfile(out_file);
    if (!outfile.is_open()) {
        std::cerr << ">>> 错误: 无法打开文件 " << out_file << " 进行写入" << std::endl;
        return;
    }

    outfile << "time";
    for (int j = 1; j <= 7; ++j) {
        outfile << ",q_ref" << j;
    }
    for (int j = 1; j <= 7; ++j) {
        outfile << ",q" << j;
    }
    for (int j = 1; j <= 7; ++j) {
        outfile << ",dq_ref" << j;
    }
    for (int j = 1; j <= 7; ++j) {
        outfile << ",dq" << j;
    }
    for (int j = 1; j <= 7; ++j) {
        outfile << ",tau_m" << j;
    }
    for (int j = 1; j <= 7; ++j) {
        outfile << ",tau_cmd" << j;
    }
    for (int j = 1; j <= 7; ++j) {
        outfile << ",tau_cmd_prev" << j;
    }
    for (int j = 1; j <= 7; ++j) {
        outfile << ",tau_residual" << j;
    }
    for (int j = 1; j <= 7; ++j) {
        outfile << ",tau_ff" << j;
    }
    for (int j = 1; j <= 7; ++j) {
        outfile << ",tau_i" << j;
    }
    for (int j = 1; j <= 7; ++j) {
        outfile << ",tau_c" << j;
    }
    for (int j = 1; j <= 7; ++j) {
        outfile << ",tau_g" << j;
    }
    for (int j = 1; j <= 7; ++j) {
        outfile << ",tau_bias" << j;
    }
    for (int j = 1; j <= 7; ++j) {
        outfile << ",tau_fric" << j;
    }
    outfile << "\n";

    for (size_t k = 0; k < log_count; ++k) {
        const auto &log = data_logger[k];
        outfile << std::fixed << std::setprecision(6) << log.time_s;
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.q_ref[i];
        }
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.q[i];
        }
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.dq_ref[i];
        }
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.dq[i];
        }
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.tau_m[i];
        }
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.tau_cmd[i];
        }
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.tau_cmd_prev[i];
        }
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.tau_residual[i];
        }
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.tau_ff[i];
        }
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.tau_i[i];
        }
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.tau_c[i];
        }
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.tau_g[i];
        }
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.tau_bias[i];
        }
        for (int i = 0; i < 7; ++i) {
            outfile << "," << log.tau_fric[i];
        }
        outfile << "\n";
    }
    outfile.close();

    std::cout << ">>> [5/6] 已保存 " << log_count << " 条数据。" << std::endl;
    std::cout << ">>> [6/6] 重点关注 tau_residual 列，如果它长期显著非零，说明内部还有额外补偿或模型偏差。"
              << std::endl;
}

int main(int argc, char **argv) {
    std::string traj_path;
    double speed_rate = 1.0;

    if (argc >= 2) {
        traj_path = argv[1];
    } else {
        std::cout << "请输入 CSV 轨迹文件路径: ";
        std::getline(std::cin, traj_path);
        if (traj_path.empty()) {
            std::getline(std::cin, traj_path);
        }
    }

    if (argc >= 3) {
        speed_rate = std::stod(argv[2]);
    } else {
        std::string speed_text;
        std::cout << "请输入播放速率 (建议先用 0.2 ~ 0.5): ";
        std::getline(std::cin, speed_text);
        if (speed_text.empty()) {
            std::getline(std::cin, speed_text);
        }
        speed_rate = std::stod(speed_text);
    }

    traj_path = trimQuotesAndSpaces(traj_path);
    if (traj_path.empty() || speed_rate <= 0.0) {
        std::cerr << "输入无效。" << std::endl;
        return -1;
    }

    try {
        std::error_code ec;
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
        return -1;
    }
    return 0;
}
