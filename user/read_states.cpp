#include <iostream>
#include <cmath>
#include <thread>
#include <vector>
#include <fstream>
#include <iomanip>
#include "rokae/robot.h"
#include "print_helper.hpp"

using namespace rokae;
std::ostream &os = std::cout;

int main() {
    try{
        std::string ip = "192.168.0.160";
        std::error_code ec;
        xMateErProRobot robot(ip); 

        // *** 2. 查询信息 ***
        auto robotinfo = robot.robotInfo(ec);
        auto model = robot.model(); 
        print(os,"robot id:",robotinfo.id);
        print(os, "控制器版本号:", robotinfo.version, "机型:", robotinfo.type);
        print(os, "xCore-SDK版本:", robot.sdkVersion());


        // 上电状态
        auto pw_state = robot.powerState(ec);
        print(os,"上电状态",static_cast<int>(pw_state));


        // *** 3. 获取机器人当前位姿，轴角度，基坐标系等信息 ***
        auto joint_pos = robot.jointPos(ec); // 轴角度 [rad]
        auto joint_vel = robot.jointVel(ec); // 轴速度 [rad/s]
        auto joint_torque = robot.jointTorque(ec); // 轴力矩 [Nm]
        auto tcp_xyzabc = robot.posture(CoordinateType::endInRef, ec);
        auto flan_cart = robot.cartPosture(CoordinateType::flangeInBase, ec);
        auto base_frame = robot.baseFrame(ec); // 基坐标系
        print(os,"关节角度",joint_pos);
        print(os,"关节速度",joint_vel);
        print(os,"关节力矩",joint_torque);
        print(os, "末端相对外部参考坐标系位姿", tcp_xyzabc);
        print(os, "法兰相对基坐标系 -", flan_cart);
        print(os,"base_frame",base_frame);
        

        // 读负载
        auto current_toolset = robot.toolset(ec);
        print(os, "当前配置为:\n", current_toolset);
        // auto load_info = robot.getLoad(ec);

        std::cout << "\n>>> [实验准备] 正在计算原始状态(0负载, 0速度)的理论力矩..." << std::endl;
        std::array<double, 7> zero_dq  = {0, 0, 0, 0, 0, 0, 0}; // 零速度
        std::array<double, 7> zero_ddq = {0, 0, 0, 0, 0, 0, 0}; // 零加速度
        
        auto tau_g_base = model.getTorque(joint_pos, zero_dq, zero_ddq, TorqueType::gravity);
        auto tau_fric_base = model.getTorque(joint_pos, zero_dq, zero_ddq, TorqueType::friction);
        
        print(os, "[基准] 测量的关节真实力矩 (tau_m):", joint_torque);
        print(os, "[基准] SDK算出的纯重力 (tau_g_base):", tau_g_base);
        print(os, "[基准] SDK算出的静摩擦 (tau_fric_base):", tau_fric_base);
        
        
        // 1. 准备四个空数组，作为“筐”去接官方函数吐出来的数据
        std::array<double, 7> trq_full, trq_inertia, trq_coriolis, trq_gravity;
        
        // 2. 调用真正的官方 API (这行绝对不会再报编译错误了！)
        model.getTorqueNoFriction(joint_pos, zero_dq, zero_ddq, 
                                  trq_full, trq_inertia, trq_coriolis, trq_gravity);
        
        // 3. 优雅地打印出来对比
        print(os, "[基准] 测量的关节真实力矩 (tau_m):", joint_torque);
        
        // 我们之前想算的 tau_g_base，其实就是这里的 trq_gravity
        print(os, "[基准] SDK官方算出的重力 (trq_gravity):", trq_gravity);
        
        std::cout << "\n>>> [实验一] 正在向本地 model 注入 5kg 虚假负载..." << std::endl;
        
        // 1. 定义负载的三个核心参数
        double mass = 5.0;                                  // 负载质量 5kg
        std::array<double, 3> cog = {0.0, 0.0, 0.15};       // 负载质心 (x, y, z) 单位: 米
        std::array<double, 3> inertia = {0.01, 0.01, 0.01}; // 负载惯量 (ix, iy, iz) 

        // 2. 调用你发现的这个神仙函数！(注意：是 model 调用的，不是 robot，也不是 rtCon)
        model.setLoad(mass, cog, inertia);
        
        std::cout << "✅ 本地模型负载注入成功！(底层控制器未受影响)" << std::endl;
        // 2. 调用真正的官方 API (这行绝对不会再报编译错误了！)
        model.getTorqueNoFriction(joint_pos, zero_dq, zero_ddq, 
                                  trq_full, trq_inertia, trq_coriolis, trq_gravity);
        
        // 3. 优雅地打印出来对比
        print(os, "[基准] 测量的关节真实力矩 (tau_m):", joint_torque);
        print(os, "[基准] SDK官方算出的重力 (trq_gravity):", trq_gravity);

    }
    catch(const std::exception &e) {
        print(std::cerr, e.what());
    }
    // 你的代码
    return 0;
}