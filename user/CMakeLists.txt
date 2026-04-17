# 给我们的独立项目起个名字
project(UserAdvancedControl CXX)

# 寻找多线程依赖 (抄自官方)
set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package (Threads REQUIRED)

# ==========================================
# 自动搜索并添加所有 .cpp 文件为独立的可执行程序
# ==========================================

# 1. 搜文件夹下所有的 .cpp 文件
# CONFIGURE_DEPENDS 意味着如果你在文件夹内新建了文件，CMake 会在下次编译时自动重新生效 (CMake 3.12+)
file(GLOB USER_SOURCES CONFIGURE_DEPENDS "*.cpp")

foreach(SOURCE_FILE ${USER_SOURCES})
    # 获取文件名（不带后缀）作为程序名
    get_filename_component(EXE_NAME ${SOURCE_FILE} NAME_WE)
    
    message(STATUS "Found user source: ${EXE_NAME}.cpp -> Creating executable: ${EXE_NAME}")
    
    # 2. 编译可执行程序
    add_executable(${EXE_NAME} ${SOURCE_FILE})

    # 3. 包含官方的头文件路径
    target_include_directories(${EXE_NAME} PUBLIC ${SHARED_INCLUDEDIR})

    # 4. 链接核心SDK库、多线程库和Eigen矩阵数学库
    target_link_libraries(${EXE_NAME} Rokae::Rokae Threads::Threads eigen)
endforeach()

# =========================================================
# 👑 极度关键：给这个程序颁发“高级动力学模型”的访问许可证！
# =========================================================
target_compile_definitions(dynamic_probe PUBLIC XMATEMODEL_LIB_SUPPORTED)
target_compile_definitions(dynamic_probe2 PUBLIC XMATEMODEL_LIB_SUPPORTED)
target_compile_definitions(read_states PUBLIC XMATEMODEL_LIB_SUPPORTED)
target_compile_definitions(data_recoard PUBLIC XMATEMODEL_LIB_SUPPORTED)
target_compile_definitions(data_collect_traj PUBLIC XMATEMODEL_LIB_SUPPORTED)
target_compile_definitions(data_collect_traj2 PUBLIC XMATEMODEL_LIB_SUPPORTED)
# 如果你是在 Linux/Ubuntu 下开发，这样配置就足够了。