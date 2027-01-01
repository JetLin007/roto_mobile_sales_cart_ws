# =============================================================================
# roto-algo 算法容器 Dockerfile（方案 A：算法跑在 RK3588 板上，独立容器）
# -----------------------------------------------------------------------------
# 设计原则（与车端 roto-cart 镜像完全解耦）：
#   - 本镜像只装算法团队的运行时（ros-base + Python + 算法依赖），
#     不编译车端 C++ 业务代码，不碰 OTA 交付物。
#   - DDS 互通：与 roto-cart 同用 host 网络 + ROS_DOMAIN_ID=0 + CycloneDDS，
#     topic 自动发现，无需改任何车端代码。
#   - 算法依赖（深度学习/OpenCV/NPU 推理库）由算法团队在本文件自行追加，
#     不要往 roto-cart 的 Dockerfile 里塞。
#
# 构建：docker build -t roto-algo:dev -f algo/Dockerfile algo/
# =============================================================================
FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
# 与车端 roto-cart 容器保持一致（launch 容器已设这两个）
ENV ROS_DOMAIN_ID=0
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV MAKEFLAGS="-j2"

# 换源（与车端一致，覆盖三域名）
RUN sed -i -e 's|archive.ubuntu.com|mirrors.ustc.edu.cn|g' \
           -e 's|ports.ubuntu.com|mirrors.ustc.edu.cn|g' \
           -e 's|security.ubuntu.com|mirrors.ustc.edu.cn|g' \
           /etc/apt/sources.list

# 算法运行时基础依赖。算法团队按需在下方追加（opencv / onnxruntime / rknn 等）。
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-cyclonedds \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-ros2launch \
    python3-colcon-common-extensions \
    python3-pip \
    build-essential \
    cmake \
    && rm -rf /var/lib/apt/lists/*

# ---- 算法团队在此追加依赖（示例，按实际取消注释）----
# RUN pip3 install numpy opencv-python-headless
# RUN apt-get install -y ros-humble-vision-opencv ros-humble-image-transport

# 算法工作空间
WORKDIR /opt/algo_ws

# 只拷算法侧源码（与车端 /ws 完全独立）。robot_msgs 依赖通过挂载车端 install
# 或预置 minimal msg 解决（见 docker_setup_algo.sh 的挂载说明）。
COPY . /opt/algo_ws

# 算法侧 Python 节点无需 colcon 编译；如需 C++ 算法包在此 colcon build。
# 这里只装 Python 依赖（若有 requirements.txt）。
RUN if [ -f /opt/algo_ws/requirements.txt ]; then pip3 install -r /opt/algo_ws/requirements.txt; fi

# 默认入口：source ROS + 车端 robot_msgs → 启动算法 launch
# 宿主 install 为 --symlink-install（前缀 /ws），包级 hook 是指向 /ws/build、/ws/src
# 的绝对符号链接，故优先 source 同构挂载的 /ws/install；可重定位产物则回退 /opt/roto_ws。
# docker_setup_algo.sh 以同一入口启动，避免 Dockerfile CMD 与脚本命令分叉。
CMD [ "bash", "-c", "source /opt/ros/humble/setup.bash && if [ -f /ws/install/setup.bash ]; then source /ws/install/setup.bash; elif [ -f /opt/roto_ws/install/setup.bash ]; then source /opt/roto_ws/install/setup.bash; fi && exec ros2 launch /opt/algo_ws/launch_algo.launch.py" ]
