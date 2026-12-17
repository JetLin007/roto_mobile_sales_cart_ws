# ========== 阶段1：编译 builder ==========
FROM ros:humble-ros-base AS builder
ENV DEBIAN_FRONTEND=noninteractive
# RK3588 内存有限（8G 且默认无 swap），限制单包编译并发，避免 colcon build 峰值 OOM
ENV MAKEFLAGS="-j2"
WORKDIR /opt/roto_ws

# 换源（中科大）— 同时覆盖 archive / ports / security
RUN sed -i -e 's|archive.ubuntu.com|mirrors.ustc.edu.cn|g' \
           -e 's|ports.ubuntu.com|mirrors.ustc.edu.cn|g' \
           -e 's|security.ubuntu.com|mirrors.ustc.edu.cn|g' \
           /etc/apt/sources.list

# 依赖安装放在 COPY 源码之前：以后改代码不会让这一层缓存失效，
# 否则每次 docker build 都要重装一遍 ROS 包
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-cyclonedds \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-ros2launch \
    python3-colcon-common-extensions \
    build-essential \
    cmake \
    pkg-config \
    python3-pip \
    nlohmann-json3-dev \
    git \
    libssl-dev \
    libcurl4-openssl-dev \
    libsqlite3-dev \
    && rm -rf /var/lib/apt/lists/*

# third_party 只在 paho 版本变动时才需要重编
COPY ./third_party ./third_party

# 编译安装 Paho MQTT C 库（C++ 库依赖它）
# 注意：third_party 可能带进来宿主机残留的 build/ 目录，先 rm -rf 再建
RUN cd /opt/roto_ws/third_party/paho.mqtt.c && \
    rm -rf build && mkdir build && cd build && \
    cmake -DPAHO_BUILD_STATIC=ON -DPAHO_BUILD_SHARED=ON \
          -DPAHO_BUILD_DOCUMENTATION=OFF -DPAHO_BUILD_SAMPLES=OFF \
          -DPAHO_WITH_SSL=TRUE .. && \
    make -j2 && make install && \
    ldconfig

# 编译安装 Paho MQTT C++ 库
RUN cd /opt/roto_ws/third_party/paho.mqtt.cpp && \
    rm -rf build && mkdir build && cd build && \
    cmake -DPAHO_BUILD_DOCUMENTATION=OFF -DPAHO_BUILD_SAMPLES=OFF \
          -DPAHO_WITH_SSL=TRUE .. && \
    make -j2 && make install && \
    ldconfig

# 验证 paho 运行库已就位（pkg-config .pc 文件可选，ldconfig 看 .so 是否存在）
RUN ldconfig -p | grep -q libpaho-mqtt3as || (echo "FATAL: libpaho-mqtt3as.so not found" && exit 1); \
    ldconfig -p | grep -q libpaho-mqttpp3 || (echo "FATAL: libpaho-mqttpp3.so not found" && exit 1); \
    echo "Paho libs OK (C: $(ldconfig -p | grep libpaho-mqtt3as.so | awk '{print $1}'), C++: $(ldconfig -p | grep libpaho-mqttpp3.so | awk '{print $1}'))"

# 源码放在最后 COPY：只改 C++ 代码时，只有 colcon 这一层需要重跑，
# 前面的 apt / paho 全部命中缓存
COPY ./src ./src

# 清理可能残留的旧构建产物，确保干净构建
RUN rm -rf /opt/roto_ws/build /opt/roto_ws/install

# colcon build —— 必须在 paho 安装完成之后，这样 Bridge/service_cloud_comm
# 链接到的 paho-mqttpp3 / mqtt3as 才和运行时 /usr/local/lib 里的 ABI 完全一致
# （之前从另一台机器移过来的二进制会因 paho 版本不同 segfault exit -11）
# --parallel-workers 2：同时只编 2 个包，配合 MAKEFLAGS=-j2 控制内存峰值
RUN . /opt/ros/humble/setup.sh && \
    colcon build --parallel-workers 2 \
        --cmake-args -DCMAKE_BUILD_TYPE=Release \
        --event-handlers console_direct+

# ========== 阶段2：运行 runtime ==========
FROM ros:humble-ros-base
ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DOMAIN_ID=0
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

RUN sed -i -e 's|archive.ubuntu.com|mirrors.ustc.edu.cn|g' \
           -e 's|ports.ubuntu.com|mirrors.ustc.edu.cn|g' \
           -e 's|security.ubuntu.com|mirrors.ustc.edu.cn|g' \
           /etc/apt/sources.list && \
    apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-cyclonedds \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-ros2launch \
    libcurl4 \
    libssl3 \
    ca-certificates \
    libsqlite3-0 \
    && rm -rf /var/lib/apt/lists/* \
    && find /etc -name '*.dpkg-old' -delete -o -name '*.dpkg-dist' -delete \
    && echo "cleaned dpkg backup files (avoid overlay2 checksum corruption)"

# 从 builder 拷全套 paho-mqtt 运行库（静态库不拷，只拷 .so 动态库）
# 注意：必须整套拷，不能只拷 C++ 封装 —— C 基础库 (mqtt3a / mqtt3c / mqtt3as / mqtt3cs)
# 和 C++ 封装 (mqttpp3) 必须来自同一次 cmake/make install，否则运行时 ABI 不匹配 segfault
COPY --from=builder /usr/local/lib/libpaho-mqtt3a.so*  /usr/local/lib/
COPY --from=builder /usr/local/lib/libpaho-mqtt3c.so*  /usr/local/lib/
COPY --from=builder /usr/local/lib/libpaho-mqtt3as.so* /usr/local/lib/
COPY --from=builder /usr/local/lib/libpaho-mqtt3cs.so* /usr/local/lib/
COPY --from=builder /usr/local/lib/libpaho-mqttpp3.so* /usr/local/lib/
RUN ldconfig

WORKDIR /opt/roto_ws
COPY --from=builder /opt/roto_ws/install ./install
COPY launch ./launch
COPY scripts/cart_ota_agent.py ./scripts/

# OTA 握手目录（宿主通过 docker -v 挂载对齐）
RUN mkdir -p /opt/roto_ws/data/ota /opt/roto_ws/data/ota/cache
# driver_audio 语音 SQLite 持久化目录（宿主挂载对齐）
RUN mkdir -p /opt/roto_ws/data/voice

# 显式 source 底层 ROS 环境 + 工作空间，启动板端 launch（不含 sim 工具）
CMD [ "bash", "-c", "source /opt/ros/humble/setup.bash && source install/setup.bash && ros2 launch /opt/roto_ws/launch/launch_board.launch.py" ]
