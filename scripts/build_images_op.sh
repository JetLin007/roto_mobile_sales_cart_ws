# 本地 arm64，load 到 docker（替代你刚才的 docker build）
bash scripts/build_image.sh
# 产出: roto-cart:1.0.0-arm64

# 显式指定 tag
bash scripts/build_image.sh -t 1.0.0
# 产出: roto-cart:1.0.0-arm64

# 离线 tar（板端 docker load）
bash scripts/build_image.sh --tar /tmp/roto-cart-v1.0.0.tar

# 多架构 push（生产发布）
bash scripts/build_image.sh --multiarch --registry registry.example.com/

# 等完成后验证
docker run --rm --entrypoint sh roto-cart:1.0.0-arm64 -c 'ls /opt/roto_ws/install/service_cloud_comm/lib/service_cloud_comm/comm_mqtt_cloud'