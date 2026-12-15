# 确认端口用对了
docker logs roto-builder 2>&1 | grep "remote_driver_hw: port" | tail -1
# 期望: port=/dev/cart_485_port1

# echo 一帧
docker exec roto-builder bash -c \
  'source /opt/ros/humble/setup.bash && source install/setup.bash && \
   ros2 topic echo /remote/cmd --no-daemon --once'