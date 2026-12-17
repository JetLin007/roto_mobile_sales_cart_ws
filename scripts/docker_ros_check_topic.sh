# D1. db 里 voice_contents 实际有多少条？device_index 分布？
docker exec roto-builder python3 -c "
import sqlite3
c=sqlite3.connect('/opt/roto_ws/data/voice/voice.db')
print('total items:', c.execute('SELECT COUNT(*) FROM voice_contents').fetchone()[0])
for r in c.execute('SELECT device_index, COUNT(*) FROM voice_contents GROUP BY device_index'):
    print('  dev', r[0], '=', r[1], '条')
for r in c.execute('SELECT id,device_index,scene,LEFT(text,20) FROM voice_contents ORDER BY device_index,id'):
    print(r)
print('--- devices ---')
for r in c.execute('SELECT device_index,enabled,default_speaker,default_volume FROM devices'):
    print(r)
"

# D2. 容器日志（driver_audio 相关，近 200 行）
docker logs roto-builder --tail 500 2>&1 | grep -iE "driver_audio|voice_store|seed|migrate|QUERY|publish_report|devices|items|voice_config|reject" | tail -50

# D3. ROS 侧：订阅 /voice/library/cmd 看有没有收到（云端 UI 点一次 QUERY 后再 Ctrl+C）
docker exec roto-builder bash -c 'source /opt/ros/humble/setup.bash && source install/setup.bash && timeout 10 ros2 topic echo /voice/library/cmd robot_msgs/msg/VoiceLibraryCommand --once' &
sleep 2
# ↑ 后台挂着，这时候去云端 UI 点一次 QUERY

# D4. ROS 侧：订阅 /voice/library/report 看有没有全量上报（同上，点 QUERY 之后看）
docker exec roto-builder bash -c 'source /opt/ros/humble/setup.bash && source install/setup.bash && timeout 10 ros2 topic echo /voice/library/report robot_msgs/msg/VoiceLibraryReport --once'

# D5. bridge 日志（MQTT 上下行相关）
docker logs roto-builder --tail 500 2>&1 | grep -iE "mqtt|voice_config|voice/library|ack|uplink|encode" | tail -30