# === 窗口 A: 容器 OTA + Bridge 实时日志 ===
docker logs -f roto-builder 2>&1 | grep -v crashpad | grep -E "comm_mqtt_cloud|app_ota_manager|Connected|subscribed|disconnect"

# === 窗口 B: Agent 执行日志 ===
journalctl -u cart-ota-agent.service -f --no-pager

# === 窗口 C: 文件变化 ===
watch -n 1 'ls -la /opt/roto_ws/data/ota/ 2>/dev/null; echo "--- result.json ---"; cat /opt/roto_ws/data/ota/result.json 2>/dev/null || echo "(not yet)"'