# WiFi 静态 IP 192.168.0.194（和 RK3576 同一网段）
sudo bash scripts/setup_static_net.sh --mode wifi --ip 192.168.0.194

# 双网卡
sudo bash scripts/setup_static_net.sh --mode both \
    --wifi-ip 192.168.0.194 --eth-ip 192.168.0.195

# 网关不同
sudo GATEWAY=192.168.1.1 bash scripts/setup_static_net.sh --mode wifi --ip 192.168.1.100