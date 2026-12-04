#!/usr/bin/env bash
# setup_static_net.sh — 给 RK 设备（RK3576 / RK3588）配静态网络
#
# 用法：
#   # WiFi 静态 IP（默认 wlan0）
#   sudo bash scripts/setup_static_net.sh --mode wifi --ip 192.168.0.194
#
#   # 以太网静态 IP（用于 debug / 跟 Windows 同网段）
#   sudo bash scripts/setup_static_net.sh --mode ethernet --ip 192.168.0.195
#
#   # 同时配 WiFi + 以太网
#   sudo bash scripts/setup_static_net.sh --mode both \
#       --wifi-ip 192.168.0.194 --eth-ip 192.168.0.195
#
#   # 指定网关 / DNS（默认 192.168.0.1 + 8.8.8.8/114.114.114.114）
#   sudo GATEWAY=192.168.1.1 bash scripts/setup_static_net.sh --mode wifi --ip 192.168.1.100
#
#   # 指定 WiFi SSID（用于 WPA2 连接，NetworkManager 后端）
#   sudo WIFI_SSID=MyWifi WIFI_PASS=mypass \
#        bash scripts/setup_static_net.sh --mode wifi --ip 192.168.0.194

set -euo pipefail

# ═══════════════════════════════════════════════════════
# 默认值
# ═══════════════════════════════════════════════════════
GATEWAY="${GATEWAY:-192.168.0.1}"
DNS1="${DNS1:-8.8.8.8}"
DNS2="${DNS2:-114.114.114.114}"
PREFIX="${PREFIX:-24}"

WIFI_IFACE="${WIFI_IFACE:-wlan0}"
ETH_IFACE="${ETH_IFACE:-eth0}"

NETPLAN_DIR="/etc/netplan"
BACKUP_DIR="/root/netplan-backup-$(date '+%Y%m%d-%H%M%S')"

# ═══════════════════════════════════════════════════════
# 参数解析
# ═══════════════════════════════════════════════════════
MODE="wifi"
WIFI_IP=""
ETH_IP=""

while [ $# -gt 0 ]; do
    case "$1" in
        --mode)
            MODE="$2"; shift 2 ;;
        --ip)
            WIFI_IP="$2"; ETH_IP="$2"; shift 2 ;;
        --wifi-ip)
            WIFI_IP="$2"; shift 2 ;;
        --eth-ip)
            ETH_IP="$2"; shift 2 ;;
        --gateway)
            GATEWAY="$2"; shift 2 ;;
        --wifi-iface)
            WIFI_IFACE="$2"; shift 2 ;;
        --eth-iface)
            ETH_IFACE="$2"; shift 2 ;;
        -h|--help)
            sed -n '2,25p' "$0"; exit 0 ;;
        *)
            echo "❌ 未知参数: $1"; exit 1 ;;
    esac
done

# 需要 root
if [ "$(id -u)" -ne 0 ]; then
    echo "⚠️  需要 root 权限，正在 sudo..."
    exec sudo -E bash "$0" "$@"
fi

# 收集要配的接口
declare -A INTERFACES

case "$MODE" in
    wifi)
        [ -z "$WIFI_IP" ] && { echo "❌ --wifi-ip 或 --ip 是必须的"; exit 1; }
        INTERFACES[$WIFI_IFACE]="$WIFI_IP"
        ;;
    ethernet)
        [ -z "$ETH_IP" ] && { echo "❌ --eth-ip 或 --ip 是必须的"; exit 1; }
        INTERFACES[$ETH_IFACE]="$ETH_IP"
        ;;
    both)
        [ -z "$WIFI_IP" ] && { echo "❌ --wifi-ip 是必须的"; exit 1; }
        [ -z "$ETH_IP" ]  && { echo "❌ --eth-ip 是必须的"; exit 1; }
        INTERFACES[$WIFI_IFACE]="$WIFI_IP"
        INTERFACES[$ETH_IFACE]="$ETH_IP"
        ;;
    *)
        echo "❌ 未知 --mode: $MODE (可选: wifi | ethernet | both)"; exit 1 ;;
esac

# ═══════════════════════════════════════════════════════
# 检测网络管理后端
# ═══════════════════════════════════════════════════════
BACKEND=""

if [ -d /etc/netplan ] && command -v netplan >/dev/null 2>&1; then
    BACKEND="netplan"
elif command -v nmcli >/dev/null 2>&1 && systemctl is-active NetworkManager >/dev/null 2>&1; then
    BACKEND="nm"
elif systemctl is-active systemd-networkd >/dev/null 2>&1; then
    BACKEND="systemd-networkd"
fi

if [ -z "$BACKEND" ]; then
    echo "❌ 没检测到 netplan / NetworkManager / systemd-networkd"
    echo "   手动检查:  systemctl list-units --type=service | grep -iE 'network|netplan|manager'"
    exit 1
fi

# ═══════════════════════════════════════════════════════
# 打印计划
# ═══════════════════════════════════════════════════════
echo ""
echo "═══════════════════════════════════════════════════════"
echo "  RK 静态网络配置"
echo "  后端   : ${BACKEND}"
echo "  网关   : ${GATEWAY}"
echo "  DNS    : ${DNS1}, ${DNS2}"
echo "  前缀   : /${PREFIX}"
echo "═══════════════════════════════════════════════════════"
echo "  接口          IP"
echo "  ────────────────────────────────────────"
for iface in "${!INTERFACES[@]}"; do
    printf "  %-14s %s\n" "${iface}" "${INTERFACES[$iface]}/${PREFIX}"
done
echo "═══════════════════════════════════════════════════════"

# ═══════════════════════════════════════════════════════
# 备份旧配置
# ═══════════════════════════════════════════════════════
mkdir -p "$BACKUP_DIR"
if [ -d /etc/netplan ]; then
    cp -r /etc/netplan/* "$BACKUP_DIR/" 2>/dev/null || true
    echo "📦 已备份 netplan → ${BACKUP_DIR}/"
fi

# ═══════════════════════════════════════════════════════
# netplan 后端
# ═══════════════════════════════════════════════════════
gen_netplan() {
    local out="${NETPLAN_DIR}/99-roto-cart-static.yaml"
    local tmp="${out}.tmp"

    {
        echo "# 自动生成 — setup_static_net.sh $(date '+%Y-%m-%d %H:%M:%S')"
        echo "# 恢复:  cp ${BACKUP_DIR}/* ${NETPLAN_DIR}/ 2>/dev/null; netplan apply"
        echo "network:"
        echo "  version: 2"
        echo "  renderer: networkd"
        echo "  ethernets:"

        for iface in "${!INTERFACES[@]}"; do
            local ip="${INTERFACES[$iface]}"
            local label=""
            if [ "$iface" = "$WIFI_IFACE" ]; then
                label=" (WiFi)"
            elif [ "$iface" = "$ETH_IFACE" ]; then
                label=" (以太网)"
            fi
            cat << YAML
    # ${iface}${label}
    ${iface}:
      match:
        name: ${iface}
      dhcp4: false
      dhcp6: false
      addresses:
        - ${ip}/${PREFIX}
      routes:
        - to: default
          via: ${GATEWAY}
      nameservers:
        addresses: [${DNS1}, ${DNS2}]

YAML
        done
    } > "$tmp"

    # 语法校验
    python3 -c "import yaml,sys; yaml.safe_load(open('$tmp'))" 2>/dev/null || {
        echo "⚠️  YAML 校验没通过，但继续生成"
    }

    mv "$tmp" "$out"
    echo ""
    echo "✅ 已生成: ${out}"
    echo ""
    echo "预览:"
    sed 's/^/  /' "$out"

    echo ""
    echo "👉 执行 netplan apply 生效？[y/N]"
    read -r confirm
    if [ "$confirm" = "y" ] || [ "$confirm" = "Y" ]; then
        netplan generate 2>&1 || true
        netplan apply 2>&1 || {
            echo "❌ netplan apply 失败！"
            echo "   恢复:  cp ${BACKUP_DIR}/* ${NETPLAN_DIR}/ && netplan apply"
            exit 1
        }
        echo "✅ 已 apply，等 3s..."
        sleep 3
        echo ""
        echo "验证:"
        for iface in "${!INTERFACES[@]}"; do
            local cur
            cur=$(ip -4 addr show "$iface" 2>/dev/null | grep 'inet ' || echo "(没拿到 IP)")
            printf "  %-14s %s\n" "${iface}" "${cur}"
        done
    else
        echo "已跳过 apply"
        echo "手动执行:  netplan generate && netplan apply"
    fi
}

# ═══════════════════════════════════════════════════════
# NetworkManager 后端
# ═══════════════════════════════════════════════════════
gen_nm() {
    for iface in "${!INTERFACES[@]}"; do
        local ip="${INTERFACES[$iface]}"
        local conn_name="roto-cart-static-${iface}"

        nmcli connection delete "$conn_name" 2>/dev/null || true

        local conn_type="ethernet"
        local extra_args=""

        if [ "$iface" = "$WIFI_IFACE" ] && [ -n "${WIFI_SSID:-}" ]; then
            conn_type="wifi"
            extra_args="wifi.ssid ${WIFI_SSID} wifi.mode infrastructure"
            if [ -n "${WIFI_PASS:-}" ]; then
                extra_args="${extra_args} wifi-security.key-mgmt wpa-psk wifi-sec.psk ${WIFI_PASS}"
            fi
        fi

        nmcli connection add type "$conn_type" ifname "$iface" con-name "$conn_name" \
            ipv4.method manual \
            ipv4.addresses "${ip}/${PREFIX}" \
            ipv4.gateway "$GATEWAY" \
            ipv4.dns "${DNS1} ${DNS2}" \
            ipv4.ignore-auto-dns yes \
            ipv6.method ignore \
            connection.autoconnect yes \
            ${extra_args}

        nmcli connection up "$conn_name" 2>&1 || true
        echo "✅ NM connection 已创建: ${conn_name} (${iface} = ${ip}/${PREFIX})"
    done

    echo ""
    echo "当前连接:"
    nmcli connection show --active 2>/dev/null || true
}

# ═══════════════════════════════════════════════════════
# systemd-networkd 后端
# ═══════════════════════════════════════════════════════
gen_systemd_networkd() {
    for iface in "${!INTERFACES[@]}"; do
        local ip="${INTERFACES[$iface]}"
        local out="/etc/systemd/network/99-roto-cart-${iface}.network"
        cat > "$out" << UNIT
# 自动生成 — setup_static_net.sh $(date '+%Y-%m-%d %H:%M:%S')
[Match]
Name=${iface}

[Network]
Address=${ip}/${PREFIX}
Gateway=${GATEWAY}
DNS=${DNS1}
DNS=${DNS2}

[DHCPv4]
UseDNS=false
UseRoutes=false
UNIT
        echo "✅ 已生成: ${out}"
    done
    systemctl restart systemd-networkd
    echo "✅ systemd-networkd 已重启"
}

# ═══════════════════════════════════════════════════════
# 路由
# ═══════════════════════════════════════════════════════
echo ""
case "$BACKEND" in
    netplan)
        gen_netplan ;;
    nm)
        gen_nm ;;
    systemd-networkd)
        gen_systemd_networkd ;;
esac

# ═══════════════════════════════════════════════════════
# 完成提示
# ═══════════════════════════════════════════════════════
echo ""
echo "═══════════════════════════════════════════════════════"
echo "恢复网络（如果出问题）:"
echo "  cp ${BACKUP_DIR}/* ${NETPLAN_DIR:-/etc/netplan}/ 2>/dev/null || true"
echo "  netplan generate 2>/dev/null; netplan apply 2>/dev/null || true"
echo "═══════════════════════════════════════════════════════"
