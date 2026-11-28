#!/usr/bin/env bash
set -euo pipefail

# ==============================================================================
# QNX 8.0 NEUTRINO RTOS <-> NATIVE 60 FPS BEVY 3D ADAS SIMULATOR LAUNCHER
# Map   : --map mega10km (default ~10+ km procedural) | --map waymo (ScenarioNet HD)
# View  : --view 3d (default Chase-Cam) | --view 2d (Top-Down FSD), press [V] to toggle live
# Optimized for Intel Core i3 + Intel HD Integrated Graphics
# ==============================================================================

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
QNX_VM_IP="${QNX_VM_IP:-192.168.122.62}"
QNX_PORT="${QNX_PORT:-9090}"
QEMU_DIR="/home/aauel/qnxprojects/targets/qemu-qnx800-x86_64-1"
QNX_BIN_DIR="$PROJECT_DIR/qnx-adas-os/nto/x86_64/o"
QNX_REMOTE_DIR="/tmp/qnx_adas"
QNX_PROCS=(adas_safety_supervisor adas_perception adas_control adas_gateway)
SIM_DIR="$PROJECT_DIR/adas-3d-sim"
RUST_BIN="$SIM_DIR/target/release/qnx_rust_sim"

# Fast-path help printout without touching QNX VM or opening Bevy window
for arg in "$@"; do
    if [[ "$arg" == "-h" || "$arg" == "--help" ]]; then
        if [ -x "$RUST_BIN" ]; then
            exec "$RUST_BIN" --help
        fi
        break
    fi
done

echo -e "\033[1;36m==================================================================\033[0m"
echo -e "\033[1;36m  QNX 8.0 NEUTRINO RTOS <-> NATIVE BEVY 3D ADAS SIMULATOR         \033[0m"
echo -e "\033[1;36m  Multi-Process Microkernel IPC + MetaDrive glTF + Waymo + 10km   \033[0m"
echo -e "\033[1;36m==================================================================\033[0m"

is_qnx_port_open() {
    timeout 1 bash -c "</dev/tcp/$QNX_VM_IP/$QNX_PORT" 2>/dev/null
}

ensure_clean_vmdk_descriptor() {
    local disk_raw="$QEMU_DIR/output/disk-qemu"
    local disk_vmdk="$QEMU_DIR/output/disk-qemu.vmdk"
    if [ -f "$disk_raw" ]; then
        if [ ! -f "$disk_vmdk" ] || ! grep -q 'FLAT "disk-qemu"' "$disk_vmdk" 2>/dev/null || [ "$(wc -c < "$disk_vmdk")" -gt 350 ]; then
            local sectors
            sectors=$(( $(stat -c %s "$disk_raw") / 512 ))
            cat << EOF > "$disk_vmdk"
# Disk DescriptorFile
version=1
encoding="UTF-8"
parentCID=ffffffff
isNativeSnapshot="no"
createType="monolithicFlat"

# Extent description
RW ${sectors} FLAT "disk-qemu" 0
EOF
        fi
    fi
}

# ------------------------------------------------------------------------------
# 1. Verify / Boot QNX 8.0 VM and Deploy 4-Process ADAS OS
# ------------------------------------------------------------------------------
SSH_OPTS="-o BatchMode=yes -o LogLevel=ERROR -o ConnectTimeout=2"

echo -e "\n\033[1;33m[1/3] Checking QNX 8.0 RTOS Target ($QNX_VM_IP:$QNX_PORT)...\033[0m"
NEED_DEPLOY=0
if ! is_qnx_port_open; then
    NEED_DEPLOY=1
elif ! ssh $SSH_OPTS qnxuser@"$QNX_VM_IP" "pidin -F '%a %40n' | grep -q adas_safety_supervisor" >/dev/null 2>&1; then
    NEED_DEPLOY=1
fi

if [ "$NEED_DEPLOY" -eq 1 ]; then
    if ! ssh $SSH_OPTS qnxuser@"$QNX_VM_IP" "uname -s" >/dev/null 2>&1; then
        if [ -d "$QEMU_DIR" ] && [ -f "$QEMU_DIR/output/ifs.bin" ]; then
            echo -e "\033[1;33m[INFO] QNX VM is offline. Booting QEMU virtual machine in background...\033[0m"
            ensure_clean_vmdk_descriptor
            rm -f "$QEMU_DIR/output/qemu.pid"
            (cd "$QEMU_DIR" && nohup qemu-system-x86_64 -smp 2 --enable-kvm --cpu host -m 1G \
                -drive file=output/disk-qemu.vmdk,if=ide,id=drv0 \
                -netdev bridge,br=virbr0,id=net0 \
                -device virtio-net-pci,netdev=net0,mac=52:54:00:89:c0:37 \
                -pidfile output/qemu.pid -nographic -kernel output/ifs.bin \
                -object rng-random,filename=/dev/urandom,id=rng0 \
                -device virtio-rng-pci,rng=rng0 </dev/null > /tmp/qemu_qnx.log 2>&1 &)

            echo -n "Waiting for QNX Neutrino RTOS to boot"
            for _ in {1..20}; do
                if ssh $SSH_OPTS qnxuser@"$QNX_VM_IP" "uname -s" >/dev/null 2>&1; then
                    echo -e " \033[1;32m[READY]\033[0m"
                    break
                fi
                echo -n "."
                sleep 1
            done
            echo ""
        fi
    fi

    if ! ssh $SSH_OPTS qnxuser@"$QNX_VM_IP" "uname -s" >/dev/null 2>&1; then
        echo -e "\033[1;31m[ERROR] Cannot reach QNX VM at $QNX_VM_IP via SSH or TCP:$QNX_PORT.\033[0m"
        exit 1
    fi

    BIN_PATHS=()
    for proc in "${QNX_PROCS[@]}"; do
        p="$QNX_BIN_DIR/$proc"
        if [ ! -f "$p" ]; then
            echo -e "\033[1;31m[ERROR] QNX binary not found at $p. Run 'cd qnx-adas-os && make' first.\033[0m"
            exit 1
        fi
        BIN_PATHS+=("$p")
    done

    echo "Deploying QNX 8.0 multi-process ADAS binaries to $QNX_VM_IP:$QNX_REMOTE_DIR/..."
    ssh $SSH_OPTS qnxuser@"$QNX_VM_IP" \
        'SUP_PIDS=$(pidin -F "%a %40n" | awk "/adas_safety_supervisor/{print \$1}" | uniq); for p in $SUP_PIDS; do kill -9 "$p" 2>/dev/null || true; done; CHILD_PIDS=$(pidin -F "%a %40n" | awk "/adas_perception|adas_control|adas_gateway|qnx_adas_server/{print \$1}" | uniq); for p in $CHILD_PIDS; do kill -9 "$p" 2>/dev/null || true; done; rm -rf /tmp/qnx_adas /tmp/qnx_adas_server && mkdir -p /tmp/qnx_adas' >/dev/null 2>&1 || true
    scp $SSH_OPTS -q "${BIN_PATHS[@]}" qnxuser@"$QNX_VM_IP":"$QNX_REMOTE_DIR/"
    ssh $SSH_OPTS -f -n qnxuser@"$QNX_VM_IP" \
        "chmod +x $QNX_REMOTE_DIR/adas_* && nohup $QNX_REMOTE_DIR/adas_safety_supervisor --port $QNX_PORT </dev/null >$QNX_REMOTE_DIR/supervisor.log 2>&1 &"

    for _ in {1..15}; do
        if is_qnx_port_open; then
            break
        fi
        sleep 0.4
    done
fi

if ! is_qnx_port_open; then
    echo -e "\033[1;31m[ERROR] QNX ADAS Gateway is not listening on $QNX_VM_IP:$QNX_PORT.\033[0m"
    exit 1
fi
echo -e "\033[1;32m[OK]\033[0m QNX 8.0 Multi-Process ADAS OS listening on $QNX_VM_IP:$QNX_PORT."

# ------------------------------------------------------------------------------
# 2. Ensure Native Bevy Release Simulator Binary Is Built
# ------------------------------------------------------------------------------
echo -e "\n\033[1;33m[2/3] Checking Native Bevy 3D Release Binary ($RUST_BIN)...\033[0m"
cd "$SIM_DIR"
if [ ! -x "$RUST_BIN" ] || [ -n "$(find "$SIM_DIR/rust_sim/src" "$SIM_DIR/Cargo.toml" -newer "$RUST_BIN" 2>/dev/null)" ]; then
    echo "Building release binary via cargo build --release..."
    cargo build --release
fi
echo -e "\033[1;32m[OK]\033[0m Native Bevy binary ready."

# ------------------------------------------------------------------------------
# 3. Launch Native Bevy 3D Simulator <-> QNX 8.0 Safety Kernel
# ------------------------------------------------------------------------------
echo -e "\n\033[1;33m[3/3] Launching Native Bevy 3D QNX ADAS Simulator...\033[0m"
export BEVY_ASSET_ROOT="$SIM_DIR"
exec "$RUST_BIN" "$@"
