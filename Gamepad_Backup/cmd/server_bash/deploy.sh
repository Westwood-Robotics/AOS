#!/bin/bash
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m' # No Color

log_info() { echo -e "${GREEN}[INFO] $(date +'%Y-%m-%d %H:%M:%S') - $1${NC}"; }
log_warn() { echo -e "${YELLOW}[WARN] $1${NC}"; }
log_err() { echo -e "${RED}[ERROR] $1${NC}"; }

# 不删除已有 .env，把 key=value 注入/更新进去（文件不存在则报错）
upsert_env() {
    local file="$1" key="$2" value="$3"
    if [ ! -f "$file" ]; then
        log_err "Env file not found: $file"
        exit 1
    fi
    if grep -qE "^${key}=" "$file"; then
        # 已有该 key，整行替换
        sed -i "s|^${key}=.*|${key}=${value}|" "$file"
    else
        # 没有该 key，追加
        printf '%s=%s\n' "$key" "$value" >> "$file"
    fi
}

set -e

readonly PASSWORD=themis
echo $PASSWORD | sudo -S -v

log_info "Check Nodejs env.."

HOME_DIR="/home/themis"
NODE_BIN="/usr/bin/node"
NODE_TAR="$HOME_DIR/THEMIS/THEMIS/Beta/server/node-v22.22.3-linux-x64.tar.xz"

find $HOME_DIR/THEMIS/THEMIS/ -type f -name "*.sh" -exec chmod +x {} +
chmod +x $HOME_DIR/THEMIS/THEMIS/Startup/run_ui

install_nodejs() {
    # 接收第一个参数作为安装包路径
    local tar_path="$1"

    # 安全检查：如果没有传参数，直接报错
    if [ -z "$tar_path" ]; then
        log_err "Error: No tarball path provided to install_nodejs function!"
        return 1
    fi

    log_info "Cleaning up potential old Node.js and npm installations..."
    sudo rm -f /usr/bin/node /usr/bin/npm /usr/bin/npx
    sudo rm -rf /usr/lib/node_modules/npm
    sudo rm -rf /usr/include/node
    sudo rm -rf /usr/share/man/man1/node.1
    sudo rm -rf /usr/share/doc/node
    # ────────────────────────────────────────────────────────────

    # 检查指定的安装包是否存在
    if [ ! -f "$tar_path" ]; then
        log_err "Installation failed: Tarball $tar_path not found!"
        return 1
    fi

    # 开始安装
    log_info "Found $tar_path, installing Node.js..."

    # 解压并分发到 /usr 对应的 bin, lib, include 中
    if sudo tar -xf "$tar_path" -C /usr --strip-components=1; then
        log_info "Node.js installation successful."

        # 验证安装结果
        local node_ver=$(node -v 2>/dev/null)
        local npm_ver=$(npm -v 2>/dev/null)
        log_info "Verified: Node.js ($node_ver) and npm ($npm_ver) are ready!"
        return 0
    else
        log_err "Failed to extract $tar_path!"
        return 1
    fi
}

install_nodejs "$NODE_TAR" || true

log_info "Unpack and install servers...."

source "$HOME_DIR/THEMIS/THEMIS/Beta/settings.conf"

GAMEPAD_SERVER_DIR="$HOME_DIR/THEMIS/THEMIS/Beta/server"
NODE_ROS_FILE=$(find "$GAMEPAD_SERVER_DIR" -maxdepth 1 -type f -name "node-ros-*.tgz" -printf "%f\n" -quit)
NODE_VIDEO_FILE=$(find "$GAMEPAD_SERVER_DIR" -maxdepth 1 -type f -name "node-video-*.tgz" -printf "%f\n" -quit)

echo "node-ros file: ${NODE_ROS_FILE:-not found}"
echo "node-video file: ${NODE_VIDEO_FILE:-not found}"

extract_and_replace() {
    local FILE="$1"
    local TARGET="$2"
    local FULL_PATH="$GAMEPAD_SERVER_DIR/$FILE"
    local TARGET_DIR="$GAMEPAD_SERVER_DIR/$TARGET"

    if [ ! -f "$FULL_PATH" ]; then
        log_err "$FULL_PATH not found."
        return 1
    fi

    rm -rf "$TARGET_DIR"
    mkdir -p "$TARGET_DIR"
    log_info "Extracting $FILE to $TARGET_DIR..."

    if ! tar -xzvf "$FULL_PATH" -C "$TARGET_DIR"; then
        log_err "Extraction failed: $FILE"
        rm -rf "$TARGET_DIR"
        return 1
    fi

    if [ ! -f "$TARGET_DIR/app.js" ]; then
        log_err "app.js not found after extracting $FILE."
        rm -rf "$TARGET_DIR"
        return 1
    fi

    log_info "$TARGET deployed."
}
ensure_assets_dirs() {
    local ASSETS_DIR="$HOME_DIR/THEMIS/THEMIS/Beta/assets"

    log_info "Checking assets directories in $ASSETS_DIR..."

    if mkdir -p "$ASSETS_DIR/PGM" "$ASSETS_DIR/database"; then
        log_info "Assets directories (PGM, database) are ready."
        return 0
    else
        log_err "Failed to create assets directories!"
        return 1
    fi
}

ensure_assets_dirs

if [ -n "$NODE_ROS_FILE" ]; then
    extract_and_replace "$NODE_ROS_FILE" "node-ros"
else
    log_warn "No node-ros package found, skipping node-ros deployment."
fi

if [ -n "$NODE_VIDEO_FILE" ]; then
    extract_and_replace "$NODE_VIDEO_FILE" "node-video"
else
    log_warn "No node-video package found, skipping node-video deployment."
fi

# node-ros .env
if [ -d "$GAMEPAD_SERVER_DIR/node-ros" ]; then
    log_info "Updating node-ros .env..."
    cd "$GAMEPAD_SERVER_DIR/node-ros" || exit

    # 不删除已有 .env，动态注入/更新以下变量（缺失的 key 追加，已有的 key 覆盖）
    upsert_env .env NUC_ADDRESS "${NUC_IP}"
    upsert_env .env BODY_ADDRESS "${BODY_IP}"
    upsert_env .env HEAD_ADDRESS "${HEAD_IP}"
    upsert_env .env PORT "${PORT}"
    upsert_env .env VIDEO_PORT "${VIDEO_PORT}"
    upsert_env .env NUC_HOMEDIR "${NUC_HOMEDIR}"
    upsert_env .env HEAD_HOMEDIR "${HEAD_HOMEDIR}"
    upsert_env .env BODY_HOMEDIR "${BODY_HOMEDIR}"
    # 部署环境必须切到 production，避免打包时带入的 development 覆盖
    upsert_env .env NODE_ENV "production"

    echo "node-ros .env (updated):"
    cat .env
    cd - > /dev/null  # 切回原目录
fi

# 生成 node-video .env (已修正顶格)
if [ -d "$GAMEPAD_SERVER_DIR/node-video" ]; then
    log_info "Generating .env for node-video..."
    cd "$GAMEPAD_SERVER_DIR/node-video" || exit
    rm -f .env
cat > .env << ENVEOF
NUC_ADDRESS=${NUC_IP}
BODY_ADDRESS=${BODY_IP}
HEAD_ADDRESS=${HEAD_IP}
PORT=${PORT}
VIDEO_PORT=${VIDEO_PORT}
NUC_HOMEDIR=${NUC_HOMEDIR}
HEAD_HOMEDIR=${HEAD_HOMEDIR}
BODY_HOMEDIR=${BODY_HOMEDIR}
ENVEOF
    echo "Generated node-video .env:"
    cat .env
    cd - > /dev/null  # 切回原目录
fi


log_info "Restarting UI"
UI_EXE="$HOME_DIR/THEMIS/THEMIS/Startup/run_ui"

if [ ! -x "$UI_EXE" ]; then
	log_warn "Cannot find UI file: $UI_EXE, skipping UI restart."
elif ! screen -S themis -p ui -X stuff $'\003' 2>/dev/null; then
	log_warn "UI screen not found, skipping UI restart."
else
	sleep 1s
	if screen -S themis -p ui -X stuff "$UI_EXE --port=5000^M"; then
		log_info "UI restarted."
	else
		log_warn "Failed to restart UI in screen window."
	fi
fi
echo ''

log_info "Restarting Systemd"

sudo systemctl daemon-reload

log_info "Restarting Service"

sudo systemctl enable aggregator_api.service
sudo systemctl enable node_video.service
sudo systemctl disable log-cleaner.timer 2>/dev/null || true
sudo systemctl stop log-cleaner.timer 2>/dev/null || true
sudo systemctl restart aggregator_api.service
sudo systemctl restart node_video.service

echo "=================Server update complete====================="
