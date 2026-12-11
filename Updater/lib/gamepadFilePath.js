const path = require("path");

const isPackaged =
  process.pkg ||
  typeof process.pkg !== "undefined" ||
  process.execPath.includes("snapshot");
const rootDir = isPackaged
  ? path.dirname(process.execPath)
  : path.join(__dirname, "..");
const gamepadDir = path.join(rootDir, "..", "Gamepad");
const bashDir = path.join(gamepadDir, "cmd/server_bash");
const serviceDir = path.join(gamepadDir, "cmd/service");

const BASH_PATHS = {
  aggregator_start: {
    local: path.join(bashDir, "aggregator_start.sh"),
    remote: "THEMIS/THEMIS/Beta/bash/aggregator_start.sh",
    target: "NUC",
  },
  node_video: {
    local: path.join(bashDir, "node_video.sh"),
    remote: "THEMIS/THEMIS/Beta/bash/node_video.sh",
    target: "NUC",
  },
  setup_server: {
    local: path.join(bashDir, "setup_server.sh"),
    remote: "THEMIS/THEMIS/Beta/server/setup_server.sh",
    target: "NUC",
  },
  doctor: {
    local: path.join(bashDir, "doctor.sh"),
    remote: "THEMIS/THEMIS/Beta/scripts/doctor.sh",
    target: "NUC",
  },
  restart_fts: {
    local: path.join(bashDir, "restart_fts.sh"),
    remote: "THEMIS/THEMIS/Beta/scripts/restart_fts.sh",
    target: "NUC",
  },
  restart_ui: {
    local: path.join(bashDir, "restart_ui.sh"),
    remote: "THEMIS/THEMIS/Beta/scripts/restart_ui.sh",
    target: "NUC",
  },
  mapping: {
    local: path.join(bashDir, "mapping.sh"),
    remote: "map/mapping.sh",
    target: "BODY",
  },
  settingsConf: {
    local: path.join(rootDir, "settings.conf"),
    remote: "THEMIS/THEMIS/Beta/settings.conf",
    target: "NUC",
  },
};

const BETA_PATHS = {
  local: path.join(gamepadDir, "release/"),
  remote: "/home/themis/THEMIS/THEMIS/Beta/server/",
  target: "NUC",
};

const SERVICE_PATHS = {
  aggregator_api: {
    local: path.join(serviceDir, "aggregator_api.service"),
    tmp: "/tmp/aggregator_api.service",
    name: "aggregator_api.service",
  },
  log_cleaner_service: {
    local: path.join(serviceDir, "log-cleaner.service"),
    tmp: "/tmp/log-cleaner.service",
    name: "log-cleaner.service",
  },
  log_cleaner_timer: {
    local: path.join(serviceDir, "log-cleaner.timer"),
    tmp: "/tmp/log-cleaner.timer",
    name: "log-cleaner.timer",
  },
  node_video: {
    local: path.join(serviceDir, "node_video.service"),
    tmp: "/tmp/node_video.service",
    name: "node_video.service",
  },
};

module.exports = { BASH_PATHS, BETA_PATHS, SERVICE_PATHS, rootDir, gamepadDir };
