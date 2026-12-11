#!/usr/bin/env bash

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

chmod +x \
	"$SCRIPT_DIR/update_beta.sh" \
	"$SCRIPT_DIR/update_bash.sh" \
	"$SCRIPT_DIR/update_system_service.sh" \
	"$SCRIPT_DIR/update_run_server.sh"

run_step() {
	echo ""
	echo "======== $1 ========"
	"$SCRIPT_DIR/$2"
}

run_step "update_beta" "update_beta.sh"
run_step "update_bash" "update_bash.sh"
run_step "update_system_service" "update_system_service.sh"
run_step "update_run_server" "update_run_server.sh"

echo ""
echo "====================== All updates completed ======================"
