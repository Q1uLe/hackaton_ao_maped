# Common helpers for onsite/scripts/*.sh. Source it:  source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"
SCRIPTS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ONSITE_DIR="$(cd "$SCRIPTS_DIR/.." && pwd)"
# shellcheck disable=SC1091
source "${ENV_FILE:-$ONSITE_DIR/config/robot.env}"

die()  { echo "ERROR: $*" >&2; exit 1; }
info() { echo "[go1] $*"; }

require_domain() {
    [ -n "${ROS_DOMAIN_ID:-}" ] || die "ROS_DOMAIN_ID is not set (assigned by the organisers): export ROS_DOMAIN_ID=<n>"
}

# `docker` or `sudo docker`, whichever works for this user
docker_cmd() {
    if docker info >/dev/null 2>&1; then echo docker
    elif sudo -n docker info >/dev/null 2>&1; then echo "sudo docker"
    else die "cannot talk to the Docker daemon (add the user to the docker group or use sudo)"; fi
}

# SSH to a body Nano through the head Jetson: ssh_body <nano-ip> [ssh args...]
# Uses HEAD_SSH as jump host unless it is empty (script runs on the head itself).
ssh_body() {
    local nano="$1"; shift
    if [ -n "${JUMP:-${HEAD_SSH:-}}" ] && [ "${NO_JUMP:-0}" != "1" ]; then
        ssh -o ConnectTimeout=10 -J "${JUMP:-$HEAD_SSH}" "$@" "$BODY_USER@$nano"
    else
        ssh -o ConnectTimeout=10 "$@" "$BODY_USER@$nano"
    fi
}
