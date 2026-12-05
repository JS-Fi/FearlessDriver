# Sourced by the other scripts: resolves REPO_ROOT and loads tools/local.env.
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ENV_FILE="$REPO_ROOT/tools/local.env"
if [[ ! -f "$ENV_FILE" ]]; then
  echo "error: $ENV_FILE not found - copy tools/local.env.example to tools/local.env and edit" >&2
  exit 1
fi
# shellcheck disable=SC1090
source "$ENV_FILE"

# IPv4 only: on the home LAN `gaming-pc.local` also resolves to IPv6 ULA
# addresses that are not reachable ("No route to host"), and ssh tries them first.
SSH_CMD=(ssh -o AddressFamily=inet)
export RSYNC_RSH="ssh -o AddressFamily=inet"
