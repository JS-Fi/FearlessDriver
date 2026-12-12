# Sourced by the other scripts: resolves REPO_ROOT and loads tools/local.env.
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ENV_FILE="$REPO_ROOT/tools/local.env"
if [[ -n "${FD_FAKE_PC_DIR:-}" ]]; then
  # Tests: the "PC" is a local folder (see tools/_pc.sh); no local.env and no network.
  PC_HOST=fake-pc
  PC_USER=fake
  BEAMNG_USER_DIR="$FD_FAKE_PC_DIR"
elif [[ ! -f "$ENV_FILE" ]]; then
  echo "error: $ENV_FILE not found - copy tools/local.env.example to tools/local.env and edit" >&2
  exit 1
else
  # shellcheck disable=SC1090
  source "$ENV_FILE"
fi

# IPv4 only: on the home LAN `gaming-pc.local` also resolves to IPv6 ULA
# addresses that are not reachable ("No route to host"), and ssh tries them first.
SSH_CMD=(ssh -o AddressFamily=inet)
export RSYNC_RSH="ssh -o AddressFamily=inet"
