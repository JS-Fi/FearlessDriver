# Sourced by the learn tools: reach the game PC through one small interface.
#   pc_dir                 the mod folder on the PC
#   pc_run CMD             run a shell command line on the PC
#   pc_get REMOTE LOCAL    copy a PC file here
#   pc_put LOCAL REMOTE    copy a local file to the PC
#   fd_lock NAME DIR       take DIR/.NAME.lock (exit 5 when another live process holds it)
# With FD_FAKE_PC_DIR set the PC is that local folder and nothing touches the network.
# shellcheck source=tools/_common.sh
source "$(dirname "${BASH_SOURCE[0]}")/_common.sh"

pc_dir() { printf '%s\n' "$BEAMNG_USER_DIR/mods/unpacked/fearless_driver"; }

pc_run() {
  if [[ -n "${FD_FAKE_PC_DIR:-}" ]]; then
    bash -c "$1"
  else
    "${SSH_CMD[@]}" "$PC_USER@$PC_HOST" "$1"
  fi
}

pc_get() {
  if [[ -n "${FD_FAKE_PC_DIR:-}" ]]; then
    cp "$1" "$2"
  else
    scp -o AddressFamily=inet -q "$PC_USER@$PC_HOST:$1" "$2"
  fi
}

pc_put() {
  if [[ -n "${FD_FAKE_PC_DIR:-}" ]]; then
    cp "$1" "$2"
  else
    scp -o AddressFamily=inet -q "$1" "$PC_USER@$PC_HOST:$2"
  fi
}

# sha256 of a local file (macOS has shasum, the PC has sha256sum).
sha_local() {
  if command -v sha256sum >/dev/null 2>&1; then sha256sum "$1" | cut -d' ' -f1; else shasum -a 256 "$1" | cut -d' ' -f1; fi
}

# sha256 of a PC file, or "none" when it does not exist.
sha_remote() {
  local q
  q="$(printf '%q' "$1")"
  pc_run "if [ -f $q ]; then if command -v sha256sum >/dev/null 2>&1; then sha256sum $q; else shasum -a 256 $q; fi | cut -d' ' -f1; else echo none; fi"
}

FD_LOCK_DIR=""
fd_unlock() { if [[ -n "$FD_LOCK_DIR" ]]; then rm -rf "$FD_LOCK_DIR"; FD_LOCK_DIR=""; fi; }

fd_lock() {
  local dir="$2/.$1.lock" pid
  mkdir -p "$2"
  if ! mkdir "$dir" 2>/dev/null; then
    pid="$(cat "$dir/pid" 2>/dev/null || true)"
    if [[ -n "$pid" ]] && ! kill -0 "$pid" 2>/dev/null; then
      echo "taking over the stale lock of dead pid $pid" >&2
      rm -rf "$dir"
      mkdir "$dir" 2>/dev/null || { echo "error: lock $dir is held" >&2; exit 5; }
    else
      echo "error: lock $dir is held by pid ${pid:-?}" >&2
      exit 5
    fi
  fi
  echo "$$" >"$dir/pid"
  FD_LOCK_DIR="$dir"
  trap fd_unlock EXIT
}
