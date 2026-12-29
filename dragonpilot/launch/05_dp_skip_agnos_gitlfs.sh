# dp - Skip AGNOS auto-upgrade + self-install git-lfs (c3 rescue image).
#
# Two jobs, both idempotent and safe to run every boot:
#
#   1. git-lfs: the MR-ONE / stripped AGNOS 20.6.x rescue image ships without
#      git-lfs, which breaks git clone/fetch of LFS-backed models on first boot.
#      If missing, install a static arm64 build into the writable /data prefix.
#
#   2. Skip AGNOS upgrade: set AGNOS_VERSION to the running version so
#      agnos_init's version-mismatch check is false, avoiding a slow (or
#      unreachable, e.g. commadist.azureedge.net) 2GB system flash.
#      Controlled by DP_SKIP_AGNOS (default 1). Set 0 to restore stock behaviour.
#
# Runs before agnos_init (hooks execute inside the /AGNOS block first).

DP_SKIP_AGNOS="${DP_SKIP_AGNOS:-1}"

# --- git-lfs self-install -------------------------------------------------
GITLFS_BIN="/data/openpilot/.gitlfs/git-lfs"

dp_ensure_gitlfs() {
  # already on PATH? done.
  if command -v git-lfs >/dev/null 2>&1; then
    return 0
  fi

  # already staged in /data from a previous boot? put it on PATH.
  if [ -x "$GITLFS_BIN" ]; then
    export PATH="$(dirname "$GITLFS_BIN"):$PATH"
    return 0
  fi

  echo "dp: git-lfs not found, installing to /data (one-time)"
  mkdir -p "$(dirname "$GITLFS_BIN")"

  # Prefer a copy shipped inside the repo (git-lfs-static); otherwise download.
  local local_lfs="$DIR/git-lfs-static"
  if [ -f "$local_lfs" ]; then
    cp "$local_lfs" "$GITLFS_BIN" 2>/dev/null
  else
    # GitHub release, arm64 static tarball. Fails silently if offline: the
    # LFS smudge will still be attempted later but models are already present.
    local url ver=3.5.1
    url="https://github.com/git-lfs/git-lfs/releases/download/v${ver}/git-lfs-linux-arm64-v${ver}.tar.gz"
    if command -v curl >/dev/null 2>&1; then
      curl -sL --retry 2 --connect-timeout 8 -o /tmp/gitlfs.tgz "$url" 2>/dev/null \
        && tar xzf /tmp/gitlfs.tgz -C "$(dirname "$GITLFS_BIN")" --strip-components=1 "git-lfs-${ver}/git-lfs" 2>/dev/null \
        && mv "$(dirname "$GITLFS_BIN")/git-lfs" "$GITLFS_BIN" 2>/dev/null \
        && rm -f /tmp/gitlfs.tgz
    fi
  fi

  if [ -x "$GITLFS_BIN" ]; then
    chmod +x "$GITLFS_BIN"
    export PATH="$(dirname "$GITLFS_BIN"):$PATH"
    echo "dp: git-lfs installed at $GITLFS_BIN"
  else
    echo "dp: WARNING git-lfs install failed; LFS clone may fail on first boot"
  fi
}

# --- skip AGNOS upgrade ---------------------------------------------------
dp_skip_agnos() {
  if [ "$DP_SKIP_AGNOS" = "1" ]; then
    local cur
    cur="$(cat /VERSION 2>/dev/null)"
    if [ -n "$cur" ]; then
      export AGNOS_VERSION="$cur"
      echo "dp: AGNOS upgrade skipped (running $cur, DP_SKIP_AGNOS=1)"
    fi
  fi
}

dp_ensure_gitlfs
dp_skip_agnos

DP_LAUNCH_HOOKS="$DP_LAUNCH_HOOKS dp_ensure_gitlfs dp_skip_agnos"
