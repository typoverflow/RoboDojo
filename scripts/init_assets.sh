#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CURRENT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

# Helpers
info()  { echo -e "\e[1;32m>>> $*\e[0m"; }
warn()  { echo -e "\e[1;33m>>> $*\e[0m"; }
error() { echo -e "\e[1;31m[ERROR] $*\e[0m"; exit 1; }

# Hugging Face dataset repo. The remote Assets folder is stored at repo root:
#   hf://datasets/RoboDojo-Benchmark/RoboDojo/Assets/
HF_REPO_ID="${HF_REPO_ID:-RoboDojo-Benchmark/RoboDojo}"
HF_REVISION="${HF_REVISION:-main}"
HF_REPO_URL="${HF_REPO_URL:-https://huggingface.co/datasets/${HF_REPO_ID}}"

TARGET_DIR="${CURRENT_DIR}/Assets"
ASSET_CACHE_DIR="${CURRENT_DIR}/.cache/robodojo_assets_repo"
# Hand-authored assets (e.g. a robot you added yourself) live here and are never
# touched by the download. Mirror the Assets layout, e.g. Assets.local/Robots/yam/.
# They are linked into Assets/ on top of the downloaded set, and win on name clashes.
LOCAL_ASSETS_DIR="${LOCAL_ASSETS_DIR:-${CURRENT_DIR}/Assets.local}"
REQUIRED_ASSET_SUBDIRS=(Robots Object Material Eval_Layout)

cache_ready() {
  if [[ ! -d "${ASSET_CACHE_DIR}/Assets" ]]; then
    return 1
  fi

  local subdir
  for subdir in "${REQUIRED_ASSET_SUBDIRS[@]}"; do
    if [[ ! -d "${ASSET_CACHE_DIR}/Assets/${subdir}" ]]; then
      return 1
    fi
  done
}

# Move anything real (not a symlink) out of Assets/ into Assets.local/ so that
# rebuilding the overlay can never destroy hand-authored content. Categories are
# Assets/<category>/<item>, so <item> is the unit that gets preserved.
rescue_local_assets() {
  [[ -e "${TARGET_DIR}" && ! -L "${TARGET_DIR}" ]] || return 0

  local path rel dest
  while IFS= read -r -d '' path; do
    rel="${path#"${TARGET_DIR}"/}"
    dest="${LOCAL_ASSETS_DIR}/${rel}"
    if [[ -e "${dest}" ]]; then
      warn "  Assets.local/${rel} already exists, leaving Assets/${rel} in place."
      continue
    fi
    mkdir -p "$(dirname "${dest}")"
    mv "${path}" "${dest}"
    info "  preserved locally-authored Assets/${rel} -> Assets.local/${rel}"
  done < <(find "${TARGET_DIR}" -mindepth 2 -maxdepth 2 ! -type l -print0 2>/dev/null)
}

# Refuse to rebuild if any real content still sits under Assets/, so a bug here can
# never delete user data.
assert_target_is_disposable() {
  [[ -e "${TARGET_DIR}" && ! -L "${TARGET_DIR}" ]] || return 0
  local leftover
  leftover="$(find "${TARGET_DIR}" -mindepth 2 ! -type l -not -path '*/.*' -print -quit 2>/dev/null || true)"
  if [[ -n "${leftover}" ]]; then
    error "Refusing to rebuild '${TARGET_DIR}': real (non-symlink) content at '${leftover}'. Move it to '${LOCAL_ASSETS_DIR}' first."
  fi
}

# Assets/ is a tree of symlinks: whole categories point at the cache, unless that
# category also exists in Assets.local, in which case it is expanded per item.
build_overlay() {
  assert_target_is_disposable
  rm -rf "${TARGET_DIR}"
  mkdir -p "${TARGET_DIR}"

  local catpath cat sub
  if [[ -d "${ASSET_CACHE_DIR}/Assets" ]]; then
    for catpath in "${ASSET_CACHE_DIR}/Assets"/*; do
      [[ -e "${catpath}" ]] || continue
      cat="$(basename "${catpath}")"
      if [[ -d "${LOCAL_ASSETS_DIR}/${cat}" && -d "${catpath}" ]]; then
        mkdir -p "${TARGET_DIR}/${cat}"
        for sub in "${catpath}"/*; do
          [[ -e "${sub}" ]] || continue
          ln -sfn "${sub}" "${TARGET_DIR}/${cat}/$(basename "${sub}")"
        done
      else
        ln -sfn "${catpath}" "${TARGET_DIR}/${cat}"
      fi
    done
  fi

  if [[ -d "${LOCAL_ASSETS_DIR}" ]]; then
    for catpath in "${LOCAL_ASSETS_DIR}"/*; do
      [[ -d "${catpath}" ]] || continue
      cat="$(basename "${catpath}")"
      mkdir -p "${TARGET_DIR}/${cat}"
      for sub in "${catpath}"/*; do
        [[ -e "${sub}" ]] || continue
        ln -sfn "${sub}" "${TARGET_DIR}/${cat}/$(basename "${sub}")"
        info "  overlay: Assets/${cat}/$(basename "${sub}") -> Assets.local/${cat}/$(basename "${sub}")"
      done
    done
  fi
}

check_download_tools() {
  local venv_dir="${ROBODOJO_VENV:-${CURRENT_DIR}/.venv}"
  if [[ -f "${venv_dir}/bin/activate" ]]; then
    info "Activating virtualenv '${venv_dir}'..."
    # shellcheck disable=SC1091
    source "${venv_dir}/bin/activate"
  elif command -v conda >/dev/null 2>&1; then
    eval "$(conda shell.bash hook)" 2>/dev/null || true
    if conda env list | grep -q "^RoboDojo "; then
      info "Activating conda environment 'RoboDojo'..."
      source "$HOME/miniconda3/bin/activate" RoboDojo 2>/dev/null || conda activate RoboDojo
    fi
  fi

  if ! command -v git >/dev/null 2>&1; then
    error "git not found. Please install git first."
  fi

  if ! git lfs version >/dev/null 2>&1; then
    error "git-lfs not found. Please install git-lfs first."
  fi
}

clone_asset_repo() {
  info "Cloning sparse asset repo into '${ASSET_CACHE_DIR}'..."
  GIT_LFS_SKIP_SMUDGE=1 git clone --depth 1 --sparse "${HF_REPO_URL}" "${ASSET_CACHE_DIR}"
}

archive_asset_cache() {
  local cache_dir="$1"
  local partial_dir="${cache_dir}.partial.$(date +%Y%m%d_%H%M%S)"
  warn "Moving existing asset cache to '${partial_dir}'."
  mv "${cache_dir}" "${partial_dir}"
}

download_assets() {
  info "Repo root: ${CURRENT_DIR}"
  info "Assets target: ${TARGET_DIR}"
  info "Local overlay: ${LOCAL_ASSETS_DIR}"
  info "HF repo: ${HF_REPO_ID} (revision=${HF_REVISION})"

  # Always run first: never let a download decision put hand-authored assets at risk.
  rescue_local_assets

  if cache_ready; then
    warn "Asset cache already complete, skipping download."
    return 0
  fi

  mkdir -p "$(dirname "${ASSET_CACHE_DIR}")"

  if [[ ! -d "${ASSET_CACHE_DIR}/.git" ]]; then
    clone_asset_repo
  else
    if [[ -n "$(git -C "${ASSET_CACHE_DIR}" config --get remote.origin.promisor || true)" ]]; then
      warn "Existing cache was created as a partial clone and may hit Hugging Face promisor fetch errors."
      archive_asset_cache "${ASSET_CACHE_DIR}"
      clone_asset_repo
    else
      info "Updating sparse asset repo cache..."
      if ! git -C "${ASSET_CACHE_DIR}" fetch --depth 1 origin "${HF_REVISION}"; then
        warn "Failed to update existing asset cache."
        archive_asset_cache "${ASSET_CACHE_DIR}"
        clone_asset_repo
      fi
    fi
  fi

  git -C "${ASSET_CACHE_DIR}" sparse-checkout set Assets
  git -C "${ASSET_CACHE_DIR}" checkout "${HF_REVISION}"

  info "Pulling only Assets/** LFS objects..."
  git -C "${ASSET_CACHE_DIR}" lfs install --local >/dev/null
  git -C "${ASSET_CACHE_DIR}" lfs pull --include="Assets/**" --exclude=""
}

verify_assets() {
  if [[ ! -d "${TARGET_DIR}" ]]; then
    error "Expected '${TARGET_DIR}' after download, but it was not created."
  fi

  local subdir
  for subdir in "${REQUIRED_ASSET_SUBDIRS[@]}"; do
    if [[ ! -d "${TARGET_DIR}/${subdir}" ]]; then
      error "Asset subdir '${subdir}' missing under ${TARGET_DIR}; download incomplete."
    fi
  done
}

check_download_tools
download_assets
build_overlay
verify_assets

info "Assets directory is ready: ${TARGET_DIR}"
if [[ -d "${LOCAL_ASSETS_DIR}" ]]; then
  info "Local assets preserved in: ${LOCAL_ASSETS_DIR}"
fi
