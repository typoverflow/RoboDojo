#!/usr/bin/env bash
# Fetch the upstream I2RT YAM robot description into Assets.local/Robots/yam/.
#
# The meshes and URDFs are vendored from https://github.com/i2rt-robotics/i2rt and are
# deliberately NOT committed to this repo (see .gitignore). Run this once after cloning,
# then follow docs/yam.md.
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"

info()  { echo -e "\e[1;32m>>> $*\e[0m"; }
warn()  { echo -e "\e[1;33m>>> $*\e[0m"; }
error() { echo -e "\e[1;31m[ERROR] $*\e[0m"; exit 1; }

I2RT_REPO="${I2RT_REPO:-https://github.com/i2rt-robotics/i2rt}"
CACHE_DIR="${ROOT_DIR}/.cache/i2rt"
SRC_REL="i2rt/robot_models/arm/yam/v1"
DEST="${ROOT_DIR}/Assets.local/Robots/yam"

command -v git >/dev/null 2>&1 || error "git not found."

if [[ -d "${CACHE_DIR}/.git" ]]; then
  info "Updating i2rt cache at ${CACHE_DIR}..."
  git -C "${CACHE_DIR}" fetch --depth 1 origin HEAD && git -C "${CACHE_DIR}" checkout -q FETCH_HEAD
else
  info "Cloning ${I2RT_REPO} (shallow) into ${CACHE_DIR}..."
  mkdir -p "$(dirname "${CACHE_DIR}")"
  git clone --depth 1 -q "${I2RT_REPO}" "${CACHE_DIR}"
fi

SRC="${CACHE_DIR}/${SRC_REL}"
[[ -d "${SRC}" ]] || error "Expected ${SRC_REL} in the i2rt checkout; upstream layout may have changed."

info "Installing YAM description into ${DEST}..."
mkdir -p "${DEST}/assets"
cp "${SRC}/yam.urdf" "${SRC}/yam_linear_4310_d405.urdf" "${DEST}/"
cp "${SRC}"/assets/*.stl "${DEST}/assets/"
[[ -d "${SRC}/assets/d405" ]] && cp -r "${SRC}/assets/d405" "${DEST}/assets/"
[[ -f "${CACHE_DIR}/LICENSE" ]] && cp "${CACHE_DIR}/LICENSE" "${DEST}/LICENSE"

info "Deriving the collision-annotated URDF..."
python3 "${SCRIPT_DIR}/prepare_yam_urdf.py"

info "YAM assets ready in ${DEST}"

# update_embodiment_config_path.py only scans Assets/Robots/**, which init_assets.sh
# assembles as a symlink overlay over Assets.local. Without it the next step finds nothing.
if [[ ! -d "${ROOT_DIR}/Assets/Robots/yam" ]]; then
  warn "Assets/Robots/yam is not assembled yet - run 'bash scripts/init_assets.sh' first,"
  warn "otherwise update_embodiment_config_path.py will report 0 template files."
fi

warn "Next: python utils/update_embodiment_config_path.py   (generates curobo.yml)"
warn "Then: .venv/bin/python scripts/internal/convert_yam_usd.py   (needs a render-capable GPU)"
