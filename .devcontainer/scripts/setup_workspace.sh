#!/usr/bin/env bash
# Prepares the mounted workspace each time the container is created or started.
set -euo pipefail

workspace_root="${ROS_WS:-/workspaces/ros_ws}"

if [[ ! -d "${workspace_root}/src" ]]; then
  echo "[setup] error: ${workspace_root}/src does not exist" >&2
  exit 1
fi

# The home directory is a named volume. Volumes created by an older image may
# lack directories that the current image expects.
mkdir -p "${HOME}/ros/log" "${HOME}/ros/bags" "${CCACHE_DIR:-${HOME}/.cache/ccache}"

# Docker creates fresh volume mount points as root. Make them writable for the
# dev user.
for dir in build install log .colcon; do
  path="${workspace_root}/${dir}"
  sudo mkdir -p "${path}"
  if [[ ! -w "${path}" ]]; then
    sudo chown -R "$(id -u):$(id -g)" "${path}"
  fi
done

# clangd and CLion look for compile_commands.json at the workspace root. The
# link dangles until the first colcon build writes the database.
ln -sfnT build/compile_commands.json "${workspace_root}/compile_commands.json"

# Install any dependency added to a package.xml since the image was built.
# Offline starts keep working; the image already holds the dependencies it was
# built with.
# The ROS setup script reads unset variables, so relax nounset while sourcing.
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u
# The image's rosdep cache belongs to root; the dev user keeps its own cache in
# the home volume.
if ! { { [[ -d "${HOME}/.ros/rosdep/sources.cache" ]] || rosdep update -q --rosdistro "${ROS_DISTRO}"; } \
  && sudo apt-get update -qq \
  && rosdep install -y -q --rosdistro "${ROS_DISTRO}" --from-paths "${workspace_root}/src" --ignore-src; }; then
  echo "[setup] warning: could not install new package.xml dependencies; rebuild the container when online" >&2
fi

echo "[setup] workspace ready: cd ${workspace_root} && colcon build"
