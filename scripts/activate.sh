# Sourced by Pixi on activation (pixi run / pixi shell).
# Overlay this workspace's colcon install space on top of ROS Jazzy, if built.
# Skipped silently before the first `pixi run build`.
if [ -f "$PIXI_PROJECT_ROOT/install/local_setup.bash" ]; then
  # shellcheck disable=SC1091
  . "$PIXI_PROJECT_ROOT/install/local_setup.bash"
fi
