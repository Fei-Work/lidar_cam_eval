SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

cmake -S "$SCRIPT_DIR" -B "$SCRIPT_DIR/build" && cmake --build "$SCRIPT_DIR/build" -j8


"$SCRIPT_DIR/lib/lidar_cam_calib_cpp" --config "$SCRIPT_DIR/config/camera.yaml"