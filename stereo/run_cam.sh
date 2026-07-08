#!/bin/bash
source /opt/tros/humble/setup.bash

image_width=640
image_height=352
sub_image_width=1920
sub_image_height=1080
framerate=30.0
rotation=0.0
gdc_enable=True
cal_rotation=0.0
lpwm_enable=True
frame_ts_type=realtime
out_format=nv12
io_method=ros
device_mode=dual
dual_combine=1
stream_mode=0
sub_stream_enable=False
channel=2
channel2=0
camera_calibration_file_path=default
gdc_bin_file=
log_level=ERROR

while [[ $# -gt 0 ]]; do
  case $1 in
    --image_width) image_width=$2; shift 2 ;;
    --image_height) image_height=$2; shift 2 ;;
    --framerate) framerate=$2; shift 2 ;;
    --sub_image_width) sub_image_width=$2; shift 2 ;;
    --sub_image_height) sub_image_height=$2; shift 2 ;;
    --rotation) rotation=$2; shift 2 ;;
    --gdc_enable) gdc_enable=$2; shift 2 ;;
    --cal_rotation) cal_rotation=$2; shift 2 ;;
    --lpwm_enable) lpwm_enable=$2; shift 2 ;;
    --frame_ts_type) frame_ts_type=$2; shift 2 ;;
    --out_format) out_format=$2; shift 2 ;;
    --io_method) io_method=$2; shift 2 ;;
    --device_mode) device_mode=$2; shift 2 ;;
    --dual_combine) dual_combine=$2; shift 2 ;;
    --stream_mode) stream_mode=$2; shift 2 ;;
    --sub_stream_enable) sub_stream_enable=$2; shift 2 ;;
    --channel) channel=$2; shift 2 ;;
    --channel2) channel2=$2; shift 2 ;;
    --camera_calibration_file_path) camera_calibration_file_path=$2; shift 2 ;;
    --gdc_bin_file) gdc_bin_file=$2; shift 2 ;;
    --log_level) log_level=$2; shift 2 ;;
    *) echo "unknown param: $1"; exit 1 ;;
  esac
done

launch_args=(
  "mipi_out_format:=$out_format"
  "mipi_image_width:=$image_width"
  "mipi_image_height:=$image_height"
  "mipi_sub_image_width:=$sub_image_width"
  "mipi_sub_image_height:=$sub_image_height"
  "mipi_image_framerate:=$framerate"
  "mipi_io_method:=$io_method"
  "device_mode:=$device_mode"
  "dual_combine:=$dual_combine"
  "mipi_channel:=$channel"
  "mipi_channel2:=$channel2"
  "mipi_frame_ts_type:=$frame_ts_type"
  "mipi_rotation:=$rotation"
  "mipi_cal_rotation:=$cal_rotation"
  "mipi_gdc_enable:=$gdc_enable"
  "mipi_camera_calibration_file_path:=$camera_calibration_file_path"
  "mipi_lpwm_enable:=$lpwm_enable"
  "mipi_stream_mode:=$stream_mode"
  "mipi_sub_stream_enable:=$sub_stream_enable"
  "log_level:=$log_level"
)

if [[ -n "$gdc_bin_file" ]]; then
  launch_args+=("mipi_gdc_bin_file:=$gdc_bin_file")
fi

ros2 launch mipi_cam mipi_cam_dual_channel.launch.py "${launch_args[@]}"
