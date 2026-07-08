# amcl_global_localizer

Command-driven pure AMCL global localization helper for `/root/robot_ws`.

## What it does

- exposes `std_srvs/Trigger` service `/amcl_global_localizer/localize`
- calls AMCL global localization via `/reinitialize_global_localization`
- can optionally rotate the robot in place on `/cmd_vel` to help scan-to-map convergence (disabled by default in this workspace)
- watches `/amcl_pose`
- publishes convergence status on `/amcl_global_localizer/status`
- publishes the converged pose on `/amcl_global_localizer/result_pose`

## Run

```bash
cd /root/robot_ws
source envs.sh
ros2 launch amcl_global_localizer amcl_global_localizer.launch.py
```

Trigger one localization run:

```bash
cd /root/robot_ws
source envs.sh
ros2 service call /amcl_global_localizer/localize std_srvs/srv/Trigger
```

Check state:

```bash
cd /root/robot_ws
source envs.sh
ros2 service call /amcl_global_localizer/state std_srvs/srv/Trigger
```

Watch result pose:

```bash
cd /root/robot_ws
source envs.sh
ros2 topic echo /amcl_global_localizer/result_pose
```

## Notes

- This package does **not** replace Nav2 or AMCL. It orchestrates the existing AMCL stack.
- Do **not** trigger localization while Nav2 is actively driving a goal. If `spin_in_place:=true` is enabled, this helper can publish a short in-place spin on `/cmd_vel` and may conflict with an active controller.
- Pure AMCL global localization still depends on map quality and environment uniqueness.
- In symmetric museum geometry, AMCL can converge to the wrong pose with low covariance. Treat this as a debug helper first, not an infallible production localization oracle.
