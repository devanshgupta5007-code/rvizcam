---
name: rvizcam
description: >
  Inspect RViz2 displays, SLAM maps, Nav2 costmaps, and TF trees from the
  terminal, and audit .rviz configs statically or live against ROS 2 topics,
  QoS reliability policies, and TF frames.
license: MIT
---

# rvizcam — Visual RViz2 & ROS 2 Verification Skill

## Workflow

1. **Audit the `.rviz` file first (static or live)**:
   ```bash
   rvizcheck path/to/config.rviz
   rvizcheck path/to/config.rviz --live
   ```
   Fix any `MISSING_FIXED_FRAME`, `ROS1_PLUGIN`, `MISSING_TOPIC`, `INACTIVE_TOPIC`, `QOS_MISMATCH`, or `MISSING_TF_FRAME` issues before debugging further.

2. **Open RViz2 and capture views**:
   ```bash
   rvizcam open path/to/config.rviz
   rvizcam top 0 0 --scale 35 --out map_top.png
   rvizcam orbit --frame base_link --dist 6.0 --out orbit.png
   ```

3. **Place points, goals, poses, and visual markers**:
   ```bash
   rvizcam point 2.5 -1.0 0.0 --frame map --show --label "WP1"
   rvizcam goal 4.0 1.5 --yaw 90 --frame map
   rvizcam pose 0.0 0.0 --yaw 0 --frame map
   rvizcam marker 1.0 2.0 0.5 --color cyan --label "Target"
   ```

4. **Compare before/after tuning**:
   ```bash
   rvizcam diff before_costmap.png after_costmap.png --out diff.png
   ```

5. **Close cleanly**:
   ```bash
   rvizcam close
   ```
