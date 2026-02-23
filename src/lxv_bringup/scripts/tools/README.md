# Diagnostic and Development Tools (scripts/tools/)

This directory contains utility scripts and tools for system diagnosis, debugging, and development workflows.

## Files

### `quick_diagnosis.sh`
**Purpose:** Quick health check and diagnosis of the ROS 2 MoveIt system

**Features:**
- Check if ROS 2 is properly sourced
- Verify MoveIt installation
- Test node connectivity
- Check controller status
- Validate URDF/SRDF files
- Network diagnostics
- Gripper status check

**Usage:**
```bash
# Run full diagnostic
bash quick_diagnosis.sh

# Run specific checks only
bash quick_diagnosis.sh --controllers-only
bash quick_diagnosis.sh --network-only
```

**Output:**
- ✓ Green checkmarks for passing tests
- ✗ Red crosses for failing tests
- Detailed error messages and suggestions for fixes

**Example Output:**
```
=== ROS 2 Quick Diagnosis ===
[✓] ROS 2 environment sourced
[✓] MoveIt packages found
[✓] move_group node running
[✓] Controllers active
[✗] Gripper not responding
    → Try: ros2 control load_controller gripper_controller
[✓] Planning scene loaded
[✓] Robot description available
```

---

## Common Diagnostic Scenarios

### 1. System Won't Start
```bash
bash quick_diagnosis.sh
# Check output for missing dependencies or configuration issues
```

### 2. Planning Failures
```bash
# Check MoveIt configuration
bash quick_diagnosis.sh --moveit-config

# Verify collision objects
ros2 topic echo /planning_scene
```

### 3. Gripper Issues
```bash
# Full gripper diagnostics
bash quick_diagnosis.sh --gripper-check

# Manual gripper test
ros2 action send_goal /fr3_gripper/gripper_action \
  control_msgs/action/GripperCommand "{command: {position: 0.02, max_effort: 20.0}}"
```

### 4. Controller Problems
```bash
# Check controller status
ros2 control list_controllers

# Reload controllers
ros2 control load_controller joint_trajectory_controller
ros2 control switch_controllers --activate joint_trajectory_controller
```

---

## Diagnostic Checklist

When troubleshooting, run through this checklist:

- [ ] ROS 2 environment sourced correctly
- [ ] MoveIt packages installed
- [ ] Robot description loaded (`robot_description` parameter)
- [ ] Controllers running and active
- [ ] Planning scene initialized
- [ ] Gripper responding (if applicable)
- [ ] Network connectivity (for hardware)
- [ ] TF tree complete
- [ ] Joint states publishing

The `quick_diagnosis.sh` script automates most of these checks.

---

## Adding New Tools

When adding new diagnostic/tool scripts:

1. **Place in `scripts/tools/`**
2. **Make executable:** `chmod +x my_tool.sh`
3. **Add shebang:** `#!/bin/bash` or `#!/usr/bin/env python3`
4. **Document here** with:
   - Purpose
   - Usage examples
   - Expected output
5. **Follow naming convention:**
   - Diagnostic scripts: `*_diagnosis.sh` or `check_*.sh`
   - Development tools: `dev_*.sh` or `*_helper.sh`
   - Utilities: `util_*.sh`

---

## Development Helper Scripts

Additional useful scripts to consider adding:

### `reset_simulation.sh`
```bash
#!/bin/bash
# Reset Gazebo simulation and respawn robot
ros2 service call /reset_simulation std_srvs/srv/Empty
ros2 launch lxv_bringup demo.launch.py
```

### `monitor_performance.sh`
```bash
#!/bin/bash
# Monitor system performance metrics
watch -n 1 'ros2 topic hz /joint_states & ros2 topic bw /robot_description'
```

### `backup_config.sh`
```bash
#!/bin/bash
# Backup current configuration
tar -czf config_backup_$(date +%Y%m%d_%H%M%S).tar.gz config/ srdf/ launch/
```

---

## Integration with Development Workflow

```bash
# 1. Before starting work
bash quick_diagnosis.sh  # Ensure system is healthy

# 2. During development
# Make changes to code...
colcon build --packages-select lxv_bringup
bash quick_diagnosis.sh  # Verify changes didn't break anything

# 3. After testing
# If issues found, use diagnostic output to debug
```

## Exit Codes

Diagnostic scripts should use standard exit codes:
- `0` - All checks passed
- `1` - Minor issues detected (warnings)
- `2` - Critical issues detected (errors)
- `3` - Script execution failed

Use in scripts:
```bash
bash quick_diagnosis.sh
if [ $? -ne 0 ]; then
    echo "System not ready, please fix issues above"
    exit 1
fi
```
