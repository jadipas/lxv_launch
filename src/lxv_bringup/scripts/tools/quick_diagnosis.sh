#!/bin/bash
# Quick Trajectory Diagnosis Script
# Run this to get a complete analysis of your trajectory execution

echo "================================="
echo "TRAJECTORY EXECUTION DIAGNOSIS"
echo "================================="
echo ""

VENV_PYTHON="/home/jordan/my_ros2_ws/.venv/bin/python"
CSV_FILE="/home/jordan/my_ros2_ws/outputs/se3_promp_twothirds.csv"
OUTPUT_DIR="/home/jordan/my_ros2_ws/outputs"

if [ ! -f "$CSV_FILE" ]; then
    echo "❌ Trajectory file not found: $CSV_FILE"
    exit 1
fi

echo "✓ Found trajectory file: $CSV_FILE"
echo ""

echo "1️⃣  Analyzing trajectory with original density (stride=1)..."
$VENV_PYTHON analyze_trajectory.py 1 2>&1 | grep -A 50 "DIAGNOSTIC SUMMARY"

echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""

echo "2️⃣  Generating visualization with stride=10 (recommended)..."
$VENV_PYTHON visualize_moveit_poses.py 10 2>&1 | tail -30

echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""

echo "📊 RESULTS:"
echo "  • Analysis plots: $OUTPUT_DIR/trajectory_analysis.png"
echo "  • Waypoint details: $OUTPUT_DIR/trajectory_waypoints_detail.png"
echo "  • MoveIt waypoints: $OUTPUT_DIR/moveit_waypoints_stride10.png"
echo ""

echo "🚀 NEXT STEP:"
echo ""
echo "  Use the generated plots to tune your active trajectory consumer node."
echo ""

echo "📖 For more details, see:"
echo "  • EXECUTION_SUMMARY.md - Quick reference"
echo "  • TRAJECTORY_DIAGNOSIS.md - Detailed analysis"
echo "  • TEST_CONFIGURATIONS.md - Testing guide"
echo ""

echo "✅ Diagnosis complete!"
