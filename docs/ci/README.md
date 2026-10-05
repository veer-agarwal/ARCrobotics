# octomap_test_fix.diff
Fixes the intermittent CI timeout in ultraviolet_odin1_nav's test_calibrated_octomap_server (pipeline #2911827597): destroying OctomapServer right after creating it can deadlock in tf2_ros::TransformListener's destructor (Humble loses an executor cancel issued before its thread starts spinning).
It is test-only: the patch gives each test its own ROS context and destroys the server after rclcpp::shutdown(), which always stops that spin; the node itself lives for the whole run in real use and is unchanged.
Apply from the repository root: `git apply docs/ci/octomap_test_fix.diff` (check first with `git apply --check docs/ci/octomap_test_fix.diff`).
Verified in the CI image (ros:humble-ros-base-jammy) with 1 CPU and background load: 38 hangs before, 0 in 150 runs after.
