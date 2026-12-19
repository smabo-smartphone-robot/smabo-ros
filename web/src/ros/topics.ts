// The topics this page publishes on smabo-ros's rosbridge, with their types.
// They are names inside smabo-ros (robot_manager, nav_manager, servo_trajectory_bridge),
// not part of smabo-protocol.
export const ROS_PUBLISH: Record<string, string> = {
  '/initialpose':   'geometry_msgs/msg/PoseWithCovarianceStamped',
  '/nav/command':   'std_msgs/msg/String',
  '/robot/command': 'std_msgs/msg/String',
  '/servo/command': 'trajectory_msgs/msg/JointTrajectory',
  '/trajectory_execution_event': 'std_msgs/msg/String',   // "stop": MoveIt stops the trajectory it runs
};
