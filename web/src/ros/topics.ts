// The topics this page publishes on smabo-ros's rosbridge, with their types.
// They are names inside smabo-ros (AMCL, servo_trajectory_bridge, MoveIt),
// not part of smabo-protocol.
export const ROS_PUBLISH: Record<string, string> = {
  '/initialpose':   'geometry_msgs/msg/PoseWithCovarianceStamped',
  '/joint_trajectory': 'trajectory_msgs/msg/JointTrajectory',
  '/trajectory_execution_event': 'std_msgs/msg/String',   // "stop": MoveIt stops the trajectory it runs
};
