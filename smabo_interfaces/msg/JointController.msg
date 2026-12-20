# An action of an arm's own ROS 2 driver that moves some of its joints.

string action    # e.g. arm_controller/follow_joint_trajectory
string type      # FollowJointTrajectory | GripperCommand
string[] joints
