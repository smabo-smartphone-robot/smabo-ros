# What the connected robot can do (0 or empty: not known). In RobotState: what it tells now;
# on /robot/<stack>/limits: what that stack was started with.

float64 max_linear                      # m/s
float64 max_angular                     # rad/s
float64 radius                          # m, from base_link to the farthest corner
smabo_interfaces/JointLimit[] joints
