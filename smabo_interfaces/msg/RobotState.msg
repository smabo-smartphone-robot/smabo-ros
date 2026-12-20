# /robot/state (robot_manager; latched, on change and every second)

string robot                            # the URDF's model: the running stacks' models merged (empty: unreadable)
string package                          # the uploaded package the URDF is from (empty: smabo's own model)
string mount                            # how the URDF's mobile robot holds its motors (none: it has no wheels)
smabo_interfaces/RobotModel[] robots    # the models to choose from
smabo_interfaces/StackState nav
smabo_interfaces/StackState plan
smabo_interfaces/RobotLimits limits     # what the connected robot can do
bool busy                               # changing the URDF
string message
string error                            # the last command failed, or the model could not be read
