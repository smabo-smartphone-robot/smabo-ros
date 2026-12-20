# Navigation (Nav2) or motion planning (MoveIt2): whether it runs and the robot model it uses.

string robot        # its robot model (a RobotModel's source)
bool enabled        # started from the screen
bool available      # its container is up
bool running        # it is ready to use
string[] warnings   # things to check that do not stop it
uint32 rev          # goes up when its model's files are read again
