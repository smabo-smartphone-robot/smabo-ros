# /nav/state (nav_manager; latched, on change and every second)

string mode                         # off | mapping (SLAM) | navigation (AMCL on a saved map)
string map                          # the map in use or just saved
smabo_interfaces/SavedMap[] maps    # the saved maps, newest first
string maps_dir
bool busy                           # a command is being done
string message
