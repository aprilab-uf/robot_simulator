# Robot Simulator

This package runs a simple simulator for either a TurtleBot or drone or any other robotic platform. Currently, the simulator only publishes a ground truth pose based on the motion model for the Turtlebot. 

## Running the TurtleBot Sim

To run the TurtleBot Sim, the following command can be used:

```bash
ros2 launch robot_simulator turtlebot.launch.yaml robot_namespace:="<robot_name>" start_pose:="[<x_pose,y_pose,angle>]"
```

#### Args

`robot_namespace` is the name of the robot you want to have simulated (eg. raph, leo). `start_pose` tells the simulator where the robot starts from.

## Running the Drone Sim (NOT IMPLEMENTED)


## TODO
Eventually, the sensors on the robot will be simulated as well. Also need to add Drone Simulator