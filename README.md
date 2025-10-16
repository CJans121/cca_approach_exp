Notes on MoveIt planning
Expectation is that we have the Move Group server up and running somewhere, along with robot state publisher and joint state publisher. Here is one way to do that altogether.
```bash
ros2 launch spot_moveit_config fake_controller.launch.py
```

Then, in another shell launch the move_group_interface that does the sampled task planning
```bash
ros2 launch cca_approach_exp cca_approach_exp.launch.py
```

Other notes
IK solver info is gotten from kinematics.yaml
