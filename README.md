# Usage

This setup assumes that the **Move Group server**, **robot state publisher**, **joint state publisher**, and **RViz** (with the *MoveIt Motion Planning Plugin*) are all running.  
Together, these provide visualization of the robot’s current state and any trajectories planned through the Move Group interface.

---

## 🦿 1. Launch the Offline State Publisher

```bash
ros2 launch spot_description offline_state_publisher.launch.py configuration:='unstowed' has_arm:=True
```

This launches:
- The `robot_state_publisher` for TF broadcasting  
- The `joint_state_publisher` to publish current joint states  
- A Spot model in the **unstowed** configuration, with the arm enabled

---

## ⚙️ 2. Set the Accessory Configuration

In all of the following shells, export the `SPOT_ACCESSORIES` environment variable.  
The `xacro` arguments for the robot description are derived from this variable.

```bash
export SPOT_ACCESSORIES="ARM"
```

---

## 🧠 3. Launch the Move Group Server

Start the Move Group server, which provides the planning and execution interface:

```bash
ros2 launch spot_moveit_config move_group.launch.py
```

---

## 👁️ 4. Launch Visualization (RViz + MoveIt Plugin)

To visualize the robot and planned trajectories in RViz:

```bash
ros2 launch cca_approach_exp cca_approach_exp_viz.launch.py
```

This should automatically open RViz with the MoveIt Motion Planning Plugin configured to interact with the running Move Group server.

---

## 🧩 5. Launch the Move Group Interface (Custom Planner)

Finally, launch the node that performs sampled task planning through the Move Group interface, enabling direct comparison with the Closed-Chain Affordance (CCA) planner.

```bash
ros2 launch cca_approach_exp cca_approach_exp.launch.py
```

---

## 🧮 Other Notes

- **IK Solver Configuration:**  
  The inverse kinematics solver settings (solver type, tolerances, etc.) are specified in the `kinematics.yaml` file within the MoveIt config package.
