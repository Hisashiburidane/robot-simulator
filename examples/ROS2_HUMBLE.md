# ROS 2 reference environment

The adapter is targeted at ROS 2 Humble (the PuppyPi vendor examples use Humble). Load `/opt/ros/humble/setup.bash` before launching it. Firmware compatibility is not inferred from the simulator: compare the device's `ros2 topic list -t`, services, and action servers before using a remapping.

Start a namespaced bridge with:

```sh
ros2 launch examples/puppypi_sim.launch.py namespace:=puppypi url:=ws://127.0.0.1:9090
```

Regular robot topics and TF frames receive the selected namespace. `/clock` stays global so ROS nodes can use `use_sim_time:=true`. The simulator protocol remains un-namespaced at its WebSocket boundary.

For a robot-free native ROS 2 check, run the Compose profile documented in the repository README. It starts the adapter, a real SLAM Toolbox node and the smoke test inside one ROS container, while the Python simulator remains a separate service.
