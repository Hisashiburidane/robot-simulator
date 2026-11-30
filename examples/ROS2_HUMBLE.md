# ROS 2 reference environment

The adapter targets ROS 2 Humble. Load `/opt/ros/humble/setup.bash` before launching it. Use the inventory collector and offline comparison to review discovered names and types before choosing a remap. Verify message semantics and device behavior against the firmware in use. [Inventory workflow](../README.md#真机与模拟器接口核对)

Start a namespaced bridge with:

```sh
ros2 launch examples/puppypi_sim.launch.py namespace:=puppypi url:=ws://127.0.0.1:9090
```

Regular robot topics and TF frames receive the selected namespace. `/clock` stays global so ROS nodes can use `use_sim_time:=true`. The simulator protocol remains un-namespaced at its WebSocket boundary.

Set `PUPPYPI_LEARNING_REMAPS` in learning mode to change the adapter and browser command names together. A standalone adapter can accept the same JSON mapping with `--remaps`. [Learning remap examples](../docs/learning-workbench.md#重映射原生-ros-2-接口)

For a robot-free native ROS 2 check, run the Compose profile documented in the repository README. It starts the adapter, a real SLAM Toolbox node and the smoke test inside one ROS container, while the Python simulator remains a separate service.
