A simple trajectory planner for turtlesim using LLM

```text
[ User ] -------------> ( Text prompt ) 
                            |  
                            v  /llm_cmd
           +---------------------------------------+
           |       ROS2 node (turtlesim_llm)       |
           |                                       |
           |  +---------------------------------+  |
           |  | LLM Interface (foundry-local)   |  |
           |  | w/system Prompt (Generate JSON) |  |
           |  +---------------------------------+  |
           |                |                      |
           |                v                      |
           |    +--------------------------+       |
           |    | JSON Parser / Interpreter|       |
           |    +--------------------------+       |
           |                                       |
           |                                       |
           +---------------------------------------+
                            |           
                            |   /turtlesim_waypoint_follower/follow_cmd (ROS2 Action)
                            v
           +---------------------------------------+
           |       ROS2 node (waypoint_follower)   |
           |                                       |
           |    +-------------------------------+  |
           |    |         Control Loop          |  |<--- /turtle1/pose (turtlesim)
           |    +-------------------------------+  |           
           |                                       |
           +---------------------------------------+
                           |
                           v  /turtle1/cmd_vel
                     [ turtlesim ]
```

**_Install_**

Compilation requires Rust and ros-rust to be installed. 
More at https://github.com/ros2-rust/ros2_rust


**_Simulation_**

Generally each command should be run in separate terminal tab. Please remember to run source command. 

_turtlesim_
``` bash
ros2 run turtlesim turtlesim_node
```
_turtlesim_llm_
``` bash
ros2 run MecHaRo-Lab_turtlesim_llm_rs turtlesim_llm
```
_waypoint_follower_
``` bash
ros2 run MecHaRo-Lab_turtlesim_llm_rs waypoint_follower
```
_User - example text prompt_
``` bash
ros2 topic pub --once /llm_cmd std_msgs/msg/String "data: 'draw a rectangle'"
```

If foundry_local_sdk is not downloaded correctly: 
``` bash
curl -fL "https://www.nuget.org/api/v2/package/Microsoft.ML.OnnxRuntimeGenAI.Cuda/0.20.0" -o genai.nupkg
sudo unzip -j genai.nupkg "runtimes/linux-x64/native/*.so*" -d /usr/local/lib/
curl -fL "https://www.nuget.org/api/v2/package/Microsoft.AI.Foundry.Local.Runtime/2.5.0" -o foundry.nupkg
sudo unzip -j foundry.nupkg "runtimes/linux-x64/native/*" -d /usr/local/lib/
curl -fL "https://www.nuget.org/api/v2/package/Microsoft.ML.OnnxRuntime.Gpu.Linux/1.32.0" -o ort.nupkg
sudo unzip -j ort.nupkg "runtimes/linux-x64/native/*.so*" -d /usr/local/lib/
rm -f ort.nupkg genai.nupkg foundry.nupkg
sudo chmod 0644 /usr/local/lib/libfoundry_local.so
sudo ldconfig
```

```

