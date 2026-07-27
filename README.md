## Differential Driver
Demonstrates the forward kinnematics of a 2-wheel differential drive robot. Add this package to an existing ROS2 workspace and build.


![RViz screenshot](images/rviz.png)

```
ros2 launch differential_driver differential_driver.launch.py 
```

Edit the parameters in [differential_driver.yaml](config/differential_driver.yaml). To change the wheel rpm during runtime:

```
ros2 param set /differential_driver rpm_left -20.0
```
```
ros2 param set /differential_driver rpm_right 0.0
```