# SensingNode
Vision-based sensing node for ar_track_alvar library

Run the launch file usbcam_track_alvar_single.launch

$ roslaunch usbcam_track_alvar_single.launch 

Then you can visualize the markers labled in the scene in RViz 


## MuJoCo example

The directory [mujoco_example](mujoco_example) contains a simulation of this node that runs without ROS and without a camera. A UFACTORY xArm7 with its gripper, a camera mounted on the gripper, a table and three cubes with fiducial markers are simulated in MuJoCo. The arm moves to a look-down scan pose. The script then renders the hand camera, detects the markers, returns their poses in the structure of `LocateObjects.srv`, transforms them to the world frame through the forward kinematics of the arm, compares them with the ground truth of the simulator and lets the robot pick one of the located cubes.

    $ pip install -r mujoco_example/requirements.txt
    $ python mujoco_example/run.py

The example uses OpenCV ArUco markers in place of ALVAR markers, because ALVAR is not available in Python. See [mujoco_example/README.md](mujoco_example/README.md) for details and limits.
