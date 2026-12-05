Overrides bind-mounted into the simulator image by ../scripts/sim_up.sh (no comments inside the
xacro files: gazebo_ros2_control passes the URDF through rcl argument parsing and our comment broke it).
go1.urdf.xacro : copy of go1_description/urdf/go1.urdf.xacro (image v1.0) with
                 - cameras face, chin, rearDown disabled (cameras:= switches only left + right),
                 - lidar link renamed base_scan -> laser.
hokuyo.xacro   : copy of go1_description/urdf/sensors/hokuyo.xacro with the topic /scan -> /scan_raw.
                 - left/right cameras: plain RGB `camera` sensors (macro onsite_rgb_camera) instead of
                   `depth` sensors (depth rendering doubled the cost; ArUco needs only colour),
                   same pose, FOV, topics (/camera_left/image_raw, /camera_right/image_raw) and frames;
                   the camera mesh is dropped (only matters for the GUI).
course_w10.world : copy of go1_simulation/worlds/course_w10.world (image v1.0, md5 96092e0b...) with shadows
                   off (<scene><shadows>0</shadows>, sun cast_shadows 0): software rendering of shadow maps
                   dominated the camera cost. Geometry, markers and obstacles unchanged.
