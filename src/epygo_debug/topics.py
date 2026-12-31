"""Only observation channels shared by live views, recordings and playback."""
STAND = "/controllers/epygo_stand_controller/state"
JOINTS, ODOM, CONTROL = "/joint_states", "/odom", "/epygo_debug/control"
CHANNELS = {JOINTS: "sensor_msgs/JointState", ODOM: "nav_msgs/Odometry",
            CONTROL: "legged_controllers/EpygoControlDebug"}
