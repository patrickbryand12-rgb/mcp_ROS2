# One sample of vehicle motion for the motion cueing algorithm (MCA).
#
# This is the only input interface of the mca_ros node. Whatever produces the data (CARLA,
# a recording, a real IMU) is responsible for converting it to this convention first.
#
# Units: m/s^2, rad/s and rad.
# Channel numbers refer to the SCANeR export channels of Motion Interface 1.9.

std_msgs/Header header                 # time stamp of the sample (the node checks the spacing)

float64 accel_x_pitch                  # longitudinal acceleration   (SCANeR channel 73)
float64 accel_y_roll                   # lateral acceleration        (SCANeR channel 74)
float64 angvel_roll                    # roll angular velocity       (SCANeR channel 76)
float64 angvel_pitch                   # pitch angular velocity      (SCANeR channel 77)
float64 angvel_yaw                     # yaw angular velocity        (SCANeR channel 78)
float64 angle_roll                     # roll angle                  (SCANeR channel 79)
float64 angle_pitch                    # pitch angle                 (SCANeR channel 80)
