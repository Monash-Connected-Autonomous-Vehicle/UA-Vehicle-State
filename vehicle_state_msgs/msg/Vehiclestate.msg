std_msgs/Header header

# Unit %, range 0 to +100
# This signal contains the maximum value that may be requested for the Steering actuator.
int8 steer_request_max

# Unit %, range -100 to 0
# This signal contains the minimum value that may be requested for the Steering actuator.
int8 steer_request_min

# Unit %, range 0 to +100
# This signal contains the maximum value that may be requested for the Torque actuator.
int8 torque_request_max

# Unit %, range -100 to 0
# This signal contains the minimum value that may be requested for the Steering actuator.
int8 torque_request_min

# This signal will be set to ‘true’ when the vehicle is correctly configured to allow Steer actuator
# commands to be received and acted upon.
bool steer_automation_available

# This signal will be set to ‘true’ when the vehicle has been requested to allow Steer actuator
# commands to be received, and the request has been granted.
bool steer_automation_granted

# This signal will be set to ‘true’ when the vehicle has requested a Steer actuator value greater
# than ‘steer_request_max’ or smaller than ‘steer_request_min’.
bool steer_automation_saturated

# This signal will be set to ‘true’ when the vehicle is correctly configured to allow Torque
# actuator commands to be received and acted upon.
bool torque_automation_available

# This signal will be set to ‘true’ when the vehicle has been requested to allow Torque actuator
# commands to be received, and the request has been granted.
bool torque_automation_granted

# This signal will be set to ‘true’ when the vehicle has requested a Torque actuator value greater
# than ‘torque_request_max’ or smaller than ‘torque_request_min’.
bool torque_automation_saturated

# Unit km/h, range 0 to 127.5
float64 speed_actual

# Unit %, range -100 to +100, +100 is maximum left turn
int8 steer_setpoint

# Unit %, range -100 to 100, -100 is max brake, +100 is max throttle
int8 torque_setpoint

# Unit %, range -128 to 127
int8 pedal_actual

# Unit %, range 0 to 100
int8 brake_actual
