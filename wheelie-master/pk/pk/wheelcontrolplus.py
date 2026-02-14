#!/usr/bin/env python3
#
#   wheelcontrolplus.py

#   Node:       /wheelcontrol
#   Publish:    /wheel_state            sensor_msgs/JointState
#               /wheel_desired          sensor_msgs/JointState
#   Subscribe:  /wheel_command          sensor_msgs/JointState
#
#   Other Inputs:   Encoder Channels (GPIO)
#   Other Outputs:  Motor Driver Commands (via I2C)
#
import rclpy
import smbus
import traceback
import time

from math import pi

from pk.encoder import Encoder
from pk.driver  import Driver
from pk.gyro import Gyro

from rclpy.node         import Node
from sensor_msgs.msg    import JointState


#
#   Constants
#
# Left/right definitions
LEFT   = 0
RIGHT  = 1
MOTORS = 2

LEFTNAME  = 'leftwheel'
RIGHTNAME = 'rightwheel'
MOTORNUM  = {LEFTNAME:LEFT, RIGHTNAME:RIGHT}
assert MOTORS == len(MOTORNUM)

# Desired loop rates
SERVORATE    = 200.0            
PUBLISHRATE  =  50.0
PUBLISHCYCLE = int(SERVORATE / PUBLISHRATE)

# Others?
LRADIANRATIO = (784) / (2*pi)   # approx 49 782
RRADIANRATIO = (784) / (2*pi)   # 786
VEL_MAX = 18.0  # rad/s, not 25 -> account for offset by function
ACC_MAX = 18.0  #18.0 rad/s**2
ERROR_MAX = pi
T_FBK_LEFT = 1/10.0
T_FBK_RIGHT = 1/10.0
T_FILTER = 0.1


#
#   Utilities
#
def sat(x, limit):
    # Saturate the value to +/- the limit.
    return min(max(x, -limit), limit)

def inflate(x, offset):
    # Add the offset in each direction, leaving just a tiny deadband.
    if   (x >  1.0): return (x + offset)
    elif (x < -1.0): return (x - offset)
    else:            return (x)


#
#   Wheel Control Node Class
#
class WheelControlNode(Node):
    # Initialization.
    def __init__(self, name):
        # Initialize the node, naming it as specified
        super().__init__(name)

        # Incoming commands.
        self.cmdvel  = [0.0, 0.0]
        self.cmdtime = [self.get_clock().now(), self.get_clock().now()]

        # Initialize any other state variables.
        self.pos = {LEFT: 0.0, RIGHT: 0.0}      # rad
        self.vel = {LEFT: 0.0, RIGHT: 0.0}      # rad/s
        self.pos_des = {LEFT: 0.0, RIGHT: 0.0}
        self.vel_des = {LEFT: 0.0, RIGHT: 0.0}
        self.pwm_des = {LEFT: 0.0, RIGHT: 0.0}
        self.omega = 0.0
        self.theta = 0.0
        self.vel_still = 0
        self.pubcount = 0               # Publishing counter

        # Connect to the I2C bus #1.
        i2cbus = smbus.SMBus(1)

        # Initialize the I/O objects for the encoders/gyro/motors.
        self.encoder = Encoder()
        self.gyro = Gyro(i2cbus)
        time.sleep(0.01)
        self.driver = Driver(i2cbus)

        # Create the publishers for the actual and (internal) desired.
        self.pubdes = self.create_publisher(JointState, 'wheel_desired', 10)
        self.pubact = self.create_publisher(JointState, 'wheel_state',   10)

        # Create a subscriber to listen to wheel commands.
        self.subcmd = self.create_subscription(
            JointState, 'wheel_command', self.cb_cmdmsg, 10)

        # Create the timer to drive the node.
        self.lastnow = self.get_clock().now()
        self.timer   = self.create_timer(1/SERVORATE, self.cb_timer)
        rate         = 1e9 / self.timer.timer_period_ns
        self.dt      = 1/rate

        # Report and return.
        self.get_logger().info("Wheel control running at %fHz" % rate)

    # Shutdown
    def shutdown(self):
        # Destroy the timer.
        self.timer.destroy()

        # Clean up the low level.
        self.driver.shutdown()
        self.encoder.shutdown()
        self.gyro.shutdown()

        # Finally, shut down the node.
        self.destroy_node()


    # Command subscription callback
    def cb_cmdmsg(self, msg):
        # Check the message structure.
        assert len(msg.name) == len(msg.velocity), \
            "Wheel command msg name/velocity must have same length"

        # Note the current time (to timeout the command).
        now = self.get_clock().now()

        # Extract and save the velocity commands at this time.
        for i in range(len(msg.name)):
            mtr = MOTORNUM[msg.name[i]]
            # First set the velocity, then mark the time (so we don't
            # temporarily declare an old command as new).
            self.cmdvel[mtr]  = msg.velocity[i]
            self.cmdtime[mtr] = now


    # Timer callback
    def cb_timer(self):
        # Grab the current time and measure dt.
        now = self.get_clock().now()
        dt  = (now - self.lastnow).nanoseconds * 1e-9
        self.lastnow = now
        assert dt > 0.0, f"Timer did not advance time (dt = {dt}s)!"

        # save prev pos before updating!
        lpos_prev = self.pos[LEFT]
        rpos_prev = self.pos[RIGHT]

        # convert encoder count to motor pos in rads
        self.pos[LEFT] = self.encoder.lcount / LRADIANRATIO
        self.pos[RIGHT] = self.encoder.rcount / RRADIANRATIO

        # set motor vel
        # self.vel[LEFT] = (self.pos[LEFT] - lpos_prev) / dt...part 4
        # self.vel[RIGHT] = (self.pos[RIGHT] - rpos_prev) / dt...part 4

        lvel_raw = (self.pos[LEFT] - lpos_prev) / dt
        rvel_raw = (self.pos[RIGHT] - rpos_prev) / dt

        lvel_prev = self.vel[LEFT]
        rvel_prev = self.vel[RIGHT]

        self.vel[LEFT] = lvel_prev + (dt/T_FILTER)*(lvel_raw - lvel_prev)
        self.vel[RIGHT] = rvel_prev + (dt/T_FILTER)*(rvel_raw - rvel_prev)
        
        # crashed
        check_now = self.get_clock().now()
        left_crash = (check_now - self.cmdtime[LEFT]).nanoseconds*1e-9
        right_crash = (check_now - self.cmdtime[RIGHT]).nanoseconds*1e-9
        if left_crash > 0.25 and right_crash > 0.25:
            self.cmdvel[LEFT] = 0.0
            self.cmdvel[RIGHT] = 0.0   

        # save prev vel_des for acceleration 
        lvel_des_prev = self.vel_des[LEFT]
        rvel_des_prev = self.vel_des[RIGHT]

        # check vel_max limit
        self.vel_des[LEFT] = sat(self.cmdvel[LEFT], VEL_MAX)
        self.vel_des[RIGHT] = sat(self.cmdvel[RIGHT], VEL_MAX)

        # check acc_max limit
        lacc = (self.vel_des[LEFT] - lvel_des_prev) / dt
        racc = (self.vel_des[RIGHT] - rvel_des_prev) / dt
        lacc = sat(lacc, ACC_MAX)
        racc = sat(racc, ACC_MAX)

        self.vel_des[LEFT] = lacc*dt + lvel_des_prev
        self.vel_des[RIGHT] = racc*dt + rvel_des_prev
        
        lpos_des_prev = self.pos_des[LEFT]
        rpos_des_prev = self.pos_des[RIGHT]

        #calculating position
        #self.pos_des[LEFT] = lpos_des_prev + self.vel_des[LEFT]*dt...part 4
        #self.pos_des[RIGHT] = rpos_des_prev + self.vel_des[RIGHT]*dt...part 4

        #adding feedback
        self.pos_des[LEFT] = lpos_des_prev + self.vel_des[LEFT]*dt
        self.pos_des[RIGHT] = rpos_des_prev + self.vel_des[RIGHT]*dt
        
        self.pos_des[LEFT] = min(max(self.pos_des[LEFT], self.pos[LEFT] - ERROR_MAX), self.pos[LEFT] + ERROR_MAX)
        self.pos_des[RIGHT] = min(max(self.pos_des[RIGHT], self.pos[RIGHT] - ERROR_MAX), self.pos[RIGHT] + ERROR_MAX)

        vl_fbk = (self.pos_des[LEFT] - self.pos[LEFT]) / T_FBK_LEFT
        vr_fbk = (self.pos_des[RIGHT] - self.pos[RIGHT]) / T_FBK_RIGHT

        if self.vel_des[LEFT] >= 0:
            #self.pwm_des[LEFT] = (self.vel_des[LEFT] + vl_fbk + 3.49018) / 0.092007
            self.pwm_des[LEFT] = (self.vel_des[LEFT] + vl_fbk + 5.06748) / 0.089784 # accounting for increased weight
        else:
            #self.pwm_des[LEFT] = (self.vel_des[LEFT] + vl_fbk - 3.49018) / 0.092007
            self.pwm_des[LEFT] = (self.vel_des[LEFT] + vl_fbk - 5.06748) / 0.089784 # accounting for increased weight
        if self.vel_des[RIGHT] >= 0:
            #self.pwm_des[RIGHT] = (self.vel_des[RIGHT] + vr_fbk + 2.97914) / 0.0882068 
            self.pwm_des[RIGHT] = (self.vel_des[RIGHT] + vr_fbk + 5.68796) / 0.0884798 # accounting for increased weight
        else:
            #self.pwm_des[RIGHT] = (self.vel_des[RIGHT] + vr_fbk - 2.97914) / 0.0882068
            self.pwm_des[RIGHT] = (self.vel_des[RIGHT] + vr_fbk - 5.68796) / 0.0884798 # accounting for increased weight

        if round(self.vel[LEFT], 3) == 0.00 and round(self.vel[RIGHT], 3) == 0.00:
            self.vel_still += 1
        else:
            self.vel_still = 0
        if self.vel_still > 100:
            self.theta += 0
        else:
            (self.omega, _) = self.gyro.read()
            self.theta += dt * self.omega

        # Send the PWM.
        try:
            self.driver.pwm(self.pwm_des[LEFT], self.pwm_des[RIGHT])
        except:
            self.get_logger().warn("Unable to commmand PWM!")

        # Publish the actual and desired wheel states.  The number
        # position/velocity/efforts elements should either match the
        # number of names or be zero.
        self.pubcount = (self.pubcount + 1) % PUBLISHCYCLE
        if not self.pubcount:
            msg = JointState()
            msg.header.stamp = now.to_msg()

            msg.name         = [LEFTNAME, RIGHTNAME, 'gyro']
            msg.position     = [float(self.pos[LEFT]), float(self.pos[RIGHT]), float(self.theta)]
            msg.velocity     = [float(self.vel[LEFT]), float(self.vel[RIGHT]), float(self.omega)]
            msg.effort       = []
            self.pubact.publish(msg)

            msg.name         = [LEFTNAME, RIGHTNAME]
            msg.position     = [float(self.pos_des[LEFT]), float(self.pos_des[RIGHT])]
            msg.velocity     = [float(self.vel_des[LEFT]), float(self.vel_des[RIGHT])]
            msg.effort       = [float(self.pwm_des[LEFT]), float(self.pwm_des[RIGHT])]
            self.pubdes.publish(msg)
    
#
#   Main Code
#
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Instantiate the DEMO node.
    node = WheelControlNode('wheelcontrolplus')

    # Spin the node until interrupted.
    try:
        rclpy.spin(node)
    except BaseException as ex:
        print("Ending due to exception: %s" % repr(ex))
        traceback.print_exc()

    # Shutdown the node and ROS.
    node.shutdown()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
