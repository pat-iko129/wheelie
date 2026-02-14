#!/usr/bin/env python3
#
#   Drive the Robot
#
import sys
import time
import qwiic_scmd
import traceback

from itertools import chain


# Define the constants.
MTR_NUM_LEFT  = 0               # Motor numbers 0, 1.
MTR_NUM_RIGHT = 1
MTR_DIR_LEFT  = 0               # Motor forward direction (0 or 1).
MTR_DIR_RIGHT = 1


#
#   Drive Function
#
def driveBot(driver):
    # Set speed to zero to enable.
    print('Enabling')
    driver.set_drive(MTR_NUM_LEFT , MTR_DIR_LEFT , 0)
    driver.set_drive(MTR_NUM_RIGHT, MTR_DIR_RIGHT, 0)
    driver.enable()

    # Wait, just in case.
    time.sleep(0.25)

    # Ramp up/down.  NOTE, sending a 255 commands seems to trigger a
    # spike, which can pull the battery down enough to kill the Pi!
    for speed in chain(range(10,250,5), range(250,10,-5)):
        print("Speed = %3d" % speed)
        driver.set_drive(MTR_NUM_LEFT,  MTR_DIR_LEFT,  speed)
        driver.set_drive(MTR_NUM_RIGHT, MTR_DIR_RIGHT, speed)
        time.sleep(.05)

    # Set speed to zero.
    print('Stopping')
    driver.set_drive(MTR_NUM_LEFT , MTR_DIR_LEFT , 0)
    driver.set_drive(MTR_NUM_RIGHT, MTR_DIR_RIGHT, 0)

    # Wait, just in case.
    time.sleep(0.25)

    # Set speed to zero.
    print('Disabling')
    driver.disable()


#
#   Main
#
if __name__ == "__main__": 
    # Establish a connection to the motor drivers.
    driver = qwiic_scmd.QwiicScmd()

    # Check.
    if driver.connected == False:
        print("Motor Driver not connected!")
        sys.exit(0)

    # Initialize.
    driver.begin()
    print("Motor driver initialized.")

    # Run while watching exceptions.
    try:
        driveBot(driver)
    except BaseException as ex:
        driver.disable()
        print("Ending due to exception: %s" % repr(ex))
        traceback.print_exc()
        sys.exit(0)
