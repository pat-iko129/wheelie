import sys
import time
import qwiic_scmd
import traceback
from itertools import chain
import logging

logging.basicConfig(level=logging.DEBUG, # Set the minimum logging level
                    format='%(asctime)s - %(levelname)s - %(message)s')

## CONSTANTS
MTR_NUM_LEFT  = 0               # Motor numbers 0, 1.
MTR_NUM_RIGHT = 1
MTR_DIR_LEFT  = 0               # Motor forward direction (0 or 1).
MTR_DIR_RIGHT = 1

# left dir, left speed, right dir, right speed
ACTION_TABLE = {"straight": (0, 185, 1, 200),
                "turnR": (0, 185, 0, 200),
                "turnL": (1, 185, 1, 200)}    

class DriveTrain:
    def __init__(self):
        self.driver = qwiic_scmd.QwiicScmd()
        if self.driver.connected == False:
            print("Motor Driver not connected!")
            sys.exit(0)
        self.driver.begin()
        self.stop()
        self.driver.enable()

    def change_speed(self, mtr_num, mtr_dir, speed):
        self.driver.set_drive(mtr_num, mtr_dir, speed)
    
    def stop(self):
        self.driver.set_drive(MTR_NUM_LEFT , MTR_DIR_LEFT , 0)
        self.driver.set_drive(MTR_NUM_RIGHT, MTR_DIR_RIGHT, 0)

    def turn_off(self):
        self.stop()
        self.driver.disable()

def square_test(turndir):
    logging.info("Starting up drivetrain...")
    bot = DriveTrain()

    try:
        for _ in range(4):
            bot.change_speed(MTR_NUM_LEFT, ACTION_TABLE["straight"][0], ACTION_TABLE["straight"][1])
            bot.change_speed(MTR_NUM_RIGHT, ACTION_TABLE["straight"][2], ACTION_TABLE["straight"][3])
            time.sleep(2.4)

            # turn right
            turn = "turn" + turndir.upper()
            bot.change_speed(MTR_NUM_LEFT, ACTION_TABLE[turn][0], ACTION_TABLE[turn][1])
            bot.change_speed(MTR_NUM_RIGHT, ACTION_TABLE[turn][2], ACTION_TABLE[turn][3])
            time.sleep(0.4)

        bot.stop()
        bot.turn_off()
        logging.info("Turning off drivetrain...")
    except KeyboardInterrupt:
        logging.warning("User ended drivetrain.")
        bot.stop()
        bot.turn_off()
        logging.info("Turning off drivetrain...")

def straight_test():
    logging.info("Starting up drivetrain...")
    bot = DriveTrain()

    try:
        bot.change_speed(MTR_NUM_LEFT, ACTION_TABLE["straight"][0], ACTION_TABLE["straight"][1])
        bot.change_speed(MTR_NUM_RIGHT, ACTION_TABLE["straight"][2], ACTION_TABLE["straight"][3])
        time.sleep(2.4)

        bot.stop()
        bot.turn_off()
        logging.info("Turning off drivetrain...")
    except KeyboardInterrupt:
        logging.warning("User ended drivetrain.")
        bot.stop()
        bot.turn_off()
        logging.info("Turning off drivetrain...")

def triangle_test(turndir):
    logging.info("Starting up drivetrain...")
    bot = DriveTrain()

    try:
        for _ in range(3):
            bot.change_speed(MTR_NUM_LEFT, ACTION_TABLE["straight"][0], ACTION_TABLE["straight"][1])
            bot.change_speed(MTR_NUM_RIGHT, ACTION_TABLE["straight"][2], ACTION_TABLE["straight"][3])
            time.sleep(2.4)

            # turn right
            turn = "turn" + turndir.upper()
            bot.change_speed(MTR_NUM_LEFT, ACTION_TABLE[turn][0], ACTION_TABLE[turn][1])
            bot.change_speed(MTR_NUM_RIGHT, ACTION_TABLE[turn][2], ACTION_TABLE[turn][3])
            time.sleep(0.45)

        bot.stop()
        bot.turn_off()
        logging.info("Turning off drivetrain...")
    except KeyboardInterrupt:
        logging.warning("User ended drivetrain.")
        bot.stop()
        bot.turn_off()
        logging.info("Turning off drivetrain...")

# square_test("R")
# straight_test()
triangle_test("R")