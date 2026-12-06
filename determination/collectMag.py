import numpy as np
import ahrs
import datetime
import time
import os

from ahrs.utils import WMM
from ahrs import DCM
from ahrs import Quaternion
from ahrs.filters import EKF
from ekf_sun import EKF_SunMag

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

import pni_rm3100
import smbus_pni_rm3100
import smbus2

import qwiic_icm20948
import sys

from AD7998_driver import AD7998

import socket
import struct


# Test the filter with actual data

class AD_ekf:

    def __init__(self):
        """
        MOST IMPORTANT SETTING: select mode. set to 1 for test
        """
        self.testMode = 1

        # for data collection (USER INPUTS)
        self.rate = 0.2                                 # [Hz]
        self.fileRegen = 300                            # [sec]
        self.processNoise = [0.1**2, 0.3**2, 0.5**2]    # [1 sigma]
        self.q0 = np.array([0.6, 0.8, 0, 0])
        self.saveRes = True

        # for sample data generation
        self.num_samples = 100
        self.magMeas = None
        self.sunMeas = None
        self.gyrMeas = None

        # for plotting
        self.h = None
        self.s = None

        self.DCMs = None

        if (self.testMode):
            """Configure Magnetometer"""
            self.pni_object = pni_rm3100.PniRm3100()
            self.i2cbus = smbus2.SMBus(1) # Opens /dev/i2c-1
            self.pni_object.print_status_statements = True

            # Assign PNI Device Address
            # Default is I2C_ADDR_LL (0x20)
            #self.pni_object.assign_device_addr(self.pni_object.DeviceAddress.I2C_ADDR_LH)
            if (self.testMode):
                self.pni_object.assign_device_addr(self.pni_object.DeviceAddress.I2C_ADDR_LL)

            # Assign CCR, TMRC, CMM, POLL
            # self.pni_object.assign_xyz_ccr(x_ccr_in = self.pni_object.CcrRegister.CCR_DEFAULT, 
            #                         y_ccr_in = self.pni_object.CcrRegister.CCR_DEFAULT, 
            #                         z_ccr_in = self.pni_object.CcrRegister.CCR_DEFAULT)
            #self.pni_object.assign_tmrc(self.pni_object.TmrcRegister.TMRC_37HZ)
            self.pni_object.assign_cmm_byte(cmm_start=False)
            self.pni_object.assign_poll_byte(poll_x=True, poll_y=True, poll_z=True)

            # Take the settings we've assigned and write them their respective registers on the Magnetometer 
            smbus_pni_rm3100.write_config(self.i2cbus, self.pni_object)

            

    def estimationLoop(self):
        # initialize filter

        # set up for data collection loop
        sampleTime = time.time()
        diffTime = 0
        numSamples = 0          

        """
        STATE ESTIMATION LOOP

        This is the primary loop for collecting data points and updating the state estimation.
        """
        # Data collection loop
        while diffTime < (1/self.rate):
            sampleTime = time.time()

            # Collect measurements

            sunMeas = self.collectSunMeas()
            if (self.testMode):
                # collect measurements directly
                magMeas = self.collectMagGyroMeas()

            curTime = time.time()
            diffTime = sampleTime - curTime
            numSamples += 1

            diffTime = time.time() - (sampleTime + (1/self.rate))
            if (diffTime) < 0:
                time.sleep(-diffTime)



    # Collect mag and gyro measurements from sensors
    def collectMagGyroMeas(self):
        # Collect mag measurement
        self.pni_object.assign_poll_byte(poll_x=True, poll_y=True, poll_z=True)
        smbus_pni_rm3100.write_poll(self.i2cbus, self.pni_object)
        xNorth, yEast, zDown = smbus_pni_rm3100.read_meas(self.i2cbus, self.pni_object)
        print(f"mag: {xNorth}, {yEast}, {zDown}")
        magX = xNorth
        magY = yEast
        magZ = zDown

        magMeas = np.array([magX, magY, magZ])

        return magMeas
    
   
    def main(self):
        self.estimationLoop()



if __name__ == "__main__":
    filter = AD_ekf()
    filter.main()
