import numpy as np
import pandas as pd
import ahrs
import datetime
from zoneinfo import ZoneInfo
import time
import os

from ahrs.utils import WMM
from ahrs import DCM
from ahrs import Quaternion
from ahrs.filters import EKF
from ekf_sunMag import EKF_SunMag

import pni_rm3100
import smbus_pni_rm3100
import smbus2

import qwiic_icm20948
import sys

from AD7998_driver import AD7998

import socket
import struct

import pvlib


# Test the filter with actual data

class AD_ekf:

    def __init__(self):
        """
        MOST IMPORTANT SETTING: select mode. set to 1 for test. set to 0 for flight
        """
        self.testMode = 0
        self.testingOutside = 0

        self.DEBUG = 1

        # for data collection (USER INPUTS)
        self.rate = 0.5                                  # [Hz]
        self.fileRegen = 300                            # [sec]
        self.processNoise = [(0.015*180/np.pi)**2/(1/self.rate), 0.3**2, 1.2**2/(1/self.rate)]    # [1 sigma]
        self.q0 = np.array([0, 1, 0, 0])                # X pointing north, Z pointing up
        self.saveRes = True
        self.wmm = ahrs.utils.WMM(latitude=41.839652, longitude=-84.750008, height=1)    # Reading, MI. defaults to today using datetime

        # for plotting
        self.sunRef = self.refSunVec(41.839652, -84.750008, 0.26, datetime.datetime.now(ZoneInfo("UTC")))
        if (self.testMode and self.testingOutside):
            self.magRef = self.refMagVec(42.293267, -83.711680, 0.26)   # Ann Arbor lat/lon
        else:
            self.magRef = self.refMagVec(41.839652, -84.750008, 0.26)

        self.DCMs = None

        # Configure photodiodes
        AD7998_ADDR = 0x20
        if (self.testMode):
            AD7998_ADDR = 0x23
        self.adc_object = AD7998(AD7998_ADDR)

        if (self.testMode):
            """Configure Magnetometer"""
            self.pni_object = pni_rm3100.PniRm3100()
            self.i2cbus = smbus2.SMBus(1) # Opens /dev/i2c-1
            self.pni_object.print_status_statements = False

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

            """Configure IMU"""
            self.IMU = qwiic_icm20948.QwiicIcm20948()
            self.IMU.begin()
            self.IMU.setFullScaleRangeGyro(0b11)

            register = self.IMU._i2c.readByte(self.IMU.address, self.IMU.AGB2_REG_GYRO_CONFIG_1)
            print(f"register val for imu range: {register}")

        self.gyroSensitivityScale = 16.4            # TODO: change if changing previous line!
            

    def estimationLoop(self):        
        time.sleep(5)

        # initialize filter
        ekf = EKF_SunMag(mag_ref=self.magRef, sun_ref=self.sunRef, noises=self.processNoise, frame='NED', frequency=self.rate)
        Q_k = self.q0

        # set up for data collection loop
        sampleTime = time.time()
        diffTime = 0
        numSamples = 0

        # Set up data recording
        directory = "./Results"
        fileName = os.path.join(directory, str(time.time())+".csv")
        os.makedirs(directory, exist_ok=True)

        header = "unixTime,q0,q1,q2,q3,photo -X,photo +Y,photo +X,photo +Z,photo -Y,magX(nT),magY(nT),magZ(nT),gyrX(rad/s),gyrY(rad/s),gyrZ(rad/s)\n"
        if self.saveRes:
            print(f"files will be saved to {fileName}")
            with open(fileName, 'a') as f:
                f.write(header)
                f.write(f"{sampleTime},{Q_k[0]},{Q_k[1]},{Q_k[2]},{Q_k[3]}0,0,0,0,0,0,0,0,0,0,0\n")  

        

        """
        STATE ESTIMATION LOOP
        This is the primary loop for collecting data points and updating the state estimation.
        """

        # Data collection loop
        while diffTime < (1/self.rate):
            sampleTime = time.time()

            # Collect measurements
            sunMeas, sunVolts = self.collectSunMeas()
            if (self.testMode):
                magMeas, gyrMeas = self.collectMagGyroMeas()
                lat = 42.28       # degrees North
                lon = -83.74     # degrees East-positive
                alt = 0.26        # km above mean sea level
            else:
                lat, lon, alt, magMeas, gyrMeas = self.receiveDataFromFSW()
                print(f"GPS data received: lat = {lat}, lon = {lon}, alt = {alt}")

            if self.DEBUG:
                print(f"measured sun vector: {sunMeas}")
                print(f"measured mag vector: {magMeas}")
                print(f"measured gyro rates: {gyrMeas}\n")
                print(f"Performing Estimation for sample {numSamples}...")

            # Calculate reference vectors, only every minute
            if ((numSamples/self.rate) % 60 == 0):
                self.magRef = self.refMagVec(lat, lon, alt)
                self.sunRef = self.refSunVec(lat, lon, alt, datetime.datetime.now(ZoneInfo("UTC")))
                print(f"### reference vectors updated ###")

                if self.saveRes:
                    with open(fileName, 'a') as f:
                        f.write(f"newMagRef,{self.magRef[0]},{self.magRef[1]},{self.magRef[2]}\n")
                        f.write(f"newSunRef,{self.sunRef[0]},{self.sunRef[1]},{self.sunRef[2]}\n")

                # Perform estimation!
                Q_k1 = ekf.update(q=Q_k, gyr=gyrMeas, sun=sunMeas, mag=magMeas, magnetic_ref=self.magRef, sun_ref=self.sunRef)

            else:
                Q_k1 = ekf.update(q=Q_k, gyr=gyrMeas, sun=sunMeas, mag=magMeas)            

            P_k1 = ekf.P
            K_k1 = ekf.K

            Q_k = Q_k1
            numSamples += 1

            # DEBUG
            # print(f"Estimation complete. New state estimate: {Q_k1}")
            # print(f"New covariance: {P_k1}\n")

            # Write to next row of csv file
            if self.saveRes:
                if numSamples > (self.fileRegen * self.rate):
                    fileName = os.path.join(directory, str(time.time())+".csv")
                    with open(fileName, 'a') as f:
                        f.write(header)
                    numSamples = 0
                with open(fileName, 'a') as f:
                    f.write(f"{sampleTime},{Q_k1[0]},{Q_k1[1]},{Q_k1[2]},{Q_k1[3]},{sunVolts[0]},{sunVolts[1]},{sunVolts[2]},{sunVolts[3]},{sunVolts[4]},{magMeas[0]},{magMeas[1]},{magMeas[2]},{gyrMeas[0]},{gyrMeas[1]},{gyrMeas[2]},\n")        # TODO: remove extra for flight
                    # write covariance and Kalman gain every 10 seconds
                    if ((numSamples/self.rate) % 10 == 0):
                        f.write(f"COVARIANCE,{P_k1[0,0]},{P_k1[0,1]},{P_k1[0,2]},{P_k1[0,3]},{P_k1[1,0]},{P_k1[1,1]},{P_k1[1,2]},{P_k1[1,3]},{P_k1[2,0]},{P_k1[2,1]},{P_k1[2,2]},{P_k1[2,3]},{P_k1[3,0]},{P_k1[3,1]},{P_k1[3,2]},{P_k1[3,3]}\n")
                        f.write(f"KALMANGAIN,{','.join(map(str, K_k1.flatten()))},\n")

            # Transmit data to FSW
            if (not self.testMode):
                dataToSend = np.array([Q_k1[0],Q_k1[1],Q_k1[2],Q_k1[3],sunMeas[0],sunMeas[1],sunMeas[2]], dtype='>f4')
                self.transmitDataToFSW(dataToSend)

            # Wait until it's time to sample again
            curTime = time.time()
            diffTime = sampleTime - curTime

            diffTime = time.time() - (sampleTime + (1/self.rate))
            if (diffTime) < 0:
                time.sleep(-diffTime)


    # Collect photodiode measurements from PhotoUnos  
    def collectSunMeas(self):
        ADC_CH2 = 2
        ADC_CH3 = 3
        ADC_CH4 = 4
        ADC_CH5 = 5
        ADC_CH6 = 6

        rawCounts = self.adc_object.get_data()
        voltage2 = (rawCounts[ADC_CH2]/4096) * 3.0
        voltage3 = (rawCounts[ADC_CH3]/4096) * 3.0
        voltage4 = (rawCounts[ADC_CH4]/4096) * 3.0
        voltage5 = (rawCounts[ADC_CH5]/4096) * 3.0
        voltage6 = (rawCounts[ADC_CH6]/4096) * 3.0

        sunVolts = np.array([voltage2, voltage3, voltage4, voltage5, voltage6])
        sunMeas = self.calcSunVec(sunVolts)

        return sunMeas, sunVolts

    # Takes in the measured sun vector as [-X, +Y, +X, +Z, -Y]
    def calcSunVec(self, sunMeas):
        plusX = sunMeas[2]
        minusX = -sunMeas[0]
        plusY = sunMeas[1]
        minusY = -sunMeas[4]
        plusZ = sunMeas[3]

        # DEBUG: PRINT
        # print(f"+X: {plusX}")
        # print(f"-X: {minusX}")
        # print(f"+Y: {plusY}")
        # print(f"-Y: {minusY}")
        # print(f"+Z: {plusZ}")

        sunZ = plusZ            # this assumes that the Sun is always above the vehicle
        if (abs(minusX) > plusX):
            sunX = minusX
        else:
            sunX = plusX
        if (abs(minusY) > plusY):
            sunY = minusY
        else:
            sunY = plusY

        sun_vec = np.array([sunX, sunY, sunZ])
        sun_vec = sun_vec / np.linalg.norm(sun_vec)

        return sun_vec

    # Collect mag and gyro measurements from sensors
    def collectMagGyroMeas(self):
        # Collect mag and gyro measurements
        smbus_pni_rm3100.write_poll(self.i2cbus, self.pni_object)
        self.IMU.getAgmt()

        # Process measurements
        while not smbus_pni_rm3100.read_status(self.i2cbus, self.pni_object):
            print("waiting for DRDY line to go high before collecting mag meas")
            time.sleep(0.001)
        xNorth, yEast, zDown = smbus_pni_rm3100.read_meas(self.i2cbus, self.pni_object)
        magX = -zDown
        magY = xNorth
        magZ = -yEast

        magMeas = np.array([magX, magY, magZ]) * 1000   # convert to [nT]

        gyrX = -self.IMU.gyRaw / self.gyroSensitivityScale * np.pi / 180    # convert to [rad]
        gyrY = self.IMU.gzRaw / self.gyroSensitivityScale * np.pi / 180    # convert to [rad]
        gyrZ = -self.IMU.gxRaw / self.gyroSensitivityScale * np.pi / 180    # convert to [rad]
        gyrMeas = np.array([gyrX, gyrY, gyrZ])

        # Cleanup
        self.pni_object.assign_poll_byte(poll_x=True, poll_y=True, poll_z=True)

        return magMeas, gyrMeas

    # Receive mag and gyro measurements from FSW
    def receiveDataFromFSW(self):
        LISTEN_IP = "127.0.0.1"
        LISTEN_PORT = 50010
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((LISTEN_IP, LISTEN_PORT))

        #print(f"Listening on {LISTEN_IP}:{LISTEN_PORT}...")    # removed to reduce terminal output
        data, addr = sock.recvfrom(1024)
        print(f"Received data from: {addr}\n")
        sock.close()

        accelX, accelY, accelZ, gyrXraw, gyrYraw, gyrZraw, magXraw, magYraw, magZraw, lat, lon, alt = struct.unpack('!12f', data[:48])

        alt = alt / 1000    # convert [m] to [km]

        gyrX = -gyrYraw / self.gyroSensitivityScale * np.pi / 180    # convert to [rad]
        gyrY = gyrZraw / self.gyroSensitivityScale * np.pi / 180    # convert to [rad]
        gyrZ = -gyrXraw / self.gyroSensitivityScale * np.pi / 180    # convert to [rad]

        magX = -magZraw
        magY = magXraw
        magZ = -magYraw

        magMeas = np.array([magX, magY, magZ]) * 1000   # convert to [nT]
        gyrMeas = np.array([gyrX, gyrY, gyrZ])

        # DEBUG
        print(f"mag received from FSW: [{magX}, {magY}, {magZ}]")
        print(f"gryo received from FSW: [{gyrX}, {gyrY}, {gyrZ}]\n")
        print(f"GPS received from FSW: [{lat}, {lon}, {alt}]\n")        
        
        return lat, lon, alt, magMeas, gyrMeas

    # Transmit current state and measured sun vector to FSW
    def transmitDataToFSW(self, data):
        TARGET_IP = "192.168.0.237"
        TARGET_PORT = 50005
        ADCS_UUID = 1

        packet = struct.pack('>I', ADCS_UUID) + data.tobytes()

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.sendto(packet, (TARGET_IP, TARGET_PORT))

        print(f"Sent data to {TARGET_IP}")      # took out " : {packet}"
        sock.close()

    # Calculate current reference magnetic field vector
    def refMagVec(self, lat, lon, alt):
        if (self.testMode and (not self.testingOutside)):
            return np.array((-9, 38, 22))

        if (lat == 0):
            return self.magRef

        self.wmm = WMM(latitude=lat, longitude=lon, height=alt, date=datetime.date.today())

        magXref = self.wmm.X
        magYref = self.wmm.Y
        magZref = self.wmm.Z

        magRef = np.array((magXref, magYref, magZref))

        print(f"reference mag vector: {magRef}")

        return magRef

    # Calculate current reference sun vector
    def refSunVec(self, lat, lon, alt, t):
        if (self.testMode and (not self.testingOutside)):
            return np.array((1.0, 0.0, 0.0))

        if (lat == 0):
            return self.sunRef
        
        # Make sure time is timezone-aware
        if t.tzinfo is None:
            t = t.replace(tzinfo=datetime.timezone.utc)

        # Calculate solar position
        solar_position = pvlib.solarposition.get_solarposition(
            time=pd.DatetimeIndex([t]),
            latitude=lat,
            longitude=lon,
            altitude=alt
        )

        # Extract azimuth and elevation (degrees)
        azimuth = np.radians(solar_position["azimuth"].iloc[0])
        elevation = np.radians(solar_position["elevation"].iloc[0])

        # Convert to NED unit vector
        sunRef = np.array([
            np.cos(elevation) * np.cos(azimuth),  # North
            np.cos(elevation) * np.sin(azimuth),  # East
            -np.sin(elevation)                  # Down
        ])

        print(f"reference sun vector: {sunRef}")

        return sunRef


    def plot(self):

        L = 0.5  # Half-length of box along each axis

        vertices = L * np.array([
            [-1, -1, -1],
            [ 1, -1, -1],
            [ 1,  1, -1],
            [-1,  1, -1],
            [-1, -1,  1],
            [ 1, -1,  1],
            [ 1,  1,  1],
            [-1,  1,  1]
        ])

        # Pairs of vertex indices defining box edges
        edges = [
            (0, 1), (1, 2), (2, 3), (3, 0),
            (4, 5), (5, 6), (6, 7), (7, 4),
            (0, 4), (1, 5), (2, 6), (3, 7)
        ]

        # --------------------------------------------------
        # SET UP 3D PLOT
        # --------------------------------------------------

        fig = plt.figure(figsize=(9, 8))
        ax = fig.add_subplot(111, projection="3d")

        ax.set_xlim(-1, 1)
        ax.set_ylim(-1, 1)
        ax.set_zlim(-1, 1)

        ax.set_xlabel("Inertial X")
        ax.set_ylabel("Inertial Y")
        ax.set_zlabel("Inertial Z")
        ax.set_box_aspect([1, 1, 1])
        ax.set_title("Spacecraft Attitude Animation")

        # Draw inertial-frame vectors ONCE; they remain fixed
        ax.quiver(
            0, 0, 0,
            *self.magRef,
            color="blue",
            linewidth=2,
            arrow_length_ratio=0.12,
            label="B-field vector"
        )

        ax.quiver(
            0, 0, 0,
            *self.sunRef,
            color="red",
            linewidth=2,
            arrow_length_ratio=0.12,
            label="Sun Vector"
        )

        # Draw inertial coordinate axes
        ax.quiver(0, 0, 0, 1.2, 0, 0, color="gray",
                alpha=0.35, arrow_length_ratio=0.08)
        ax.quiver(0, 0, 0, 0, 1.2, 0, color="gray",
                alpha=0.35, arrow_length_ratio=0.08)
        ax.quiver(0, 0, 0, 0, 0, 1.2, color="gray",
                alpha=0.35, arrow_length_ratio=0.08)

        # Spacecraft box edges
        box_lines = []
        for edge in edges:
            line, = ax.plot([], [], [], color="black", linewidth=2)
            box_lines.append(line)

        # Optional body axes: X (orange), Y (green), Z (purple)
        axis_length = 0.8
        body_axes = [
            ax.plot([], [], [], color="orange", linewidth=2)[0],
            ax.plot([], [], [], color="green", linewidth=2)[0],
            ax.plot([], [], [], color="purple", linewidth=2)[0]
        ]

        ax.legend(loc="upper left")

        ax.view_init(elev=30, azim=45)

        # --------------------------------------------------
        # ANIMATION
        # --------------------------------------------------

        def update(i):
            C = self.DCMs[i].T    # transpose b/c A represents ref to body

            # Transform box vertices from body to inertial coordinates
            vertices_inertial = (C @ vertices.T).T

            # Update box edges
            for line, (start, end) in zip(box_lines, edges):
                p1 = vertices_inertial[start]
                p2 = vertices_inertial[end]

                line.set_data([p1[0], p2[0]], [p1[1], p2[1]])
                line.set_3d_properties([p1[2], p2[2]])

            # Update spacecraft body axes
            unit_axes = np.eye(3)
            colors_axes = body_axes

            for j, line in enumerate(colors_axes):
                direction = C @ unit_axes[j] * axis_length

                line.set_data([0, direction[0]], [0, direction[1]])
                line.set_3d_properties([0, direction[2]])

            ax.set_title(
                f"Attitude Estimation - EKF — Frame {i + 1}/{len(self.DCMs)}"
            )

            return box_lines + body_axes


        ani = FuncAnimation(
            fig,
            update,
            frames=len(self.DCMs),
            interval=750,
            blit=False
        )

        plt.tight_layout()

        ani.save("spacecraft_attitude_ekf.mp4", writer="ffmpeg", fps=8)

        #plt.close()


    def main(self):
        self.estimationLoop()
        # plot2d(Q, magTrue, self.q0)
        self.plot()



if __name__ == "__main__":
    filter = AD_ekf()
    filter.main()
