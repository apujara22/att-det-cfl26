import numpy as np
import ahrs
import datetime
import time
import os

from ahrs.utils import WMM
from ahrs import DCM
from ahrs import Quaternion
from ahrs.filters import EKF
from ekf_sunMag import EKF_SunMag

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

from pygeomag import GeoMag, calculate_decimal_year

from att_plotter import AttitudePlotter


# Test the filter with actual data

class AD_ekf:

    def __init__(self):
        """
        MOST IMPORTANT SETTING: select mode. set to 1 for test
        """
        self.testMode = 1

        # for data collection (USER INPUTS)
        self.rate = 2                                   # [Hz]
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
        self.magRef = None
        self.sunRef = None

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
            self.IMU.setFullScaleRangeGyro(0b00)

        self.gyroSensitivityScale = 32.8            # TODO: change if changing previous line!
            

    def estimationLoop(self):
        conn = self.initiateTCP()
        plotter = AttitudePlotter()

        # reference vectors
        #self.magRef = self.refMagVec()     # TODO: UNCOMMENT
        self.magRef = np.array((-9, 38, 22))
        self.sunRef = self.refSunVec()

        # initialize filter
        ekf = EKF_SunMag(mag_ref=self.magRef, noises=self.processNoise, frame='NED', frequency=self.rate)
        Q_k = self.q0

        # set up for data collection loop
        sampleTime = time.time()
        diffTime = 0
        numSamples = 0

        # Set up data recording
        directory = "./Results"
        fileName = os.path.join(directory, str(time.time())+".csv")
        os.makedirs(directory, exist_ok=True)

        header = "unixTime,q0,q1,q2,q3,sunX,sunY,sunZ\n"
        if self.saveRes:
            print(f"files will be saved to {fileName}")
            with open(fileName, 'a') as f:
                f.write(header)
                f.write(f"{sampleTime},{Q_k[0]},{Q_k[1]},{Q_k[2]},{Q_k[3]},0,0,0\n")  

        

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
                magMeas, gyrMeas = self.collectMagGyroMeas()
            else:
                magMeas, gyrMeas = self.receiveDataFromFSW()

            # Calculate reference vectors, only every minute
            if (numSamples % 300 == 0):   # TODO: modify this condition
                magRef = self.refMagVec()

            print(f"measured sun vector: {sunMeas}")
            print(f"measured mag vector: {magMeas}")
            print(f"measured gyro rates: {gyrMeas}\n")
            print(f"starting estimation now")

            # Perform estimation!
            Q_k1 = ekf.update(q=Q_k, gyr=gyrMeas, sun=sunMeas, mag=magMeas)
            Q_k = Q_k1
            numSamples += 1

            # DEBUG
            print(f"performed ekf update. new state estimate: {Q_k1}\n")

            # Write to next row of csv file
            if self.saveRes:
                if numSamples > (self.fileRegen * self.rate):
                    fileName = os.path.join(directory, str(time.time())+".csv")
                    with open(fileName, 'a') as f:
                        f.write(header)
                    numSamples = 0
                with open(fileName, 'a') as f:
                    f.write(f"{sampleTime},{Q_k1[0]},{Q_k1[1]},{Q_k1[2]},{Q_k1[3]},{sunMeas[0]},{sunMeas[1]},{sunMeas[2]}\n")

            # Transmit data to FSW
            if (not self.testMode):
                dataToSend = np.array([Q_k1[0],Q_k1[1],Q_k1[2],Q_k1[3],sunMeas[0],sunMeas[1],sunMeas[2]], dtype='>f4')
                self.transmitDataToFSW(dataToSend)

            # Transmit data to my laptop
            message = ",".join(map(str, Q_k1)) + "\n"
            conn.sendall(message.encode())

            plotter.update(Q_k1)

            # Wait until it's time to sample again
            curTime = time.time()
            diffTime = sampleTime - curTime
            numSamples += 1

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

        return sunMeas


    # Takes in the measured sun vector as [-X, +Y, +X, +Z, -Y]
    def calcSunVec(self, sunMeas):
        plusX = sunMeas[2]
        minusX = -sunMeas[0]
        plusY = sunMeas[1]
        minusY = -sunMeas[4]
        plusZ = sunMeas[3]

        # DEBUG: PRINT
        print(f"+X: {plusX}")
        print(f"-X: {minusX}")
        print(f"+Y: {plusY}")
        print(f"-Y: {minusY}")
        print(f"+Z: {plusZ}")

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
            print("waiting for DRDY line to go high before collecting mag meas\n")
            time.sleep(0.001)
        xNorth, yEast, zDown = smbus_pni_rm3100.read_meas(self.i2cbus, self.pni_object)
        magX = xNorth
        magY = yEast
        magZ = zDown

        magMeas = np.array([magX, magY, magZ])

        gyrX = self.IMU.gyRaw
        gyrY = self.IMU.gzRaw
        gyrZ = self.IMU.gxRaw
        gyrMeas = np.array([gyrX, gyrY, gyrZ]) / self.gyroSensitivityScale

        # Cleanup
        self.pni_object.assign_poll_byte(poll_x=True, poll_y=True, poll_z=True)

        return magMeas, gyrMeas


    # Receive mag and gyro measurements from FSW
    def receiveDataFromFSW(self):
        LISTEN_IP = "127.0.0.1"
        LISTEN_PORT = 50010
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((LISTEN_IP, LISTEN_PORT))

        print(f"Listening on {LISTEN_IP}:{LISTEN_PORT}...")
        data, addr = sock.recvfrom(1024)
        print(f"Received data from: {addr}\n")
        sock.close()

        accX, accY, accZ, gyrX, gyrY, gyrZ, magX, magY, magZ= struct.unpack('!9f', data[:36])     # TODO: add gps lat, lon, alt to this and change to be 12 floats and 48 bytes

        magMeas = np.array([magX, magY, magZ])
        gyrMeas = np.array([gyrX, gyrY, gyrZ]) / self.gyroSensitivityScale

        # DEBUG
        # print(f"mag: [{magX}, {magY}, {magZ}]")
        # print(f"gryo: [{gyrX}, {gyrY}, {gyrZ}]\n")
        # print(f"gryo: [{accelX}, {accelY}, {accelZ}]\n")        
        
        return magMeas, gyrMeas

    # Transmit current state and measured sun vector to FSW
    def transmitDataToFSW(self, data):
        TARGET_IP = "192.168.0.237"
        TARGET_PORT = 50005
        ADCS_UUID = 1

        packet = struct.pack('>I', ADCS_UUID) + data.tobytes()

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.sendto(packet, (TARGET_IP, TARGET_PORT))

        print(f"Sent data to {TARGET_IP}: {packet}")
        sock.close()

    # TODO: change this to use WMM reference from AHRS
    def refMagVec(self):
        geo_mag = GeoMag()
        
        if (self.testMode):
            latitude = 42.28       # degrees North
            longitude = -83.74     # degrees East-positive
            altitude = 0.26        # km above mean sea level
        else:
            # TODO: grab from data coming from FSW
            time.sleep(0.001)

        # Calculate magnetic field
        result = geo_mag.calculate(glat=latitude, glon=longitude, alt=altitude, time=2026.95)
        magXref = result.x / 1000  # North
        magYref = result.y / 1000  # East
        magZref = result.z / 1000  # Down
        magRef = np.array((magXref, magYref, magZref))

        print(f"reference mag vector: {magXref}, {magYref}, {magZref}")

        return magRef

    # TODO
    def refSunVec(self):
        return np.array((1, 0, 0))
    

    def plot2d(self, DCMs, magTrue, true1):

        DCMs = np.zeros(np.size(Q, 1), np.size(Q, 2), np.size(Q, 3))
        for i in range(1, Q):
            DCMs[1:3, 1:3, i] = Q[i].to_DCM()

        theta = np.linspace(0.01, 2*np.pi-0.01, 50)
        trueX = np.cos(theta)
        trueY = np.sin(theta)
        trueZ = np.zeros(np.size(theta))
        true_vectors = np.column_stack((trueX, trueY, trueZ))

        measured_vectors = DCMs * np.eye(3)



        # Time vector (replace dt with your actual sampling interval)
        dt = 1
        time = np.arange(len(true_vectors)) * dt

        # Create three subplots
        fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)

        axis_labels = ['X', 'Y', 'Z']

        for i in range(3):
            axes[i].plot(
                time, true_vectors[:, i],
                label=f'True {axis_labels[i]}',
                linewidth=2
            )

            axes[i].plot(
                time, measured_vectors[:, i],
                '--',
                label=f'Measured {axis_labels[i]}',
                linewidth=1.5
            )

            axes[i].set_ylabel(f'{axis_labels[i]} Component')
            axes[i].legend(loc='upper right')
            axes[i].grid(True)

        axes[0].set_title('True vs Measured Vector Components')
        axes[2].set_xlabel('Time (s)')

        plt.tight_layout()
        plt.show()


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

    
    def initiateTCP(self):
        HOST = "127.0.0.1"
        PORT = 5000

        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((HOST, PORT))
        server.listen(1)

        print("Waiting for visualization client...")
        conn, addr = server.accept()
        print(f"Connected to {addr}")

        return conn


    def main(self):
        self.estimationLoop()
        # plot2d(Q, magTrue, self.q0)
        self.plot()



if __name__ == "__main__":
    filter = AD_ekf()
    filter.main()
