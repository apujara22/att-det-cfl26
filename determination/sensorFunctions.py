# For collecting photodiode data with PiBeanie from PhotoUnos

import time
import numpy as np

from AD7998_instructor import AD7998

def collect(rate):

    AD7998_ADDR = 0x20
    ADC = AD7998(AD7998_ADDR)

    print("Recording data for channels 2-6:")

    ADC_CH2 = 2
    ADC_CH3 = 3
    ADC_CH4 = 4
    ADC_CH5 = 5
    ADC_CH6 = 6

    interval = float(input("Enter the data collection interval in seconds: "))
    if interval < 0 or interval > 10:
        raise Exception("bro quit playing. 0 <= interval <= 10 seconds")

    print("ctrl-C to exit")
    time.sleep(0.5)

    startTime = time.time()
    diffTime = 0
    numSamples = 0

    data2 = 0
    data3 = 0
    data4 = 0
    data5 = 0
    data6 = 0

    while diffTime <= (0):                      # changed this to just collect one measurement
        rawCounts = ADC.get_data()

        rawVolts2 = (rawCounts[ADC_CH2]/4096) * 3.0
        rawVolts3 = (rawCounts[ADC_CH3]/4096) * 3.0
        rawVolts4 = (rawCounts[ADC_CH4]/4096) * 3.0
        rawVolts5 = (rawCounts[ADC_CH5]/4096) * 3.0
        rawVolts6 = (rawCounts[ADC_CH6]/4096) * 3.0

        data2 += rawVolts2
        data3 += rawVolts3
        data4 += rawVolts4
        data5 += rawVolts5
        data6 += rawVolts6

        sampleTime = time.time()
        diffTime = startTime - sampleTime
        numSamples += 1

    data2 = data2 / numSamples
    data3 = data3 / numSamples
    data4 = data4 / numSamples
    data5 = data5 / numSamples
    data6 = data6 / numSamples        

    return np.array((data2, data3, data4, data5, data6))