# For collecting photodiode data with PiBeanie from PhotoUnos

import time
import numpy as np

from AD7998_driver import AD7998

def collect(rate):

    AD7998_ADDR = 0x20
    ADC = AD7998(AD7998_ADDR)

    print("Recording data for channels 2-7:")

    ADC_CH2 = 2
    ADC_CH3 = 3
    ADC_CH4 = 4
    ADC_CH5 = 5
    ADC_CH6 = 6
    ADC_CH7 = 7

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

    while (1):                      # changed this to just collect one measurement
        rawCounts = ADC.get_data()

        data2 = (rawCounts[ADC_CH2]/4096) * 3.0
        data3 = (rawCounts[ADC_CH3]/4096) * 3.0
        data4 = (rawCounts[ADC_CH4]/4096) * 3.0
        data5 = (rawCounts[ADC_CH5]/4096) * 3.0
        data6 = (rawCounts[ADC_CH6]/4096) * 3.0
        data7 = (rawCounts[ADC_CH7]/4096) * 3.0

        print(f"sample {numSamples}:\t\t{data2}\t{data3}\t{data4}\t{data5}\t{data6}\t{data7} V") 

        sampleTime = time.time()
        diffTime = startTime - sampleTime
        numSamples += 1     

        time.sleep(1/rate)

    return np.array((data2, data3, data4, data5, data6))

def main():
    collect(1)


if __name__ == "__main__":
    main()
