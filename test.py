import machine
import time

class BMP280_SPI:
    def __init__(self, spi, cs):
        self.spi = spi
        self.cs = cs
        self.cs.value(1)
        self.t_fine = 0
        self.dig_T1 = 0
        self.dig_T2 = 0
        self.dig_T3 = 0
        self.dig_P1 = 0
        self.dig_P2 = 0
        self.dig_P3 = 0
        self.dig_P4 = 0
        self.dig_P5 = 0
        self.dig_P6 = 0
        self.dig_P7 = 0
        self.dig_P8 = 0
        self.dig_P9 = 0
        self._read_calibration()
        self._write_register(0xF5, 0x00)
        self.set_mode()

    def _read_register(self, register, length):
        self.cs.value(0)
        self.spi.write(bytes([register | 0x80]))
        data = bytearray(length)
        self.spi.readinto(data)
        self.cs.value(1)
        return data

    def _write_register(self, register, value):
        self.cs.value(0)
        self.spi.write(bytes([register & 0x7F, value]))
        self.cs.value(1)

    def _read_u16(self, reg):
        data = self._read_register(reg, 2)
        return (data[1] << 8) | data[0]

    def _read_s16(self, reg):
        val = self._read_u16(reg)
        if val > 32767:
            val -= 65536
        return val

    def _read_calibration(self):
        self.dig_T1 = self._read_u16(0x88)
        self.dig_T2 = self._read_s16(0x8A)
        self.dig_T3 = self._read_s16(0x8C)
        self.dig_P1 = self._read_u16(0x8E)
        self.dig_P2 = self._read_s16(0x90)
        self.dig_P3 = self._read_s16(0x92)
        self.dig_P4 = self._read_s16(0x94)
        self.dig_P5 = self._read_s16(0x96)
        self.dig_P6 = self._read_s16(0x98)
        self.dig_P7 = self._read_s16(0x9A)
        self.dig_P8 = self._read_s16(0x9C)
        self.dig_P9 = self._read_s16(0x9E)

    def set_mode(self, mode=0b11, osrs_t=0b101, osrs_p=0b101):
        ctrl_meas = (osrs_t << 5) | (osrs_p << 2) | mode
        self._write_register(0xF4, ctrl_meas)

    def _get_raw_data(self):
        data = self._read_register(0xF7, 6)
        adc_P = (data[0] << 12) | (data[1] << 4) | (data[2] >> 4)
        adc_T = (data[3] << 12) | (data[4] << 4) | (data[5] >> 4)
        return adc_T, adc_P

    def get_temperature(self):
        adc_T, _ = self._get_raw_data()
        var1 = (((adc_T >> 3) - (self.dig_T1 << 1)) * self.dig_T2) >> 11
        var2 = (((((adc_T >> 4) - self.dig_T1) * ((adc_T >> 4) - self.dig_T1)) >> 12) * self.dig_T3) >> 14
        self.t_fine = var1 + var2
        T = (self.t_fine * 5 + 128) >> 8
        return T / 100

    def get_pressure(self):
        _, adc_P = self._get_raw_data()
        var1 = self.t_fine - 128000
        var2 = var1 * var1 * self.dig_P6
        var2 = var2 + ((var1 * self.dig_P5) << 17)
        var2 = var2 + (self.dig_P4 << 35)
        var1 = ((var1 * var1 * self.dig_P3) >> 8) + ((var1 * self.dig_P2) << 12)
        var1 = (((1 << 47) + var1) * self.dig_P1) >> 33
        if var1 == 0:
            return 0
        p = 1048576 - adc_P
        p = (((p << 31) - var2) * 3125) // var1
        var1 = (self.dig_P9 * (p >> 13) * (p >> 13)) >> 25
        var2 = (self.dig_P8 * p) >> 19
        p = ((p + var1 + var2) >> 8) + (self.dig_P7 << 4)
        return p / 25600  # hPa

spi = machine.SPI(1, baudrate=100000, polarity=0, phase=0, sck=machine.Pin(8), mosi=machine.Pin(10), miso=machine.Pin(9))
cs = machine.Pin(5, machine.Pin.OUT)
bmp = BMP280_SPI(spi, cs)

while True:
    temp = bmp.get_temperature()
    press = bmp.get_pressure()
    print(f"Temperature: {temp:.2f} C, Pressure: {press:.2f} hPa")
    time.sleep(1)

