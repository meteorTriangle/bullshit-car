import serial
import time
import sched


# --- 根據您的 Pi 進行修改 ---
SERIAL_PORT = '/dev/ttyUSB0'  # 如果不行，試試看 '/dev/ttyACM0'
BAUD_RATE = 115200
# --------------------------

def BCC_checksum(data: bytes) -> int:
    """計算 BCC 校驗和"""
    checksum = 0
    for byte in data:
        checksum ^= byte
    return checksum

class ominiBot:
    def __init__(self,
                     port = '/dev/ttyUSB1',
                     baud = 115200):
            self.ser = serial.Serial(port, baud, timeout=1)
            time.sleep(2)  # 等待序列埠穩定
            if self.ser.is_open:
                print(f"成功連接到 {port}")
            self.sysConfig(0b1001, 0b0011, 7199, 1, 165)
            self.carConfig(110, 110, 55, 60)
            self.pidConfig(300, 10.5, 0, 80, 10.5)
            self.forceStop()
            print("初始化完成。")
    def sysConfig(self, motorDir, encoderDir, motorPwmMax, motorPwmMin, encoderPpr):
        if(not (1 <= motorPwmMin < motorPwmMax <= 7199) or
           encoderPpr <= 0 or encoderPpr > 65535):
            raise ValueError("參數無效")
        data = bytearray()
        data += "{".encode('utf-8')
        data += "#".encode('utf-8')
        data += motorDir.to_bytes(1, 'big')
        data += (encoderDir.to_bytes(1, 'big'))
        data += (motorPwmMax.to_bytes(2, 'big'))
        data += (motorPwmMin.to_bytes(2, 'big'))
        data += (encoderPpr.to_bytes(2, 'big'))
        data += ((0).to_bytes(2, 'big'))  # 預留位元組
        bcc = self.__calculate_bcc(data)  # 計算 BCC，排除起始字元
        data += (bcc.to_bytes(1, 'big'))
        data += ("}".encode('utf-8'))
        self.ser.write(data)
        time.sleep(0.1)  # 等待設定生效
    
    def carConfig(self, wheelDistance, axleDistance, motorGearRatio, wheelDiameter):
        if(wheelDistance <= 0 or axleDistance <= 0 or
           motorGearRatio <= 0 or wheelDiameter <= 0):
            raise ValueError("參數無效")
        data = bytearray()
        data += ("{".encode('utf-8'))
        data += ("$".encode('utf-8'))
        data += (wheelDistance.to_bytes(2, 'big'))
        data += (axleDistance.to_bytes(2, 'big'))
        data += (motorGearRatio.to_bytes(2, 'big'))
        data += (wheelDiameter.to_bytes(2, 'big'))
        data += ((0).to_bytes(2, 'big'))  # 預留位元組
        bcc = self.__calculate_bcc(data)  # 計算 BCC，排除起始字元
        data += (bcc.to_bytes(1, 'big'))
        data += ("}".encode('utf-8'))
        self.ser.write(data)
        time.sleep(0.1)  # 等待設定生效
        
    def pidConfig(self, pos_kp, pos_ki, pos_kd, vel_kp, vel_ki):
        data = bytearray()
        data += ("{".encode('utf-8'))
        data += ("@".encode('utf-8'))
        data += (int(pos_kp*100).to_bytes(2, 'big', signed=True))
        data += (int(pos_ki*100).to_bytes(2, 'big', signed=True))
        data += (int(pos_kd*100).to_bytes(2, 'big', signed=True))
        data += (int(vel_kp*100).to_bytes(2, 'big', signed=True))
        data += (int(vel_ki*100).to_bytes(2, 'big', signed=True))
        bcc = self.__calculate_bcc(data)  # 計算 BCC，排除起始字元
        data += (bcc.to_bytes(1, 'big'))
        data += ("}".encode('utf-8'))
        self.ser.write(data)
        time.sleep(0.1)  # 等待設定生效
    def forceStop(self):
        data = bytearray()
        data += ("{".encode('utf-8'))
        data += ("&".encode('utf-8'))
        data += ((0).to_bytes(1, 'big'))
        data += ((0x05).to_bytes(1, 'big'))
        data += ((0).to_bytes(8, 'big'))
        bcc = self.__calculate_bcc(data)  # 計算 BCC，排除起始字元
        data += (bcc.to_bytes(1, 'big'))
        data += ("}".encode('utf-8'))
        print("強制停止指令發送中...")
        print(data.hex())
        self.ser.write(data)
        # time.sleep(0.1)  # 等待設定生效
    def motorSpeedSet(self, m1Speed, m2Speed, m3Speed, m4Speed):
        data = bytearray()
        data += ("{".encode('utf-8'))
        data += ("&".encode('utf-8'))
        data += ((2).to_bytes(1, 'big'))
        data += ((0x04).to_bytes(1, 'big'))
        data += (m1Speed.to_bytes(2, 'big', signed=True))
        data += (m2Speed.to_bytes(2, 'big', signed=True))
        data += (m3Speed.to_bytes(2, 'big', signed=True))
        data += (m4Speed.to_bytes(2, 'big', signed=True))
        bcc = self.__calculate_bcc(data)  # 計算 BCC，排除起始字元
        data += (bcc.to_bytes(1, 'big'))
        data += ("}".encode('utf-8'))
        self.ser.write(data)
        # time.sleep(0.1)  # 等待設定生效
    def carSpeedSet(self, xSpeed, ySpeed, angularSpeed):
        data = bytearray()
        data += ("{".encode('utf-8'))
        data += ("%".encode('utf-8'))
        data += ((2).to_bytes(1, 'big'))
        data += ((0x04).to_bytes(1, 'big'))
        data += (xSpeed.to_bytes(2, 'big', signed=True))
        data += (ySpeed.to_bytes(2, 'big', signed=True))
        data += (angularSpeed.to_bytes(2, 'big', signed=True))
        data += ((0).to_bytes(2, 'big'))  # 預留位元組
        bcc = self.__calculate_bcc(data)  # 計算 BCC，排除起始字元
        data += (bcc.to_bytes(1, 'big'))
        data += ("}".encode('utf-8'))
        self.ser.write(data)
        # time.sleep(0.1)  # 等待設定生效
    def carPosSet(self, xPos, yPos, angularPos):
        data = bytearray()
        data += ("{".encode('utf-8'))
        data += ("%".encode('utf-8'))
        data += ((1).to_bytes(1, 'big'))
        data += ((0x04).to_bytes(1, 'big'))
        data += (xPos.to_bytes(2, 'big', signed=True))
        data += (yPos.to_bytes(2, 'big', signed=True))
        data += (angularPos.to_bytes(2, 'big', signed=True))
        data += ((0).to_bytes(2, 'big'))  # 預留位元組
        bcc = self.__calculate_bcc(data)  # 計算 BCC，排除起始字元
        data += (bcc.to_bytes(1, 'big'))
        data += ("}".encode('utf-8'))
        self.ser.write(data)
        # time.sleep(0.1)  # 等待設定生效
    def __calculate_bcc(self, data):
        bcc = 0
        for byte in data:
            bcc ^= byte
        return bcc
        
        
if __name__ == "__main__":
    def task(t):
        print("執行排程任務{:f}.".format(time.time()))
        rel = speed_curve(t)
        while time.time() - t < 0.004:
            pass
        if(rel != 0):
            task(time.time())
        else:
            return
    T = 0.0
    def speed_curve(t):
        global T
        if T == 0:
            T = t
            return 1
        else:
            dt = t - T
            if dt <= 1:
                msp = int(200 * dt)
            elif dt <= 1.5:
                msp = 200
            elif dt <= 2.5:
                msp = int(200 - 200 * (dt - 1.5))
            else:
                msp = 0
                return 0
            bot.motorSpeedSet(msp, msp, msp, msp)
            return 1
    bot = ominiBot(port=SERIAL_PORT, baud=BAUD_RATE)
    time.sleep(1)
    task(time.time())
    bot.forceStop()
    print("測試完成。")


