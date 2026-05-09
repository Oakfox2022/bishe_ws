#!/usr/bin/env python
# -*- encoding: utf-8 -*-

'''
@file          :UsbCheck.py
@Description   :四足机器人测试接口
@Date          :2025/02/28 09:53
@Autor         :Bling
@Version       :v1.0
'''

import threading
import serial
import time
import struct
import signal
import sys
import math
import os

# 通信地址定义
USB_FRAME_HEAD = bytes.fromhex("42")  # 通信序列帧头
USB_FRAME_LENMAX = 64  # 通信序列字节最长长度
USB_FRAME_LENMIN = 4  # 通信序列字节最短长度

# 通信地址
# >> 关节控制
USB_ADDR_POSE    = bytes.fromhex("01")   # 位置控制（多关节）
USB_ADDR_PD  = bytes.fromhex("02")   # 参数控制
USB_ADDR_ENABLE = bytes.fromhex("03")   # 关节指令
USB_ADDR_CLEAR  = bytes.fromhex("04")   # 关节指令
USB_ADDR_CAL    = bytes.fromhex("05")   # 关节标定
USB_ADDR_ERROR  = bytes.fromhex("06")   # 关节电机状态

# >> 系统设置
USB_ADDR_HEART  = bytes.fromhex("11")   # 系统心跳
USB_ADDR_STATUS = bytes.fromhex("12")   # 系统状态
USB_ADDR_MUSIC  = bytes.fromhex("13")   # 系统音乐
USB_ADDR_LIGHT  = bytes.fromhex("14")   # 系统灯光
USB_ADDR_RESET  = bytes.fromhex("15")   # 系统重置
USB_ADDR_REBOOT = bytes.fromhex("16")   # 系统重启

# >> 系统设置
USB_ADDR_BOOT   = bytes.fromhex("21")   # 固件升级控制
USB_ADDR_LEN    = bytes.fromhex("22")   # 固件代码长度
USB_ADDR_UPDATE = bytes.fromhex("23")   # 固件代码传输
USB_ADDR_VERSION    = bytes.fromhex("24")   # 版本号

# 机械臂关节编号
JOINT_F1 = 0  # 关节1
JOINT_F2 = 1  # 关节2
JOINT_F3 = 2  # 关节3
JOINT_B1 = 3  # 关节4
JOINT_B2 = 4  # 关节5
JOINT_B3 = 5  # 关节6
# 蜂鸣器音效
BUZZER_NONE = 0     # 无
BUZZER_OK = 1       # 确认/OK
BUZZER_WARN = 2     # 报警/Warnning
BUZZER_OVER = 3     # 完成/Finish
BUZZER_TIP = 4      # 提示/Ding
BUZZER_START = 5    # 开机/Systemstart

# 关节电机参数
LEG_PARAM_PMIN = -math.pi * 4  # 关节电机最小角度：rad
LEG_PARAM_PMAX = math.pi * 4    # 关节电机最大角度：rad

LEG_PARAM_VMIN = -20.0          # 关节电机最小速度：rad/s
LEG_PARAM_VMAX = 20.0          # 关节电机最大速度：rad/s

LEG_PARAM_TMIN = -60.0          # 关节电机最小力矩：N*m
LEG_PARAM_TMAX = 60.0           # 关节电机最大力矩：N*m

class Leaper:
    """
    机械臂参数
    """
    

    def __init__(self):
        self.joint = [0] * 6  # 关节电机信息
        for i in range(6):
            self.joint[i] = self.Joint()  # 关节电机信息

    class Joint:
        """
        关节电机信息
        """

        def __init__(self):
            self.position = 0.0  # 位置信息：rad
            self.velocity = 0.0  # 速度信息：rad/s
            self.torque = 0.0    # 力矩信息：N*m or %
            self.KP = 5.0        # 位置增益
            self.KD = 1.0        # 速度增益

class Uart:
    """
    定义串口通信类
    """
    # 初始化串口

    def __init__(self, port):
        self.port = port  # 串口名称
        self.baudRate = 115200  # 波特率
        self.serial = None  # 初始化串口对象
        self.thread = None  # 串口线程
        self.running = False  # 串口是否运行

        self.booting = False  # 是否在升级
        self.bootEnable = False  # 是否允许升级

        self.recStart = False  # 数据接收开始标志
        self.recIndex = 0  # 接收序列号
        self.len = 0  # 帧长
        self.recBuff = [0] * USB_FRAME_LENMAX  # 临时接收数据区
        self.timeHart = time.time()  # 记录心跳信号发送时间：s(float)
        self.connect = False  # 通信连接标志
        self.timeDrop = time.time()  # 记录通信掉线时间
        self.leaper = Leaper()  # 初始化机械臂参数

    # 开启串口通信接收子线程
    def start(self):
        self.serial = serial.Serial(
            self.port,
            int(self.baudRate),
            timeout=1,
            parity=serial.PARITY_NONE,
            stopbits=1,
        )
        # 创建子线程并启动
        self.thread = threading.Thread(target=self.serialThread)
        self.running = True
        print("[Info] uart receive thread start!")
        self.thread.start()

    # 停止进程
    def stop(self, signum, frame):
        # 停止子线程
        self.running = False
        self.thread.join()
        # iapThread.join()
        # 关闭串口
        if self.serial:
            self.serial.close()
        print("[Info] uart thread closed!")
        sys.exit()

    def serialThread(self):
        """
        串口接收多线程
        """
        # 判断串口是否运行
        while self.running:
            # 判断串口是否可读
            if self.serial.in_waiting > 0:
                data = self.serial.read(1)
                self.receiveHandle(data)

    def float2Uint(self, data, min, max):
        """
        将浮点数转换为uint16_t数组
        """
        temp = (data - min)*(65535/(max - min));
        if temp < 0:
            temp = 0
        elif temp > 65535:
            temp = 65535
        return (int)(temp)
    
    def uint2Float(self, data, min, max):
        """
        将uint16_t数组转换为浮点数
        """
        return (data/65535)*(max - min) + min

    def receiveHandle(self, data):
        """
        串口接收数据,协议校验
        """
        # 判断串口是否运行
        if self.running == False:
            return
        
        # 如果接收到的字节是帧头且串口没有开始接收
        if data == USB_FRAME_HEAD and not self.recStart:
            self.recStart = True
            self.recBuff[0] = data
            self.recBuff[2] = USB_FRAME_LENMIN
            self.recIndex = 1
        elif self.recIndex == 2:
            self.recBuff[2] = data
            self.recIndex += 1
            self.len = int.from_bytes(data, byteorder="big", signed=False)
            if self.len > USB_FRAME_LENMAX or self.len < USB_FRAME_LENMIN:  # 判断帧长是否合理
                self.recBuff[2] = USB_FRAME_LENMIN
                self.recIndex = 0
                self.recStart = False
        elif self.recStart and self.recIndex < USB_FRAME_LENMAX:  # 连续接收数据帧
            if data == USB_FRAME_HEAD and self.recIndex == 1:
                self.recIndex = 1
            else:
                self.recBuff[self.recIndex] = data
                self.recIndex += 1

        if (
            self.recIndex >= USB_FRAME_LENMAX or self.recIndex >= self.len
        ) and self.recIndex > USB_FRAME_LENMIN:
            check = int(0)  # 数据校验

            for i in range(self.len - 1):  # 校验和（Byte）
                check += int.from_bytes(self.recBuff[i], byteorder="big", signed=False)

            check = int(check % 256)
            if check == int.from_bytes(
                self.recBuff[self.len - 1], byteorder="big", signed=False
            ):  # 数据校验
                self.recIndex = 0
                self.recStart = False
                self.recLength = USB_FRAME_LENMAX
                self.timeDrop = time.time()  # 刷新通信掉线时间
                self.connect = True  # 通信连接成功标志
                self.transDataFrame()  # 接收成功，数据回响
    """
    串口通信帧数据解析,C语言与Python转换标准:
    ----------------------------------------------------------------
    字符    C类型	                Python类型	           标准大小
    x	    填充字节	            无对应值	             []3
    c	    char	                长度为1的bytes	         1
    b	    signed char	            integer	                1
    B	    unsigned char	        integer	                1
    ?	    _Bool	                bool	                1
    h	    short	                integer	                2
    H	    unsigned char	        integer	                2
    i	    int	                    integer	                4
    I	    unsigned int	        integer	                4
    l	    long	                integer	                4
    L	    unsigned long	        integer	                4
    q	    long long	            nteger	                8
    Q	    unsigned long long      integer	                8
    n	    ssize_t	                integer	                []4
    N	    size_t	                integer	                []4
    e	    []5	                    float	                2
    f	    float	                float	                4
    d	    double	                float	                8
    s	    char[]	                bytes	                []6
    p	    char[]	                bytes	                []7
    P	    void*	                integer	                []8
    -----------------------------------------------------------------
    """

    def transDataFrame(self):
        """
        通信协议解析
        """
        if self.recBuff[1] == USB_ADDR_POSE:   # 关节位置信息
            for i in range(6):
                tempByte = (int)(struct.unpack("H", self.recBuff[i*6 + 3] + self.recBuff[i*6 + 4], )[0])  # 关节位置信息
                self.leaper.joint[i].position = self.uint2Float(tempByte, LEG_PARAM_PMIN, LEG_PARAM_PMAX)  # 关节位置信息
                tempByte = (int)(struct.unpack("H", self.recBuff[i*6 + 5] + self.recBuff[i*6 + 6], )[0])  # 关节速度信息
                self.leaper.joint[i].velocity = self.uint2Float(tempByte, LEG_PARAM_VMIN, LEG_PARAM_VMAX)  # 关节速度信息
                tempByte = (int)(struct.unpack("H", self.recBuff[i*6 + 7] + self.recBuff[i*6 + 8], )[0])  # 关节力矩信息
                self.leaper.joint[i].torque = self.uint2Float(tempByte, LEG_PARAM_TMIN, LEG_PARAM_TMAX)  # 关节力矩信息
        
        elif self.recBuff[1] == USB_ADDR_BOOT and self.recBuff[3] == bytes([1]):  # 开始传输
            self.booting = True

        elif self.recBuff[1] == USB_ADDR_BOOT and self.recBuff[3] == bytes([0x02]):  # 停止传输
            self.booting = False
            iapThread.join()
        
        elif self.recBuff[1] == USB_ADDR_BOOT and self.recBuff[3] == bytes([0x04]):  # 询问长度
            if self.bootEnable and bootBufferLen > 0:
                self.setBootLength(bootBufferLen)
            else:
                self.setBootLength(0)


    def transmitFrame(self, addr, data):
        """
        串口发送帧数据转换
        addr: 通信地址
        data: 数据流
        """
        # 判断串口是否运行
        if self.running == False:
            return

        if data == None:
            frame = (
                USB_FRAME_HEAD  # 帧头
                + addr  # 地址
                + (4).to_bytes(1, byteorder="little", signed=False))  # 帧长
        elif len(data) > 0:
            frame = (
                USB_FRAME_HEAD  # 帧头
                + addr  # 地址
                + (len(data) + 4).to_bytes(1,
                                           byteorder="little", signed=False)  # 帧长
                + data  # 数据
            )

        check = int(0)
        for i in frame:
            check += i
            check = int(check % 256)
        frame = frame + check.to_bytes(1, byteorder="little", signed=False)
        self.serial.write(frame + bytes.fromhex("00"))

    def setBuzzerAudio(self, audio):
        """
        蜂鸣器音效设置
        audio=0: 静音
        audio=1: 确认/OK
        audio=2: 报警/Warnning
        audio=3: 完成/Finish
        audio=4: 提示/Ding
        audio=5: 开机/Systemstart
        """
        if  audio > 5:
            print("[Error] 蜂鸣器音效设置错误,请选择1~5种模式!")
            return
        self.transmitFrame(USB_ADDR_MUSIC, struct.pack("<B", audio))

    def setRgbLight(self, light):
        """
        灯效设置
        light=0: 关闭RGB灯/OFF
        light=1: 绿灯闪烁/START
        light=2: 绿灯常亮/TASK
        light=3: 黄灯常亮/WARNNING
        light=4: 红灯闪烁/ERROR
        """
        if  light > 4:
            print("[Error] 灯效设置错误,请选择1~4种模式!")
            return
        self.transmitFrame(USB_ADDR_LIGHT, struct.pack("<B", light))

    def setJointsEnable(self,joint,enable):
        """
        设置机械臂关节使能
        joint: 关节编号(至下而上1~6),其他值为控制全部机械臂关节
        enable: True/False
        """
        stream = struct.pack("<B", joint) + struct.pack("<B", enable)
        self.transmitFrame(USB_ADDR_CAL, stream)


### 机械臂关节设置
    # 全关节使能
    def jointEnable(self):
        stream = struct.pack("<B", 8) + struct.pack("<B", 1)
        self.transmitFrame(USB_ADDR_ENABLE, stream)

    # 全关节失能
    def jointDisable(self):
        stream = struct.pack("<B", 8) + struct.pack("<B", 2)
        self.transmitFrame(USB_ADDR_ENABLE, stream)

    # 全关节清除错误
    def jointClear(self):
        stream = struct.pack("<B", 8)
        self.transmitFrame(USB_ADDR_CLEAR, stream)

    # 全关节标定
    def setCalibrateAll(self):
        stream = struct.pack("<B", 8) + struct.pack("<B", 2)
        self.transmitFrame(USB_ADDR_CAL, stream)

    # 单关节标定
    def setCalibrate(self,joint):
        stream = struct.pack("<B", joint) + struct.pack("<B", 2)
        self.transmitFrame(USB_ADDR_CAL, stream)


    def setPosition(self):
        """
        设置机械臂多关节角度
        """
        stream = bytes()
        for i in range(6):
            tempByte = self.float2Uint(self.leaper.joint[i].position, LEG_PARAM_PMIN, LEG_PARAM_PMAX)
            stream = stream + struct.pack("<h", tempByte)
            tempByte = self.float2Uint(self.leaper.joint[i].position, LEG_PARAM_PMIN, LEG_PARAM_PMAX)
            stream = stream + struct.pack("<h", tempByte)
            tempByte = self.float2Uint(self.leaper.joint[i].position, LEG_PARAM_PMIN, LEG_PARAM_PMAX)
            stream = stream + struct.pack("<h", tempByte)

        self.transmitFrame(USB_ADDR_POSE, stream)


### 机械臂系统控制
    def transmitSysHeart(self):
        """
        发送系统心跳(下位机掉线检测时间3s, 掉线后不主动上传数据)
        """
        thisTime = time.time()  # 获取系统时间：s(float)
        if thisTime - self.timeHart > 0.5:  # 自动0.5s发送一次心跳信号
            self.transmitFrame(USB_ADDR_HEART, None)
            self.timeHart = thisTime

        if thisTime - self.timeDrop > 3:  # 3s掉线检测
            self.connect = False

    def systemReset(self):
        """
        系统复位(灯光等外设复位)
        """
        self.transmitFrame(USB_ADDR_RESET, None)

    def systemReboot(self):
        """
        系统重启
        """
        self.transmitFrame(USB_ADDR_REBOOT, None)


### 机械臂在线升级控制

    def setBootLength(self,len):
        """
        发送固件数据长度
        """
        stream = struct.pack("<I", len)
        self.transmitFrame(USB_ADDR_LEN, stream)

    def setBootCrtl(self,crtl):
        """
        发送固件控制指令
        """
        stream = struct.pack("<B", crtl)
        self.transmitFrame(USB_ADDR_BOOT, stream)

    def setBootCode(self,data,len):
        """
        发送固件数据长度
        """
        stream = struct.pack("<B", len)
        for i in range(0, 20):
            stream = stream + struct.pack("<B", data[i])
        self.transmitFrame(USB_ADDR_UPDATE, stream)


    def iapThread(self, bootBuffer, bootBufferLen):
        """
        在线升级多线程
        """
        index = 0
        indexTemp = 0 
        bootData = [0] * 20
        
        print("[Info] 等待回复开始指令!!! ")
        # 判断是否处于正在在线升级过程中
        while not self.booting and self.bootEnable:
            time.sleep(0.1)
        while index < bootBufferLen and self.bootEnable:
            if index + 20 > bootBufferLen:  # 判断为最后一组数据
                len = bootBufferLen - index
                for i in range(0, len):
                    bootData[i] = bootBuffer[index + i]
                self.setBootCode(bootData, len)
                index += len
            else:                           
                for i in range(0, 20):
                    bootData[i] = bootBuffer[index + i]
                self.setBootCode(bootData, 20)
                indexTemp += 20
                index += 20
                if indexTemp > 4096:
                    self.booting = False
                    indexTemp = 0
                    while not self.booting and self.bootEnable:
                        time.sleep(0.1)

            # 以进度条的形式显示升级进度
            print("\r", end="")
            print("进度: {}%: ".format(index * 100 // bootBufferLen), chr(9608) * (index * 100 // bootBufferLen // 2), end="")
            sys.stdout.flush()
        print("\r\n在线升级结束")
        self.bootEnable = False
        self.booting = False
        self.setBootCrtl(3)
        time.sleep(1)


if __name__ == "__main__":
    """
    串口通信测试
    """
    # 串口通信
    uart = Uart("/dev/ttyRight")
    uart.start()
    signal.signal(signal.SIGINT, uart.stop)  # 定义软件退出信号量

    # 如果有main的参数中有*.bin文件，则进行升级
    if len(sys.argv) > 1:
        if os.path.exists(sys.argv[1]):
            print("[Info] 进入在线升级控制!!! ")
            print("[Info] 等待读取文件!!! ")
            bootBuffer = open(sys.argv[1], "rb").read()
            bootBufferLen = len(bootBuffer)
            print("[Info] 等待系统重启!!! ")
            uart.systemReboot()
            time.sleep(0.5)
            print("[Info] 发送代码长度!!! ")
            uart.setBootLength(bootBufferLen)
            uart.bootEnable = True
            uart.booting = False
            print("[Info] 开启线程 ")
            iapThread = threading.Thread(target=uart.iapThread, args=(bootBuffer, bootBufferLen))
            iapThread.start()

            while uart.bootEnable:
                time.sleep(0.1)

    while uart.running:
        user_input = input("请输入内容: 1:标定, 2使能, 3失能, 4,复位,  5清除错误, 6.实时数据, 7.正弦化测试,8.蜂鸣器测试， 9.RGB灯测试\n")
        print("你输入的内容是：", user_input)

        if user_input == '1':
            double_input = input("请输入标定关节:1.前腿, 2.后腿, 3.全部关节 ")
            if double_input == '1':
                print("你输入的关节是：前腿")
                for i in range(3):
                    uart.setCalibrate(i)
                    time.sleep(0.5)
                print("前腿标定完成")
            elif double_input == '2':
                print("你输入的关节是：后腿")
                for i in range(3):
                    uart.setCalibrate(i+3)
                    time.sleep(0.5) 
                print("后腿标定完成")
            elif double_input == '3':
                print("你输入的关节是：全部关节")
                uart.setCalibrateAll()
                time.sleep(1)
                print("标定完成")
            else:
                print("输入错误")
            
        elif user_input == '2':
            uart.jointEnable()
        elif user_input == '3':
            uart.jointDisable()
        elif user_input == '4':
            for i in range(6):
                uart.leaper.joint[i].position = 0
            uart.setPosition()            
        elif user_input == '5':
            uart.jointClear()
        elif user_input == '6':
            while True:
                uart.transmitSysHeart()
                print("[Info] 实时数据: ", end="")
                for i in range(0,6):
                    print("{:.3f}  ".format(uart.leaper.joint[i].position), end="")
                print("\r\n")
                time.sleep(0.3)
        elif user_input == '7':
            double_input = input("请输入关节号: ")
            time_step = 0
            if double_input == '1':
                print("你输入的关节是：前侧关节")
                while True:
                    uart.leaper.joint[0].position = 0.3*math.sin(2*math.pi*time_step)
                    uart.setPosition()
                    time.sleep(0.1)
                    time_step += 1
            elif double_input == '2':
                print("你输入的关节是：前髋关节")
                while True:
                    uart.leaper.joint[1].position = 0.3*math.sin(2*math.pi*time_step)
                    uart.setPosition()
                    time.sleep(0.1)
                    time_step += 1
            elif double_input == '3':
                print("你输入的关节是：前膝关节")
                while True:
                    uart.leaper.joint[2].position = 0.3*math.sin(2*math.pi*time_step)
                    uart.setPosition()
                    time.sleep(0.1)
                    time_step += 1
            elif double_input == '4':
                print("你输入的关节是：后侧关节")
                while True:
                    uart.leaper.joint[3].position = 0.3*math.sin(2*math.pi*time_step)
                    uart.setPosition()
                    time.sleep(0.1)
                    time_step += 1
            elif double_input == '5':
                print("你输入的关节是：后髋关节")
                while True:
                    uart.leaper.joint[4].position = 0.3*math.sin(2*math.pi*time_step)
                    uart.setPosition()
                    time.sleep(0.1)
                    time_step += 1
            elif double_input == '6':
                print("你输入的关节是：后膝关节")
                while True:
                    uart.leaper.joint[5].position = 0.3*math.sin(2*math.pi*time_step)
                    uart.setPosition()
                    time.sleep(0.1)
                    time_step += 1
        elif user_input == '8':     # 蜂鸣器测试
            for i in range(6):
                uart.setBuzzerAudio(i)
                time.sleep(1)
        elif user_input == '9':     # RGB测试
            for i in range(5):
                uart.setRgbLight(i)
                time.sleep(1)
            uart.setRgbLight(2)
        else:
            print("输入错误，请重新输入")
            continue
