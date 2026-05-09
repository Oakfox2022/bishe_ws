#!/usr/bin/env python
# -*- encoding: utf-8 -*-
'''
@file          :upboot.py
@Description   :固件升级程序
@Date          :2025/05/21 16:41:45
@Autor         :Leo
@Version       :v1.0
'''

import threading
import serial
import time
import struct
import signal
import sys
import os
import glob

# 通信帧头定义
USB_FRAME_HEAD = bytes.fromhex("42")  # 通信序列帧头
USB_FRAME_LENMAX = 40  # 通信序列字节最长长度
USB_FRAME_LENMIN = 4  # 通信序列字节最短长度

# 通信地址定义
USB_ADDR_REBOOT = bytes([77])   # 系统重启
USB_ADDR_BOOT_CRTL = bytes([33])    # BOOT升级控制 1:开始传输/继续传输 2：停止传输 3：传输完成
USB_ADDR_BOOT_LEN = bytes([34])     # 代码长度
USB_ADDR_BOOT_CODE = bytes([35])    # 写入升级源码
USB_ADDR_BOOT_VER = bytes([36])     # 获取版本号


class Uart:
    """
    定义串口通信类
    """
    # 初始化串口

    def __init__(self, port):
        self.port = port  # 串口名称
        self.baudRate = 115200  # 波特率
        self.serial = None  # 初始化串口对象
        self.threadRec = None  # 串口线程
        self.threadBoot = None  # 固件升级线程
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
        self.threadRec = threading.Thread(target=self.serialThread)
        self.running = True
        self.threadRec.start()

    # 停止进程
    def stop(self, signum, frame):
        print("[Info] 停止请求已收到，准备退出...")
        self.running = False
        if self.threadRec and self.threadRec.is_alive():
            self.threadRec.join()
        if self.threadBoot and self.threadBoot.is_alive():
            self.threadBoot.join()
        if self.serial:
            self.serial.close()
        print("[Info] 串口已关闭!")
        sys.exit(0)  # 确保程序退出

    def serialThread(self):
        """
        串口接收多线程
        """
        # 判断串口是否运行
        while self.running:
            # 判断串口是否可读
            if self.serial.in_waiting > 0:
                # 修改点1：读取全部可用数据
                data = self.serial.read(self.serial.in_waiting)
                self.receiveHandle(data)
                # print("[Info] 接收数据块: ", data.hex())

    def receiveHandle(self, data):
        """
        串口接收数据,协议校验
        """
        # 修改点2：逐字节处理接收数据
        for byte in data:
            byte = bytes([byte])  # 将整数转换为字节格式
            # 调试输出（测试时可取消注释）
            # print(f"[Debug] Processing byte: {byte.hex()}")
            
            if self.running == False:
                return
            # 如果接收到的字节是帧头且串口没有开始接收
            if byte == USB_FRAME_HEAD and not self.recStart:
                self.recStart = True
                self.recBuff[0] = byte
                self.recIndex = 1
                self.recBuff[2] = bytes([USB_FRAME_LENMIN])  # 初始化最小帧长
            elif self.recStart:
                if self.recIndex == 2:  # 处理长度字节
                    # 修改点3：修正字节序为little
                    self.len = int.from_bytes(byte, byteorder="little", signed=False)
                    if USB_FRAME_LENMIN <= self.len <= USB_FRAME_LENMAX:
                        self.recBuff[2] = byte
                        self.recIndex += 1
                    else:  # 非法长度重置接收
                        self.recStart = False
                        self.recIndex = 0
                elif self.recIndex < USB_FRAME_LENMAX:
                    self.recBuff[self.recIndex] = byte
                    self.recIndex += 1

                # 完成帧接收校验
                if self.recIndex >= self.len and self.recIndex >= USB_FRAME_LENMIN:
                    check = sum(int.from_bytes(b, 'big') for b in self.recBuff[:self.len-1]) % 256
                    if check == int.from_bytes(self.recBuff[self.len-1], 'big'):
                        self.transDataFrame()  # 协议解析
                    # 重置接收状态
                    self.recStart = False
                    self.recIndex = 0
                    self.recLength = USB_FRAME_LENMAX
                    self.timeDrop = time.time()  # 刷新通信掉线时间
                    self.connect = True  # 通信连接成功标志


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
        if self.recBuff[1] == USB_ADDR_BOOT_CRTL and self.recBuff[3] == bytes([1]):  # 开始传输
            self.booting = True

        elif self.recBuff[1] == USB_ADDR_BOOT_CRTL and self.recBuff[3] == bytes([0x02]):  # 停止传输
            self.booting = False
            self.threadBoot.join()
        
        elif self.recBuff[1] == USB_ADDR_BOOT_CRTL and self.recBuff[3] == bytes([0x04]):  # 询问长度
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


    def systemReboot(self):
        """
        系统重启
        """
        self.transmitFrame(USB_ADDR_REBOOT, None)


    def setBootLength(self,len):
        """
        发送固件数据长度
        """
        stream = struct.pack("<I", len)
        self.transmitFrame(USB_ADDR_BOOT_LEN, stream)

    def setBootCrtl(self,crtl):
        """
        发送固件控制指令
        """
        stream = struct.pack("<B", crtl)
        self.transmitFrame(USB_ADDR_BOOT_CRTL, stream)

    def setBootCode(self,data,len):
        """
        发送固件数据长度
        """
        stream = struct.pack("<B", len)
        for i in range(0, 20):
            stream = stream + struct.pack("<B", data[i])
        self.transmitFrame(USB_ADDR_BOOT_CODE, stream)


    def iapThread(self, bootBuffer, bootBufferLen):
        """
        在线升级多线程
        """
        index = 0
        indexTemp = 0 
        bootData = [0] * 20
        
        print("[Info] 等待设备响应... ")
        # 判断是否处于正在在线升级过程中
        while not self.booting and self.bootEnable and self.running:
            time.sleep(0.1)
        while index < bootBufferLen and self.bootEnable and self.running:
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
            print("传输进度: {}%:[".format(index * 100 // bootBufferLen), chr(9608) * (index * 100 // bootBufferLen // 2), end=" ]")
            sys.stdout.flush()
        print("\r\n软件升级完成, 请重启设备!!!")
        self.bootEnable = False
        self.booting = False
        self.setBootCrtl(3)
        time.sleep(1)
        # self.stop(0, 1) # 退出程序


if __name__ == "__main__":
    """
    串口通信测试
    """
    # 串口通信
    # 获取当前目录下所有 .bin 文件
    bin_files = glob.glob("*.bin")
    fileBoot = ""
    if(len(bin_files) > 0):
        for i in range(len(bin_files)):
            print('  [', i+1, '] ', bin_files[i])

        while fileBoot == "":
            inputData = input("[Info] 输入以上编号，请选需要升级的软件...\n")
            for i in range(len(bin_files)):
                if str(i+1) == inputData:
                    fileBoot = bin_files[i]
                    break
            if fileBoot == "":
                print("[Error] 输入错误, 请重新输入!!!")
        
    else:
        print("[Error] 当前目录下未检索到固件文件(.bin)!!!")
        exit()
    
    # 关闭Boot程序，退出串口通信
    print('关闭Boot程序, 退出串口通信!!!')
    os.system('killall -9 boot')
    time.sleep(1)

    # 根据文件名自动选择串口设备
    if "Leaper_STM32F4_MCB" in fileBoot:
        uart = Uart("/dev/ttyMcb")
        print("[Info] 自动选择 MCB 主控控制器（/dev/ttyMcb）")
    elif "Leaper_STM32F4_MDB" in fileBoot:
        # 如果是 MDB 左/右腿，需要用户选择
        print('检测到MDB固件文件，请选择设备:')
        print('  [1] 左腿控制器（/dev/ttyLeft）')
        print('  [2] 右腿控制器（/dev/ttyRight）')
        while True:
            legChoice = input("[Info] 输入编号选择设备: ")
            if legChoice == "1":
                uart = Uart("/dev/ttyLeft")
                print("[Info] 已选择左腿控制器（/dev/ttyLeft）")
                break
            elif legChoice == "2":
                uart = Uart("/dev/ttyRight")
                print("[Info] 已选择右腿控制器（/dev/ttyRight）")
                break
            else:
                print("[Error] 输入错误，请重新输入！")
    else:
        print("[Error] 固件文件名无法识别，请确认文件名是否正确（应包含Leaper_STM32F4_MCB或Leaper_STM32F4_MDB）！")
        exit()

    uart.start()
    signal.signal(signal.SIGINT, uart.stop)  # 定义软件退出信号量
    time.sleep(1)
    
    print("[Info] 已选择固件: ", fileBoot)
    if os.path.exists(fileBoot):
        print("[Info] 准备升级软件, 请勿拔动设备!!!")
        print("[Info] 升级后请重启设备!!! ")
        print("[Info] 读取系统文件... ")
        bootBuffer = open(fileBoot, "rb").read()
        bootBufferLen = len(bootBuffer)
        print("[Info] 文件大小为: ", bootBufferLen)
        time.sleep(0.5)
        print("[Info] 发送代码长度!!! ")
        uart.setBootLength(bootBufferLen)
        uart.bootEnable = True
        uart.booting = False
        uart.threadBoot = threading.Thread(target=uart.iapThread, args=(bootBuffer, bootBufferLen), daemon=True)
        uart.threadBoot.start()

        while uart.bootEnable:
            time.sleep(0.1)