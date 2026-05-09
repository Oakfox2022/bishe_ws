#pragma once

/**
 ********************************************************************************************************
 *                                               示例代码
 *                                             EXAMPLE  CODE
 *
 *                      (c) Copyright 2024; SaiShu.Lcc.; Leo; https://bjsstech.com
 *                                   版权所属[SASU-北京赛曙科技有限公司]
 *
 *            The code is for internal use only, not for commercial transactions(开源学习).
 *            The code ADAPTS the corresponding hardware circuit board(代码适配四足机器人-Leaper),
 *            The specific details consult the professional(欢迎联系我们,代码持续更正，敬请关注相关开源渠道).
 *********************************************************************************************************
 * @file imu.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief IMU串口通信
 * @version 0.1
 * @date 2024-10-17
 *
 * @copyright Copyright (c) 2024
 *
 */

#include <iostream>
#include <libserial/SerialPort.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <thread>
#include <sys/time.h>
#include <unistd.h>
#include <chrono>

using namespace LibSerial;

class UartImu
{
private:
// USB通信帧
#define USB_FRAME_LEN 11    // 固定帧通信：帧长11
#define USB_ADDR_TIME 0x50  // [R] 系统时间
#define USB_ADDR_ACC 0x51   // [R] 加速度
#define USB_ADDR_GYRO 0x52  // [R] 角速度
#define USB_ADDR_ANGLE 0x53 // [R] 欧拉角
#define USB_ADDR_MAG 0x54   // [R] 磁场数据

    /**
     * @brief 串口通信结构体
     *
     */
    typedef struct
    {
        bool start;                  // 开始接收标志
        uint8_t index;               // 接收序列
        uint8_t buff[USB_FRAME_LEN]; // 临时缓冲数据
    } SerialStruct;

    std::unique_ptr<std::thread> threadRec; // 串口接收子线程
    std::shared_ptr<SerialPort> serialPort = nullptr;
    std::string portName; // 端口名字
    bool isOpen = false;
    SerialStruct serialStr;                                      // 串口通信数据结构体
    std::chrono::time_point<std::chrono::steady_clock> timeLast; // 控制频率测试

    /**
     * @brief 32位数据内存对齐/联合体
     *
     */
    typedef union
    {
        uint8_t buff[4];
        float float32;
        int int32;
    } Bit32Union;

    /**
     * @brief 16位数据内存对齐/联合体
     *
     */
    typedef union
    {
        uint8_t buff[2];
        short int16;
        uint16_t uint16;
    } Bit16Union;

    /**
     * @brief IMU数据结构体
     *
     */
    typedef struct
    {
        double accx;   // 加速度x
        double accy;   // 加速度y
        double accz;   // 加速度z
        double gyrox;  // 角速度x
        double gyroy;  // 角速度y
        double gyroz;  // 角速度z
        double roll;   // 横滚角x
        double pitch;  // 俯仰角y
        double yaw;    // 偏航角z
        double magx;   // 磁场x
        double magy;   // 磁场y
        double magz;   // 磁场z
        double temp;   // 温度
        uint32_t time; // 时间戳
    } ImuData;

    /**
     * @brief 串口接收字节数据
     *
     * @param charBuffer
     * @param msTimeout
     * @return int
     */
    int receiveBytes(unsigned char &charBuffer, size_t msTimeout = 0)
    {
        /*try检测语句块有没有异常。如果没有发生异常,就检测不到。
        如果发生异常，則交给 catch 处理，执行 catch 中的语句* */
        try
        {
            /*从串口读取一个数据,指定msTimeout时长内,没有收到数据，抛出异常。
            如果msTimeout为0，则该方法将阻塞，直到数据可用为止。*/
            serialPort->ReadByte(charBuffer, msTimeout); // 可能出现异常的代码段
        }
        catch (const ReadTimeout &) // catch捕获并处理 try 检测到的异常。
        {
            return -2;
        }
        catch (const NotOpen &) // catch()中指明了当前 catch 可以处理的异常类型
        {
            std::cerr << "Port Not Open ..." << std::endl;
            return -1;
        }
        return 0;
    };

    /**
     * @brief
     *
     * @param data
     * @return int
     */
    int transmitByte(unsigned char data)
    {
        // try检测语句块有没有异常
        try
        {
            serialPort->WriteByte(data); // 写数据到串口
        }
        catch (const std::runtime_error &) // catch捕获并处理 try 检测到的异常。
        {
            std::cerr << "The Write() runtime_error." << std::endl;
            return -2;
        }
        catch (const NotOpen &) // catch捕获并处理 try 检测到的异常。
        {
            std::cerr << "Port Not Open ..." << std::endl;
            return -1;
        }
        serialPort->DrainWriteBuffer(); // 等待，直到写缓冲区耗尽，然后返回。
        return 0;
    }

public:
    // 定义构造函数
    UartImu() {};
    // 定义析构函数
    ~UartImu() { close(); };

    ImuData data;
    bool received = false; // 数据是否接收完成

    /**
     * @brief 串口通信初始化
     *
     * @return true
     * @return false
     */
    bool init(std::string port)
    {
        serialPort = std::make_shared<SerialPort>();
        if (serialPort == nullptr)
        {
            std::cerr << "Serial Create Failed ." << std::endl;
            return false;
        }
        // try检测语句块有没有异常
        try
        {
            serialPort->Open(port);                                     // 打开串口
            serialPort->SetBaudRate(BaudRate::BAUD_921600);             // 设置波特率
            serialPort->SetCharacterSize(CharacterSize::CHAR_SIZE_8);   // 8位数据位
            serialPort->SetFlowControl(FlowControl::FLOW_CONTROL_NONE); // 设置流控
            serialPort->SetParity(Parity::PARITY_NONE);                 // 无校验
            serialPort->SetStopBits(StopBits::STOP_BITS_1);             // 1个停止位
        }
        catch (const OpenFailed &) // catch捕获并处理 try 检测到的异常。
        {
            std::cerr << "Serial port: " << port << " open failed ..." << std::endl;
            isOpen = false;
            return false;
        }
        catch (const AlreadyOpen &) // catch捕获并处理 try 检测到的异常。
        {
            std::cerr << "Serial port: " << port << " open failed ..." << std::endl;
            isOpen = false;
            return false;
        }
        catch (...) // catch捕获并处理 try 检测到的异常。
        {
            std::cerr << "Serial port: " << port << " recv exception ..." << std::endl;
            isOpen = false;
            return false;
        }

        // 数据初始化
        serialStr.start = false;
        serialStr.index = 0;
        isOpen = true;
        data.accx = 0.0;
        data.accy = 0.0;
        data.accz = 0.0;
        data.gyrox = 0.0;
        data.gyroy = 0.0;
        data.gyroz = 0.0;
        data.roll = 0.0;
        data.pitch = 0.0;
        data.yaw = 0.0;
        data.magx = 0.0;
        data.magy = 0.0;
        data.magz = 0.0;
        data.time = 0;

        threadReceive(); // 开启数据接收子线程

        return true;
    }

public:
    /**
     * @brief 启动接收子线程
     *
     */
    void threadReceive(void)
    {
        if (!isOpen) // 串口是否正常打开
            return;

        // 启动串口接收子线程
        threadRec = std::make_unique<std::thread>([this]()
                                                  {while (isOpen) {receiveCheck(); } });
    }

    /**
     * @brief 关闭串口通信
     *
     */
    void close(void)
    {
        isOpen = false;
        threadRec->join();
        if (serialPort != nullptr)
        {
            serialPort->Close();
            serialPort = nullptr;
        }
        printf("IMU Uart thread closed...\n");
    }

    /**
     * @brief 串口接收校验
     *
     */
    void receiveCheck(void)
    {
        if (!isOpen) // 串口是否正常打开
            return;

        uint8_t resByte = 0;
        int ret = receiveBytes(resByte, 0);
        if (ret == 0)
        {
            if (resByte == 0x55 && !serialStr.start) // 监听帧头
            {
                serialStr.start = true;      // 开始接收数据
                serialStr.buff[0] = resByte; // 获取帧头
                serialStr.index = 1;
            }
            else if (serialStr.start && serialStr.index < USB_FRAME_LEN) // 开始接收数据
            {
                serialStr.buff[serialStr.index] = resByte; // 读取数据
                serialStr.index++;                         // 索引下移
            }

            // 帧长接收完毕
            if (serialStr.index >= USB_FRAME_LEN)
            {
                uint8_t check = 0; // 初始化校验和
                for (int i = 0; i < USB_FRAME_LEN - 1; i++)
                    check += serialStr.buff[i]; // 累加校验和

                if (check == serialStr.buff[USB_FRAME_LEN - 1]) // 校验和相等
                    dataTransform();

                serialStr.index = 0;     // 重新开始下一轮数据接收
                serialStr.start = false; // 重新监听帧头
            }
        }
    }

    /**
     * @brief 串口通信协议数据转换
     */
    void dataTransform(void)
    {
        received = true;
        switch (serialStr.buff[1])
        {
        case USB_ADDR_ACC: // 加速度（x,y,z）
        {
            double base = 16.0 * 9.80665 / 32768.0; // 单位：9.8m/s^2 → m/s^2
            Bit16Union bit16U;
            bit16U.buff[0] = serialStr.buff[2];
            bit16U.buff[1] = serialStr.buff[3];
            data.accx = (double)bit16U.int16 * base; // 单位：9.8m/s^2 → m/s^2
            bit16U.buff[0] = serialStr.buff[4];
            bit16U.buff[1] = serialStr.buff[5];
            data.accy = (double)bit16U.int16 * base; // 单位：9.8m/s^2 → m/s^2
            bit16U.buff[0] = serialStr.buff[6];
            bit16U.buff[1] = serialStr.buff[7];
            data.accz = (double)bit16U.int16 * base; // 单位：9.8m/s^2 → m/s^2
            bit16U.buff[0] = serialStr.buff[8];
            bit16U.buff[1] = serialStr.buff[9];
            data.temp = (double)bit16U.int16 / 100.0; // 单位：°C

            // 计算控制频率
            // auto timeNow = std::chrono::steady_clock::now();
            // std::chrono::duration<double> timeSpent = timeNow - timeLast;
            // timeLast = timeNow;
            // std::cout << "IMU-Frequency: " << 1.0 / timeSpent.count() << " Hz" << std::endl;
            break;
        }
        case USB_ADDR_GYRO: // 角速度（x,y,z）
        {
            double base = 2000.0 * M_PI / 32768.0 / 180.0; // 单位：°/s → rad/s
            Bit16Union bit16U;
            bit16U.buff[0] = serialStr.buff[2];
            bit16U.buff[1] = serialStr.buff[3];
            data.gyrox = (double)bit16U.int16 * base; // 单位：°/s → rad/s
            bit16U.buff[0] = serialStr.buff[4];
            bit16U.buff[1] = serialStr.buff[5];
            data.gyroy = (double)bit16U.int16 * base; // 单位：°/s → rad/s
            bit16U.buff[0] = serialStr.buff[6];
            bit16U.buff[1] = serialStr.buff[7];
            data.gyroz = (double)bit16U.int16 * base; // 单位：°/s → rad/s
            break;
        }
        case USB_ADDR_ANGLE: // 欧拉角（x,y,z）
        {
            double base = 180.0 / 32768.0 * M_PI / 180.0; // 单位：° → rad
            Bit16Union bit16U;
            bit16U.buff[0] = serialStr.buff[2];
            bit16U.buff[1] = serialStr.buff[3];
            data.roll = (double)bit16U.int16 * base; // 单位：° → rad
            bit16U.buff[0] = serialStr.buff[4];
            bit16U.buff[1] = serialStr.buff[5];
            data.pitch = (double)bit16U.int16 * base; // 单位：° → rad
            bit16U.buff[0] = serialStr.buff[6];
            bit16U.buff[1] = serialStr.buff[7];
            data.yaw = (double)bit16U.int16 * base; // 单位：° → rad
            break;
        }

        default:
            break;
        }
    }
};
