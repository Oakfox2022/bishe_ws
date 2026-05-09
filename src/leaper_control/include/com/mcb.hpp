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
 * @file mcb.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 上下位机串口通信(主控)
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

using namespace LibSerial;

class UartMcb
{
private:
// USB通信帧
#define USB_FRAME_HEAD 0x42 // USB通信帧头
#define USB_FRAME_LENMIN 4  // USB通信帧最短字节长度
#define USB_FRAME_LENMAX 64 // USB通信帧最长字节长度

// USB通信地址
#define USB_ADDR_HEART 0x11    // 系统心跳
#define USB_ADDR_STATUS 0x12   // 系统状态：电压、电流、在线状态
#define USB_ADDR_MUSIC 0x13    // 蜂鸣器音效控制
#define USB_ADDR_LIGHT 0x14    // 系统灯光
#define USB_ADDR_RESET 0x15    // 系统重置
#define USB_ADDR_REBOOT 0x16   // 系统重启
#define USB_ADDR_TASK 0x18     // 系统任务
#define USB_ADDR_SERVER 0x19   // 启停服务
#define USB_ADDR_POWEROFF 0x1A // 系统断电

    /**
     * @brief 串口通信结构体
     *
     */
    typedef struct
    {
        bool start;                     // 开始接收标志
        uint8_t index;                  // 接收序列
        uint8_t buff[USB_FRAME_LENMAX]; // 临时缓冲数据
    } SerialStruct;

    std::unique_ptr<std::thread> threadRec; // 串口接收子线程
    std::shared_ptr<SerialPort> serialPort = nullptr;
    std::string portName; // 端口名字
    bool isOpen = false;
    SerialStruct serialStr; // 串口通信数据结构体
    long timeHeart = 0;     // 心跳计数器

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
        int int16;
        uint16_t uint16;
    } Bit16Union;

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

    /**
     * @brief 获取系统当前时间戳:ms
     *
     * @return long
     */
    long getSystTime()
    {
        struct timeval tv;
        gettimeofday(&tv, NULL);
        return tv.tv_sec * 1000 + tv.tv_usec / 1000;
    }

public:
    // 定义构造函数
    UartMcb() {};
    // 定义析构函数
    ~UartMcb() { close(); };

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
            std::cerr << "[Error] Serial Create Failed ." << std::endl;
            return false;
        }
        // try检测语句块有没有异常
        try
        {
            serialPort->Open(port);                                     // 打开串口
            serialPort->SetBaudRate(BaudRate::BAUD_115200);             // 设置波特率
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

        serialStr.start = false;
        serialStr.index = 0;
        isOpen = true;

        threadReceive(); // 开启数据接收子线程
        usleep(100 * 1000);

        return true;
    }

    /**
     * @brief 蜂鸣器音效
     *
     */
    enum Buzzer
    {
        BUZZER_OFF = 0,  // 静音
        BUZZER_OK,       // 确认
        BUZZER_WARNNING, // 报警
        BUZZER_FINISH,   // 完成
        BUZZER_DING,     // 提示
        BUZZER_START,    // 开机
    };

    int task = -1;     // 系统任务ID
    int isGlove = -1;  // 启动数据服务
    int isSpeech = -1; // 启动语音服务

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
        printf("Uart thread closed...\n");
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
            if (resByte == USB_FRAME_HEAD && !serialStr.start) // 监听帧头
            {
                serialStr.start = true;               // 开始接收数据
                serialStr.buff[0] = resByte;          // 获取帧头
                serialStr.buff[2] = USB_FRAME_LENMIN; // 初始化帧长
                serialStr.index = 1;
            }
            else if (serialStr.index == 2) // 接收帧的长度
            {
                serialStr.buff[serialStr.index] = resByte;
                serialStr.index++;
                if (resByte > USB_FRAME_LENMAX ||
                    resByte < USB_FRAME_LENMIN) // 帧长错误
                {
                    serialStr.buff[2] = USB_FRAME_LENMIN; // 重置帧长
                    serialStr.index = 0;
                    serialStr.start = false; // 重新监听帧长
                }
            }
            else if (serialStr.start &&
                     serialStr.index < USB_FRAME_LENMAX) // 开始接收数据
            {
                serialStr.buff[serialStr.index] = resByte; // 读取数据
                serialStr.index++;                         // 索引下移
            }

            // 帧长接收完毕
            if ((serialStr.index >= USB_FRAME_LENMAX ||
                 serialStr.index >= serialStr.buff[2]) &&
                serialStr.index > USB_FRAME_LENMIN) // 检测是否接收完数据
            {
                uint8_t check = 0; // 初始化校验和
                uint8_t length = USB_FRAME_LENMIN;
                length = serialStr.buff[2]; // 读取本次数据的长度
                for (int i = 0; i < length - 1; i++)
                    check += serialStr.buff[i]; // 累加校验和

                if (check == serialStr.buff[length - 1]) // 校验和相等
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
        switch (serialStr.buff[1])
        {
        case USB_ADDR_TASK: // 系统任务
        {
            task = serialStr.buff[3];
            break;
        }
        case USB_ADDR_SERVER: // 启停服务
        {
            if (serialStr.buff[3] == 1) // 语音服务
            {
                isSpeech = serialStr.buff[4];
            }
            else if (serialStr.buff[3] == 2) // 数据服务
            {
                isGlove = serialStr.buff[4];
            }
            break;
        }
        case USB_ADDR_POWEROFF: // 系统断电
        {
            std::system("poweroff");
            break;
        }

        default:
            break;
        }
    }

    /**
     * @brief 蜂鸣器音效控制
     *
     * @param audio
     */
    void setBuzzerAudio(Buzzer audio)
    {
        if (!isOpen)
            return;
        uint8_t buff[6] = {0}; // 多发送一个字节
        uint8_t check = 0;     // 校验位

        buff[0] = USB_FRAME_HEAD; // 帧头
        buff[1] = USB_ADDR_MUSIC; // 地址
        buff[2] = 5;              // 帧长
        switch (audio)
        {
        case Buzzer::BUZZER_OFF: // 静音
            buff[3] = 0;
            break;
        case Buzzer::BUZZER_START: // 开机
            buff[3] = 1;
            break;
        case Buzzer::BUZZER_OK: // 确认
            buff[3] = 2;
            break;
        case Buzzer::BUZZER_DING: // 提示
            buff[3] = 3;
            break;
        case Buzzer::BUZZER_WARNNING: // 报警
            buff[3] = 4;
            break;
        case Buzzer::BUZZER_FINISH: // 完成
            buff[3] = 5;
            break;
        }

        for (int i = 0; i < 4; i++)
            check += buff[i];
        buff[4] = check;

        // 循环发送数据
        std::vector<uint8_t> data;
        for (int i = 0; i < 6; i++)
            data.push_back(buff[i]);
        serialPort->Write(data);

        timeHeart = getSystTime(); // 更新心跳时间
    }

    /**
     * @brief 发送心跳信号
     *
     * @param timeMs 间隔时长Ms
     */
    void transmitHeart(uint16_t timeMs)
    {
        if (!isOpen)
            return;
        if (timeMs < 10)
            timeMs = 10;

        long times = getSystTime();
        if (times - timeHeart < timeMs) // ms
            return;

        timeHeart = times; // 更新心跳计数器

        uint8_t buff[5];   // 多发送一个字节
        uint8_t check = 0; // 校验位

        buff[0] = USB_FRAME_HEAD; // 帧头
        buff[1] = USB_ADDR_HEART; // 地址
        buff[2] = 4;              // 帧长

        for (size_t i = 0; i < 3; i++)
            check += buff[i];
        buff[3] = check;

        // 循环发送数据
        std::vector<uint8_t> data;
        for (int i = 0; i < 5; i++)
            data.push_back(buff[i]);
        serialPort->Write(data);
    }
};
