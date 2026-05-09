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
 * @file uart.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 上下位机串口通信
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

/**
 * @brief 关节状态
 *
 */
class JointPose
{
public:
    double position = 0.0f; // 位置信息：rad
    double velocity = 0.0f; // 速度信息：rad/s
    double torque = 0.0f;   // 力矩信息：N*m or %
    double kp = 0.0f;
    double kd = 0.0f;
};

class UartLeg
{
private:
// USB通信帧
#define USB_FRAME_HEAD 0x42 // USB通信帧头
#define USB_FRAME_LENMIN 4  // USB通信帧最短字节长度
#define USB_FRAME_LENMAX 64 // USB通信帧最长字节长度

// USB通信地址
// >> 关节控制
#define USB_ADDR_POSE 1   // [R/W]姿态控制（多关节：位置、速度、力矩）
#define USB_ADDR_PD 2     // [R/W]PD参数控制
#define USB_ADDR_ENABLE 3 // 关节指令
#define USB_ADDR_CLEAR 4  // 清除关节故障
#define USB_ADDR_CAL 5    // 关节标定
#define USB_ADDR_ERROR 6  // 关节电机状态

// >> 系统设置
#define USB_ADDR_HEART 0x11  // 系统心跳
#define USB_ADDR_RESET 0x15  // 系统重置
#define USB_ADDR_REBOOT 0x16 // 系统重启

// >> 固件升级
#define USB_ADDR_BOOT 0x21    // 固件升级控制
#define USB_ADDR_LEN 0x22     // 固件代码长度
#define USB_ADDR_UPDATE 0x23  // 固件代码传输
#define USB_ADDR_VERSION 0x24 // 版本号

// 关节标定偏差
#define OFFSET_HIP 0.576   // 标定偏差: 33°
#define OFFSET_THIGH 0.785 // 标定偏差: 45°
#define OFFSET_CALF 0.8145 // 标定偏差: 46.7°

#define LIMIT_HIP 0.53   // 关节限位: 30°
#define LIMIT_THIGH 0.7  // 关节限位: 40°
#define LIMIT_CALF 0.785 // 关节限位: 45°
#define ERROR_CALF 1.8   // URDF偏移角度
#define PI 3.1415926535897931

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
    UartLeg() {};
    // 定义析构函数
    ~UartLeg() { close(); };
    /**
     * @brief 机械腿通道号
     *
     */
    enum LegChannel
    {
        LEG_LEFT = 0, // 左侧腿
        LEG_RIGHT,    // 右侧腿
        LEG_ALL,      // 全部腿
    };
    LegChannel channel; // 机械腿通道

    /**
     * @brief 串口通信初始化
     *
     * @return true
     * @return false
     */
    bool init(std::string port, LegChannel ch)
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
        clearErrJoint(JointNum::JOINT_ALL); // 清除关节故障
        transmitHeart(10);                  // 发送心跳信号:10ms
        channel = ch;                       // 机械腿通道

        return true;
    }

    /**
     * @brief 数据归一化（double转uint16）
     *
     * @param data
     * @param min
     * @param max
     * @return uint16_t
     */
    uint16_t normalize(double data, double min, double max)
    {
        uint32_t out = 0;
        double temp = 0.0;

        if (min >= max)
            return 0;

        if (data > max)
            data = max;
        else if (data < min)
            data = min;

        temp = ((data - min) * 65535) / (max - min);
        out = (uint32_t)temp;
        if (out > 65536)
            out = 65536;

        return out;
    }

    /**
     * @brief 数据反归一化（uint16转double）
     *
     * @param data
     * @param min
     * @param max
     * @return double
     */
    double denormalize(uint16_t data, double min, double max)
    {
        double out = 0.0;
        if (min >= max)
            return 0;

        out = (double)data * (max - min) / 65535.0 + min;
        if (out > max)
            out = max;
        else if (out < min)
            out = min;

        return out;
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

    /**
     * @brief 关节编号
     *
     */
    enum JointNum
    {
        JOINT_F_HIP = 0,   // 前侧髋关节
        JOINT_F_THIGH = 1, // 前侧大腿关节
        JOINT_F_CAF = 2,   // 前侧小腿关节
        JOINT_B_HIP = 3,   // 后侧髋关节
        JOINT_B_THIGH = 4, // 后侧大腿关节
        JOINT_B_CAF = 5,   // 后侧小腿关节
        JOINT_ALL = 6,     // 全部关节
    };

public:
    JointPose jointStates[6]; // 关机状态信息:前（Hip/Thigh/Calf）+ 后（Hip/Thigh/Calf）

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
        usleep(10 * 1000);
        printf("Uart thread closed...\n");
        threadRec->join();
        if (serialPort != nullptr)
        {
            serialPort->Close();
            serialPort = nullptr;
        }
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
        case USB_ADDR_POSE: // 姿态控制（多关节：位置、速度、力矩）状态
        {
            if (serialStr.buff[2] == 40)
            {
                for (int i = 0; i < 6; i++)
                {
                    Bit16Union pos16U, vel16U, tor16U;
                    for (int j = 0; j < 2; j++)
                    {
                        pos16U.buff[j] = serialStr.buff[j + 3 + 6 * i];
                        vel16U.buff[j] = serialStr.buff[j + 5 + 6 * i];
                        tor16U.buff[j] = serialStr.buff[j + 7 + 6 * i];
                    }

                    if (channel == LegChannel::LEG_LEFT) // 左腿
                    {
                        // 位置
                        if (i == 0)
                            jointStates[i].position = OFFSET_HIP - denormalize(pos16U.uint16, -12.566, 12.566);
                        else if (i == 3)
                            jointStates[i].position = OFFSET_HIP + denormalize(pos16U.uint16, -12.566, 12.566);
                        else if (i == 1 || i == 4)
                            jointStates[i].position = -OFFSET_THIGH - denormalize(pos16U.uint16, -12.566, 12.566);
                        else if (i == 2 || i == 5)
                            jointStates[i].position = (denormalize(pos16U.uint16, -12.566, 12.566) * 2.0 / 3.0) - OFFSET_CALF - ERROR_CALF;

                        // 速度 + 力矩
                        if (i == 0 || i == 1 || i == 4) // HIP
                        {
                            jointStates[i].velocity = -denormalize(vel16U.uint16, -20.0, 20.0);
                            jointStates[i].torque = -denormalize(tor16U.uint16, -60.0, 60.0); // 力矩
                        }
                        else
                        {
                            jointStates[i].velocity = denormalize(vel16U.uint16, -20.0, 20.0);
                            jointStates[i].torque = denormalize(tor16U.uint16, -60.0, 60.0); // 力矩
                        }
                    }
                    else if (channel == LegChannel::LEG_RIGHT) // 右腿
                    {
                        if (i == 0)
                            jointStates[i].position = -OFFSET_HIP - denormalize(pos16U.uint16, -12.566, 12.566);
                        else if (i == 3)
                            jointStates[i].position = -OFFSET_HIP + denormalize(pos16U.uint16, -12.566, 12.566);
                        else if (i == 1 || i == 4)
                            jointStates[i].position = -OFFSET_THIGH + denormalize(pos16U.uint16, -12.566, 12.566);
                        else if (i == 2 || i == 5)
                            jointStates[i].position = -((denormalize(pos16U.uint16, -12.566, 12.566) * 2.0 / 3.0) + OFFSET_CALF) - ERROR_CALF;

                        // 速度
                        if (i == 0 || i == 2 || i == 5) // BL_THIGH
                        {
                            jointStates[i].velocity = -denormalize(vel16U.uint16, -20.0, 20.0);
                            jointStates[i].torque = -denormalize(tor16U.uint16, -60.0, 60.0); // 力矩
                        }
                        else
                        {
                            jointStates[i].velocity = denormalize(vel16U.uint16, -20.0, 20.0);
                            jointStates[i].torque = denormalize(tor16U.uint16, -60.0, 60.0); // 力矩
                        }
                    }
                }
            }
            break;
        }

        default:
            break;
        }
    }

    /**
     * @brief 设置关节姿态（单侧6组关节）
     *
     * @param joints
     */
    void setPoseJoint(JointPose joints[6])
    {
        if (!isOpen)
            return;

        joints[2].position += ERROR_CALF;
        joints[5].position += ERROR_CALF;

        // 关节限位
        if (joints[0].position > LIMIT_HIP) // HIP
            joints[0].position = LIMIT_HIP;
        else if (joints[0].position < -LIMIT_HIP)
            joints[0].position = -LIMIT_HIP;
        if (joints[3].position > LIMIT_HIP) // HIP
            joints[3].position = LIMIT_HIP;
        else if (joints[3].position < -LIMIT_HIP)
            joints[3].position = -LIMIT_HIP;

        if (joints[1].position > 3.2) // THIGH
            joints[1].position = 3.2;
        else if (joints[1].position < -LIMIT_THIGH)
            joints[1].position = -LIMIT_THIGH;
        if (joints[4].position > 3.2) // THIGH
            joints[4].position = 3.2;
        else if (joints[4].position < -LIMIT_THIGH)
            joints[4].position = -LIMIT_THIGH;

        if (joints[2].position > LIMIT_CALF) // CALF
            joints[2].position = LIMIT_CALF;
        else if (joints[2].position < -LIMIT_CALF)
            joints[2].position = -LIMIT_CALF;
        if (joints[5].position > LIMIT_CALF) // CALF
            joints[5].position = LIMIT_CALF;
        else if (joints[5].position < -LIMIT_CALF)
            joints[5].position = -LIMIT_CALF;

        // 校正数据
        JointPose jointsReal[6];
        if (channel == LegChannel::LEG_LEFT) // 左腿
        {
            // 位置
            jointsReal[0].position = OFFSET_HIP - joints[0].position; // Hip
            jointsReal[3].position = joints[3].position - OFFSET_HIP; // Hip

            jointsReal[1].position = -OFFSET_THIGH - joints[1].position; // Thigh
            jointsReal[4].position = -OFFSET_THIGH - joints[4].position; // Thigh

            jointsReal[2].position = (joints[2].position + OFFSET_CALF) * 3.0 / 2.0; // Calf(减速比2/3)
            jointsReal[5].position = (joints[5].position + OFFSET_CALF) * 3.0 / 2.0; // Calf(减速比2/3)

            // 速度 + 力矩
            for (int i = 0; i < 6; i++)
            {
                if (i == 0 || i == 1 || i == 4)
                {
                    jointsReal[i].velocity = -joints[i].velocity;
                    jointsReal[i].torque = -joints[i].torque;
                }
                else
                {
                    jointsReal[i].velocity = joints[i].velocity;
                    jointsReal[i].torque = joints[i].torque;
                }
            }
        }
        else if (channel == LegChannel::LEG_RIGHT) // 右腿
        {
            // 位置
            jointsReal[0].position = -OFFSET_HIP - joints[0].position; // Hip
            jointsReal[3].position = joints[3].position + OFFSET_HIP;  // Hip

            jointsReal[1].position = joints[1].position + OFFSET_THIGH; // Thigh
            jointsReal[4].position = joints[4].position + OFFSET_THIGH; // Thigh

            jointsReal[2].position = -(OFFSET_CALF + joints[2].position) * 3.0 / 2.0; // Calf(减速比2/3)
            jointsReal[5].position = -(OFFSET_CALF + joints[5].position) * 3.0 / 2.0; // Calf(减速比2/3)

            // 速度 + 力矩
            for (int i = 0; i < 6; i++)
            {
                if (i == 0 || i == 2 || i == 5)
                {
                    jointsReal[i].velocity = -joints[i].velocity;
                    jointsReal[i].torque = -joints[i].torque;
                }
                else
                {
                    jointsReal[i].velocity = joints[i].velocity;
                    jointsReal[i].torque = joints[i].torque;
                }
            }
        }

        uint8_t buff[41];  // 多发送一个字节
        uint8_t check = 0; // 校验位

        buff[0] = USB_FRAME_HEAD; // 通信帧头
        buff[1] = USB_ADDR_POSE;  // 地址
        buff[2] = 40;             // 帧长

        for (int i = 0; i < 6; i++)
        {
            Bit16Union pos16U, vel16U, tor16U;
            pos16U.uint16 = normalize(jointsReal[i].position, -12.566, 12.566); // 角度
            vel16U.uint16 = normalize(jointsReal[i].velocity, -20.0, 20.0);     // 速度
            tor16U.uint16 = normalize(jointsReal[i].torque, -60.0, 60.0);       // 力矩

            for (int j = 0; j < 2; j++)
            {
                buff[j + 3 + 6 * i] = pos16U.buff[j];
                buff[j + 5 + 6 * i] = vel16U.buff[j];
                buff[j + 7 + 6 * i] = tor16U.buff[j];
            }
        }

        for (int i = 0; i < 39; i++)
            check += buff[i];
        buff[39] = check; // 校验位

        // 循环发送数据
        std::vector<uint8_t> data;
        for (int i = 0; i < 41; i++)
            data.push_back(buff[i]);
        serialPort->Write(data);

        timeHeart = getSystTime(); // 更新心跳时间
    }

    /**
     * @brief 设置关节姿态
     *
     * @param joint 关节编号
     * @param position 角度
     * @param velocity 速度
     * @param torque 力矩
     */
    void setPoseJoint(JointNum joint, double position, double velocity, double torque)
    {
        if (!isOpen)
            return;
        double posReal = 0.0;
        double velReal = 0.0;
        double torReal = 0.0;
        if (joint == JOINT_F_CAF || joint == JOINT_B_CAF) // CALF
            position += ERROR_CALF;

        // 关节限位
        if (position > LIMIT_HIP && joint == JOINT_F_HIP) // HIP
            position = LIMIT_HIP;
        else if (position < -LIMIT_HIP && joint == JOINT_F_HIP)
            position = -LIMIT_HIP;

        if (position > 3.2 && joint == JOINT_F_THIGH) // THIGH
            position = 3.2;
        else if (position < -LIMIT_THIGH && joint == JOINT_F_THIGH)
            position = -LIMIT_THIGH;

        if (position > LIMIT_CALF && joint == JOINT_F_CAF) // CALF
            position = LIMIT_CALF;
        else if (position < -LIMIT_CALF && joint == JOINT_F_CAF)
            position = -LIMIT_CALF;

        if (position > LIMIT_HIP && joint == JOINT_B_HIP) // HIP
            position = LIMIT_HIP;
        else if (position < -LIMIT_HIP && joint == JOINT_B_HIP)
            position = -LIMIT_HIP;

        if (position > 3.2 && joint == JOINT_B_THIGH) // THIGH
            position = 3.2;
        else if (position < -LIMIT_THIGH && joint == JOINT_B_THIGH)
            position = -LIMIT_THIGH;

        if (position > LIMIT_CALF && joint == JOINT_B_CAF) // CALF
            position = LIMIT_CALF;
        else if (position < -LIMIT_CALF && joint == JOINT_B_CAF)
            position = -LIMIT_CALF;

        // 根据通道号和关节编号计算实际角度
        if (channel == LegChannel::LEG_LEFT) // 左腿
        {
            if (joint == JointNum::JOINT_F_HIP)
                posReal = OFFSET_HIP - position; // Hip
            else if (joint == JointNum::JOINT_B_HIP)
                posReal = position - OFFSET_HIP; // Hip
            else if (joint == JointNum::JOINT_F_THIGH || joint == JointNum::JOINT_B_THIGH)
                posReal = -OFFSET_THIGH - position; // Thigh
            else if (joint == JointNum::JOINT_F_CAF || joint == JointNum::JOINT_B_CAF)
                posReal = (position + OFFSET_CALF) * 3.0 / 2.0; // Calf(减速比2/3)

            // 速度+力矩
            if (joint == JointNum::JOINT_F_HIP || joint == JointNum::JOINT_F_THIGH || joint == JointNum::JOINT_B_THIGH)
            {
                velReal = -velocity;
                torReal = -torque;
            }
            else
            {
                velReal = velocity;
                torReal = torque;
            }
        }
        else if (channel == LegChannel::LEG_RIGHT) // 右腿
        {
            if (joint == JointNum::JOINT_F_HIP)
                posReal = -position - OFFSET_HIP; // Hip
            else if (joint == JointNum::JOINT_B_HIP)
                posReal = position + OFFSET_HIP; // Hip
            else if (joint == JointNum::JOINT_F_THIGH || joint == JointNum::JOINT_B_THIGH)
                posReal = OFFSET_THIGH + position; // Thigh
            else if (joint == JointNum::JOINT_F_CAF || joint == JointNum::JOINT_B_CAF)
                posReal = (-position - OFFSET_CALF) * 3.0 / 2.0; // Calf(减速比2/3)

            // 速度+力矩
            if (joint == JointNum::JOINT_F_HIP || joint == JointNum::JOINT_F_CAF || joint == JointNum::JOINT_B_CAF)
            {
                velReal = -velocity;
                torReal = -torque;
            }
            else
            {
                velReal = velocity;
                torReal = torque;
            }
        }

        uint8_t buff[12];  // 多发送一个字节
        uint8_t check = 0; // 校验位
        Bit16Union bit16U;

        buff[0] = USB_FRAME_HEAD; // 通信帧头
        buff[1] = USB_ADDR_POSE;  // 地址
        buff[2] = 11;             // 帧长
        buff[3] = (uint8_t)joint; // 关节编号

        bit16U.uint16 = normalize(posReal, -12.566, 12.566); // 角度
        buff[4] = bit16U.buff[0];
        buff[5] = bit16U.buff[1];
        bit16U.uint16 = normalize(velReal, -20.0, 20.0); // 速度
        buff[6] = bit16U.buff[0];
        buff[7] = bit16U.buff[1];
        bit16U.uint16 = normalize(torReal, -60.0, 60.0); // 力矩
        buff[8] = bit16U.buff[0];
        buff[9] = bit16U.buff[1];

        for (int i = 0; i < 10; i++)
            check += buff[i];
        buff[10] = check; // 校验位

        // 循环发送数据
        std::vector<uint8_t> data;
        for (int i = 0; i < 12; i++)
            data.push_back(buff[i]);
        serialPort->Write(data);

        timeHeart = getSystTime(); // 更新心跳时间
    }

    /**
     * @brief 设置单关节PD参数
     *
     * @param joint
     * @param kp
     * @param kd
     */
    void setPdJoint(JointNum joint, double kp, double kd)
    {
        if (!isOpen)
            return;

        uint8_t buff[10];  // 多发送一个字节
        uint8_t check = 0; // 校验位
        Bit16Union bit16U;

        buff[0] = USB_FRAME_HEAD; // 通信帧头
        buff[1] = USB_ADDR_PD;    // 地址
        buff[2] = 9;              // 帧长
        buff[3] = (uint8_t)joint; // 关节编号

        bit16U.uint16 = normalize(kp, 0.0, 5000.0); // Kp
        buff[4] = bit16U.buff[0];
        buff[5] = bit16U.buff[1];
        bit16U.uint16 = normalize(kd, 0.0, 100.0); // Kd
        buff[6] = bit16U.buff[0];
        buff[7] = bit16U.buff[1];

        for (int i = 0; i < 8; i++)
            check += buff[i];
        buff[8] = check; // 校验位

        // 循环发送数据
        std::vector<uint8_t> data;
        for (int i = 0; i < 10; i++)
            data.push_back(buff[i]);
        serialPort->Write(data);

        timeHeart = getSystTime(); // 更新心跳时间
    }

    /**
     * @brief 设置关节PD参数（单侧6组关节）
     *
     * @param joints
     */
    void setPdJoint(JointPose joints[6])
    {
        if (!isOpen)
            return;

        uint8_t buff[29];  // 多发送一个字节
        uint8_t check = 0; // 校验位

        buff[0] = USB_FRAME_HEAD; // 通信帧头
        buff[1] = USB_ADDR_PD;    // 地址
        buff[2] = 28;             // 帧长

        for (int i = 0; i < 6; i++)
        {
            Bit16Union kp16U, kd16U;
            kp16U.uint16 = normalize(joints[i].kp, 0.0, 5000.0); // Kp
            kd16U.uint16 = normalize(joints[i].kd, 0.0, 100.0);  // Kd

            for (int j = 0; j < 2; j++)
            {
                buff[j + 3 + 4 * i] = kp16U.buff[j];
                buff[j + 5 + 4 * i] = kd16U.buff[j];
            }
        }

        for (int i = 0; i < 27; i++)
            check += buff[i];
        buff[27] = check; // 校验位

        // 循环发送数据
        std::vector<uint8_t> data;
        for (int i = 0; i < 29; i++)
            data.push_back(buff[i]);
        serialPort->Write(data);

        timeHeart = getSystTime(); // 更新心跳时间
    }

    /**
     * @brief 关节使能/失能
     *
     * @param joint 关节编号
     * @param enable 使能/失能
     */
    void setEnaJoint(JointNum joint, bool enable)
    {
        if (!isOpen)
            return;

        uint8_t buff[7];   // 多发送一个字节
        uint8_t check = 0; // 校验位

        buff[0] = USB_FRAME_HEAD;  // 帧头
        buff[1] = USB_ADDR_ENABLE; // 地址
        buff[2] = 6;               // 帧长
        buff[3] = (uint8_t)joint;
        if (enable)
            buff[4] = 1;
        else
            buff[4] = 2;

        for (size_t i = 0; i < 5; i++)
            check += buff[i];
        buff[5] = check;

        // 循环发送数据
        std::vector<uint8_t> data;
        for (int i = 0; i < 7; i++)
            data.push_back(buff[i]);
        serialPort->Write(data);

        timeHeart = getSystTime(); // 更新心跳时间
    }

    /**
     * @brief 清除关节故障
     *
     * @param joint
     */
    void clearErrJoint(JointNum joint)
    {
        if (!isOpen)
            return;

        uint8_t buff[6];   // 多发送一个字节
        uint8_t check = 0; // 校验位

        buff[0] = USB_FRAME_HEAD; // 帧头
        buff[1] = USB_ADDR_CLEAR; // 地址
        buff[2] = 5;              // 帧长
        buff[3] = (uint8_t)joint;

        for (size_t i = 0; i < 4; i++)
            check += buff[i];
        buff[4] = check;

        // 循环发送数据
        std::vector<uint8_t> data;
        for (int i = 0; i < 6; i++)
            data.push_back(buff[i]);
        serialPort->Write(data);

        timeHeart = getSystTime(); // 更新心跳时间
        usleep(10 * 1000);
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
