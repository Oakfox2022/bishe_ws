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
 * @file show.hpp
 * @author Leo (leo@saishukeji.com)
 * @brief 绘制曲线图
 * @version 0.1
 * @date 2025-03-24
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <iostream>
#include "matplotlibcpp.hpp"
#include <vector>
#include <chrono>
#include <cmath>
#include <thread>

namespace plt = matplotlibcpp;

class Showing
{
private:
#define LEN_DATA 6 // 曲线长度

    int count = 1;                                      // 曲线数量
    double period = 0.05;                               // 采样周期:s
    int depth = 500;                                    // 数据深度
    double clock = 0.0;                                 // 时钟
    std::vector<double> time[LEN_DATA], data[LEN_DATA]; // 数据
    std::string labels[LEN_DATA];                       // 数据标签
    std::unique_ptr<std::thread> threadShow;            // 图表显示线程
    bool showing = false;                               // 显示标志位
    bool pushing = false;                               // 数据更新标志位

    /**
     * @brief 实时滑动显示曲线图
     *
     */
    void show()
    {
        while (pushing)
            ;

        plt::clf(); // 清空当前图像

        for (int i = 0; i < count; i++)
        {
            if (i == 0)
                plt::named_plot(labels[i], time[i], data[i], "r-"); // X 轴数据（红色）
            else if (i == 1)
                plt::named_plot(labels[i], time[i], data[i], "g-"); // Y 轴数据（绿色）
            else if (i == 2)
                plt::named_plot(labels[i], time[i], data[i], "b-"); // Z 轴数据（蓝色）
            else if (i == 3)
                plt::named_plot(labels[i], time[i], data[i], "y-"); // 其他数据（黄色）
            else if (i == 4)
                plt::named_plot(labels[i], time[i], data[i], "c-"); // 其他数据（青色）
            else if (i == 5)
                plt::named_plot(labels[i], time[i], data[i], "m-"); // 其他数据（品红色）
            else
                plt::named_plot(labels[i], time[i], data[i], "k-"); // 其他数据（黑色）
        }
        plt::legend();           // 添加图例
        plt::xlabel("Time (s)"); // 设定轴标签
        plt::ylabel("IMU Acceleration (m/s²)");
        // plt::ylim(-12, 12); // 固定Y轴范围(-,+)
        plt::pause(period);
    }

public:
    /**
     * @brief Construct a new Showing object
     *
     * @param num 显示曲线数量
     * @param per 采样周期（s）
     */
    Showing(int num, double per, bool enable)
    {
        count = num;
        if (count > LEN_DATA)
            count = LEN_DATA;
        period = per;
        showing = enable;

        // 启动显示子线程
        if (showing)
            threadShow = std::make_unique<std::thread>([this]()
                                                       {while (showing) {show(); } });
    };
    ~Showing() { close(); };

    /**
     * @brief 关闭图像显示线程
     *
     */
    void close(void)
    {
        if (showing)
        {
            showing = false;
            threadShow->join();
            std::cout << ("---- Thread matplot closed!!! ----\n") << std::endl;
        }
    }

    /**
     * @brief 更新显示数据
     *
     * @param index
     * @param da
     */
    void setData(int index, double da)
    {
        if (index >= LEN_DATA || !showing)
            return;
        pushing = true;

        if ((int)time[index].size() >= depth)
            time[index].erase(time[index].begin());
        if ((int)data[index].size() >= depth)
            data[index].erase(data[index].begin());

        time[index].push_back(clock);
        data[index].push_back(da);
        clock += period;
        pushing = false;
    }

    /**
     * @brief 设置曲线标签
     *
     * @param index
     * @param label
     */
    void setLabel(int index, std::string label)
    {
        if (index >= LEN_DATA)
            return;
        labels[index] = label;
    }
};
