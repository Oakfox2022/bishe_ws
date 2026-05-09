#!/bin/bash

echo ">> 开始恢复机器人代码，请稍等..."
rm -rf /root/workspace/leaper_ros_kits/
sleep 1

echo ">> 正在解压..."
unzip -oq /opt/leaper_ros_kits.zip -d /root/workspace/

chmod -R 777 /root/workspace/leaper_ros_kits/ 
echo ">> 恢复完成!!!"
