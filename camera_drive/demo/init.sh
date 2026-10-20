#!/bin/bash

# 根据geac设备底软是jp5还是jp6使用不同的编解码库
version=$(cat /proc/version)
# 判断设备是jp5还是jp6
if echo $version | grep -q "jp5"; then
    # 如果是jp5，将codec_so/jp5/的内容拷贝到lib下
    cp -a ../lib/codec_so/jp5/* ../lib/
elif echo $version | grep -q "jp6"; then
    # 如果是jp6，将codec_so/jp6/的内容拷贝到lib下
    cp -a ../lib/codec_so/jp6/* ../lib/
else
    echo ""
fi

# 获取当前目录的父目录
parent_dir=$(dirname "$(pwd)")

# 追加lib/sensorlib到路径中
final_path="${parent_dir}/lib/sensorlib"

# 检查路径是否存在
if [ ! -d "$final_path" ]; then
    echo "Error: Directory $final_path does not exist."
    exit 1
fi

# 检查/etc/ld.so.conf中是否已经有未被注释的相同路径
if grep -q "^${final_path}$" /etc/ld.so.conf; then
    echo "The path $final_path is already correctly added to /etc/ld.so.conf."
    sudo ldconfig
    exit 0
fi

# 从/etc/ld.so.conf中找到所有包含lib/sensorlib的行并注释它们
sudo sed -i "s/^.*lib\/sensorlib.*/# &/g" /etc/ld.so.conf

# 将路径追加到/etc/ld.so.conf中
echo "$final_path" | sudo tee -a /etc/ld.so.conf > /dev/null

# 更新动态链接器的缓存
sudo ldconfig

# 检查是否存在 /dev/gmslcam 设备节点
if ls /dev/gmslcam* 1>/dev/null 2>&1; then
    sudo chown nvidia:nvidia /dev/video*
    sudo chown nvidia:nvidia /dev/gmslcam*
else
    sudo chown nvidia:nvidia /dev/video*
fi

sudo chown nvidia:nvidia /dev/ttyTHS1
sudo chown nvidia:nvidia /dev/ttysWK2

# 输出确认信息
echo "Path $final_path has been added to /etc/ld.so.conf and ldconfig cache updated."
