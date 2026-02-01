#!/bin/bash
set -e
# config="603"
config="901"
cd /home/lww/project/07_Miner/ESP-Miner-v2.12.2

# 1. 更新子模块
# git submodule update --init --recursive

# 2. 设置 ESP-IDF
source /home/lww/usr/esp/esp-idf/export.sh

# 3. 构建 Web 前端
cd main/http_server/axe-os
npm ci
npm run build
cd ../../..

# 4. 编译固件
idf.py set-target esp32s3
idf.py build

# 5. 生成 NVS 分区（支持多种配置）
# for config in 102 201 202 203 204 205 207 302 303 400 401 402 403 601 602 701 702; do
#     /home/lww/usr/esp/esp-idf/components/nvs_flash/nvs_partition_generator/nvs_partition_generator.py generate config-${config}.cvs config-${config}.bin 0x6000
# done
if [ -f config-${config}.bin ];then
    rm config-${config}.bin
fi
if [ -f config.bin ];then
    rm config.bin
fi
/home/lww/usr/esp/esp-idf/components/nvs_flash/nvs_partition_generator/nvs_partition_gen.py generate config-${config}.cvs config-${config}.bin 0x6000
cp config-${config}.bin config.bin
# 6. 创建工厂镜像
# pip install esptool
./merge_bin.sh -c esp-miner-factory-${config}-v2.12.2.bin