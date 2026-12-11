#!/bin/bash
# 在妙算3上原生编译（不要在本机交叉编译，避免 glibc 版本不兼容）
set -e
cd "$(dirname "$0")"

mkdir -p build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j"$(nproc)"

echo "build done: build/bin/m400_data_acquisition"
echo "run on Manifold 3: ./build/bin/m400_data_acquisition"