#!/usr/bin/env python3
from rknnlite.api import RKNNLite
import pkg_resources

# 打印 RKNNLite 支持的方法
rknn = RKNNLite()
print("RKNNLite methods:\n", dir(rknn), "\n")

# 打印 rknn_toolkit_lite2 安装版本
version = pkg_resources.get_distribution("rknn_toolkit_lite2").version
print("rknn_toolkit_lite2 version:", version)
