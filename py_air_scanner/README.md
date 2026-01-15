# py_air_scanner 使用指南（Python）

快速上手使用 Python 版 AIRScanner。

## 安装与导入

1、将py_air_scanner包拷贝到项目目录：<PROJECT_DIR>

2、在需要往导入py_air_scanner之前，加入如下代码：
```python
import sys
sys.path.append(r"<PROJECT_DIR>/py_air_scanner")

import py_air_scanner as air_scanner

s = air.Scanner()
```
