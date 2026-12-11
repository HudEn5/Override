# Bartmoss 蓝方路线交接 · 2026-12-12

## 从这里开始

1. 解压整个包，在 VS Code 中打开含 `makefile` 和 `.vscode` 的 `Override` 文件夹。安装 VEX Robotics 扩展，选用 C++ SDK `V5_20240802_15_00_00`。包内 `build/Bartmoss.bin` 是本次默认构建产物，`BUILD-ID.txt` 记录 Git 提交和固件 SHA-256。
2. 核对接线后在 VEX 扩展中选择 **槽位 3**，构建并下载 **Bartmoss**。将手臂放在机械起点，车摆到蓝方实测起点，启动后保持静止直到惯导校准结束。
3. 无场控时，按 **↓** 从起点执行本次整条试验路线。按 **A** 运行原路线，场控自动也走原路线。按 **B** 或拨动摇杆可退出本地自动。
4. 采集时将手柄通过 USB 接电脑，保持与主控无线连接。在工程根目录执行 `node scripts/monitor-drive-websocket.mjs 120`，用 Y 开启回传，完成后再按 Y 关闭。原始记录保存在 `build/data`。接收器需要 Node.js 22 或更高版本。

## 实车接线

| 设备 | 配置 |
| --- | --- |
| 左底盘 LF / LM / LBD / LBU | 17 / 18 / 19 / 20，6:1 |
| 右底盘 RF / RM / RBD / RBU | 6 / 8 / 9 / 10，6:1 |
| ArmL / ArmR | 11 / 2，36:1，右侧反转 |
| 夹爪 / 惯导 / 气动 | 智能口 1 / 智能口 4 / 三线 H |

电机方向和端口详见 [control-config.h](../include/control-config.h)。轮径 2.75 英寸，主动齿轮 30 齿、从动 36 齿，轮距 325 mm。

## 路线修改与验收

在 [route.cpp](../src/route.cpp) 修改动作参数。下表 STEP 编号对应按 ↓ 启动的 `reverse_pickup` 整线；A 的步骤编号不同。

| 步骤 | 本版动作 | 实车核对 |
| --- | --- | --- |
| 18 → 19，第一组 Cup 放蓝座 | 250 mm 直行；最后 20 mm 内两侧同向且轮速均降到 100 rpm 以内时，可直接接 4 V、380 ms 推靠 | 若肉眼感觉顿一下，在原始日志查 DPH 的交接轮速和剩余距离 |
| 23 → 26，第二组 Cup 前换向 | 后退 300 mm，右转到绝对航向 77°，前进 600 mm，再慢进 80 mm | 旧三轮换向平均 2.42 s；当时为空场测试，实际夹取率待测 |
| 37～43，前往导入桶 | 退离蓝座后分步转向和前进，对准 55°，以 **3 V 推 460 ms** 再闭爪 | A 和 ↓ 共用 460 ms；观察桶前推靠深度和夹取 |
| 48 → 49，最后一组回蓝座 | 405 mm 直行；规划结束、车停稳且剩余 0～25 mm 时，可交给 4 V、300 ms 推靠 | 原 12 mm 窗口三次超时。复测须同时确认进入 STEP 49、车头限位卡实以及整线结果 |

02:41 的三轮是历史对照，其中两轮整线 DONE，一轮在 STEP 58 报 SPEED ERR。当前 25 mm 窗口和 460 ms 推靠组合仍待整线实车确认。请记录带载情况、结束 STEP、结果及总耗时。完整动作说明见[路线指南](ROUTE_GUIDE.md)。

## VS Code 报红时

打开“问题”面板核对文件和行号。本次两条诊断均指向 `runtime-info.cpp` 第 21 行。恢复包内的 `.vscode/c_cpp_properties.json` 和 `.vscode/settings.json` 后，两条诊断消失。复现时对照这两份配置：Windows 使用 SDK 的 `arm-none-eabi/armv7-ar/thumb` 头文件目录，工作区不单独指定 `gcc/include/sys` 为系统搜索路径。在 Windows 工程根目录运行 `.\scripts\build.ps1 -Rebuild` 可单独验证固件编译。
