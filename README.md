# 双轮足平衡控制

## 工程目录

| 目录 | 工程 | 主控 |
|---|---|---|
| `串联腿/底盘` | DM串联腿底盘 | STM32H723 |
| `并联腿/底盘` | 并联腿底盘 | STM32F407 |
| `并联腿/云台` | 并联腿配套云台 | STM32F407 |

各工程保留原来的`Core`、`Drivers`、`Middlewares`、`User`分层，以及CubeMX配置、启动文件、链接脚本和CMake配置。`User/Matlab`保留本工程根目录下的增益计算脚本。第三方源码及工程需要的DSP库随仓库保存，无需子模块。

## 编译

准备ARM GNU Toolchain（`arm-none-eabi-gcc`及newlib）、CMake和Ninja。并联底盘的CMake配置要求4.1及以上；其余工程可使用同一版本。编译前确认工具链在PATH中。

```bash
git clone https://github.com/istics1998/Balanced-Legs_2-wheels.git
cd Balanced-Legs_2-wheels

cmake -S "串联腿/底盘" -B "build/串联底盘" -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build "build/串联底盘"

cmake -S "并联腿/底盘" -B "build/并联底盘" -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build "build/并联底盘"

cmake -S "并联腿/云台" -B "build/并联云台" -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build "build/并联云台"
```

烧录接口按各工程的OpenOCD配置和实际调试器选择。引脚、时钟、CAN及外设配置见各目录的`wheel_leg.ioc`。

## 控制代码

VMC位于`User/Algorithm/vmc`，底盘任务位于`User/App/Chassis_Task`。串联腿和并联腿分别使用各自的杆长、电机方向、零位和控制参数，不能互换固件。

保留当前最终源码及原有调试开关。串联底盘当前仍使用零输出调试调用；并联底盘保留当前正常指令调用。烧录前应按实际调试阶段核对发送支路。并联底盘采用`-O3`替代`-Ofast`，避免优化器忽略非有限数检查。

## 核验范围

两个底盘的VMC数学关系和异常分支已完成主机检查；三个工程共146个应用层及Core C文件通过主机语法检查。头文件大小写和缺少标准头文件的问题已处理，云台控制逻辑保持原样。当前环境缺少ARM交叉编译器，未完成三个工程的固件链接、烧录或实机验证；上述命令为工程构建入口，不表示已完成整机测试。并联腿支撑力反算修正后，离地阈值仍需按实机重新核对。

仓库不包含旧版本、补丁、备份、构建结果、仿真缓存和调试日志。第三方组件保留原许可声明。
