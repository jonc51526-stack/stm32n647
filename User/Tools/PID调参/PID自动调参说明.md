# PID 自动调参框架说明

## 目标

本目录用于底盘 4 个编码器电机速度环的自动调参。PC 端通过无线串口 `COM7` 与 MCU 通信，下发 PID 和目标角速度命令，MCU 通过 `USART2 printf` 返回调参数据。

自动调参流程采用“实车阶跃测试 -> 采集数据 -> AI/规则分析 -> 给出下一轮 PID”的闭环方式。AI 分析时需要同时参考 `PID调试方法.md` 和本轮测试输出数据。

## 通信约定

PC 下发使用 `packet_protocol` 二进制帧，不使用 ASCII 文本命令。

```text
PACKET_CMD_SET_PID      float[4]: motor_id, Kp, Ki, Kd
PACKET_CMD_MOTOR        float[4]: omega0, omega1, omega2, omega3
PACKET_CMD_TUNE_STREAM  uint8[1]: 0关闭，1开启
PACKET_CMD_TUNE_RESET   空payload
```

MCU 上报使用文本行：

```text
PT,seq,ms,sp0,fb0,u0,cnt0,sp1,fb1,u1,cnt1,sp2,fb2,u2,cnt2,sp3,fb3,u3,cnt3
EV,ms,event,args...
```

其中 `sp/fb` 是 `omega * 1000` 后的整数，`u` 是 PWM/PID 输出，`cnt` 是本周期编码器增量。

## 测试工况

后续测试按以下轮胎目标角速度执行：

```text
前进/后退阶跃:
  omega = 6.00
  四个轮同向同速

原地转向阶跃:
  omega = 2.50
  左右两侧轮反向

差速前进阶跃:
  快侧 omega = 8.00
  慢侧 omega = 4.00
  左右两侧轮同向不同速
```

PID 分组策略：

```text
前进/后退 + 差速前进: 使用同一套速度环 PID
原地转向: 可单独使用一套速度环 PID
```

也就是说，自动调参后续至少需要维护两组 PID 配置：

```text
drive_pid: 前进、后退、差速前进使用
turn_pid:  原地转向使用
```

每组 PID 仍然可以按 4 个电机分别保存参数。

## 正式流程

运行一轮测试：

```powershell
python run_once.py
```

当前单轮基础阶跃动作：

```text
1. 开启 TUNE_STREAM
2. 下发 4 个电机 PID
3. stop 0.5s
4. +target_omega 1.0s
5. stop 0.5s
6. -target_omega 1.0s
7. stop 0.5s
8. 关闭 TUNE_STREAM
```

后续正式调参时，应按“前进/后退、原地转向、差速前进”分别采集数据，并根据对应 PID 分组分析。

## 输出文件

每轮结果保存到：

```text
runs/run_YYYYMMDD_HHMMSS/
```

主要文件：

```text
raw.txt          原始串口文本，排查通信问题用
telemetry.csv    解析后的四电机采样数据
events.csv       MCU 事件记录
manifest.json    本轮配置、样本数、丢帧检查
```

`runs/` 是运行输出目录，测试数据不作为正式框架内容保留。

## 文件说明

```text
config.json          串口、测试时长、目标速度、当前 PID 配置
packet_client.py     构造并发送 packet_protocol 二进制帧
telemetry_parser.py  解析 PT / EV 文本行
serial_capture.py    串口接收、raw.txt 保存、结构化解析
test_runner.py       单轮阶跃测试流程
run_once.py          正式单轮测试入口
PID调试方法.md       AI 判断 PID 调整方向的依据
requirements.txt     Python 依赖
PID自动调参说明.md   当前说明文档
```

## AI 分析要求

AI 分析时读取：

```text
PID调试方法.md
telemetry.csv
events.csv
manifest.json
```

分析重点：

```text
rise time
overshoot
steady-state error
settling behavior
PWM 是否长时间饱和
停止后的残余速度
正反向一致性
四个电机之间的一致性
```

当通信数据不完整、事件缺失、序号丢帧明显时，不允许更新 PID。

## 安全要求

- 每轮测试结束或异常退出时必须发送 `MOTOR 0,0,0,0`。
- 串口数据不完整、事件缺失或有明显丢帧时，不更新 PID。
- PID 单轮变化必须限幅，避免实车失控。
- 若出现严重超调、长时间 PWM 饱和或车辆动作异常，应停止自动调参。
