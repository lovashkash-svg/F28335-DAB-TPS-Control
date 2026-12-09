# F28335-DAB-TPS-Control

基于 **TMS320F28335**（延旭 F28335 开发板 / CCS 20.5.0 环境）的 **三重移相（TPS, Triple Phase Shift）双有源桥 DC-DC 变换器** 闭环控制工程，附带 **MATLAB/Simulink** 与 **PLECS** 仿真模型。

> ⚠️ **高压安全提示**：本工程包含电力电子变换器驱动与闭环控制代码。上电测试前请务必确认采样分压比、死区时间、过压/不平衡保护阈值与实际硬件一致，并在低压或无功率条件下先通过 CCS Watch 调试验证发波与保护逻辑。

---

## 目录结构

```text
F28335-DAB-TPS-Control/
├── firmware/                  # CCS 工程（原 test-lock-loop 闭环工程）
│   ├── app/                   # 应用层源码
│   │   ├── main.c             # 系统初始化与主循环
│   │   ├── board_init.c       # 系统时钟、XINTF、ePWM GPIO 及中断初始化
│   │   ├── isr.c              # ePWM1 / Timer0 中断服务函数
│   │   ├── control.c          # 软启动、PI 电压闭环、TPS 动态 D1/D2 计算与保护
│   │   ├── pwm_tps.c          # ePWM1~4 TPS 移相发波与 Trip-Zone 封波
│   │   └── adc8162.c          # ADCS8162 外扩 16 位并行 ADC 采样与换算
│   ├── include_app/           # 应用层头文件与参数配置（user_config.h 等）
│   ├── include/               # TI DSP2833x 官方头文件
│   ├── source/                # TI DSP2833x 外设驱动源码
│   ├── cmd/                   # RAM / Flash 链接脚本（默认 28335_RAM_lnk.cmd）
│   └── targetConfigs/         # 仿真器配置（USB200.ccxml 等）
└── simulation/                # 仿真建模文件
    ├── plecs/
    │   └── onlyfortest.plecs  # PLECS 4.9 仿真模型
    └── simulink/
        └── x1kw100khz10x2820x290x2880x29.slx  # MATLAB/Simulink 1kW 100kHz 仿真模型
```

---

## 核心功能特性

1. **三重移相（TPS）调制 (`app/pwm_tps.c`)**
   - 使用 `ePWM1` ~ `ePWM4` 输出 4 组互补带死区 PWM（默认死区 `300 ns`）：
     - `ePWM1A/B` -> `S11 / S12`
     - `ePWM2A/B` -> `S14 / S13`
     - `ePWM3A/B` -> `S22 / S24`
     - `ePWM4A/B` -> `S21 / S23`
   - 支持固定 `D1/D2` 模式（`TPS_D1D2_MODE_FIXED`）与动态优化 `D1/D2` 模式（`TPS_D1D2_MODE_DYNAMIC`）。
   - 采用 **Trip-Zone (OST)** 硬件级一键封波（`TPS_PWM_ForceAllLow`），确保故障或待机时 A/B 互补通道均强制拉低。

2. **外扩高速并行 ADC 采样 (`app/adc8162.c`)**
   - 通过 F28335 XINTF（`0x4000` 地址）读取 **ADCS8162**（8 通道 16 位双极性 `±10 V`）。
   - 通道 `IN1` / `IN2` 采样输出侧正负半母线电压 `Vc2`、`Vc3`（默认分压比 `40:1`，即 `780 kΩ / 20 kΩ`），并计算总输出电压 `g_vout_total` 与中点不平衡度 `g_vbalance`。

3. **软启动、闭环控制与多重保护 (`app/control.c`)**
   - **安全上电默认状态**：`PWM_OUTPUT_ENABLE_DEFAULT = 0`，上电后默认封波，需在 CCS Watch 中手动开启。
   - **三种运行模式**：手动移相调试模式（`g_manual_dphi_enable`）、开环观测模式（`g_control_enable = 0`）、软启动 + 电压 PI 闭环模式（`g_control_enable = 1`）。
   - **软件故障锁存与故障码 (`g_fault_code`)**：
     - `0`: 无故障 (`FAULT_NONE`)
     - `1`: ADC 采样超时 (`FAULT_ADC_TIMEOUT`)
     - `2`: ADC 输入超限 (`FAULT_ADC_RANGE`)
     - `3`: 总输出过压 (`FAULT_VOUT_OV`)
     - `4` / `5`: `Vc2` / `Vc3` 过压 (`FAULT_VC2_OV` / `FAULT_VC3_OV`)
     - `6` / `7`: `Vc2` / `Vc3` 负压异常 (`FAULT_VC2_NEG` / `FAULT_VC3_NEG`)
     - `8`: 上下母线不平衡超限 (`FAULT_BALANCE_OV`)

---

## 快速上手

### 1. CCS 导入与编译
1. 打开 **Code Composer Studio**（本工程开发于 CCS 20.5.0 / TI C2000 编译器 `18.12.3.LTS`）。
2. 选择 `File -> Import... -> CCS Projects`，定位到本仓库的 `firmware/` 目录导入工程 `test-lock-loop`。
3. 所有应用层关键参数（系统时钟、开关频率、死区、分压比、PI 参数、保护阈值）均集中在 [`firmware/include_app/user_config.h`](firmware/include_app/user_config.h)，按实际硬件修改后编译即可。

### 2. CCS Watch 常用调试变量
| 变量名 | 说明 |
| :--- | :--- |
| `g_pwm_output_enable` | PWM 输出总使能（`0` 封波，`1` 释放 Trip-Zone） |
| `g_manual_dphi_enable` | 手动移相调试开关（`1` 使用 `g_dphi_manual`） |
| `g_control_enable` | 闭环使能（`0` 开环，`1` 电压 PI 闭环） |
| `g_tps_d1d2_mode` | `0` 固定 `D1/D2`，`1` 动态计算 `D1/D2` |
| `g_vout_total`, `g_vc2`, `g_vc3` | 采样换算后的总输出电压与半母线电压 |
| `g_d1_cmd`, `g_d2_cmd`, `g_dphi_cmd` | 当前实际下发的 TPS 占空比/移相角 |
| `g_fault_latched`, `g_fault_code` | 故障锁存标志与故障码（排查后置 `g_fault_reset_request = 1` 复位） |

### 3. 仿真模型说明
- **PLECS**：使用 PLECS 4.9 及以上版本打开 `simulation/plecs/onlyfortest.plecs`。
- **MATLAB/Simulink**：使用 MATLAB 打开 `simulation/simulink/x1kw100khz10x2820x290x2880x29.slx`（1 kW / 100 kHz 变换器模型）。

---

## License

本项目采用 [MIT License](LICENSE) 开源。
