# 交接文档：UR5_Waste_sorting 本机环境核查与搭建（给 Codex）

> 用途：请在用户的 Windows 笔记本上执行本文档，**收集环境信息并完成开发环境搭建**，最后按第 5 节模板把结果回报给用户（用户会转交给另一个助手继续后续开发）。
> 仓库：https://github.com/kevxiaox/UR5_Waste_sorting（公开）

---

## 0. 硬性边界（必须遵守）

1. **不连接、不控制机器人**：不要运行任何带 `--robot-ip` 的命令，不要运行 `tools/check_robot.py`，不要修改网卡 IP。
2. **不修改仓库代码**，不 commit、不 push。只允许新建被 `.gitignore` 忽略的东西（`.venv/`、`logs/`、`__pycache__/`）。
3. **所有 Python 包只装进仓库内的虚拟环境 `.venv`**，不要装进系统 Python。
4. 需要管理员权限、重启电脑、或卸载已有软件时，**先问用户**。
5. 某步失败时：记录完整报错，不要自行绕过安全检查或改项目配置；能继续的后续步骤继续做，最后统一回报。
6. 所有命令在 **PowerShell** 中执行。

## 1. 已知信息（无需再收集）

| 项目 | 值 |
|---|---|
| 系统 | Windows 11 家庭版 25H2，内部版本 26200.9974 |
| 显卡 | NVIDIA GeForce RTX 4050 Laptop，6 GB 显存，驱动 32.0.15.9191（= 591.91） |
| 内存 | 15.8 GB（空闲时约 68% 占用） |
| 磁盘 | E: 为独立 NVMe，用于开发；C:/D: 在另一块盘 |
| ZED SDK | **用户说已安装**（版本、路径待核实） |
| 项目要求 | Python 3.13（实验室实测版本）；numpy 2.5.4、opencv-python 5.0.0.93、torch 2.14.1、torchvision 0.29.1、ultralytics 8.4.183、ur_rtde；ZED Python API（pyzed，不在 PyPI，需用 SDK 自带 `get_python_api.py` 安装） |
| 云端验证结果（Linux, CPU） | `integrated_robot` 101 个测试全部通过；`vision_workspace` 118 个全部通过 |

---

## 2. 第一阶段：只读信息收集（不安装任何东西）

逐条执行，**完整保留输出**用于回报。

```powershell
# 2.1 显卡驱动与 CUDA 能力（重点：右上角 "CUDA Version"）
nvidia-smi

# 2.2 ZED SDK 安装位置、版本、相关环境变量
Get-ChildItem "C:\Program Files (x86)\ZED SDK" -ErrorAction SilentlyContinue | Select-Object Name
Get-ChildItem Env: | Where-Object Name -match "ZED|CUDA"
Get-ChildItem "C:\Program Files\NVIDIA GPU Computing Toolkit\CUDA" -ErrorAction SilentlyContinue | Select-Object Name

# 2.3 已有的 Python / Git / VS Build Tools
py --list
git --version
Get-ChildItem "C:\Program Files (x86)\Microsoft Visual Studio\Installer\vswhere.exe" -ErrorAction SilentlyContinue | ForEach-Object { & $_.FullName -products * -format text | Select-String "displayName|installationVersion" }

# 2.4 WSL / Docker 现状（只查看）
wsl --status
wsl -l -v
docker --version

# 2.5 网卡（确认有无有线网口；只查看，不要修改）
Get-NetAdapter | Select-Object Name, InterfaceDescription, Status, LinkSpeed

# 2.6 E 盘空间
Get-PSDrive E | Select-Object Used, Free
```

**ZED 相机实测**（需要用户配合把 ZED Mini 插到 USB 3.0 口）：
- 让用户打开开始菜单里的 **ZED Explorer**，确认能否看到实时画面；记录 ZED Explorer 显示的 SDK 版本与相机型号/序列号（序列号只记录是否识别，不必回报具体数字）。
- 若 SDK 目录下有 `tools\ZED_Diagnostic.exe`，可运行一次并记录结论。

如果 ZED SDK 找不到，**停止第 3 节第 3.4 步**，在回报中说明，并询问用户 SDK 实际安装路径。

---

## 3. 第二阶段：搭建开发环境

### 3.1 安装缺失的基础软件（缺什么装什么，装前告知用户）
- **Python 3.13 64 位**（python.org，勾选 "Add python.exe to PATH"）。若 `py --list` 已有 3.13 则跳过。
- **Git for Windows**（默认选项）。
- 暂**不需要**安装 VS Build Tools，除非 3.3 中 `ur_rtde` 安装失败。

装完后**新开**一个 PowerShell 再继续。

### 3.2 克隆仓库、创建虚拟环境
```powershell
setx PIP_CACHE_DIR E:\cache\pip
mkdir E:\dev -Force; cd E:\dev
git clone https://github.com/kevxiaox/UR5_Waste_sorting.git
cd E:\dev\UR5_Waste_sorting
py -3.13 -m venv .venv
# 若下一行提示禁止运行脚本，先执行：Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
.\.venv\Scripts\Activate.ps1
python --version          # 应为 3.13.x，且提示符带 (.venv)
python -m pip install --upgrade pip
```
之后**每一条 pip / python 命令都必须在已激活 `(.venv)` 的窗口中执行**。

### 3.3 安装依赖
```powershell
cd E:\dev\UR5_Waste_sorting\integrated_robot
python -m pip install -r requirements.txt          # ur_rtde
```
- 若 `ur_rtde` 无可用 Windows 轮子而需编译失败：**记录报错并跳过**，不要自行安装 Boost/编译；回报即可。

**GPU 版 torch（Windows 下 PyPI 默认是 CPU 版，必须指定 PyTorch 源）**：
- 先看 2.1 中 `nvidia-smi` 的 `CUDA Version`：
  - ≥ 13.0：使用 `cu130` 源；
  - 12.x：到 https://pytorch.org/get-started/locally/ 查 torch 2.14.1 对应的 `cu12x` 源。
- 安装前先到 pytorch.org 确认该源确有 torch 2.14.1 的 Windows / cp313 轮子。
```powershell
python -m pip install torch==2.14.1 torchvision==0.29.1 --index-url https://download.pytorch.org/whl/cu130
python -m pip install -r requirements-vision.txt   # 其余：ultralytics、numpy、opencv
python -m pip check
```
- 安装 requirements-vision.txt 后，确认 torch **没有被覆盖成 CPU 版**（见 3.5 第 2 条）。若被覆盖，用上面的 `--index-url` 命令加 `--force-reinstall --no-deps` 重新安装 torch/torchvision。

### 3.4 安装 ZED Python API（pyzed）到虚拟环境
```powershell
# 路径按 2.2 查到的实际 SDK 路径调整
python "C:\Program Files (x86)\ZED SDK\get_python_api.py"
```

### 3.5 验证
```powershell
cd E:\dev\UR5_Waste_sorting
python -c "import numpy, cv2; print('numpy', numpy.__version__, 'cv2', cv2.__version__)"
python -c "import torch, torchvision; print('torch', torch.__version__, 'tv', torchvision.__version__, 'cuda', torch.cuda.is_available(), torch.cuda.get_device_name(0) if torch.cuda.is_available() else '-')"
python -c "import ultralytics; print('ultralytics', ultralytics.__version__)"
python -c "import rtde_receive, rtde_control, rtde_io; print('ur_rtde OK')"
python -c "import pyzed.sl as sl; print('pyzed OK', sl.Camera().get_sdk_version())"
python -c "from ultralytics import YOLO; m=YOLO(r'integrated_robot\vision\weights\best.pt'); print(m.names)"
```
期望：`cuda True` 且设备名含 RTX 4050；YOLO 类别为 `aluminum_can, paper_cup, plastic_bottle, sponge`。

**笔记本双显卡**：若 `cuda False` 或 ZED 报找不到 GPU，提示用户在「设置 → 系统 → 屏幕 → 显示卡」中把 `E:\dev\UR5_Waste_sorting\.venv\Scripts\python.exe` 设为「高性能」，并接上电源后重试。

### 3.6 运行全部测试与离线回放（无硬件、模拟机器人）
```powershell
cd E:\dev\UR5_Waste_sorting\integrated_robot
python -m unittest discover -s tests                # 期望：Ran 101 tests ... OK
foreach ($f in "plastic_bottle","paper_cup","sponge","aluminum_can") {
  python run_sorting.py --replay "fixtures/vision/${f}_stable.jsonl"
  Start-Sleep -Seconds 2                            # 必须间隔，见第 4 节已知问题 1
}
cd E:\dev\UR5_Waste_sorting\vision_workspace
python -m unittest discover -s tests                # 期望：Ran 118 tests ... OK
```
每次回放期望输出 `SIMULATION`、`RESULT: COMPLETED`、`sorted 1 object(s)`。

### 3.7 实时相机 + 模拟机器人（需用户在场，可选）
仅在 3.5 中 pyzed 与 CUDA 均正常时进行：
```powershell
cd E:\dev\UR5_Waste_sorting\integrated_robot
python run_sorting.py --zed
```
这条命令**不带 `--robot-ip`，使用模拟机器人**。请用户观察窗口中相机画面与区域叠加框是否与桌面对得上；按 `Q` 退出。记录是否出画面、是否检测到物体、有无报错。

---

## 4. 已知问题（不要当成新故障上报，但若现象不同请说明）

1. **同一秒内连续回放会被拒绝**：任务 ID 按秒+帧号生成（`integrated_robot/run_sorting.py:166`），并与持久日志 `logs/sim_sorting.jsonl` 查重，第二次会出现 `REFUSED ... Duplicate task ID` / `sorted 0`。回放之间间隔 ≥1 秒即可。**不要修改代码。**
2. `download.pytorch.org` 在某些网络下会被拦截；若 pip 卡住无进度超过 10 分钟，记录并告知用户。
3. `vision_workspace/Vision_Module_Final.zip` 实际是一个目录（不是压缩包），属正常。
4. `vision_workspace/test_zed.py` 是硬件脚本，不是单元测试，不会被 `unittest discover` 收集。

---

## 5. 回报模板（请按此格式填写后交给用户）

```markdown
### A. 环境信息
- nvidia-smi：驱动版本 = ___；CUDA Version = ___；显存 = ___
- ZED SDK：版本 = ___；安装路径 = ___；CUDA 相关环境变量 = ___
- ZED Explorer：相机型号 = ___；是否出画面 = 是/否；USB 口 = 3.0/2.0
- Python：py --list 输出 = ___；venv 内 python --version = ___
- Git 版本 = ___；VS Build Tools = 有/无
- WSL：状态 = ___；已装发行版 = ___；Docker = 有/无（版本）
- 有线网卡：有/无（型号）
- E 盘剩余空间 = ___

### B. 安装结果（每项：成功 / 失败+报错摘要 / 跳过+原因）
- ur_rtde：___（版本 ___）
- torch：___（版本 ___，使用的源 ___）
- torchvision / ultralytics / numpy / opencv：___
- pyzed：___
- pip check：___

### C. 验证结果
- torch.cuda.is_available() = ___；设备名 = ___
- pyzed get_sdk_version() = ___
- YOLO 权重类别 = ___

### D. 测试结果
- integrated_robot：Ran ___ tests，结果 ___（若失败，附失败测试名与报错）
- vision_workspace：Ran ___ tests，结果 ___
- 回放：plastic_bottle ___ / paper_cup ___ / sponge ___ / aluminum_can ___
- （可选）run_sorting.py --zed：是否出画面 ___；检测到的类别与置信度 ___；报错 ___

### E. 问题与偏差
- 与本文档预期不一致的地方、完整报错、你做过的任何非文档步骤：___
- 需要用户决定的事项：___
```
