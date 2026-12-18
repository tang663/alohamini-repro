# 05 语音控制（栈 A：robot_agent + 树莓派远程音频，AlohaMini 2edu）

目标：对机器人说“举双手”“拿酒瓶”“拿蓝色方块”，系统完成 **远程录音 → 语音识别 → 规划 → 校验 → 调用动作脚本 → 语音播报**。

**机型**：语音控制当时在 **AlohaMini 2edu** 上跑，Host 用 `--robot_model alohamini2edu`。若你的机器是 2 Pro，改用 `alohamini2pro`。

**两个版本**：
- **早期 DeepSeek 版**（本文 1–7 节，`~/robot_agent/`）：FunASR/Google STT + DeepSeek + edge-tts；
- **最终跑通的阿里云百炼版**（第 8 节，`~/robot_agent_aliyun_独立目录/robot_agent_aliyun/`）：Qwen3-ASR-Flash + qwen-plus + CosyVoice，含关键词直连，完整流程见 `reference/voice/语音控制手臂抬起_完整流程.md`。

## 1. 组件与数据流

- **硬件**：原机 RGB 摄像头（用于“拿酒瓶/拿方块”的视觉流程）+ 一个外接麦克风（接树莓派，用于收音；播报用喇叭）。不需要 RealSense。

```
[树莓派麦克风] ──SSH arecord──► PC: WAV
                                  │
                                  ▼
                 STT：FunASR（本地，可选）或 Google STT
                                  │ 文本
                                  ▼
                 llm_planner.py（DeepSeek API）→ {"dsl": {...}, "reply": "..."}
                                  │
                    dsl_validator.py 校验
                                  │
                    executor_ros.py 分派
                     ├─ RAISE_ARMS → subprocess: raise_arms_action.py
                     └─ PICK_BOTTLE → subprocess: move_lift_with_vision_5.py
                                  │
                 PC: edge-tts 合成音频 → SSH 树莓派 aplay 播放
```

| 文件（PC `~/robot_agent/`） | 作用 | 参考实现 |
|---|---|---|
| `voice_agent.py` | 主循环：录音 → 识别 → 规划 → 校验 → 执行 → 播报 | `reference/voice/voice_agent.py` |
| `llm_planner.py` | DeepSeek Chat 规划器；`SYSTEM_PROMPT` 定义可用 DSL | `reference/voice/llm_planner.py` |
| `dsl_validator.py` | DSL 结构校验（类型、必填字段、组合结构递归） | `reference/voice/dsl_validator.py` |
| `executor_ros.py` | 把 DSL 分派到实际动作（子进程调脚本） | `reference/voice/executor_ros.py`（早期完整版，缺 `PICK_BOTTLE`；需按本机最终版补） |
| `remote_audio.py` | SSH 调树莓派 `arecord` 录音、`aplay` 播放 | `reference/voice/remote_audio.py` |
| `raise_arms_action.py` | MoveIt 同时控制左右臂举到指定关节角 | `reference/voice/raise_arms_action.py` |
| `move_lift_with_vision_5.py` | 方块识别 + 底盘对准 + 升降 + 右臂夹取 | `reference/voice/move_lift_with_vision_5.py` |
| `pi_audio_io.py`（树莓派） | 树莓派端播放辅助脚本（被 `remote_audio.py` SSH 调用） | `reference/raspberrypi/pi_audio_io.py` |

## 2. 环境准备

### PC

```bash
conda activate <你的ROS环境外的普通环境>     # 语音主程序用系统 python3.10 也可，但需装：
pip install openai edge-tts pygame SpeechRecognition
# 若用 FunASR 本地识别（可选，模型较大）：
pip install funasr modelscope soundfile
# 话题通信的 Python 包
pip install pyzmq opencv-python "numpy<2"
```

DeepSeek Key 用环境变量，**不要写进代码**：

```bash
export DEEPSEEK_API_KEY='sk-你的新Key'
# 永久生效写入 ~/.bashrc 后 source ~/.bashrc
```

> 对话中旧 Key 已在公开分享链接里出现，必须吊销重开（<https://platform.deepseek.com/api_keys>）。

### 树莓派

```bash
which arecord aplay
arecord -l          # 找到麦克风设备，如 plughw:CARD=amcameraforward,DEV=0
aplay -l
```

`remote_audio.py` 顶部按实际修改：

```python
PI_HOST = "pi5@<PI_IP>"        # 对话里是 pi5@192.168.8.121
PI_SCRIPT = "/home/pi5/pi_audio_io.py"
MIC_DEVICE = "plughw:CARD=amcameraforward,DEV=0"
```

## 3. 启动顺序

1. **树莓派**：启动 `alohamini_host`（见 02/04）；启动 `simple_image_server.py`（5556）。
2. **PC**：启动 `alohamini_moveit_config hardware_execution.launch.py`，调用 `command_enable`（`raise_arms_action.py` 和 `move_lift_with_vision_5.py` 都需要 `/move_action`）。
3. **PC**：进入 `~/robot_agent`，确认 `dsl_validator.py`、`executor_ros.py` 在同目录（`voice_agent.py` 直接 `from ... import ...`）。
4. **PC**：

```bash
cd ~/robot_agent
python3 voice_agent.py
```

启动后会播报“语音助手已启动”，然后循环等待说话。

## 4. DSL 与规划器

`llm_planner.py` 的 `SYSTEM_PROMPT` 定义了原子动作，DeepSeek 被要求只输出 `{"dsl": {...}, "reply": "..."}`：

| DSL | 参数 | 处理 |
|---|---|---|
| `RAISE_ARMS` | — | 子进程运行 `raise_arms_action.py` |
| `PICK_BOTTLE` | `target_height_mm`（默认 80） | 子进程运行 `move_lift_with_vision_5.py`（对话最终版把高度写死在 `main()` 的 80，或按参数传） |
| `REPORT` | `message` | 只播报 `reply`，不执行动作 |
| `SEQUENCE` / `PARALLEL` / `IF` | `children` / `condition` | 递归校验与执行（当前机器人主要用前两类） |
| 其他已注册但未实现的动作 | `NAVIGATE_TO`、`DOCK_AT`、`DETECT`、`PICK_UP`、`PLACE_IN`、`CHASE`、`STOP`、`WAIT` | 仅保留接口，未接机器人能力 |

`executor_ros.py` 的改造要点（对话结论）：
- 不要在 `voice_agent.py` 里另起后台 `rclpy.spin` 线程，否则和子进程/节点回调冲突；
- `_pick_bottle` 与 `_raise_arms` 都用 `subprocess.run(["python3", "<脚本>"])` 独立进程执行，便于隔离 ROS 初始化与 ZMQ 连接；
- 需要等待子进程返回码判定成功。

## 5. 录音与播报

- 录音：`remote_audio.py` 的 `record_on_pi()` 通过 SSH 在树莓派执行：
  ```bash
  arecord -D plughw:CARD=amcameraforward,DEV=0 -t wav -f S16_LE -r 16000 -c 1 \
          -V mono -s 1.5 -d 10 /home/pi5/<file>.wav
  ```
  说话后静音 1.5 s 自动结束，最多 10 s；随后 `scp` 回 PC。旧版是固定录 5 秒，延迟高 2–4 秒。
- 播报：`play_on_pi(text)` 用 `edge-tts` 在 PC 合成 MP3/WAV，base64 通过 SSH 传到树莓派，调用 `~/pi_audio_io.py` 用 `aplay` 播放；播放前若 `aplay` 报 `audio open error 524`，先 `fuser -k` 清占用或等设备释放。
- 若 FunASR 未安装或加载失败，`voice_agent.py` 自动回退 Google STT（需要外网）；对话里长期是回退状态也能用。

## 6. 验收

| 步骤 | 操作 | 期望 |
|---|---|---|
| 文本规划单独测 | `python3 llm_planner.py` | 打印“拿蓝色方块”的 DSL + reply |
| 录音单独测 | 在 `remote_audio.py` 里跑 `record_on_pi()` | 落地一个 wav，能听清你说话 |
| 举双手单独测 | `python3 raise_arms_action.py` | 双臂同时抬起到目标关节角 |
| 抓方块单独测 | `python3 move_lift_with_vision_5.py` | 完成 04 的抓取流程 |
| 全链路 | `python3 voice_agent.py` 说“举双手” | 识别→DSL→双臂举起→播报“任务完成” |

## 7. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `DEEPSEEK_API_KEY 未设置` | 环境变量没导出 | `export DEEPSEEK_API_KEY=...` |
| `openai` 版本不兼容（proxy/httpx 报错） | openai 1.x 与 httpx 版本冲突 | `pip install "httpx==0.27.2"`（对话中的版本） |
| `FunASR 未就绪` | 没装或 import 失败 | 忽略，自动回退 Google STT；或按官方装 funasr |
| `DSL 不合法: 未知 DSL 类型: RAISE_ARMS` | `dsl_validator.py` 是旧版 | 用 `reference/voice/dsl_validator.py` 覆盖 |
| `Full dictionary is not installed for 'zh'` | 树莓派 espeak 缺少中文语音 | 不影响 `edge-tts` 播报；忽略或安装中文语音包 |
| `aplay: audio open error 524` | 音频设备被占/未释放 | 重启前 `fuser -k /dev/snd/*`；或播报前先清设备 |
| 播报/识别卡住 | `ALL_PROXY` 等代理影响外网访问（对话里出现过） | `unset ALL_PROXY http_proxy https_proxy` 后重试 |
| 输入“拿酒瓶”识别失败 | 方块的视觉阈值是红色/蓝色版本不一致 | 按 04 的“颜色阈值”一节确认检测颜色与实物一致 |
| 语音执行动作时 ROS 冲突/重复 shutdown | `voice_agent.py` 与子进程共享 ROS 上下文 | 保持 `voice_agent.py` 不启后台 spin，动作走子进程；或在 `executor_ros` 中只调 subprocess |

## 8. 阿里云百炼版（最终在 2edu 上跑通的语音控制）

完整原始文档：`reference/voice/语音控制手臂抬起_完整流程.md`（用户 2026-12-18 提供）。与 DeepSeek 版的主要差异：

| 项 | 阿里云百炼版 |
|---|---|
| 程序目录 | `~/robot_agent_aliyun_独立目录/robot_agent_aliyun` |
| ASR | Qwen3-ASR-Flash（OpenAI 兼容接口，本地 wav base64） |
| LLM | qwen-plus（`https://dashscope.aliyuncs.com/compatible-mode/v1`） |
| TTS | CosyVoice（`cosyvoice-v3-flash`，音色 `longanyang`，24000 Hz） |
| Key | 目录下 `.env` 的 `DASHSCOPE_API_KEY`（不可外传；泄露后到百炼控制台删除重建） |
| 代理 | `.env` 追加 `NO_PROXY=dashscope.aliyuncs.com,127.0.0.1,localhost`；终端先 `unset all_proxy ALL_PROXY` |
| 触发词 | 举双手 / 举手 / 手臂抬起来 / 抬起手臂 / 手臂举起来 / 举起手臂 / raise arms（命中直接走 `RAISE_ARMS`，绕过 LLM） |

**四终端启动（2edu，树莓派 IP 以 `192.168.43.42` 为例）**

1. 树莓派：
   ```bash
   ssh pi5@192.168.43.42
   cd lerobot_alohamini
   conda activate lerobot_alohamini
   python -m lerobot.robots.alohamini.alohamini_host --robot_model alohamini2edu
   ```
2. 上位机 MoveIt + RViz + bridge（**不要漏 `arm_mapping_dir`**，目录不存在 bridge 会启动即死）：
   ```bash
   source /opt/ros/humble/setup.bash
   source ~/ros2_ws/install/setup.bash
   ros2 launch alohamini_bringup hardware.launch.py host:=192.168.43.42 \
     arm_mapping_dir:=~/.config/alohamini/192.168.43.42 \
     enable_moveit:=true use_rviz:=true enable_cameras:=true
   # 映射目录必须存在；没有就从旧 IP 复制：
   # cp -r ~/.config/alohamini/192.168.8.121 ~/.config/alohamini/192.168.43.42
   ```
3. 使能：
   ```bash
   ros2 service call /alohamini_lerobot_bridge/command_enable std_srvs/srv/SetBool '{data: true}'
   ```
4. 语音助手：
   ```bash
   cd ~/robot_agent_aliyun_独立目录/robot_agent_aliyun
   unset all_proxy ALL_PROXY
   python3 voice_agent.py
   ```

**阿里云版排障要点**

| 现象 | 原因 | 处理 |
|---|---|---|
| `command_enable` 一直 `waiting for service` | bridge 没活 | `ros2 daemon stop` 后重新 `ros2 node list` 确认；不会看缓存假象 |
| `ValueError: arm_mapping_dir is not a directory` + `bridge_node: process has died` | 映射目录不存在 | 复制旧 IP 目录为当前 IP 同名目录后重启 launch |
| 重复节点警告 / action 为空 | 残留多套 MoveIt | `pkill -9 -f hardware.launch; pkill -9 -f rviz2; pkill -9 -f robot_state_publisher; pkill -9 -f alohamini_camera; ros2 daemon stop` |
| 图动实不动（RViz 动、真机不动） | bridge 死 / 未使能 / action 缺失 | 依次查 `ros2 node list | grep bridge` → `command_enable` → `ros2 action list` |
| TTS `SSLEOFError` / `RemoteDisconnected` | 走了 `ALL_PROXY` 代理访问阿里云 | `unset all_proxy ALL_PROXY`；确认 `.env` 有 `NO_PROXY` 行 |
| 日志 `code=-4` | 旧脚本把 `CONTROL_FAILED` 当成功打印 | 以真实机械臂动作是否发生为准；没动按“图动实不动”排查 |