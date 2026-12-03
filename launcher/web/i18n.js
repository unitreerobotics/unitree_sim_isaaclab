/* Unitree Sim Launcher - Chinese / English switch (no dependencies).
 *
 * The page is written in Chinese (index.html, app.js and the launcher's own messages from the back end).
 * In English mode this file translates what is on screen instead of every string in the code:
 *   - a MutationObserver translates every text node and the title / placeholder / alt / aria-label attributes
 *     as soon as they are added or changed (so messages built at run time and toasts are covered too);
 *   - confirm / alert / prompt are wrapped.
 * The original Chinese is remembered per node, so switching back restores it without reloading.
 * Translation of a string: whole-string table -> regex rules (word order) -> longest-first phrase table -> punctuation.
 * Logs (pre.log), code and inputs are not translated. Add new phrases to SUB (or EXACT for one-character words).
 */
"use strict";
(function () {
  const STORE = "launcher_lang";
  const CJK = /[一-鿿（）：，。；、？！“”]/;

  /* whole (trimmed) string only - short words that would be ambiguous as a part of a longer text */
  const EXACT = {
    "低": "Low", "中": "Mid", "高": "High", "有": "Yes", "无": "None", "个": "", "肘": "Elbow", "等": "etc.",
    "请先连接": "Please connect first", "仿真": "Sim", "真机": "Real", "急停": "E-stop", "录制": "Recordings",
    "全部": "All", "其它": "Other", "命令": "Command", "关节": "Joint", "最大": "Max", "相关": "Corr.",
    "内容": "Content", "时长": "Duration", "时间": "Time", "来源": "Source", "工具": "Tool", "结果": "Result",
    "错误": "Error", "分析": "Analyze", "回放": "Replay", "目录": "Folder", "文件": "File", "失败": "failed",
    "完成": "done", "结束": "End", "运行": "Run", "升降": "Lift", "台面": "Surface", "场景": "Scene",
    "任务": "Tasks", "机器人": "Robot", "显示": "Display", "选项": "Options", "输出": "Output", "停止": "Stop",
    "连接": "Connect", "断开": "Disconnect", "保存": "Save", "取消": "Cancel", "复制": "Copy", "浏览": "Browse",
    "选择": "Select", "默认": "Default", "自动": "Auto", "步进": "Stepped", "实时": "Real time", "复位": "Reset",
    "种子": "Seed", "头部": "Head", "左腕": "Left wrist", "右腕": "Right wrist", "正面": "Front", "幅度": "Amplitude",
    "调用": "Call", "电机": "Motor", "腰部": "Waist", "镜像": "Mirror", "项目": "Project", "主目录": "Home",
    "灯光": "Lighting", "未选择": "not selected", "未连接": "Not connected", "已连接": "Connected",
    "已停止": "Stopped", "未运行": "Not running", "运行中": "Running", "正在停止": "Stopping", "在运行": "running",
    "启动中": "starting", "进行中": "in progress", "已保存": "Saved", "已复制": "Copied", "必填": "required",
    "行走": "Walking", "未识别": "Unidentified", "暂无": "None yet", "刷新": "Refresh", "删除": "Delete",
    "演练": "Dry run", "有仿真": "with sim",
  };

  /* [regex, replacement] applied to the Chinese text before the phrase table (where English word order differs) */
  const RULES = [
    [/ · (\d+) 个$/, " · $1 tasks"],
    [/依据(.+?)自动识别/, "auto-detected from $1"],
    [/没有收到(\S*?)的 (rt\/\w+)/, (m, who, topic) => `No ${topic} received` + (who ? ` from ${who}` : "")],
    [/(\S+?)的 rt\/lowcmd 正被其它程序发布/, "rt/lowcmd of $1 is being published by another program"],
    [/(\S+?)的 rt\/lowstate 电机数不足/, "rt/lowstate of $1 has too few motors"],
    [/(真机|仿真)的 (.+?) 正被其它程序发布/, "$2 of the $1 is being published by another program"],
    [/按(真机|仿真)当前姿态/, "From the current $1 pose "],
    [/请重启(真机|仿真)侧程序/, "restart the program on the $1 side "],
    [/已有仿真(正在停止|在运行)/, "A simulation is already $1 "],
    [/无法识别任务 (\S+) 的机器人类型/, "Cannot identify the robot type of task $1"],
    [/没有 (\S+) 的校准空场景任务/, "No calibration empty-scene task for $1 "],
    [/(\S+) 没有末端执行器 (\S+) 的机器人模型/, "$1 has no robot model for end effector $2 "],
    [/^(.+?) 的位姿有碰撞或不在地面上，仍然使用？$/, "The pose of $1 collides or is not on the ground. Use it anyway?"],
    [/场景中有 (\d+) 个引用的资产无法打开/, "$1 referenced assets in the scene cannot be opened"],
    [/^未连接: (真机|仿真)$/, "Not connected: $1"],
    [/(\S+) 不需要释放运控服务/, "$1 does not need the motion-control service released"],
    [/^(\S+) 正在进行$/, "$1 is in progress"],
    [/^关节 (\d+)$/, "Joint $1"],
    [/(\d+) 条错误/, "$1 errors"],
    [/已有 1 个仿真在运行（非本工具启动，PID/, "There is 1 simulation running (not started by this tool, PID"],
    [/^(.*?)（已 (\d+) s）$/, "$1 ($2 s)"],
    [/超出升降范围 (偏高|偏低)/, "beyond the lift range, $1"],
    [/(\d+(?:\.\d+)?) 个物体/, "$1 objects"],
    [/(\S+) 没有移动底盘/, "$1 has no mobile base"],
  ];

  /* phrases, matched longest first anywhere inside a text */
  const SUB = {
    /* ---- top bar / tabs ---- */
    "启动仿真": "Launch sim", "创建任务": "Create task", "真机校准": "Real-robot calibration", "仿真状态": "Simulation status",
    "仿真未运行": "Sim not running", "DDS 连接（仿真域 1 / 真机域 0）": "DDS connection (sim domain 1 / real robot domain 0)",
    "DDS 未连接": "DDS not connected", "停止本工具发出的所有底盘 / 关节命令": "Stop all base / joint commands sent by this tool",
    "■ 急停": "■ E-stop",

    /* ---- launch page ---- */
    "机器人类型": "Robot type", "末端执行器": "End effector", "搜索任务名 …": "Search tasks …", "最近启动": "Recently launched",
    "← 选择一个任务": "← Select a task", "为这个任务指定机器人类型 / 末端执行器": "Set the robot type / end effector for this task",
    "恢复自动识别": "Restore auto-detection", "运行设备": "Device", "CPU（推荐）": "CPU (recommended)", "仿真窗口": "Sim window",
    "无窗口 + WebRTC 推流": "Headless + WebRTC stream", "推流 IP": "Stream IP", "初始视角": "Initial view",
    "自动（移动机器人跟随）": "Auto (follow mobile robots)", "固定全景": "Fixed overview", "跟随机器人": "Follow robot", "不设置": "Not set",
    "Isaac Sim 的 Camera Light：隐藏场景灯光，光从相机位置照出（视口和机器人相机都是）":
      "Isaac Sim Camera Light: scene lights hidden, light comes from the camera position (both viewport and robot cameras)",
    "Isaac Sim 的 Stage Lights：使用场景自带的灯光（球形环境光、USD 场景灯）":
      "Isaac Sim Stage Lights: use the scene's own lights (dome light, USD scene lights)",
    "相机（图像服务）": "Cameras (image server)", "头部左": "Head left", "头部右": "Head right",
    "R1-A7-D 速度档位": "R1-A7-D speed gear",
    "真机对齐参数（robots/sysid：底盘延迟 / 加减速、关节摩擦 / 偏置、腰部摩擦）":
      "Real-robot alignment (robots/sysid: base latency / acceleration, joint friction / bias, waist friction)",
    "开（贴近真机）": "On (close to real robot)", "关（理想响应）": "Off (ideal response)",
    "仿真控制接口（Agent / SDK：暂停、带种子复位、奖励）": "Sim control API (Agent / SDK: pause, seeded reset, reward)",
    "高级选项": "Advanced options",
    "仿真 DDS 网卡（留空：由 DDS 库自动选择物理网卡，其它机器可访问仿真；lo：仅本机，拔网线 / 改地址不会断开控制）":
      "Sim DDS interface (empty: the DDS library picks a physical NIC and other machines can reach the sim; lo: this machine only, unplugging the cable / changing the address won't break control)",
    "相机标定文件（默认：按机器人使用 calib/ 中的默认文件）": "Camera calibration file (default: the calib/ file of the robot)",
    "真机相机的内参、头部双目外参和腕部手眼标定（uni_calib 导出），仿真相机按它构建，Agent 的像素→3D 换算也用它。文件缺失或不完整时，使用 calib/ 中对应机器人的默认文件：G1-D / G1 用 g1_d，R1-A7-D / R1-7A 用 r1_d，H2-D / H1-2 用 h2_d。修改后重启仿真生效。":
      "Intrinsics, head stereo extrinsic and wrist hand-eye calibration of the real robot's cameras (exported by uni_calib). The simulated cameras are built from it, and the agents' pixel → 3D conversion uses it too. If the file is missing or incomplete, the default file of the robot in calib/ is used: G1-D / G1 → g1_d, R1-A7-D / R1-7A → r1_d, H2-D / H1-2 → h2_d. Restart the sim to apply.",
    "渲染帧率": "Render FPS", "控制频率 Hz": "Control rate Hz", "额外参数": "Extra args", "例如 --render_sync": "e.g. --render_sync",
    "⚠ 已有仿真在运行（非本工具启动）": "⚠ A simulation is already running (not started by this tool)",
    "它们占用 DDS 域 1 和图像端口，新仿真无法同时运行。": "They occupy DDS domain 1 and the image ports, so a new simulation cannot run at the same time.",
    "停止这些仿真": "Stop these simulations", "▶ 启动仿真": "▶ Launch sim", "■ 停止仿真": "■ Stop sim",
    "⏸ 暂停": "⏸ Pause", "▶ 继续": "▶ Resume", "步数": "Steps", "步进模式下前进 N 个控制步": "Advance N control steps in stepped mode",
    "步进 N": "Step N", "复位种子（空 = 沿用）": "Reset seed (empty = keep)", "按种子复位整个 episode": "Reset the whole episode with the seed",
    "过滤日志": "Filter log", "自动滚动": "Auto-scroll", "仿真运行后显示相机画面": "Camera images appear once the sim is running",
    "全部机器人（": "All robots (", "未识别（": "Unidentified (", "无法自动识别机器人的任务，选中后指定": "Tasks whose robot could not be detected; select one to set it",
    "全部末端执行器（": "All end effectors (", "无 / 未识别": "None / unidentified", "无手部开关": "no hand flag",
    "使用上次的参数": "Use the previous options", "注册元数据": "registry metadata", "任务名": "task name", "手动选择": "manual choice",
    "项目注册表（与 sim_main 一致，导入": "project registry (same as sim_main, imported in", "源码静态扫描": "static source scan",
    "（正在读取注册表…）": " (reading registry…)", "任务来源：": "Task source: ",
    "个任务需要手动选择机器人类型": " tasks need a robot type chosen manually",
    "导入任务代码出错（sim_main 也会失败）": "Importing the task code failed (sim_main will fail too)",
    "正在导入 tasks 读取注册表 …": "Importing tasks to read the registry …", "任务列表已刷新": "Task list refreshed",
    "任务 (": "Tasks (", "无预览图": "No preview", "自建场景": "Custom scene", "需选择机器人": "Robot needed",
    "sim_main 不支持": "not supported by sim_main", "没有符合条件的任务": "No matching tasks", "（无手部开关）": " (no hand flag)",
    "✓ 自动识别": "✓ auto-detected", "请选择…": "Select…", "无（不加手部开关）": "None (no hand flag)",
    "无法从注册元数据或任务名识别这个任务的机器人，请在下面指定（之后会记住）":
      "The robot of this task cannot be detected from registry metadata or the task name; set it below (it will be remembered)",
    "手动指定（自动识别：": "Set manually (auto-detected: ", "自动识别": "auto-detected", "识别不对？": "Wrong?",
    "sim_main.py 的 --robot_type 不包含": "sim_main.py --robot_type does not include",
    "修改这个任务的机器人类型 / 末端执行器": "Change the robot type / end effector of this task", "请选择机器人类型": "Please select a robot type",
    "已恢复自动识别": "Auto-detection restored", "⏳ 正在提交启动 …": "⏳ Submitting launch …",
    "启动前检查发现端口被占用，仿真未启动": "Pre-launch check found ports in use; the sim was not started", "正在启动仿真 …": "Starting sim …",
    "停止这些不是由本工具启动的仿真？": "Stop these simulations that were not started by this tool?",
    "（发送 Ctrl+C，等同在其终端按 Ctrl+C）": "(sends Ctrl+C, same as pressing Ctrl+C in their terminal)",
    "已发送停止信号": "Stop signal sent", "正在停止仿真 …": "Stopping sim …", "遗留的图像服务": "leftover image server",
    "本工具的仿真": "this tool's sim", "其它仿真": "another sim", "其它程序的连接（临时端口）": "another program's connection (ephemeral port)",
    "其它程序": "another program", "端口被占用：": "Ports in use: ", "端口被占用": "Port in use", "用户": "User", "启动于": "started",
    "结束该进程（PID": "Kill this process (PID", "占用者已经不在了，可以重新启动。": "The holder is gone; you can launch again.",
    "结束 PID": "Kill PID", "（之前仿真遗留的图像服务进程）？": " (leftover image-server process of an earlier sim)?", "已结束 PID": "Killed PID",
    "仍有端口被占用": "Some ports are still in use", "端口已全部空闲，可以启动仿真": "All ports are free; you can launch the sim",
    "重新检查：仍被占用": "Rechecked: still in use", "仿真启动失败：端口已被占用（Address already in use）": "Sim failed to start: port already in use (Address already in use)",
    "已有其它仿真进程在运行": "Another sim process is already running", "⚠ 已有": "⚠ There are", "已有": "There are", "，或": ", or",
    "个仿真在运行（非本工具启动，PID": " simulations running (not started by this tool, PID",
    "），需先停止才能启动新仿真 —— 选择任务后可在右侧一键停止。": ") - stop them before launching a new one; after selecting a task you can stop them on the right.",
    "已就绪：DDS 域 1。键盘测试：": "Ready: DDS domain 1. Keyboard test: ",
    "；或用 xr_teleoperate 连接本机图像服务（55555–55557）。窗口模式下请先左键点击仿真窗口。":
      "; or connect xr_teleoperate to this machine's image server (55555–55557). In window mode, left-click the sim window first.",
    "首次启动 Isaac Sim 需要加载扩展、编译着色器，可能需要几分钟。": "The first Isaac Sim start loads extensions and compiles shaders; it may take a few minutes.",
    "步进模式：仿真只在请求时前进": "Stepped mode: the sim only advances on request", "步进模式": "Stepped mode", "实时模式": "Real-time mode",
    "已暂停": "Paused", "已继续": "Resumed", "· ✓ 成功": "· ✓ success", "· 关节目标": "· joint targets", "奖励合计": "total reward",
    "奖励": "reward", "/ 累计": "/ cumulative", "控制接口：": "Control API: ", "前进": "Advanced", "步，": " steps, ",
    "已复位：episode": "Reset: episode", "，种子": ", seed", "没有图像": "No image", "launcher 未连接": "launcher not connected",
    "· 真机 域0 (": "· real robot domain 0 (", "· ● 录制中": "· ● recording", "· 仿真 域1": "· sim domain 1",
    "急停：原地保持": "E-stop: hold in place",
    "已急停：停止本工具的所有命令（手臂原地保持后缓慢释放，底盘零速度）": "E-stopped: all commands of this tool stopped (arms hold in place then release slowly, base at zero velocity)",
    "录制已保存": "Recording saved", "回放失败:": "Replay failed:", "回放已停止": "Replay stopped", "回放完成，可以分析了": "Replay finished; ready to analyze",
    "上次结果：": "Last result: ", "；错误：": "; error: ", "手臂激励失败:": "Arm excitation failed:", "激励失败:": "Excitation failed:",
    "激励已停止": "Excitation stopped", "激励完成": "Excitation finished", "急停已执行": "E-stop executed", "DDS 进程已退出": "DDS process exited",

    /* ---- file browser / port dialog ---- */
    "选择文件": "Select file", "选择目录": "Select folder", "上一级": "Up", "（空）": "(empty)", "复制排查命令": "Copy diagnostic command",
    "重新检查": "Recheck", "知道了": "OK",

    /* ---- create task page ---- */
    "从场景 USD 创建任务": "Create a task from a scene USD",
    "场景 + 机器人 + 末端执行器 → 生成可直接启动的任务（机器人、相机、DDS 与参考任务一致）。生成的文件可手动编辑，重新生成时不会覆盖已编辑文件。":
      "Scene + robot + end effector → a task ready to launch (robot, cameras and DDS as in the reference tasks). Generated files can be edited by hand; regenerating does not overwrite edited files.",
    "场景 USD": "Scene USD", "机器人 + 末端执行器": "Robot + end effector",
    "（至少选一个，可多选，每个组合生成一个任务）": "(at least one; multiple allowed, one task per combination)", "请选择": "Please select",
    "任务名与机器人位姿": "Task name and robot pose", "必填，例如 Kitchen": "Required, e.g. Kitchen", "任务 ID：": "Task ID: ",
    "自动（RobotBase 标记 / 最佳工作台位置）": "Auto (RobotBase marker / best work surface)", "在场景中选择…": "Pick in scene…",
    "场景灯光：USD 中自带的灯（吸顶灯、筒灯等），有阴影。渲染器环境光：Isaac Lab 默认开启（强度 1），无阴影、均匀照亮所有表面（封闭房间内也是），画面亮但偏平；调低或设为 0 后由场景灯光决定明暗。穹顶光：来自天空方向的光，室内会被墙和天花板挡住，适合室外或开阔场景。":
      "Scene lights: lights inside the USD (ceiling lights, downlights, …), with shadows. Renderer ambient light: on by default in Isaac Lab (intensity 1), no shadows, lights every surface evenly (even in closed rooms) - bright but flat; lower it or set 0 to let the scene lights decide. Dome light: light from the sky; indoors it is blocked by walls and ceilings, suited to outdoor or open scenes.",
    "自动（场景自带灯光时不加穹顶光）": "Auto (no dome light if the scene has lights)", "添加穹顶光": "Add dome light", "不加穹顶光": "No dome light",
    "穹顶光强度": "Dome light intensity", "穹顶光颜色": "Dome light color",
    "场景灯光强度倍数（1 = 原样，0 = 关闭）": "Scene light multiplier (1 = as is, 0 = off)",
    "渲染器环境光强度（1 = 默认，0 = 关闭）": "Renderer ambient intensity (1 = default, 0 = off)",
    "保留机器人金属质感（需要开阔的穹顶光可反射，否则金属部件发黑）": "Keep the robot's metallic look (needs an open dome light to reflect, otherwise metal parts turn black)",
    "生成后也可以在场景 SPEC 文件里修改": "After generation you can also change", "，修改后重启仿真生效。": " in the scene SPEC file; restart the sim to apply.",
    "生成后检查场景物理（GPU 跑 1000 步：沉降时掉落 / 翻倒、运行中滑动 / 翻倒 / NaN、缓慢爬行、复位能否恢复；每个场景约 2–4 分钟）":
      "Check scene physics after generation (1000 GPU steps: falling / tipping while settling, sliding / tipping / NaN while running, slow creep, recovery on reset; about 2–4 min per scene)",
    "检查不过时自动修复（换几组物理参数重跑检查，最多 4 组、每组约 2–4 分钟，把最好的一组写进场景配置）":
      "Repair automatically if the check fails (rerun with up to 4 physics parameter sets, about 2–4 min each, and write the best one to the scene config)",
    "生成后无界面检查并渲染预览图（每个任务约 1–2 分钟；不勾选时用站位俯视图作为预览图）":
      "Headless check and preview render after generation (about 1–2 min per task; otherwise the top-view placement image is the preview)",
    "覆盖手动编辑过的生成文件": "Overwrite generated files that were edited by hand", "分析场景（不写文件）": "Analyze scene (writes nothing)",
    "生成任务": "Generate tasks", "已导入的场景：": "Imported scenes: ", "已导入场景的源文件在 assets/scenes/": "Sources of imported scenes are in assets/scenes/",
    "/src/ 下，请选择原始 USD": "/src/ - select the original USD",
    "场景灯光强度倍数必须是不小于 0 的数字（1 = 保持原样，0 = 关闭）": "The scene light multiplier must be a number ≥ 0 (1 = as is, 0 = off)",
    "渲染器环境光强度必须是不小于 0 的数字（1 = 默认，0 = 关闭）": "The renderer ambient intensity must be a number ≥ 0 (1 = default, 0 = off)",
    "请填写穹顶光强度（不小于 0 的数字）": "Enter a dome light intensity (a number ≥ 0)",
    "穹顶光、场景灯光和环境光都关闭了，场景会是全黑的。请至少保留一种光源": "Dome, scene and ambient lights are all off, so the scene would be black. Keep at least one light source",
    "个 omniverse:// 等地址无法下载（需要 Nucleus 服务器），这些物体不会出现在任务中。": " omniverse:// (and similar) addresses cannot be downloaded (they need a Nucleus server); these objects will not be in the task.",
    "下载并生成任务？": "Download and generate tasks?", "下载并生成任务": "Download and generate tasks",
    "点击“生成任务”时会再次确认后下载。分析结果（地面、站位推荐）未包含这些子资产。": "Clicking \"Generate tasks\" asks again before downloading. The analysis (floor, placement suggestions) does not include these sub-assets.",
    "⚠ 这个场景需要从网络下载子资产": "⚠ This scene needs sub-assets downloaded from the network", "场景引用了": "The scene references",
    "个网络上的子资产（来自": " sub-assets on the network (from", "），它们依赖的文件（子层、材质、贴图）也会一并下载。": "); the files they depend on (sublayers, materials, textures) are downloaded as well.",
    "下载后保存在本地（": "They are saved locally (",
    "和场景目录），任务之后离线可用；需要本机能访问这些地址，资产较大时可能要几分钟。": "and the scene folder), so the task works offline afterwards; this machine must reach these addresses, and large assets can take minutes.",
    "分析中 …": "Analyzing …", "生成中 …": "Generating …", "· 已用时": "· elapsed", "用时": "took",
    "已有分析 / 生成任务在进行中，请等它结束或先停止": "An analysis / generation job is already running; wait for it or stop it first",
    "请至少选择一个机器人 + 末端执行器": "Select at least one robot + end effector", "请填写任务名（必填）": "Enter a task name (required)",
    "这个场景需要从网络下载": "This scene needs to download", "个子资产（来自": " sub-assets (from", "）及其依赖文件。": ") and the files they depend on.",
    "下载后保存在本地，之后离线可用。": "They are saved locally and available offline afterwards.", "开始生成任务 …": "Generating tasks …",
    "开始分析场景 …": "Analyzing scene …", "停止当前的分析 / 生成？（已写入的文件不会回滚，可重新生成并勾选覆盖）": "Stop the current analysis / generation? (files already written are not rolled back; regenerate with overwrite checked)",
    "正在停止 …": "Stopping …", "运行中 …": "Running …", "等待确认下载": "Waiting for download confirmation", "失败（返回码": "failed (exit code",
    "去启动 →": "Go to launch →", "个下载失败：": " downloads failed: ", "；仍有": "; still", "个网络引用未能本地化": " network references could not be made local",
    "网络子资产：已下载 / 复用": "Network sub-assets: downloaded / reused", "个文件（": " files (", "⚠ 场景副本仍从": "⚠ The scene copy still loads",
    "/ 以外加载": "/ - files from outside:", "个文件：": " files: ", "✓ 场景资源完整：所用文件都在": "✓ Scene assets complete: all files used are in",
    "中，拷贝该目录即可在其他机器使用": "; copy that folder to use it on another machine", "⚠ USD 引用了": "⚠ The USD references",
    "+ 个本机不存在的资产（无法拷贝），如": "+ assets that do not exist on this machine (cannot be copied), e.g.", "已生成": "Generated", "个任务": " tasks",
    "调整机器人站位：编辑": "To adjust the robot placement, edit", "（pos / yaw_deg / joint_pos），保存后重启仿真即可。": "(pos / yaw_deg / joint_pos), save and restart the sim.",
    "请在第 3 步点击“在场景中选择…”放置机器人，或在 USD 中放置名为 RobotBase 的 prim。": "In step 3 click \"Pick in scene…\" to place the robot, or put a prim named RobotBase in the USD.",
    "分析完成（未写入任何文件）。确认无误后点击“生成任务”。": "Analysis done (no files written). If it looks right, click \"Generate tasks\".",
    "未选择，自动放置": "not selected, placed automatically", "。再次点击“在场景中选择…”可重新选择。": ". Click \"Pick in scene…\" again to change it.",

    /* ---- pose picker ---- */
    "在场景中选择机器人位姿": "Pick the robot pose in the scene", "场景文件修改过时重新分析": "Re-analyze when the scene file has changed",
    "重新分析": "Re-analyze", "左键单击放置机器人，按住拖动设定朝向 · 右键拖动平移 · 滚轮缩放 · Q / E 旋转 15°":
      "Left-click to place the robot, drag to set the heading · right-drag to pan · wheel to zoom · Q / E rotate 15°",
    "适应窗口": "Fit", "工作台面": "Work surfaces", "障碍物": "Obstacles", "不可用的候选": "Unusable candidates", "推荐站位": "Suggested placements",
    "按评分排序，点击选择": "sorted by score, click to select",
    "面向桌面 / 台面边缘，距离与参考任务相同，底盘与身体不碰撞，并为手臂预留空间：身体两侧到台面边缘左右各 0.5 m 内没有障碍（橙色虚线框），台面上方 0.4 m 深、0.45 m 高的工作区至少 90% 空闲（蓝色虚线框）。升降柱按台面高度自动调整。评分综合工作高度、台面进深、手臂空间、周围空间和可抓取物体。":
      "Facing a table / counter edge at the same distance as the reference tasks, base and body collision-free, with room for the arms: no obstacles within 0.5 m on either side of the body along the edge (orange dashed box), and at least 90% of the 0.4 m deep, 0.45 m high work zone above the surface free (blue dashed box). The lift is adjusted to the surface height. The score combines working height, surface depth, arm room, surrounding room and graspable objects.",
    "当前位姿": "Current pose", "朝向 yaw [°]": "Heading yaw [°]", "使用此位姿": "Use this pose", "底盘碰撞": "base collision",
    "身体碰撞": "body collision", "不在地面上": "not on the ground", "手臂两侧空间不足": "not enough room beside the arms",
    "台面上方有障碍，手臂会碰到": "obstacle above the surface, the arms would hit it", "无法加载": "Cannot load", "请先在第 1 步选择场景 USD": "Select a scene USD in step 1 first",
    "请先在第 2 步选择机器人": "Select a robot in step 2 first", "正在分析场景 …": "Analyzing scene …", "场景分析失败（日志：/api/job/": "Scene analysis failed (log: /api/job/",
    "m/像素，分析用时": "m/px, analysis took", "像素，": "px, ", "· 进深": "· depth", "开阔地面 · 周围": "Open floor · clear for", "m 无障碍": "m around",
    "不可用": "unusable", "没有找到合适的站位，请在图上手动放置。": "No suitable placement found; place the robot on the map by hand.",
    "：场景分析中没有该机器人": ": this robot is not in the scene analysis", "前方台面": "Surface ahead", "m，距台面边缘": "m, distance to edge",
    "前方没有工作台面": "No work surface ahead", "，台面上方": ", above the surface", "% 空闲": "% free", "偏高": "too high by", "偏低": "too low by",
    "✔ 可用": "✔ usable", "升降：": "Lift: ", "位置 (": "Position (", ")，朝向": "), heading",
    "请先在图上放置机器人或选择推荐站位": "Place the robot on the map or choose a suggested placement first", "已选择推荐站位 #": "Suggested placement #",
    "已在场景中选择位姿": "Pose picked in the scene", "（升降柱按前方台面高度设置）": " (lift set from the surface height ahead)",

    /* ---- calibration page ---- */
    "立即急停：手臂原地保持后缓慢释放；只影响本工具发出的命令": "Emergency stop now: arms hold in place then release slowly; only affects commands from this tool",
    "真机网卡": "Real-robot NIC", "手臂激励": "Arm excitation", "真机校准时手臂会自动运动。": "During real-robot calibration the arms move by themselves.",
    "开始前必须确保机器人周围": "Before starting, make sure that within",
    "m 内无人、无障碍物（桌子等已移开），遥控器 / 急停在手边并有人专门看护；运动中发现任何异常立即按页面右下角的“急停”或遥控器急停。":
      "m of the robot there are no people or obstacles (tables etc. removed), the remote / e-stop is at hand and someone is watching; on anything unusual press \"E-stop\" at the bottom right of the page or the remote's e-stop immediately.",
    "左键拖动旋转，右键拖动平移，滚轮缩放": "Left-drag to rotate, right-drag to pan, wheel to zoom", "正在加载机器人模型 …": "Loading robot model …",
    "斜前方": "Front-diagonal", "俯视（安全圈）": "Top (safety circle)", "斜后方": "Rear-diagonal", "▶ 播放": "▶ Play",
    "选择机器人后显示动作预览": "Select a robot to preview the motion", "动画即实际动作；地面红圈为需要清空的安全半径。起始姿态：": "The animation is the actual motion; the red circle on the floor is the safety radius to keep clear. Start pose: ",
    "关节（双臂同时）": "Joints (both arms together)", "完整运行检查、计时与录制，但不向真机发送任何命令": "Runs all checks, timing and recording, but sends no commands to the real robot",
    "演练（不发送命令）": "Dry run (send no commands)", "R1-A7-D 需要先进入调试模式": "R1-A7-D must enter debug mode first",
    "（释放厂商运控服务 ai）。进入后手臂会卸力下垂，请先扶住手臂；标定结束后不会自动退出调试模式，恢复正常运控需重启机器人。":
      " (releases the vendor motion-control service ai). The arms then go limp and drop - hold them first; debug mode is not left automatically after calibration, restart the robot to restore normal control.",
    "进入调试模式": "Enter debug mode", "▶ 开始手臂激励": "▶ Start arm excitation", "在当前位置保持，回到起始姿态后缓慢释放": "Hold at the current position, return to the start pose, then release slowly",
    "■ 停止": "■ Stop", "原地保持后缓慢释放（不回到起始姿态），底盘发零速度": "Hold in place then release slowly (no return to the start pose); base gets zero velocity",
    "“回放到仿真”：把录到的真机命令发给校准空场景（自动启动），用于验证写入的参数": "\"Replay in sim\": sends the recorded real-robot commands to the empty calibration scene (started automatically) to verify the written parameters",
    "分析结果": "Analysis", "（移动底盘）": " (mobile base)", "（无 / 未配置）": "(none / not configured)", "（未选择）": "(not selected)", "（未连接）": "(not connected)",
    "请选择连接真机的网卡": "Select the NIC connected to the real robot", "重新连接": "Reconnect", "启动仿真 …": "Starting sim …", "连接中 …": "Connecting …",
    "● 真机数据正常": "● Real-robot data OK", "● 没有收到真机 rt/lowstate（网卡是否正确？机器人是否开机？）": "● No rt/lowstate from the real robot (right NIC? robot powered on?)",
    "⚠ 其它程序正在发": "⚠ Another program is publishing", "（unirobot / 遥操作？），激励前请关闭": " (unirobot / teleoperation?); close it before excitation",
    "范围 ±": "range ±", "· 时长约": "· about", "分钟 · 最大速度": "min · max speed", "rad/s · 升降": "rad/s · lift", "m · 安全半径": "m · safety radius",
    "当前实测姿态": "current measured pose", "典型的手臂自然下垂姿态（连接真机后改为实测姿态）": "typical arms-hanging pose (the measured pose once connected to the real robot)",
    "真机安全检查（每次开始前逐项确认）": "Real-robot safety check (confirm each item before every start)", "（安全半径": " (safety radius",
    "模型加载失败：": "Failed to load model: ", "（关节": " (joint", "❚❚ 暂停": "❚❚ Pause",
    "让 R1-A7-D 进入调试模式（释放运控服务 ai）？": "Put the R1-A7-D into debug mode (release the motion-control service ai)?",
    "进入后手臂会卸力下垂，请先扶住手臂；之后需要重启机器人才能恢复正常运控。": "The arms will then go limp and drop - hold them first; restart the robot afterwards to restore normal control.",
    "已进入调试模式": "Debug mode entered", "机器人已处于调试模式": "The robot is already in debug mode", "动作规划未加载": "Motion plan not loaded",
    "未连接真机：请选择连接真机的网卡后重新连接": "Real robot not connected: select its NIC and reconnect", "请逐项勾选真机安全检查": "Tick every item of the real-robot safety check",
    "即将让真机手臂自动运动约": "The real robot's arms are about to move automatically for about", "秒（幅度": "s (amplitude", "%，最大速度": "%, max speed",
    "⚠ 请再次确认：机器人周围": "⚠ Confirm again: within", "m 内无人、无障碍物，急停在手边并有人看护。": "m of the robot there are no people or obstacles, the e-stop is at hand and someone is watching.",
    "运动中可随时按“停止”（保持后回到起始姿态再释放）或“急停”（原地保持后缓慢释放）。": "During the motion you can press \"Stop\" (hold, return to the start pose, then release) or \"E-stop\" (hold in place then release slowly) at any time.",
    "确认开始？": "Start?", "演练：完整运行检查与计时，但不向真机发送任何命令。继续？": "Dry run: runs all checks and timing but sends no commands to the real robot. Continue?",
    "手臂激励开始（自动录制）": "Arm excitation started (recording automatically)", "关节偏离过大（碰撞 / 受阻？）": "joint deviation too large (collision / blocked?)",
    "关节接近限位": "joint near its limit", "关节速度超限": "joint velocity over limit", "关节数据中断": "joint data interrupted",
    "检测到其它程序在发 rt/lowcmd": "another program is publishing rt/lowcmd", "真机中止，仿真随之停止": "real robot aborted, sim stopped with it",
    "⚠ 已急停 ·": "⚠ E-stopped ·", "（演练）": " (dry run)", "动作：": "Motion: ", "进度：": "Progress: ", "真机最大跟踪误差：": "Real-robot max tracking error: ",
    "接近限位": "near limit", "偏离过大": "deviation too large", "个关节": " joints", "仿真数据": "Sim data", "· 演练": "· dry run",
    "把录到的真机命令按原时序发给校准空场景（没有运行时自动启动）并录下仿真响应": "Send the recorded real-robot commands with their original timing to the empty calibration scene (started if not running) and record the sim response",
    "回放到仿真": "Replay in sim", "查看分析": "View analysis", "还没有录制": "No recordings yet", "删除录制": "Delete recording",
    "这段录制已有仿真数据，回放会替换它。继续？": "This recording already has sim data; replaying replaces it. Continue?",
    "正在启动校准空场景": "Starting the empty calibration scene", "，就绪后自动回放（约 1–3 分钟）": "; replay starts when it is ready (about 1–3 min)",
    "开始回放到仿真（": "Replaying in sim (", "正在分析录制": "Analyzing recording", "仿真参数文件": "Sim parameter file", "运动范围": "Range of motion",
    "偏差(均值)": "Bias (mean)", "时间差 ms": "Lag ms", "真机跟踪 RMS": "Real tracking RMS", "仿真跟踪 RMS": "Sim tracking RMS",
    "偏差 = 仿真 − 真机（rad）；时间差 > 0 表示仿真滞后。点击一行查看曲线。": "Bias = sim − real (rad); lag > 0 means the sim lags. Click a row to see the curves.",
    "验证：仿真 vs 真机（回放）（": "Verification: sim vs real (replay) (", "延迟 ms": "Latency ms", "转子惯量 kg·m²": "Armature kg·m²",
    "粘性 N·m·s/rad": "Viscous N·m·s/rad", "库仑 N·m": "Coulomb N·m", "静摩擦 N·m": "Static friction N·m", "偏置 N·m": "Bias N·m",
    "重力比例": "Gravity scale", "（未辨识）": " (not identified)", "（残差）": " (residual)", "（按 0 写入）": " (written as 0)", "预览修改": "Preview changes",
    "写入仿真参数": "Write sim parameters", "验证：写入后对这段录制点“回放到仿真”，再分析": "Verify: after writing, click \"Replay in sim\" for this recording, then analyze again",
    "没有真机数据": "No real-robot data", "手臂关节辨识（相对 URDF 刚体模型）": "Arm joint identification (relative to the URDF rigid-body model)",
    "激励结束，录制已保存，开始自动分析": "Excitation finished, recording saved, analyzing automatically",
    "正在分析录制（长录制首次约 2–3 分钟，之后有缓存）": "Analyzing the recording (about 2–3 min the first time for a long one, cached afterwards)",
    "自动分析失败：": "Automatic analysis failed: ", "（没有真机关节数据）": " (no real-robot joint data)",
    "自动分析完成，但没有可写入的结果": "Automatic analysis finished, but there is nothing to write", "；拟合较差（R² < 0.3）：": "; poor fit (R² < 0.3): ",
    "激励没有完整完成（": "The excitation did not finish (", "），结果可能不完整。": "); results may be incomplete.",
    "自动分析完成：是否把辨识结果写入仿真配置": "Automatic analysis finished: write the identified parameters to the sim config", "辨识了": "Identified",
    "个关节，平均 R²": " joints, mean R²", "参数见下表；原文件会备份到录制目录，重启仿真后生效。": "Parameters are in the table below; the original file is backed up to the recording folder, restart the sim to apply.",
    "写入配置": "Write config", "暂不写入": "Not now", "没有写入；之后可以在分析结果中随时写入": "Nothing written; you can write it from the analysis at any time",
    "（没有变化）": " (no change)", "已写入": "Written to", "，重启仿真后生效": "; restart the sim to apply", "把手臂关节的辨识参数写入": "Write the identified arm joint parameters to",
    "（原文件会备份到录制目录；重启仿真后生效）": "(the original file is backed up to the recording folder; restart the sim to apply)",

    /* ---- agent page ---- */
    "连接 Agent": "Connect an Agent",
    "Agent 通过 MCP（推荐）或 HTTP API 使用与界面相同的功能：查任务、启动 / 停止仿真、读取仿真与真机状态、看相机、移动底盘、设关节（仅仿真）、分析校准数据、从 USD 创建任务。MCP 服务会在本工具未运行时自动启动它。":
      "Agents use the same functions as this page via MCP (recommended) or the HTTP API: list tasks, launch / stop the sim, read sim and real-robot state, view cameras, move the base, set joints (sim only), analyze calibration data, create tasks from USD. The MCP server starts this tool automatically when it is not running.",
    "其它 MCP 客户端（JSON 配置）": "Other MCP clients (JSON config)", "真机权限": "Real-robot permissions",
    "或写入": "or write", "与上面的命令二选一": "as an alternative to the command above",
    "使用示例：在 Codex 里直接用自然语言下达任务。这个例子只读取与观察，不移动机器人。":
      "Usage example: in Codex, give the task directly in natural language. This example only reads and observes; it does not move the robot.",
    "允许 Agent 控制真机底盘 / 升降（域 0）": "Allow the Agent to drive the real robot's base / lift (domain 0)", "最大线速度 m/s": "Max linear speed m/s",
    "最大角速度 rad/s": "Max angular speed rad/s", "单次最长 s": "Max duration per command s",
    "关节命令永远不会发给真机；读取真机状态与相机始终允许。": "Joint commands are never sent to the real robot; reading real-robot state and cameras is always allowed.",
    "工具调试": "Tool console", "调用记录": "Call log", "参数不是合法 JSON": "Arguments are not valid JSON",
    "允许 Agent 驱动真机底盘 / 升降（DDS 域 0）？": "Allow the Agent to drive the real robot's base / lift (DDS domain 0)?",
    "速度与时长受下方上限限制；关节命令始终不会发给真机。": "Speed and duration are capped by the limits below; joint commands are never sent to the real robot.",
    "无法连接 launcher:": "Cannot reach the launcher:",

    /* ---- back end: sim.py / server.py ---- */
    "创建仿真环境（首次启动需编译着色器 / 转换 URDF，较慢）": "Creating the sim environment (the first start compiles shaders / converts URDF, slow)",
    "环境已创建": "Environment created", "图像服务已启动": "Image server started", "DDS 已连接（域 1）": "DDS connected (domain 1)", "控制器已创建": "Controller created",
    "异常退出（返回码": "Exited abnormally (exit code", "仿真正在启动中，请勿重复点击": "The sim is starting; don't click again",
    "），请等它退出后再启动": "); wait for it to exit before launching", "检测到其它终端启动的仿真进程（PID": "Sim processes started from another terminal detected (PID",
    "），它们与新仿真共用 DDS 域 1 和图像端口，请先关闭": "); they share DDS domain 1 and the image ports with a new sim, close them first",
    "）被": ") held by", "（遗留图像服务，可结束）": " (leftover image server, can be killed)", "端口被占用，未启动仿真：": "Ports in use, sim not started: ",
    "启动 Isaac Sim ...": "Starting Isaac Sim ...", "正在停止 ...": "Stopping ...", "没有运行的仿真（用 launch_sim 启动）": "No sim running (start one with launch_sim)",
    "仿真正在停止": "The sim is stopping", "这个仿真没有开启仿真控制接口（启动选项“仿真控制接口”/ --sim_api）": "This sim has no control API enabled (launch option \"Sim control API\" / --sim_api)",
    "仿真还在启动，控制接口尚未就绪（wait_sim_ready）": "The sim is still starting; the control API is not ready yet (wait_sim_ready)", "不是外部仿真进程": "is not an external sim process",
    "未注册的任务:": "Unregistered task:", "--robot_type 必须是 sim_main.py 支持的值:": "--robot_type must be one supported by sim_main.py:",
    "未知末端执行器": "Unknown end effector", "命令不允许:": "Command not allowed:", "未设置真机图像服务 IP": "Real-robot image server IP not set",
    "请选择机器人": "Please select a robot", "真机校准目前只支持": "Real-robot calibration currently supports only", "向真机发送底盘命令需要确认": "Base commands to the real robot need confirmation",
    "关节命令只允许发给仿真": "Joint commands are only allowed for the sim",
    "机器人周围安全半径内无人、无障碍物（桌子等已移开）": "No people or obstacles within the safety radius around the robot (tables etc. removed)",
    "遥控器 / 急停在手边，有人专门看护，随时可以按急停": "Remote / e-stop at hand, someone dedicated is watching and can press the e-stop at any time",
    "已关闭 unirobot、xr_teleoperate、键盘工具等所有会控制手臂的程序": "All programs that control the arms (unirobot, xr_teleoperate, keyboard tools, …) are closed",
    "机器人处于调试模式（手臂不受厂商运控控制，自然下垂），机器人站稳 / 底盘不动": "The robot is in debug mode (arms not controlled by the vendor service, hanging), robot stands firmly / base not moving",
    "末端执行器（夹爪 / 灵巧手）与连接时选择的一致，激励中保持固定姿态，手里没有拿任何东西（多出的质量会被当成关节偏差）":
      "The end effector (gripper / dexterous hand) matches the one chosen when connecting, stays in a fixed pose during excitation and holds nothing (extra mass would be taken as joint bias)",
    "校准空场景只支持 G1-D / R1-A7-D / H2-D": "Empty calibration scenes support only G1-D / R1-A7-D / H2-D", "的校准空场景任务（tasks/calib_tasks）": " calibration empty-scene task (tasks/calib_tasks)",
    "仿真正在运行": "A sim is running", "，请先停止": "; stop it first", "当前姿态（升降": "current pose (lift", "m）无法安全执行：": "m) cannot run safely: ",
    "下面是从典型姿态（手臂自然下垂、腰部回正、升降": "Shown below is the motion from the typical pose (arms hanging, waist centered, lift",
    "m）开始时的动作，请先调整机器人姿态": "m); adjust the robot's pose first", "只支持 G1-D / R1-A7-D / H2-D": "Only G1-D / R1-A7-D / H2-D are supported",
    "先连接 G1-D / R1-A7-D / H2-D": "Connect a G1-D / R1-A7-D / H2-D first", "向真机发送手臂命令需要确认": "Arm commands to the real robot need confirmation",
    "请逐项确认安全检查：": "Confirm every safety-check item: ", "先连接真机（G1-D / R1-A7-D / H2-D）": "Connect the real robot first (G1-D / R1-A7-D / H2-D)",
    "进入调试模式前需要确认（手臂可能卸力下垂）": "Entering debug mode needs confirmation (the arms may go limp and drop)", "录制不存在": "Recording does not exist",
    "正在启动或没有响应，请稍候，或先在启动页停止它": "is starting or not responding; wait, or stop it on the launch page first", "尚未分析": "Not analyzed yet",
    "请先连接": "Please connect",

    /* ---- back end: catalog / robot profiles / task builder ---- */
    "抓放圆柱": "Pick & place cylinder", "抓放红方块": "Pick & place red block", "堆叠红黄绿方块": "Stack red, yellow, green blocks",
    "红方块放入抽屉": "Red block into drawer", "移动圆柱（行走）": "Move cylinder (walking)", "桌面安装": "Table mount", "立柱安装": "Pillar mount",
    "的机器人类型：请在右侧选择机器人类型和末端执行器开关": ": choose the robot type and end-effector flag on the right", "sim_main.py 不支持 --robot_type": "sim_main.py does not support --robot_type",
    "渲染帧率必须是数字": "Render FPS must be a number", "控制频率必须是整数": "Control rate must be an integer", "回放 / 数据生成需要选择数据目录": "Replay / data generation needs a data folder",
    "Dex1 夹爪": "Dex1 gripper", "Dex3 灵巧手": "Dex3 dexterous hand", "Inspire 灵巧手": "Inspire dexterous hand", "Dex2-5 腱绳手": "Dex2-5 tendon hand",
    "人形，固定底座；Wholebody 任务可行走": "Humanoid, fixed base; walks in Wholebody tasks", "人形，固定底座": "Humanoid, fixed base",
    "轮式底盘 + 升降柱 + 腰部 + 双臂": "Wheeled base + lift column + waist + two arms", "轮式底盘 + 升降 + 腰部俯仰 + 头部 + 双臂": "Wheeled base + lift + waist pitch + head + two arms",
    "轮式底盘 + 两级升降 + 腰部 + 头部 + 双臂": "Wheeled base + two-stage lift + waist + head + two arms", "R1-7A 单臂": "R1-7A single arm",
    "固定 7 自由度单臂（桌面 / 立柱安装）": "Fixed 7-DoF single arm (table / pillar mount)", "项目中新增的机器人（启动器没有它的详细配置）": "Robot added to the project (the launcher has no detailed profile for it)",
    "穹顶光强度、场景灯光倍数和环境光强度必须是不小于 0 的数字": "Dome intensity, scene light multiplier and ambient intensity must be numbers ≥ 0",
    "穹顶光颜色应为 #rrggbb 或 [r, g, b]（0–1）": "Dome color must be #rrggbb or [r, g, b] (0–1)", "场景 USD 文件不存在:": "Scene USD file does not exist:",
    "(未选择)": "(not selected)", "场景文件必须是 .usd / .usda / .usdc / .usdz": "The scene file must be .usd / .usda / .usdc / .usdz",
    "poses 应为 {机器人: {x, y, yaw, joint_pos}}": "poses must be {robot: {x, y, yaw, joint_pos}}", "机器人位姿需要 x、y、yaw 三个数字（joint_pos 可选）": "A robot pose needs three numbers x, y, yaw (joint_pos optional)",
    "请至少选择一个机器人+末端组合": "Select at least one robot + end-effector combination", "（未知:": " (unknown:",
    "请填写任务名（必填，例如 Kitchen 或 Warehouse-Shelf）": "Enter a task name (required, e.g. Kitchen or Warehouse-Shelf)",
    "任务名只能包含字母、数字和 -，以字母开头，长度 2–41（例如 Kitchen 或 Warehouse-Shelf）": "The task name may contain only letters, digits and -, must start with a letter and be 2–41 long (e.g. Kitchen or Warehouse-Shelf)",
    "手动位姿需要 x、y、yaw 三个数字": "A manual pose needs three numbers x, y, yaw", "”还在进行中（": "\" is still running (", "请等它结束或先停止": "wait for it to finish or stop it first",
    "启动生成脚本（加载 USD 库）": "Starting the generator (loading USD libraries)", "场景俯视图生成失败:": "Scene top view failed:", "场景俯视图生成超时": "Scene top view timed out",
    "场景俯视图": "Scene top view", "检查场景依赖的文件": "Checking the files the scene depends on", "下载网络子资产": "Downloading network sub-assets",
    "分析场景（地面、障碍物、工作台）": "Analyzing the scene (floor, obstacles, work surfaces)", "计算机器人站位": "Computing robot placement", "复制场景资源": "Copying scene assets",
    "写入任务文件": "Writing task files", "生成预览图": "Rendering previews", "碰撞体试验": "Collider trial", "种未静止的商品换另一种碰撞体（凸包 / SDF）实测": " unsettled items tested with the other collider type (convex hull / SDF)",
    "：验证选定的": ": verifying the chosen", "种碰撞体": " collider types", "无界面检查任务": "Headless check of task", "（每个约 1–2 分钟）": " (about 1–2 min each)",
    "检查场景物理": "Checking scene physics", "（GPU 1000 步，约 2–4 分钟）": " (GPU 1000 steps, about 2–4 min)", "场景修复": "Scene repair", "USD 文件不存在:": "USD file does not exist:",
    "无法打开 USD": "Cannot open USD",
    "（家具 / 物体缺失，也就没有它们的台面站位），": " (missing furniture / objects, so no placements at their surfaces), ",
    "例如": "e.g.", "：请在右侧选择机器人类型和末端执行器开关": ": choose the robot type and end-effector flag on the right", "碰撞": "collision", "把缺失的资产一起拷贝过来后点“重新分析”。": "Copy the missing assets over too, then click \"Re-analyze\".",
    "场景没有碰撞体：站位按可见几何估计，但仿真中机器人会穿过墙和家具、物体会掉下去。建议先给场景加碰撞体。": "The scene has no colliders: placement is estimated from the visible geometry, but in the sim the robot passes through walls and furniture and objects fall through. Add colliders to the scene first.",
    "个可见物体没有碰撞体（仿真中可以穿过），已按障碍物处理，例如": " visible objects have no colliders (passable in the sim); treated as obstacles, e.g.",
    "地面在 USD 中的高度是": "The floor height in the USD is", "m：生成的任务把场景下移": "m: the generated task moves the scene down by", "m（地面在 z 0），": "m (floor at z 0), ",
    "这里的坐标都是下移之后的。": "coordinates here are after the shift.", "没有找到地面：任务会在 z 0 加一个地面。": "No floor found: the task adds a ground plane at z 0.",
    "地面没有碰撞体：任务会在 z 0 加一个地面。": "The floor has no collider: the task adds a ground plane at z 0.", "USD 没有 defaultPrim：任务引用它的全部": "The USD has no defaultPrim: the task references all",
    "个根节点。": " root prims.", "场景很大，俯视图精度": "Large scene, top-view resolution", "cm/像素：选好后请放大确认站位。": "cm/px: zoom in to confirm the placement after choosing.",

    /* ---- back end: DDS / calibration / agent tools ---- */
    "DDS 进程未启动（返回码": "DDS process not started (exit code", "DDS 未连接：请先在“真机校准”页连接（或启动仿真后由 Agent 自动连接）": "DDS not connected: connect on the \"Real-robot calibration\" page first (or launch a sim and let the Agent connect)",
    "DDS 进程无响应（": "DDS process not responding (", "已在录制": "Already recording", "失败:": "failed:", "（已中断": " (interrupted for",
    "：本进程的 DDS 套接字绑定在": ": this process's DDS socket is bound to", "，这个地址已不在本机任何网卡上（网线被拔 /": ", which is no longer on any NIC of this machine (cable unplugged /",
    "网卡地址被修改 / Wi-Fi 切换）。DDS 不会自行恢复：": "NIC address changed / Wi-Fi switched). DDS does not recover by itself: ",
    "（仿真：重新启动仿真）；": "(sim: relaunch the sim); ", "本机仿真可在启动选项里设 dds_iface=lo，使其不依赖物理网卡": "a local sim can set dds_iface=lo in the launch options so it does not depend on a physical NIC",
    "（仿真是否在运行？是否与仿真使用同一个 DDS 网卡？）": " (is the sim running? does it use the same DDS NIC?)", "正在进行": "in progress",
    "move_ee 正在控制手臂：先 release_arms / cancel": "move_ee is controlling the arms: release_arms / cancel first", "已急停：命令未执行": "E-stopped: command not executed",
    "未连接:": "Not connected:", "向真机发送命令需要确认（confirm_real）": "Commands to the real robot need confirmation (confirm_real)",
    "（遥操作 / 键盘工具？）；先停止它，或用 force 强制": " (teleoperation / keyboard tool?); stop it first, or use force", "该机器人没有移动底盘": "This robot has no mobile base",
    "手臂激励只支持 G1-D / R1-A7-D / H2-D": "Arm excitation supports only G1-D / R1-A7-D / H2-D", "（仿真是否在运行？）": " (is the sim running?)",
    "（unirobot / 遥操作 / 键盘工具？），": " (unirobot / teleoperation / keyboard tool?), ", "为避免冲突不启动；先关闭它": "not starting to avoid a conflict; close it first",
    "（限位": " (limit", "真机关节读数超出 URDF 限位：": "Real-robot joint readings outside the URDF limits: ", "（电机编号 / 零位不对？头部 / 腰部可先转回限位内，": " (wrong motor index / zero? turn head / waist back within the limits, ",
    "或不勾选该关节）": "or untick that joint)", "规划动作（碰撞检查）": "Planning motion (collision check)", "（升降高度：": " (lift height: ",
    "已停止（未开始）": "Stopped (not started)", "计算重力前馈": "Computing gravity feed-forward", "rad（范围": "rad (range", "rad（上限": "rad (limit",
    "使能（增益渐入）": "Enabling (gains ramping in)", "结束：释放": "Finished: releasing", "数据中断：释放": "Data interrupted: releasing",
    "检测到其它控制程序：释放": "Other control program detected: releasing", "停止：保持": "Stop: holding", "停止：回到起始姿态": "Stop: returning to the start pose",
    "急停：释放（增益渐降）": "E-stop: releasing (gains ramping down)", "释放（增益渐降）": "Releasing (gains ramping down)", "已释放": "Released",
    "category: 1 = 物体复位, 2 = 全部复位": "category: 1 = reset objects, 2 = reset all", "没有收到仿真的 rt/lowstate（仿真是否在运行？）": "No rt/lowstate from the sim (is the sim running?)",
    "夹爪命令只允许发给仿真": "Gripper commands are only allowed for the sim", "多指手用它自己的 DDS 话题控制": "Multi-finger hands are controlled through their own DDS topics",
    "该机器人没有夹爪话题": "This robot has no gripper topic", "未连接仿真": "Sim not connected", "录制中没有真机命令话题，无法回放": "The recording has no real-robot command topic; cannot replay",
    "正在录制，请先停止录制再回放": "Recording in progress; stop it before replaying", "未连接真机": "Real robot not connected", "move_ee 正在控制手臂：先 release_arms": "move_ee is controlling the arms: release_arms first",
    "未知命令": "Unknown command", "真机与仿真必须使用不同的 DDS 域（真机 0，仿真 1）": "Real robot and sim must use different DDS domains (real 0, sim 1)", "DDS 初始化失败:": "DDS initialization failed:",
    "肩前后（pitch）": "Shoulder pitch", "肩侧向（roll）": "Shoulder roll", "肩旋转（yaw）": "Shoulder yaw", "腕旋转（roll）": "Wrist roll", "腕俯仰（pitch）": "Wrist pitch",
    "腕偏转（yaw）": "Wrist yaw", "腰部左右转（yaw）": "Waist yaw", "腰部俯仰（pitch）": "Waist pitch", "头部俯仰（pitch）": "Head pitch", "头部左右转（yaw）": "Head yaw",
    "侧倾（roll）": "roll", "俯仰（pitch）": "pitch", "左右转（yaw）": "yaw",
    "没有对应的 rt/lowcmd 电机（独立话题或未配置），不能激励": "has no rt/lowcmd motor (separate topic or not configured); cannot excite",
    "没有配置增益（launcher/arm_excite.py ROBOTS），不能激励": "has no gains configured (launcher/arm_excite.py ROBOTS); cannot excite",
    "工作姿态会碰到机体：": "The working pose would hit the body: ", "（升降太低？）": " (lift too low?)", "从当前姿态移到工作姿态会碰到机体：": "Moving from the current pose to the working pose would hit the body: ",
    "（R1-A7-D 请先把升降调高）": " (R1-A7-D: raise the lift first)", "：为避免碰撞（": ": range reduced to avoid a collision (", "）缩小范围": ")",
    "：范围太小（碰撞 / 限位），跳过": ": range too small (collision / limit), skipped", "起始姿态": "Start pose", "移动到工作姿态": "Moving to the working pose",
    "保持工作姿态": "Holding the working pose", "：静止点": ": hold point", "rad（保持）": "rad (hold)", "：匀速往返": ": constant-speed sweep", "：匀速": ": constant speed",
    "：回到工作姿态": ": back to the working pose", "：扫频": ": chirp", "：快速阶跃（保持）": ": fast step (hold)", "：快速阶跃": ": fast step", "回到起始姿态": "Back to the start pose",
    "不是手臂激励录制（没有 arm_excite.json）": "Not an arm-excitation recording (no arm_excite.json)", "真机相对 URDF 刚体模型（末端执行器": "Identification of the real robot relative to the URDF rigid-body model (end effector",
    "）的辨识结果（仿真模拟的就是该模型）；延迟减去仿真的控制步": ") (the model the sim simulates); latency minus the sim control step", "小于 0 按 0 写入。": "values below 0 are written as 0.",
    "延迟：": "Latency: ", "个关节由机器人上报的电机力矩 tau_est 确定，": " joints from the motor torque tau_est reported by the robot, ",
    "个由模型残差确定（tau_est 与重建力矩不一致）。": " from the model residual (tau_est disagrees with the reconstructed torque). ", "个关节延迟为负（": " joints have negative latency (",
    "）：状态数据比其时间戳旧，": "): the state data is older than its timestamp, ", "真机执行几乎没有延迟。": "the real robot executes with almost no latency.",
    "写入后启动校准空场景，对这段录制“回放到仿真”再分析，比较仿真与真机的跟踪差距来验证": "After writing, start the empty calibration scene, \"Replay in sim\" this recording and analyze again to compare sim and real tracking",
    "录制中没有真机数据：拟合的是仿真自身（用于检查仿真模型）": "No real-robot data in the recording: the fit is of the sim itself (to check the sim model)",
    "没有底盘命令或底盘状态数据（录制时需要有人/工具驱动底盘）": "No base command or base state data (someone / some tool must drive the base while recording)",
    "底盘数据太短（< 3 s）": "Base data too short (< 3 s)", "命令幅值": "Command amplitude", "太小，未拟合（需 ≥": "too small, not fitted (needs ≥",
    "升降运动不足（需要以 > 50% 指令连续升 / 降至少 1 cm）": "Not enough lift motion (needs > 50% command raising / lowering continuously by at least 1 cm)",
    "需要同时有真机和仿真的 rt/lowstate（镜像录制，或录制后“回放到仿真”）": "Needs rt/lowstate from both real robot and sim (mirrored recording, or \"Replay in sim\" after recording)",
    "按激励轨迹时间对齐（真机按墙钟，仿真按仿真时间），只比较两侧命令完全相同的激励段": "Aligned on the excitation trajectory time (real by wall clock, sim by sim time); only segments with identical commands on both sides are compared",
    "真机与仿真数据重叠不足 2 s": "Real and sim data overlap by less than 2 s", "关节几乎没有运动：请在录制时遥操作手臂（或回放有动作的录制）": "The joints barely move: teleoperate the arms while recording (or replay a recording with motion)",
    "个关节有命令但几乎没有运动（< 5 mrad 标准差），未列出": " joints have commands but barely move (< 5 mrad std), not listed", "录制不存在:": "Recording does not exist:",
    "请先分析这段录制": "Analyze this recording first", "这段录制没有底盘数据": "This recording has no base data", "没有手臂关节的拟合结果（需要真机数据）": "No arm joint fit (needs real-robot data)",
    "没有拟合结果": "has no fit result", "请选择要写入的轴": "Select the axes to write", "没有图像（仿真 / 图像服务是否在运行？该相机是否启用？）": "No image (is the sim / image server running? is this camera enabled?)",
    "收到的不是 JPEG 图像": "The received data is not a JPEG image", "没有运行的仿真，也没有指定 robot": "No sim running and no robot given", "真机已按": "The real robot is connected as",
    "连接（网卡": "(NIC", "而这次操作需要": "but this operation needs", "正在运行的仿真": "the running sim", "请求指定": "requested", "）。为避免切断真机连接，": "). To avoid cutting the real-robot connection, ",
    "不自动重连：请先在“真机校准”页断开真机，或运行与真机相同机器人的仿真": "not reconnecting automatically: disconnect the real robot on the \"Real-robot calibration\" page first, or run a sim of the same robot",
    "真机（在“真机校准”页选择网卡并连接）": "real robot (select the NIC and connect on the \"Real-robot calibration\" page)", "未知关节": "Unknown joint", "；可用:": "; available:",
    "未知工具": "Unknown tool", "未知参数": "Unknown arguments", "缺少参数": "Missing arguments", "未设置真机图像服务地址（真机校准页 → 图像服务 IP）": "Real-robot image server address not set (calibration page → image server IP)",
    "get_camera_image(info=true) 目前只接了仿真一侧的关节状态": "get_camera_image(info=true) currently only uses the sim-side joint state", "机器人没有相机": "The robot has no camera",
    "（有:": " (available:", "没有移动底盘": "has no mobile base", "用户未允许 Agent 控制真机（Agent 页 → 允许控制真机底盘）": "The user has not allowed the Agent to control the real robot (Agent page → allow real-robot base control)",
    "set_gripper 只支持 Dex1 夹爪（当前末端:": "set_gripper only supports the Dex1 gripper (current end effector:", "开口宽度 [m]": "opening width [m]", "必须 >= 0": "must be >= 0",
    "set_gripper: 给出 right 和 / 或 left（开口宽度 [m]，或 \"open\" / \"close\"）": "set_gripper: give right and / or left (opening width [m], or \"open\" / \"close\")",
    "未知机器人": "Unknown robot", "（可选:": " (choices:", "（可选：": " (choices: ", "move_ee 目前只支持仿真（真机执行器尚未放开）": "move_ee supports only the sim for now (real-robot execution not enabled yet)",
    "check_reach 目前只支持仿真": "check_reach supports only the sim for now", "get_ee_pose 目前只支持仿真": "get_ee_pose supports only the sim for now",
    "没有收到仿真的 rt/sim_state（仿真是否在运行？）": "No rt/sim_state from the sim (is the sim running?)", "仿真没有发布 rt/rewards_state；用 --sim_api 启动可读取奖励与终止状态": "The sim does not publish rt/rewards_state; launch with --sim_api to read rewards and termination",
    "未知任务": "Unknown task", "图像服务（teleimager 配置端口）": "image server (teleimager configured port)", "相机图像流": "camera image stream", "仿真控制接口（--sim_api）": "sim control API (--sim_api)",
    "（无权限查看进程：可能是其它用户 / root 的程序，用 sudo ss -tanp 查看）": " (no permission to see the process: maybe another user's / root's program, check with sudo ss -tanp)",
    "（进程已退出或无权限）": " (process exited or no permission)", "这是之前一次仿真（已被结束或崩溃）遗留的图像服务进程，可以安全结束。": "This is a leftover image-server process from an earlier sim (stopped or crashed); it is safe to kill.",
    "本工具正在运行的仿真占用了它：先停止当前仿真。": "This tool's running sim holds it: stop the current sim first.", "另一个仿真（终端或其它启动器启动）正在使用它：先关闭那个仿真。": "Another sim (started from a terminal or another launcher) uses it: close that sim first.",
    "这不是服务端，而是其它程序（例如浏览器与本地代理之间）的一条连接恰好用它作本地临时端口。": "This is not a server but a connection of another program (e.g. between a browser and a local proxy) that happens to use it as its local ephemeral port.",
    "关闭那条连接（重启该程序）即可；长期解决：sudo sysctl -w net.ipv4.ip_local_reserved_ports=60000": "Closing that connection (restart the program) is enough; permanent fix: sudo sysctl -w net.ipv4.ip_local_reserved_ports=60000",
    "（写入 /etc/sysctl.d/ 永久生效）。": " (write it to /etc/sysctl.d/ to persist).", "其它程序正在监听这个端口：关闭它，或确认它是否应当占用该端口。": "Another program listens on this port: close it, or make sure it should own this port.",
    "不是占用仿真端口的遗留图像服务进程，不会结束它": "is not a leftover image-server process holding a sim port; not killing it",
    "查询机器人运控状态的返回内容无法识别": "Unrecognized reply when querying the robot's motion-control state", "查询机器人运控状态失败（代码": "Querying the robot's motion-control state failed (code",
    "机器人当前的运控状态（": "The robot's current motion-control state (", "）不是预期的": ") is not the expected",
    "，为安全起见不自动进入调试模式；请先手动让机器人进入调试模式": "; for safety debug mode is not entered automatically - put the robot into debug mode by hand first",
    "进入调试模式失败（代码": "Entering debug mode failed (code", "10 秒内没有确认机器人已进入调试模式": "No confirmation within 10 s that the robot entered debug mode",
    "进入调试模式没有完成：40 秒内没有返回": "Entering debug mode did not finish: no reply within 40 s", "进入调试模式失败：程序没有正常结束（": "Entering debug mode failed: the program did not exit normally (",
    "无输出": "no output", "仿真 API 无响应（": "Sim API not responding (", "）：仿真是否以 --sim_api 启动并在运行？": "): was the sim launched with --sim_api and is it running?",
    "仿真 API 通信失败:": "Sim API communication failed:",

    /* ---- generic words (only reached when no longer phrase matched) ---- */
    "台面": "surface", "仿真": "sim", "真机": "real robot", "机器人": "robot", "末端": "end effector", "关节": "joint", "录制": "recording", "急停": "e-stop",
    "停止": "stop", "启动": "launch", "分析": "analyze", "回放": "replay", "任务": "task", "场景": "scene", "失败": "failed", "完成": "done",
    "错误": "error", "运行中": "running", "已停止": "stopped", "未运行": "not running", "正在停止": "stopping", "在运行": "running",
    "暂停": "pause", "升降": "lift", "域": "domain ", "个": " ",
  };

  /* ------------------------------------------------------------------ translation */
  let lang = "zh";
  try { lang = localStorage.getItem(STORE) || (/^zh/i.test(navigator.language || "") ? "zh" : "en"); } catch {}
  const keys = Object.keys(SUB).sort((a, b) => b.length - a.length);
  const SUB_RE = new RegExp(keys.map((k) => k.replace(/[.*+?^${}()|[\]\\]/g, "\\$&")).join("|"), "g");
  const PUNCT = { "（": " (", "）": ") ", "：": ": ", "，": ", ", "。": ". ", "；": "; ", "、": ", ", "？": "? ", "！": "! ", "“": "\"", "”": "\"", "　": " " };
  const cache = new Map();

  function trCore(s) {
    const e = EXACT[s] ?? SUB[s];
    if (e !== undefined) return e;
    for (const [re, rep] of RULES) s = s.replace(re, rep);
    s = s.replace(SUB_RE, (m) => SUB[m]);
    s = s.replace(/[（）：，。；、？！“”　]/g, (c) => PUNCT[c]);
    return s.replace(/\( +/g, "(").replace(/ +([),;:!?])/g, "$1").replace(/ +\. /g, ". ").replace(/ {2,}/g, " ");
  }
  /* translate one string to English (keeps the leading / trailing whitespace of the original) */
  function tr(s) {
    if (lang !== "en" || typeof s !== "string" || !CJK.test(s)) return s;
    let r = cache.get(s);
    if (r === undefined) {
      const m = /^(\s*)([\s\S]*?)(\s*)$/.exec(s);
      let body = trCore(m[2]).trim();
      if (/^[\u4e00-\u9fff]/.test(m[2])) body = body.charAt(0).toUpperCase() + body.slice(1);
      r = m[1] + body + m[3];
      if (cache.size > 5000) cache.clear();
      cache.set(s, r);
    }
    return r;
  }

  /* ------------------------------------------------------------------ DOM */
  const ATTRS = ["title", "placeholder", "alt", "aria-label"];
  const SKIP = "script, style, code, textarea, pre.log, [data-no-i18n]";
  const textOrig = new WeakMap();   // text node -> {zh, en}
  const attrOrig = new WeakMap();   // element -> {attr: {zh, en}}

  function doText(node) {
    const p = node.parentElement;
    if (!p || p.closest(SKIP)) return;
    const o = textOrig.get(node), cur = node.data;
    if (o && cur === o.en) return;           // our own translation
    if (lang !== "en") return;
    if (!CJK.test(cur)) return;
    let en = tr(cur);
    /* Chinese needs no space where a text node meets an element, English does ("…themselves.<b>Before…") */
    if (node.previousSibling && /^[\u4e00-\u9fff\uff08\uff0c\uff1a\uff1b\u3002]/.test(cur) && /^[A-Za-z0-9(]/.test(en)) en = " " + en;
    if (node.nextSibling && /[\u4e00-\u9fff\uff09\uff0c\uff1a\uff1b\u3002]$/.test(cur) && /[A-Za-z0-9.,:;)]$/.test(en)) en += " ";
    textOrig.set(node, { zh: cur, en });
    if (en !== cur) node.data = en;
  }
  function doAttr(el, a) {
    const v = el.getAttribute(a);
    if (v === null) return;
    const m = attrOrig.get(el) || {}, o = m[a];
    if (o && v === o.en) return;
    if (lang !== "en" || !CJK.test(v) || el.closest("[data-no-i18n]")) return;
    const en = tr(v);
    m[a] = { zh: v, en }; attrOrig.set(el, m);
    if (en !== v) el.setAttribute(a, en);
  }
  function walk(root) {
    if (root.nodeType === 3) { doText(root); return; }
    if (root.nodeType !== 1) return;
    if (root.matches(SKIP)) return;
    ATTRS.forEach((a) => root.hasAttribute(a) && doAttr(root, a));
    const tw = document.createTreeWalker(root, NodeFilter.SHOW_ELEMENT | NodeFilter.SHOW_TEXT, {
      acceptNode: (n) => (n.nodeType === 1 && n.matches(SKIP) ? NodeFilter.FILTER_REJECT : NodeFilter.FILTER_ACCEPT),
    });
    for (let n = tw.nextNode(); n; n = tw.nextNode()) {
      if (n.nodeType === 3) doText(n); else ATTRS.forEach((a) => n.hasAttribute(a) && doAttr(n, a));
    }
  }
  /* back to Chinese: restore every node / attribute that still shows our translation */
  function restore(root) {
    const tw = document.createTreeWalker(root, NodeFilter.SHOW_ELEMENT | NodeFilter.SHOW_TEXT);
    for (let n = tw.currentNode; n; n = tw.nextNode()) {
      if (n.nodeType === 3) { const o = textOrig.get(n); if (o && n.data === o.en) n.data = o.zh; continue; }
      const m = attrOrig.get(n); if (!m) continue;
      for (const a in m) if (n.getAttribute(a) === m[a].en) n.setAttribute(a, m[a].zh);
    }
  }

  const obs = new MutationObserver((recs) => {
    if (lang !== "en") return;
    for (const r of recs) {
      if (r.type === "characterData") doText(r.target);
      else if (r.type === "attributes") doAttr(r.target, r.attributeName);
      else r.addedNodes.forEach(walk);
    }
  });

  /* native dialogs */
  const _confirm = window.confirm.bind(window), _alert = window.alert.bind(window), _prompt = window.prompt.bind(window);
  window.confirm = (m) => _confirm(tr(String(m ?? "")));
  window.alert = (m) => _alert(tr(String(m ?? "")));
  window.prompt = (m, d) => _prompt(tr(String(m ?? "")), d);

  /* ------------------------------------------------------------------ switch */
  function setLang(l) {
    lang = l === "en" ? "en" : "zh";
    try { localStorage.setItem(STORE, lang); } catch {}
    document.documentElement.lang = lang === "en" ? "en" : "zh-CN";
    const b = document.getElementById("btn-lang");
    if (b) b.querySelectorAll("button[data-lang]").forEach((x) => x.classList.toggle("on", x.dataset.lang === lang));
    if (lang === "en") walk(document.body); else restore(document.body);
  }

  window.I18N = { tr, setLang, get lang() { return lang; } };
  setLang(lang);
  obs.observe(document.body, { subtree: true, childList: true, characterData: true, attributes: true, attributeFilter: ATTRS });
  document.getElementById("btn-lang")?.addEventListener("click", (e) => {
    const x = e.target.closest("button[data-lang]");
    setLang(x ? x.dataset.lang : lang === "en" ? "zh" : "en");
  });
})();
