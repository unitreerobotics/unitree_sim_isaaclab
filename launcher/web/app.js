/* Unitree Sim Launcher - front end (no dependencies). */
"use strict";

const $ = (s, el = document) => el.querySelector(s);
const $$ = (s, el = document) => [...el.querySelectorAll(s)];
const esc = (s) => String(s ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
const fmt = (v, d = 3) => (v === null || v === undefined || Number.isNaN(v) ? "—" : typeof v === "number" ? (+v.toFixed(d)).toString() : String(v));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

async function api(path, body, method) {
  const opt = { method: method || (body !== undefined ? "POST" : "GET"), headers: {} };
  if (body !== undefined) { opt.body = JSON.stringify(body); opt.headers["Content-Type"] = "application/json"; }
  const r = await fetch(path, opt);
  let j;
  try { j = await r.json(); } catch { throw new Error(`HTTP ${r.status}`); }
  if (!j.ok) { const e = new Error(j.error || `HTTP ${r.status}`); e.code = j.code; e.requestId = j.request_id; throw e; }
  return j.data;
}

function toast(msg, kind = "") {
  const el = document.createElement("div");
  el.className = "toast " + kind;
  el.textContent = msg;
  $("#toast").appendChild(el);
  setTimeout(() => el.remove(), kind === "err" ? 7000 : 3500);
}
async function guarded(btn, fn) {
  if (btn) btn.disabled = true;
  try { return await fn(); } catch (e) { toast(e.message, "err"); } finally { if (btn) btn.disabled = false; }
}
function copyText(text) {
  (navigator.clipboard?.writeText(text) || Promise.reject()).then(() => toast("已复制", "ok")).catch(() => {
    const ta = document.createElement("textarea"); ta.value = text; document.body.appendChild(ta); ta.select();
    document.execCommand("copy"); ta.remove(); toast("已复制", "ok");
  });
}
function bindSeg(el, onChange) {
  el.addEventListener("click", (e) => {
    const b = e.target.closest("button[data-v]"); if (!b) return;
    $$("button", el).forEach((x) => x.classList.toggle("on", x === b));
    onChange && onChange(b.dataset.v);
  });
}
const segValue = (el) => $("button.on", el)?.dataset.v;
const setSeg = (el, v) => $$("button", el).forEach((x) => x.classList.toggle("on", x.dataset.v === String(v)));

const S = {
  cat: null, filter: { robot: null, ee: null, scene: null, q: "" }, task: null, opts: {},
  sim: null, logSince: 0, logJob: null, eventsSince: 0, tab: "launch", cam: "head", dds: null, snapshot: null,
  buildJob: null, buildSince: 0, recs: [], analysis: null, agentInfo: null, tools: [],
};
const TELEOP = {
  g129: (ee) => `python tools/g1_keyboard_teleop.py --hand ${ee}`, g1d: () => "python tools/g1d_keyboard_teleop.py", h2d: () => "python tools/h2d_keyboard_teleop.py",
  r1a7d: () => "python tools/r1a7d_keyboard_teleop.py", r17a: () => "python tools/r17a_keyboard_teleop.py",
};

/* ====================================================================== tabs */
function showTab(tab) {
  S.tab = tab;
  $$("#tabs button").forEach((b) => b.classList.toggle("active", b.dataset.tab === tab));
  $$(".page").forEach((p) => p.classList.toggle("active", p.id === "page-" + tab));
  try { localStorage.setItem("launcher_tab", tab); } catch {}
  if (tab === "calib") { loadIfaces(); loadRecordings(); }
  if (tab === "agent") loadAgent();
  if (tab === "build") loadScenes();
}
$("#tabs").addEventListener("click", (e) => { const b = e.target.closest("button[data-tab]"); if (b) showTab(b.dataset.tab); });

/* ====================================================================== launch page */
function robotLabel(r) { return S.cat.robots[r]?.label || r; }
function eeLabel(e) { return S.cat.end_effectors[e]?.label || e; }

function renderFilters() {
  const c = S.cat, f = S.filter;
  // robot / end effector dropdowns: generated from the detected tasks (with counts)
  const unresolved = c.tasks.filter((t) => !t.robot).length;
  const robots = Object.entries(c.robots).filter(([, v]) => v.count);
  if (f.robot && f.robot !== "__none__" && !c.robots[f.robot]?.count) f.robot = null;
  $("#f-robot").innerHTML = `<option value="">全部机器人（${c.tasks.length}）</option>` +
    robots.map(([k, v]) => `<option value="${k}">${esc(v.label)}（${v.count}）</option>`).join("") +
    (unresolved ? `<option value="__none__">未识别（${unresolved}）</option>` : "");
  $("#f-robot").value = f.robot || "";
  $("#f-robot-desc").textContent = f.robot && f.robot !== "__none__"
    ? `${c.robots[f.robot]?.desc || ""}　--robot_type ${f.robot}` : f.robot === "__none__" ? "无法自动识别机器人的任务，选中后指定" : "";
  const inRobot = c.tasks.filter((t) => matchRobot(t, f.robot));
  const eeCount = {};
  inRobot.forEach((t) => { const k = t.end_effector || ""; eeCount[k] = (eeCount[k] || 0) + 1; });
  if (f.ee !== null && f.ee !== undefined && !(f.ee in eeCount)) f.ee = null;
  $("#f-ee").innerHTML = `<option value="*">全部末端执行器（${inRobot.length}）</option>` +
    Object.entries(eeCount).map(([k, n]) => `<option value="${esc(k)}">${k ? esc(eeLabel(k)) : "无 / 未识别"}（${n}）</option>`).join("");
  $("#f-ee").value = f.ee === null || f.ee === undefined ? "*" : f.ee;
  $("#f-ee-desc").textContent = f.ee ? (c.end_effectors[f.ee]?.flag || "无手部开关") : "";
  const scenes = {};
  c.tasks.forEach((t) => { if (matchRobot(t, f.robot) && matchEe(t, f.ee)) scenes[t.scene] = t.scene_label; });
  if (f.scene && !(f.scene in scenes)) f.scene = null;
  $("#scene-list").innerHTML = [`<span class="chip ${!f.scene ? "on" : ""}" data-s="">全部</span>`].concat(Object.entries(scenes).map(([k, v]) =>
    `<span class="chip ${f.scene === k ? "on" : ""}" data-s="${esc(k)}">${esc(v)}</span>`)).join("");
  renderRegistry();
  const hist = (c.history || []).filter((h) => c.tasks.some((t) => t.id === h.task)).slice(0, 8);
  $("#history").innerHTML = hist.length ? hist.map((h) => `<button data-task="${esc(h.task)}" title="使用上次的参数">↻ ${esc(h.task)}</button>`).join("") : '<span class="muted small">暂无</span>';
}

const RESOLVED_BY = { metadata: "注册元数据", name: "任务名", override: "手动选择" };
function renderRegistry() {
  const r = S.cat.registry || {}, n = S.cat.tasks.length;
  const src = r.source === "registry" ? `项目注册表（与 sim_main 一致，导入 ${r.seconds ?? "?"} s）` : "源码静态扫描" + (r.refreshing ? "（正在读取注册表…）" : "");
  let html = `<div>任务来源：${src} · ${n} 个 <a class="link" id="reg-refresh">刷新</a></div>`;
  if (S.cat.unresolved) html += `<div class="hi">${S.cat.unresolved} 个任务需要手动选择机器人类型</div>`;
  if (r.error) html += `<details><summary class="hi">导入任务代码出错（sim_main 也会失败）</summary><pre>${esc(r.error)}</pre></details>`;
  $("#registry").innerHTML = html;
}
$("#registry").addEventListener("click", (e) => {
  if (e.target.id !== "reg-refresh") return;
  guarded(null, async () => {
    $("#registry").firstElementChild.textContent = "正在导入 tasks 读取注册表 …";
    await api("/api/task/registry/refresh", { wait: true });
    await reloadCatalog(); toast("任务列表已刷新", "ok");
  });
});
async function reloadCatalog() {
  const keep = S.task;
  S.cat = await api("/api/catalog");
  renderFilters(); renderTasks();
  if (keep && S.cat.tasks.some((t) => t.id === keep)) selectTask(keep, true);
}
// the registry is read in the background after files changed: pick it up when it is ready
setInterval(() => { if (S.cat && S.cat.registry?.source !== "registry" && !document.hidden) reloadCatalog().catch(() => {}); }, 4000);

const matchRobot = (t, r) => !r || (r === "__none__" ? !t.robot : t.robot === r);
const matchEe = (t, e) => e === null || e === undefined || (t.end_effector || "") === e;
function filteredTasks() {
  const f = S.filter, q = f.q.toLowerCase();
  return S.cat.tasks.filter((t) => matchRobot(t, f.robot) && matchEe(t, f.ee) &&
    (!f.scene || t.scene === f.scene) && (!q || (t.id + t.scene_label).toLowerCase().includes(q)));
}
/* the selected task must match the dropdowns, else it is deselected */
function keepSelectionConsistent() {
  const t = S.cat.tasks.find((x) => x.id === S.task);
  if (t && !(matchRobot(t, S.filter.robot) && matchEe(t, S.filter.ee))) {
    S.task = null; $("#cfg").hidden = true; $("#cfg-empty").hidden = false;
  }
}

function renderTasks() {
  const tasks = filteredTasks();
  const running = S.sim?.running ? S.sim.task : null;
  $("#task-count").textContent = `任务 (${tasks.length})`;
  const f = S.filter;
  $("#filter-desc").textContent = [f.robot && (f.robot === "__none__" ? "未识别" : robotLabel(f.robot)), f.ee && eeLabel(f.ee),
    f.scene && S.cat.scenes[f.scene]].filter(Boolean).join(" · ");
  $("#task-grid").innerHTML = tasks.map((t) => `
    <div class="task ${S.task === t.id ? "on" : ""}" data-task="${esc(t.id)}">
      <div class="thumb" ${t.image ? `style="background-image:url('${t.image}')"` : ""}>${t.image ? "" : "无预览图"}</div>
      <div class="meta">
        <div class="name">${esc(t.scene_label)}</div>
        <div class="tags">${t.robot ? `<span class="tag">${esc(robotLabel(t.robot))}</span>` : ""}${t.end_effector ? `<span class="tag">${esc(eeLabel(t.end_effector))}</span>` : ""}
          ${t.mount_label ? `<span class="tag">${esc(t.mount_label)}</span>` : ""}${t.wholebody ? '<span class="tag">行走</span>' : ""}
          ${t.custom_scene ? '<span class="tag">自建场景</span>' : ""}${running === t.id ? '<span class="tag running">运行中</span>' : ""}
          ${t.needs_choice ? '<span class="tag warn">需选择机器人</span>' : ""}${t.unsupported_robot ? '<span class="tag warn">sim_main 不支持</span>' : ""}</div>
        <div class="id">${esc(t.id)}</div>
      </div>
    </div>`).join("") || '<div class="empty">没有符合条件的任务</div>';
}

$("#f-robot").addEventListener("change", (e) => {
  S.filter.robot = e.target.value || null; S.filter.ee = null;
  renderFilters(); keepSelectionConsistent(); renderTasks();
});
$("#f-ee").addEventListener("change", (e) => {
  S.filter.ee = e.target.value === "*" ? null : e.target.value;
  renderFilters(); keepSelectionConsistent(); renderTasks();
});
$("#scene-list").addEventListener("click", (e) => { const b = e.target.closest("[data-s]"); if (!b) return; S.filter.scene = b.dataset.s || null; renderFilters(); renderTasks(); });
$("#task-search").addEventListener("input", (e) => { S.filter.q = e.target.value; renderTasks(); });
$("#task-grid").addEventListener("click", (e) => { const c = e.target.closest("[data-task]"); if (c) selectTask(c.dataset.task); });
$("#history").addEventListener("click", (e) => {
  const b = e.target.closest("[data-task]"); if (!b) return;
  const h = S.cat.history.find((x) => x.task === b.dataset.task);
  if (h) S.opts = { ...S.opts, ...h.options };
  selectTask(b.dataset.task, true);
});

function selectTask(id, keepOpts) {
  const t = S.cat.tasks.find((x) => x.id === id); if (!t) return;
  S.task = id;
  S.filter.robot = t.robot || "__none__"; S.filter.ee = t.end_effector || "";  // the dropdowns show what is launched
  renderFilters();
  $("#cfg-empty").hidden = true; $("#cfg").hidden = false;
  $("#cfg-task").textContent = id;
  $("#cfg-sub").textContent = [t.robot && robotLabel(t.robot), t.end_effector && eeLabel(t.end_effector), t.scene_label, t.mount_label].filter(Boolean).join(" · ");
  renderResolve(t);
  writeOpts(); renderTasks(); previewCmd();
  try { localStorage.setItem("launcher_task", id); } catch {}
  $("#cfg").scrollIntoView({ block: "nearest" });
}

function eeOptionLabel(k) {
  const e = S.cat.end_effectors[k] || {};
  return `${e.label || k}　${e.flag || "（无手部开关）"}`;
}
function fillRobotSelects(t) {
  const auto = t.auto || {};
  const mark = (v, a) => (v === a ? "　✓ 自动识别" : "");
  const rsel = $("#cfg-robot");
  rsel.innerHTML = (t.robot ? "" : '<option value="">请选择…</option>') + S.cat.robot_types.map((r) =>
    `<option value="${r}">${esc(robotLabel(r))}　--robot_type ${esc(r)}${mark(r, auto.robot)}</option>`).join("");
  rsel.value = t.robot || "";
  fillEeSelect(t, rsel.value);
}
function fillEeSelect(t, robot) {
  const auto = t.auto || {};
  const preferred = (S.cat.robots[robot]?.end_effectors || []).filter((k) => S.cat.end_effectors[k]);
  const others = Object.keys(S.cat.end_effectors).filter((k) => !preferred.includes(k));
  const opt = (k) => `<option value="${k}">${esc(eeOptionLabel(k))}${k === auto.end_effector ? "　✓ 自动识别" : ""}</option>`;
  const esel = $("#cfg-ee");
  esel.innerHTML = (preferred.length ? `<optgroup label="${esc(robotLabel(robot) || "")}">${preferred.map(opt).join("")}</optgroup>` : "") +
    `<optgroup label="${preferred.length ? "其它" : "全部"}">${others.map(opt).join("")}<option value="">无（不加手部开关）</option></optgroup>`;
  const cur = t.robot === robot ? t.end_effector : null;
  esel.value = cur && S.cat.end_effectors[cur] ? cur : (preferred[0] || "");
}
function renderResolve(t) {
  const a = t.auto || {};
  let html;
  if (t.needs_choice) html = '<span class="hi">无法从注册元数据或任务名识别这个任务的机器人，请在下面指定（之后会记住）</span>';
  else {
    html = `<span class="mono">--robot_type ${esc(t.robot)}${t.hand_flag ? " " + esc(t.hand_flag) : ""}</span> · ` +
      (t.resolved_by === "override" ? `手动指定（自动识别：${a.robot ? esc(a.robot) + " · " + esc(a.end_effector || "无") : "无"}）` : `依据${RESOLVED_BY[t.resolved_by] || "?"}自动识别`) +
      '<a id="assign-open">识别不对？</a>';
  }
  if (t.unsupported_robot) html += `<div class="hi">sim_main.py 的 --robot_type 不包含 ${esc(t.robot)}</div>`;
  $("#cfg-resolve").innerHTML = html;
  if (t.needs_choice) openAssign(t); else $("#assign-box").hidden = true;
  $("#btn-start").disabled = !!(t.needs_choice || t.unsupported_robot || S.sim?.external?.length);
}
function openAssign(t) {
  $("#assign-title").textContent = t.needs_choice ? "为这个任务指定机器人类型 / 末端执行器" : "修改这个任务的机器人类型 / 末端执行器";
  fillRobotSelects(t);
  $("#assign-clear").hidden = t.resolved_by !== "override" || !(t.auto || {}).robot;
  $("#assign-cancel").hidden = !!t.needs_choice;
  $("#assign-box").hidden = false;
}
$("#cfg-resolve").addEventListener("click", (e) => {
  if (e.target.id === "assign-open") openAssign(S.cat.tasks.find((x) => x.id === S.task));
});
$("#cfg-robot").addEventListener("change", (e) => fillEeSelect(S.cat.tasks.find((x) => x.id === S.task), e.target.value));
$("#assign-cancel").onclick = () => { $("#assign-box").hidden = true; };
$("#assign-save").onclick = (e) => guarded(e.currentTarget, async () => {
  const robot = $("#cfg-robot").value;
  if (!robot) throw new Error("请选择机器人类型");
  await api("/api/task/override", { task: S.task, robot, end_effector: $("#cfg-ee").value || null });
  await reloadCatalog(); previewCmd(); toast("已保存", "ok");
});
$("#assign-clear").onclick = (e) => guarded(e.currentTarget, async () => {
  await api("/api/task/override", { task: S.task, clear: true });
  await reloadCatalog(); previewCmd(); toast("已恢复自动识别", "ok");
});

function writeOpts() {
  const o = S.opts, cfg = $("#cfg");
  $$(".seg[data-name]", cfg).forEach((el) => setSeg(el, o[el.dataset.name]));
  $$("input.input[data-name], select[data-name]", cfg).forEach((el) => { el.value = o[el.dataset.name] ?? ""; });
  $$(".checks[data-name]", cfg).forEach((el) => $$("input", el).forEach((c) => { c.checked = (o[el.dataset.name] || []).includes(c.value); }));
  $$("input[type=checkbox][data-name]", cfg).forEach((el) => { el.checked = !!o[el.dataset.name]; });
  applyShow();
}
function readOpts() {
  const o = { ...S.opts }, cfg = $("#cfg");
  $$(".seg[data-name]", cfg).forEach((el) => { o[el.dataset.name] = segValue(el); });
  $$("input.input[data-name], select[data-name]", cfg).forEach((el) => { o[el.dataset.name] = el.type === "number" ? Number(el.value) : el.value; });
  $$(".checks[data-name]", cfg).forEach((el) => { o[el.dataset.name] = $$("input:checked", el).map((c) => c.value); });
  $$("input[type=checkbox][data-name]", cfg).forEach((el) => { o[el.dataset.name] = el.checked; });
  S.opts = o;
  return o;
}
function applyShow() {
  const t = S.cat.tasks.find((x) => x.id === S.task);
  const ctx = { ...S.opts, robot: t?.robot };
  $$("[data-show]", $("#cfg")).forEach((el) => {
    const [k, vs] = el.dataset.show.split("=");
    el.hidden = !vs.split(",").includes(String(ctx[k]));
  });
}
let previewTimer;
function previewCmd() {
  clearTimeout(previewTimer);
  previewTimer = setTimeout(async () => {
    if (!S.task) return;
    try { const r = await api("/api/sim/preview", { task: S.task, options: readOpts() }); $("#cmd-preview").textContent = r.command; }
    catch (e) { $("#cmd-preview").textContent = "⚠ " + e.message; }
  }, 150);
}
$("#cfg").addEventListener("click", (e) => {
  const b = e.target.closest(".seg button"); if (!b) return;
  $$("button", b.parentElement).forEach((x) => x.classList.toggle("on", x === b));
  readOpts(); applyShow(); previewCmd();
});
$("#cfg").addEventListener("input", (e) => { if (e.target.closest("#cfg-robot, #cfg-ee")) return; readOpts(); applyShow(); previewCmd(); });
$("#btn-copy-cmd").onclick = () => copyText($("#cmd-preview").textContent);
$("#btn-start").onclick = (e) => guarded(e.currentTarget, async () => {
  const st = await api("/api/sim/start", { task: S.task, options: readOpts() });
  S.sim = st; S.logSince = 0; $("#sim-log").textContent = "";
  toast("正在启动仿真 …", "ok"); renderSim(); poll();
  S.cat.history = [{ task: S.task, options: S.opts }].concat((S.cat.history || []).filter((h) => h.task !== S.task));
  renderFilters();
});
$("#btn-stop-ext").onclick = (e) => guarded(e.currentTarget, async () => {
  const ext = S.sim?.external || [];
  if (!confirm(`停止这些不是由本工具启动的仿真？\n${ext.map((p) => "PID " + p.pid + "  " + p.cmd).join("\n")}\n（发送 Ctrl+C，等同在其终端按 Ctrl+C）`)) return;
  await api("/api/sim/stop_external", { pids: ext.map((p) => p.pid) });
  toast("已发送停止信号", "ok");
});
$("#btn-stop").onclick = (e) => guarded(e.currentTarget, async () => { await api("/api/sim/stop", {}); toast("正在停止仿真 …"); });

function renderSim() {
  const s = S.sim; if (!s) return;
  const pill = $("#pill-sim");
  const dot = $(".dot", pill);
  dot.className = "dot " + (s.running ? (s.phase === "running" ? "ok" : "warn") : (s.phase === "failed" ? "bad" : ""));
  $("span", pill).textContent = s.running ? `${s.phase_label} · ${s.task}` : (s.job ? `${s.phase_label}` : "仿真未运行");
  $("#btn-start").hidden = !!s.running; $("#btn-stop").hidden = !s.running;
  const cur = S.cat?.tasks.find((x) => x.id === S.task);
  $("#btn-start").disabled = !!(s.external?.length || cur?.needs_choice || cur?.unsupported_robot);
  $("#btn-start").title = s.external?.length ? "已有其它仿真进程在运行" : "";
  const ext = s.external || [];
  $("#ext-warn").hidden = !ext.length;
  $("#ext-banner").hidden = !ext.length || !!s.running;
  if (ext.length) $("#ext-banner").innerHTML = `⚠ 已有 ${ext.length} 个仿真在运行（非本工具启动，PID ${ext.map((p) => p.pid).join(", ")}），需先停止才能启动新仿真 —— 选择任务后可在右侧一键停止。`;
  if (ext.length) $("#ext-list").innerHTML = ext.map((p) => `<div class="mono small">PID ${p.pid} · ${esc(p.cmd.replace(/^.*sim_main\.py/, "sim_main.py"))}</div>`).join("");
  const panel = $("#run-panel");
  panel.hidden = !s.job;
  if (!s.job) return;
  $("#run-task").textContent = s.task || s.job.title;
  $("#run-progress").style.width = (s.running ? s.progress : 100) + "%";
  $("#run-progress").style.background = s.phase === "failed" ? "var(--bad)" : s.running ? "var(--accent)" : "var(--muted)";
  const up = s.uptime ? ` · ${Math.floor(s.uptime / 60)}:${String(Math.floor(s.uptime % 60)).padStart(2, "0")}` : "";
  $("#run-phase").textContent = `${s.phase_label}${up}${s.job.pid ? " · PID " + s.job.pid : ""}`;
  $("#log-errors").textContent = s.errors?.length ? `⚠ ${s.errors.length} 条错误` : "";
  const tele = TELEOP[s.robot];
  $("#run-hint").innerHTML = s.phase === "running"
    ? `已就绪：DDS 域 1。键盘测试：<code>${esc(tele ? tele(s.end_effector) : "—")}</code>；或用 xr_teleoperate 连接本机图像服务（55555–55557）。窗口模式下请先左键点击仿真窗口。`
    : "首次启动 Isaac Sim 需要加载扩展、编译着色器，可能需要几分钟。";
}

/* ---------------------------------------------------------------- simulation API control bar */
let scBusy = false;
async function refreshSimCtl() {
  const on = !!(S.sim?.running && S.sim.sim_api);
  $("#simctl").hidden = !on;
  if (!on || scBusy || S.tab !== "launch" || document.hidden) return;
  scBusy = true;
  try {
    const st = await api("/api/sim/control", { cmd: "get_state", args: { fields: ["rewards", "terminations"] } });
    const s = st.status, stepped = s.mode === "stepped";
    $("#sc-mode").textContent = stepped ? "步进模式" : s.paused ? "已暂停" : "实时";
    $("#sc-mode").className = "tag" + (s.paused || stepped ? "" : " running");
    setSeg($("#sc-modeseg"), s.mode);
    $("#sc-pause").hidden = stepped || s.paused; $("#sc-resume").hidden = stepped || !s.paused;
    $("#sc-step").disabled = !stepped;
    const r = st.rewards || {}, ep = s.episode || {};
    const ok = st.success === undefined ? "" : st.success ? " · ✓ 成功" : "";
    const tg = s.joint_targets && Object.keys(s.joint_targets).length ? ` · 关节目标 ${Object.keys(s.joint_targets).length}` : "";
    $("#sc-info").textContent = `tick ${s.tick} · t ${s.sim_time}s · episode ${ep.id} (seed ${ep.seed}) · 奖励 ${fmt(r.total)} / 累计 ${fmt(Object.values(r.episode_sums || {})[0])}${ok}${tg}`;
  } catch (e) { $("#sc-info").textContent = "控制接口：" + e.message; } finally { scBusy = false; }
}
setInterval(refreshSimCtl, 1000);
const simctl = (cmd, args, msg) => guarded(null, async () => { const r = await api("/api/sim/control", { cmd, args }); if (msg) toast(msg(r), "ok"); refreshSimCtl(); return r; });
$("#sc-pause").onclick = () => simctl("pause", {}, () => "已暂停");
$("#sc-resume").onclick = () => simctl("resume", {}, () => "已继续");
bindSeg($("#sc-modeseg"), (v) => simctl("set_mode", { mode: v }, () => v === "stepped" ? "步进模式：仿真只在请求时前进" : "实时模式"));
$("#sc-step").onclick = () => simctl("step", { n: Number($("#sc-n").value) || 1, timeout: 600 }, (r) => `前进 ${r.steps} 步，奖励合计 ${r.reward_sum}`);
$("#sc-reset").onclick = () => {
  const seed = $("#sc-seed").value === "" ? undefined : Number($("#sc-seed").value);
  simctl("reset", seed === undefined ? {} : { seed }, (r) => `已复位：episode ${r.episode.id}，种子 ${r.episode.seed}`);
};

function appendLog(lines) {
  if (!lines.length) return;
  const pre = $("#sim-log"), filt = $("#log-filter").value.toLowerCase();
  const html = lines.filter((l) => !filt || l.toLowerCase().includes(filt)).map((l) => {
    const c = /error|failed|traceback|exception/i.test(l) ? "e" : /warn/i.test(l) ? "w" : /success|ready|started/i.test(l) ? "s" : "";
    return c ? `<span class="${c}">${esc(l)}</span>` : esc(l);
  }).join("\n");
  pre.insertAdjacentHTML("beforeend", (pre.textContent ? "\n" : "") + html);
  if (pre.childNodes.length > 6000) pre.textContent = pre.textContent.slice(-200000);
  if ($("#log-follow").checked) pre.scrollTop = pre.scrollHeight;
}
$("#log-filter").addEventListener("input", async () => { $("#sim-log").textContent = ""; const r = await api("/api/sim/log?since=0"); appendLog(r.lines); });

bindSeg($("#cam-seg"), (v) => { S.cam = v; refreshCam(true); });
let camBusy = false;
async function refreshCam(force) {
  if (camBusy || S.tab !== "launch" || document.hidden) return;
  if (!(S.sim?.running && S.sim.phase === "running")) { $("#cam-img").removeAttribute("src"); $("#cam-msg").hidden = false; $("#cam-msg").textContent = "仿真运行后显示相机画面"; return; }
  camBusy = true;
  try {
    const r = await fetch(`/api/camera?target=sim&camera=${S.cam}&t=${Date.now()}`);
    if (r.ok && r.headers.get("content-type")?.includes("image")) {
      const url = URL.createObjectURL(await r.blob());
      const img = $("#cam-img"); const old = img.src; img.src = url; if (old.startsWith("blob:")) URL.revokeObjectURL(old);
      $("#cam-msg").hidden = true;
    } else { const j = await r.json().catch(() => ({})); $("#cam-img").removeAttribute("src"); $("#cam-msg").hidden = false; $("#cam-msg").textContent = j.error || "没有图像"; }
  } catch { } finally { camBusy = false; }
}

/* ====================================================================== polling */
let polling = false;
async function poll() {
  if (polling) return; polling = true;
  try {
    const q = new URLSearchParams({ sim_log_since: S.logSince, events_since: S.eventsSince, dds: S.tab === "calib" ? 1 : 0, agent: S.tab === "agent" ? 1 : 0 });
    const st = await api("/api/state?" + q);
    const prevRunning = S.sim?.running;
    S.sim = st.sim;
    if (st.sim_log) {
      if (st.sim_log.job !== S.logJob) { S.logJob = st.sim_log.job; $("#sim-log").textContent = ""; }
      appendLog(st.sim_log.lines); S.logSince = st.sim_log.next;
    }
    renderSim();
    if (prevRunning !== S.sim.running) renderTasks();
    S.dds = st.dds;
    if (st.dds.snapshot) S.snapshot = st.dds.snapshot;
    renderDdsPill();
    for (const ev of st.dds.events) { S.eventsSince = Math.max(S.eventsSince, ev.seq); onDdsEvent(ev); }
    if (S.tab === "calib") renderCalibLive();
    if (st.agent_log) renderAgentLog(st.agent_log);
  } catch (e) {
    $("span", $("#pill-sim")).textContent = "launcher 未连接";
    $(".dot", $("#pill-sim")).className = "dot bad";
  } finally { polling = false; }
}
setInterval(poll, 1000);
setInterval(() => refreshCam(), 1000);

function renderDdsPill() {
  const d = S.dds, pill = $("#pill-dds");
  if (!d?.connected) { $(".dot", pill).className = "dot"; $("span", pill).textContent = "DDS 未连接"; $("#btn-estop").hidden = true; return; }
  const sides = Object.keys((S.snapshot || {}).sides || {});
  const real = d.config?.real_iface ? ` · 真机 域0 (${d.config.real_iface})` : "";
  $(".dot", pill).className = "dot ok";
  $("span", pill).textContent = `${robotLabel(d.config.robot)} · 仿真 域1${real}${d.recording ? " · ● 录制中" : ""}`;
  $("#btn-estop").hidden = false;
  void sides;
}
$("#btn-estop").onclick = () => guarded(null, async () => { await api("/api/dds/cmd", { cmd: "estop" }); toast("已急停：停止所有命令并发送零速度", "ok"); });

function onDdsEvent(ev) {
  if (ev.event === "record_stopped" && ev.purpose !== "replay") { toast("录制已保存", "ok"); loadRecordings(); }
  if (ev.event === "replay_done") { toast(ev.error ? "回放失败: " + ev.error : ev.stopped ? "回放已停止" : "回放完成，可以分析了", ev.error ? "err" : "ok"); loadRecordings(); }
  if (ev.event === "excite_done") toast(ev.error ? "激励失败: " + ev.error : ev.stopped ? "激励已停止" : "激励完成", ev.error ? "err" : "ok");
  if (ev.event === "estop") toast("急停已执行");
  if (ev.event === "error") toast(ev.msg, "err");
  if (ev.event === "worker_exit") toast("DDS 进程已退出", "err");
}

/* ====================================================================== file browser */
const FS = { target: null, dirs: false, ext: "", sel: null, path: "" };
async function fsOpen(targetId, opts) {
  FS.target = targetId; FS.dirs = !!opts.dirs; FS.ext = opts.ext || ""; FS.sel = null;
  $("#fs-title").textContent = FS.dirs ? "选择目录" : `选择文件 ${FS.ext}`;
  const cur = (document.getElementById(targetId) || $(`[data-name="${targetId}"]`))?.value;
  await fsLoad(cur || "");
  $("#fs-dialog").showModal();
}
async function fsLoad(path) {
  const r = await api(`/api/fs?path=${encodeURIComponent(path)}&ext=${encodeURIComponent(FS.ext)}&dirs=${FS.dirs ? 1 : 0}`);
  FS.path = r.path; FS.parent = r.parent; FS.sel = FS.dirs ? r.path : null;
  $("#fs-path").value = r.path;
  $("#fs-sel").textContent = FS.sel || "";
  $("#fs-shortcuts").innerHTML = r.shortcuts.map((s) => `<span class="chip" data-p="${esc(s.path)}">${esc(s.label)}</span>`).join("");
  $("#fs-list").innerHTML = r.entries.map((e) => `<li data-n="${esc(e.name)}" data-d="${e.dir ? 1 : 0}"><span>${e.dir ? "📁" : "📄"} ${esc(e.name)}</span><span class="s">${e.dir ? "" : (e.size / 1048576).toFixed(1) + " MB"}</span></li>`).join("") || '<li class="muted">（空）</li>';
}
$("#fs-list").addEventListener("click", (e) => {
  const li = e.target.closest("li[data-n]"); if (!li) return;
  const full = FS.path.replace(/\/$/, "") + "/" + li.dataset.n;
  if (li.dataset.d === "1" && !FS.dirs) { fsLoad(full); return; }
  $$("li", $("#fs-list")).forEach((x) => x.classList.toggle("sel", x === li));
  FS.sel = full; $("#fs-sel").textContent = full;
});
$("#fs-list").addEventListener("dblclick", (e) => {
  const li = e.target.closest("li[data-n]"); if (!li) return;
  const full = FS.path.replace(/\/$/, "") + "/" + li.dataset.n;
  if (li.dataset.d === "1") fsLoad(full); else { FS.sel = full; $("#fs-ok").click(); }
});
$("#fs-shortcuts").addEventListener("click", (e) => { const c = e.target.closest("[data-p]"); if (c) fsLoad(c.dataset.p); });
$("#fs-up").onclick = () => fsLoad(FS.parent);
$("#fs-path").addEventListener("keydown", (e) => { if (e.key === "Enter") fsLoad(e.target.value); });
$("#fs-close").onclick = () => $("#fs-dialog").close();
$("#fs-ok").onclick = () => {
  if (!FS.sel) { toast("请选择" + (FS.dirs ? "目录" : "文件"), "err"); return; }
  const el = document.getElementById(FS.target) || $(`[data-name="${FS.target}"]`);
  el.value = FS.sel; el.dispatchEvent(new Event("input", { bubbles: true }));
  $("#fs-dialog").close();
};
document.addEventListener("click", (e) => {
  const b = e.target.closest("[data-browse]"); if (!b) return;
  e.preventDefault();
  guarded(null, () => fsOpen(b.dataset.browse, { dirs: b.dataset.dirs === "1", ext: b.dataset.ext }));
});
document.addEventListener("click", (e) => { const b = e.target.closest("[data-copy]"); if (b) copyText(document.getElementById(b.dataset.copy).textContent); });

/* ====================================================================== build page */
function renderProfiles() {
  const p = S.cat.usd_profiles;
  $("#b-robots").innerHTML = Object.entries(p).map(([k, v]) =>
    `<label class="profile"><input type="checkbox" value="${k}">${esc(robotLabel(v.robot))} · ${esc(eeLabel(v.end_effector))}</label>`).join("");
}
$("#b-robots").addEventListener("change", (e) => { e.target.closest(".profile")?.classList.toggle("on", e.target.checked); buildIds(); });
function camel(s) { return s.split(/[^A-Za-z0-9]+/).filter(Boolean).map((w) => w[0].toUpperCase() + w.slice(1)).join(""); }
function buildIds() {
  const usd = $("#b-usd").value.trim();
  let name = $("#b-name").value.trim();
  if (!name && usd) name = "Scene-" + camel(usd.split("/").pop().replace(/\.[^.]+$/, ""));
  const keys = $$("#b-robots input:checked").map((c) => c.value);
  $("#b-ids").textContent = name && keys.length ? keys.map((k) => `Isaac-${name}-${S.cat.usd_profiles[k].suffix}-Joint`).join(", ") : "—";
}
["#b-usd", "#b-name"].forEach((s) => $(s).addEventListener("input", buildIds));
bindSeg($("#b-pose-mode"), (v) => { $("#b-pose").hidden = v !== "manual"; });
async function loadScenes() {
  try {
    const sc = await api("/api/task/scenes");
    $("#b-scenes").innerHTML = sc.length ? "已导入的场景：" + sc.map((s) => `<span class="chip" data-scene="${esc(s.path)}">${esc(s.name)}</span>`).join(" ") : "";
  } catch {}
}
$("#b-scenes").addEventListener("click", (e) => { const c = e.target.closest("[data-scene]"); if (!c) return; toast("已导入场景的源文件在 assets/scenes/<名称>/src/ 下，请选择原始 USD"); });
function buildParams() {
  return {
    usd: $("#b-usd").value.trim(), name: $("#b-name").value.trim(), robots: $$("#b-robots input:checked").map((c) => c.value),
    pose_mode: segValue($("#b-pose-mode")), pose: { x: $("#b-x").value, y: $("#b-y").value, yaw: $("#b-yaw").value },
    dome_light: $("#b-dome").value, check: $("#b-check").checked, force: $("#b-force").checked,
  };
}
async function runBuild(btn, action) {
  await guarded(btn, async () => {
    const job = await api(`/api/task/${action}`, buildParams());
    S.buildJob = job.id; S.buildSince = 0; $("#b-log").textContent = ""; $("#b-result").innerHTML = "";
    $("#b-stop").hidden = false;
    followBuild();
  });
}
$("#b-analyze").onclick = (e) => runBuild(e.currentTarget, "analyze");
$("#b-generate").onclick = (e) => runBuild(e.currentTarget, "generate");
$("#b-stop").onclick = () => S.buildJob && api(`/api/job/${S.buildJob}/stop`, {});
async function followBuild() {
  const id = S.buildJob;
  while (S.buildJob === id) {
    const r = await api(`/api/job/${id}/log?since=${S.buildSince}`).catch(() => null);
    if (!r) break;
    if (r.lines.length) { const pre = $("#b-log"); pre.textContent += (pre.textContent ? "\n" : "") + r.lines.join("\n"); pre.scrollTop = pre.scrollHeight; }
    S.buildSince = r.next;
    $("#b-job-state").textContent = r.running ? "运行中 …" : (r.returncode === 0 ? "完成" : `失败（返回码 ${r.returncode}）`);
    if (!r.running) {
      $("#b-stop").hidden = true;
      const res = r.meta.result;
      if (res) {
        const checks = r.meta.checks || {};
        $("#b-result").innerHTML = `<div class="result-card"><b>已生成 ${res.tasks.length} 个任务</b>
          ${res.tasks.map((t) => `<div class="task-row"><span class="mono small">${esc(t)}</span><button class="btn small primary" data-goto="${esc(t)}">去启动 →</button></div>
            ${(checks[t] || []).map((c) => `<div class="small ${/fail|!/i.test(c) ? "hi" : "muted"}">${esc(c)}</div>`).join("")}`).join("")}
          <div class="muted small" style="margin-top:6px">调整机器人站位：编辑 <code>${esc(res.spec)}:${res.spec_line}</code>（pos / yaw_deg / joint_pos），保存后重启仿真即可。</div></div>`;
        S.cat = await api("/api/catalog"); renderFilters(); renderTasks();
      } else if (r.returncode !== 0 && !r.stop_requested) {
        const all = $("#b-log").textContent.split("\n");
        const msg = all.filter((l) => l.startsWith("[create_usd_task]") || /Error|error:/.test(l)).pop() || all.pop();
        const pose = /free floor spot|--robot-pose/.test(msg);
        $("#b-result").innerHTML = `<div class="warn-box"><b>失败</b><div class="mono small">${esc(msg)}</div>${pose ? '<div class="small">请在第 3 步选择“手动指定”机器人位姿（在 Isaac Sim 中选中地面上的一点，读取 Transform 坐标），或在 USD 中放置名为 RobotBase 的 prim。</div>' : ""}</div>`;
        if (pose) { setSeg($("#b-pose-mode"), "manual"); $("#b-pose").hidden = false; }
      } else if (r.meta.action === "analyze" && r.returncode === 0) {
        $("#b-result").innerHTML = '<div class="muted">分析完成（未写入任何文件）。确认无误后点击“生成任务”。</div>';
      }
      break;
    }
    await sleep(800);
  }
}
$("#b-result").addEventListener("click", (e) => {
  const b = e.target.closest("[data-goto]"); if (!b) return;
  S.filter = { robot: null, ee: null, scene: null, q: "" }; $("#task-search").value = "";
  renderFilters(); showTab("launch"); selectTask(b.dataset.goto);
});

/* ====================================================================== calibration page */
function fillCalibSelects() {
  const sel = $("#c-robot");
  sel.innerHTML = Object.entries(S.cat.profiles.robots).map(([k, v]) => `<option value="${k}">${esc(v.label)}${v.mobile ? "（移动底盘）" : ""}</option>`).join("");
  sel.onchange = () => {
    const r = S.cat.profiles.robots[sel.value];
    const ees = S.cat.robots[sel.value]?.end_effectors?.length ? S.cat.robots[sel.value].end_effectors : r.end_effectors;
    $("#c-ee").innerHTML = (ees.length ? "" : '<option value="">（无 / 未配置）</option>') + ees.map((e) => `<option value="${e}">${esc(eeLabel(e))}</option>`).join("");
    $("#c-gear-wrap").hidden = sel.value !== "r1a7d";
  };
}
async function loadIfaces() {
  try {
    const [nics, st] = await Promise.all([api("/api/net/interfaces"), api("/api/settings")]);
    const cur = S.dds?.config?.real_iface ?? st.real.interface;
    $("#c-iface").innerHTML = '<option value="">（不连接真机，仅仿真）</option>' + nics.map((n) =>
      `<option value="${esc(n.name)}">${esc(n.name)} ${n.ipv4.length ? n.ipv4.join(", ") : ""}${n.up ? "" : "（未连接）"}</option>`).join("");
    $("#c-iface").value = cur || "";
    // mirror the active connection (also one made by an agent); not connected: the running simulation's robot
    const cfg = S.dds?.connected ? S.dds.config
      : S.sim?.running && S.sim.robot ? { robot: S.sim.robot, end_effector: S.sim.end_effector || "" } : null;
    $("#c-robot").value = cfg?.robot || st.real.robot || "g1d"; $("#c-robot").onchange();
    $("#c-ee").value = (cfg ? cfg.end_effector : st.real.end_effector) || $("#c-ee").value;
    if (cfg?.gear) $("#c-gear").value = cfg.gear;
    $("#c-imghost").value = st.real.image_host || "";
  } catch (e) { toast(e.message, "err"); }
}
$("#c-connect").onclick = (e) => guarded(e.currentTarget, async () => {
  await api("/api/dds/connect", { robot: $("#c-robot").value, end_effector: $("#c-ee").value, real_iface: $("#c-iface").value, gear: $("#c-gear").value, image_host: $("#c-imghost").value.trim() });
  toast("已连接", "ok"); poll();
});
$("#c-disconnect").onclick = (e) => guarded(e.currentTarget, async () => { await api("/api/dds/disconnect", {}); S.snapshot = null; poll(); });
$("#c-mirror").onchange = (e) => guarded(null, async () => {
  if (e.target.checked && !confirm("把真机（域 0）收到的命令实时转发到仿真（域 1）？\n不会向真机发送任何命令。")) { e.target.checked = false; return; }
  await api("/api/dds/cmd", { cmd: "mirror", on: e.target.checked });
});

function topicRows(side) {
  if (!side) return '<div class="muted small">未连接</div>';
  const rows = Object.entries(side.topics).map(([t, v]) => {
    const live = v.age !== null && v.age < 1.5;
    const w = v.kind === "cmd" && v.writers ? `<span class="w" title="其它程序（遥操作 / 键盘工具…）正在发布这个命令话题；本工具向它发命令会被拒绝（CONTROL_CONFLICT）">外部发布 ×${v.writers}</span>` : "";
    return `<div class="topic"><span class="t" title="${esc(t)}"><i class="dot ${live ? "ok" : v.count ? "warn" : ""}"></i> ${esc(t)}${w}</span><span class="mono">${live ? v.hz + " Hz" : v.count ? "停止" : "—"}</span></div>`;
  }).join("");
  const b = side.base || {}, bc = side.base_cmd || {};
  const kv = [];
  if ("lin" in b) kv.push(`速度 <b>${fmt(b.lin)}</b> m/s`, `角速度 <b>${fmt(b.ang)}</b> rad/s`);
  if ("height" in b) kv.push(`升降 <b>${fmt(b.height)}</b> m`);
  if ("lin" in bc) kv.push(`命令 <b>${fmt(bc.lin)}</b> / <b>${fmt(bc.ang)}</b>`);
  if (side.tasks?.length > 1) kv.push(`<span class="hi">⚠ 域 1 上有 ${side.tasks.length} 个仿真在发布（${side.tasks.map(esc).join("、")}），数据会混在一起</span>`);
  else if (side.task) kv.push(`任务 <b>${esc(side.task)}</b>`);
  return rows + (kv.length ? `<div class="kv">${kv.map((x) => `<span>${x}</span>`).join("")}</div>` : "");
}
let lastConnKey = null;
function renderCalibLive() {
  const d = S.dds || {}, snap = d.connected ? S.snapshot : null;
  const key = d.connected ? JSON.stringify(d.config) : "";
  if (key !== lastConnKey) { lastConnKey = key; loadIfaces(); }
  $("#c-disconnect").hidden = !d.connected;
  $("#c-connect").textContent = d.connected ? "重新连接" : "连接";
  renderDetect(d, snap);
  $("#c-real").innerHTML = snap?.sides?.real ? topicRows(snap.sides.real) : `<div class="muted small">${d.connected ? "未选择网卡（仅仿真）" : "未连接"}</div>`;
  $("#c-sim").innerHTML = topicRows(snap?.sides?.sim);
  $("#c-mirror").checked = !!d.mirror?.on;
  $("#c-mirror").disabled = !snap?.sides?.real;
  // joints
  const robot = d.config?.robot, motors = robot ? S.cat.profiles.robots[robot].motors : {};
  const rq = snap?.sides?.real?.lowstate?.q, sq = snap?.sides?.sim?.lowstate?.q;
  if (!rq && !sq) { $("#c-joints").innerHTML = '<tr><td class="muted">没有 rt/lowstate 数据（仿真是否在运行？真机网卡是否正确？）</td></tr>'; }
  else {
    $("#c-joints").innerHTML = "<tr><th>关节</th><th>#</th><th>真机</th><th>仿真</th><th>差值</th></tr>" + Object.entries(motors).map(([i, n]) => {
      const r = rq?.[i], s = sq?.[i], df = r !== undefined && s !== undefined ? s - r : null;
      return `<tr><td>${esc(n)}</td><td>${i}</td><td>${fmt(r)}</td><td>${fmt(s)}</td><td class="${df !== null && Math.abs(df) > 0.05 ? "hi" : ""}">${fmt(df)}</td></tr>`;
    }).join("");
  }
  // recording / activities
  const rec = d.recording;
  $("#r-start").hidden = !!rec; $("#r-stop").hidden = !rec;
  $("#r-timer").textContent = rec && snap?.recording ? `● ${snap.recording.elapsed} s · ${snap.recording.samples} 帧` : "";
  const acts = d.activities || {};
  const ex = acts.excite;
  $("#e-start").hidden = !!ex; $("#e-stop").hidden = !ex;
  $("#e-progress").textContent = ex ? `${ex.elapsed} / ${ex.total} s` : "";
  const robotSel = d.config?.robot || $("#c-robot").value;
  const mobile = !!S.cat.profiles.robots[robotSel]?.mobile;
  $("#excite-card").hidden = !mobile;
  $("#excite-na").hidden = mobile;
  const rp = acts.replay;
  $$("[data-replay-progress]").forEach((el) => { el.textContent = rp && el.dataset.replayProgress && rp.dir?.endsWith(el.dataset.replayProgress) ? `回放 ${Math.round(rp.progress * 100)}%` : ""; });
}

/* the simulation running on DDS domain 1 (rt/sim_state task) vs the connected robot */
function detectedSim(snap) {
  const task = snap?.sides?.sim?.task, t = task && S.cat.tasks.find((x) => x.id === task);
  return t && t.robot ? { task, robot: t.robot, end_effector: t.end_effector || "" } : null;
}
function renderDetect(d, snap) {
  const box = $("#c-detect"), det = d.connected ? detectedSim(snap) : null;
  const differs = det && (det.robot !== d.config?.robot || (det.end_effector || "") !== (d.config?.end_effector || ""));
  box.hidden = !differs;
  if (differs) box.innerHTML = `检测到仿真正在运行 <b class="mono">${esc(det.task)}</b>（${esc(robotLabel(det.robot))} · ${esc(eeLabel(det.end_effector) || "无")}），与当前连接（${esc(robotLabel(d.config.robot))} · ${esc(eeLabel(d.config.end_effector) || "无")}）不一致 <button class="btn small primary" id="c-switch">切换并重新连接</button>`;
}
$("#c-detect").addEventListener("click", (e) => {
  if (e.target.id !== "c-switch") return;
  const det = detectedSim(S.snapshot); if (!det) return;
  $("#c-robot").value = det.robot; $("#c-robot").onchange(); $("#c-ee").value = det.end_effector;
  $("#c-connect").click();
});

bindSeg($("#r-mode"));
$("#r-start").onclick = (e) => guarded(e.currentTarget, async () => {
  const mode = segValue($("#r-mode"));
  if (mode === "mirror" && !confirm("开始录制并把真机命令实时镜像到仿真？（不会向真机发送命令）")) return;
  await api("/api/calib/record/start", { label: $("#r-label").value.trim(), mode });
  toast("开始录制", "ok"); poll();
});
$("#r-stop").onclick = (e) => guarded(e.currentTarget, async () => { await api("/api/calib/record/stop", {}); poll(); loadRecordings(); });

async function excitationPreview() {
  const axis = $("#e-axis").value;
  try {
    const r = await api("/api/calib/excitation", { axis, amplitude: Number($("#e-amp").value), repeats: Number($("#e-rep").value) });
    $("#e-preview").textContent = `序列 ${r.duration} s，最大偏移约 ${r.max_excursion} ${r.unit}（正反向对称，结束时回到起点附近）`;
    $("#e-space").textContent = axis === "linear" ? Math.max(1.5, Math.ceil(r.max_excursion + 1)) : 1.5;
  } catch (e) { $("#e-preview").textContent = e.message; }
  $("#e-confirm-wrap").hidden = !$("#e-real").checked;
}
["#e-axis", "#e-amp", "#e-rep", "#e-real", "#e-sim"].forEach((s) => $(s).addEventListener("input", excitationPreview));
$("#e-start").onclick = (e) => guarded(e.currentTarget, async () => {
  const targets = [$("#e-sim").checked && "sim", $("#e-real").checked && "real"].filter(Boolean);
  if (!targets.length) throw new Error("请选择仿真和/或真机");
  if (targets.includes("real")) {
    if (!$("#e-confirm").checked) throw new Error("请先勾选安全确认");
    if (!confirm(`即将向真机（域 0）发送底盘命令：${$("#e-axis").selectedOptions[0].text}，幅值 ${$("#e-amp").value}。\n随时可按右上角“急停”。继续？`)) return;
  }
  await api("/api/calib/excite", { axis: $("#e-axis").value, amplitude: Number($("#e-amp").value), repeats: Number($("#e-rep").value), targets, confirm_real: $("#e-confirm").checked, label: "excite-" + $("#e-axis").value });
  $("#e-confirm").checked = false;
  toast("激励开始（自动录制）", "ok"); poll();
});
$("#e-stop").onclick = () => guarded(null, () => api("/api/dds/cmd", { cmd: "estop" }));

const MODE_LABEL = { real: "仅真机", mirror: "真机+镜像", sim: "仅仿真", excite_real: "激励(真机)", excite_sim: "激励(仿真)" };
async function loadRecordings() {
  try { S.recs = await api("/api/calib/recordings"); } catch { return; }
  $("#rec-table").innerHTML = "<tr><th>录制</th><th>机器人</th><th>模式</th><th>时长</th><th>数据</th><th>大小</th><th></th></tr>" + (S.recs.map((r) => `
    <tr><td><span class="mono">${esc(r.id)}</span>${r.label ? `<div class="muted small">${esc(r.label)}</div>` : ""}</td>
      <td>${esc(robotLabel(r.robot))}</td><td>${esc(MODE_LABEL[r.mode] || r.mode)}</td><td>${r.duration ? r.duration + " s" : "—"}</td>
      <td>${r.has_real ? "真机" : ""}${r.has_real && r.has_sim ? " + " : ""}${r.has_sim ? "仿真" + (r.sim_source === "replay" ? "(回放)" : r.sim_source === "mirror" ? "(镜像)" : "") : ""}</td>
      <td>${(r.size / 1048576).toFixed(1)} MB</td>
      <td><span class="muted small" data-replay-progress="${esc(r.id)}"></span>
        ${r.has_real ? `<button class="btn small" data-act="replay" data-id="${esc(r.id)}" title="把真机命令按原时序发给仿真并录制仿真响应">回放到仿真</button>` : ""}
        <button class="btn small primary" data-act="analyze" data-id="${esc(r.id)}">${r.has_analysis ? "查看分析" : "分析"}</button>
        <button class="btn small ghost" data-act="delete" data-id="${esc(r.id)}">删除</button></td></tr>`).join("") || '<tr><td class="muted" colspan="7">还没有录制</td></tr>');
}
$("#rec-table").addEventListener("click", (e) => {
  const b = e.target.closest("[data-act]"); if (!b) return;
  const id = b.dataset.id;
  guarded(b, async () => {
    if (b.dataset.act === "delete") { if (!confirm(`删除录制 ${id}？`)) return; await api(`/api/calib/recordings/${encodeURIComponent(id)}`, {}, "DELETE"); loadRecordings(); }
    if (b.dataset.act === "replay") {
      const rec = S.recs.find((r) => r.id === id);
      if (rec.has_sim && !confirm("这段录制已有仿真数据，回放会替换它。继续？")) return;
      const r = await api("/api/calib/replay", { id, reset: true });
      toast(`开始回放到仿真（${r.sim_task}），先复位仿真`, "ok");
    }
    if (b.dataset.act === "analyze") {
      const rec = S.recs.find((r) => r.id === id);
      let res = null;
      if (rec.has_analysis) res = await api(`/api/calib/analysis/${encodeURIComponent(id)}`).catch(() => null);
      if (!res) { toast("分析中 …"); res = await api("/api/calib/analyze", { id }); }
      renderAnalysis(res); loadRecordings();
    }
  });
});

/* ---------------------------------------------------------------- analysis */
const PARAM_LABEL = { delay: "延迟 s", gain: "增益", accel: "加速度", decel: "减速度", tau: "一阶滞后 s" };
function renderAnalysis(r) {
  S.analysis = r;
  $("#ana-panel").hidden = false;
  $("#ana-id").textContent = r.id;
  $("#ana-note").textContent = `分析用时 ${r.elapsed} s${r.sysid_file ? " · 仿真参数文件 " + r.sysid_file : ""}`;
  const base = r.base, cards = [];
  if (base) {
    for (const [axis, a] of Object.entries(base.axes || {})) {
      const title = { linear: "前进速度", angular: "转向角速度", lift: "升降速度" }[axis];
      if (axis === "lift") {
        cards.push(`<div class="axis-card"><h3>${title}${a.fitted !== undefined ? `<label class="inline small"><input type="checkbox" data-apply="lift">写入</label>` : ""}</h3>
          <table class="tbl"><tr><th>参数</th><th>当前仿真</th><th>拟合</th></tr><tr><td>满速 m/s</td><td>${fmt(a.current, 4)}</td><td>${fmt(a.fitted, 4)}</td></tr></table>
          <div class="muted small">${esc(a.note || (a.travel ? `行程 ${a.travel} m，${a.samples} 个样本` : ""))}</div>
          ${a.plot ? chartBox("lift", [["cmd", "命令", "--c5"], ["height", "高度 m", "--c1"]]) : ""}</div>`);
        continue;
      }
      if (!a.fitted) { cards.push(`<div class="axis-card"><h3>${title}</h3><div class="muted small">${esc(a.note || "无数据")}</div></div>`); continue; }
      cards.push(`<div class="axis-card"><h3>${title} <span class="small">${a.unit}</span><label class="inline small"><input type="checkbox" data-apply="${axis}" ${a.improvement > 5 ? "checked" : ""}>写入</label></h3>
        <table class="tbl"><tr><th>参数</th><th>当前仿真</th><th>拟合</th></tr>${Object.keys(PARAM_LABEL).map((k) =>
          `<tr><td>${PARAM_LABEL[k]}</td><td>${fmt(a.current[k])}</td><td>${fmt(a.fitted[k])}</td></tr>`).join("")}
          <tr><td>平均误差</td><td>${fmt(a.error_current, 4)}</td><td class="better">${fmt(a.error_fitted, 4)}（↓${a.improvement}%）</td></tr>
          ${a.sim_vs_real !== undefined ? `<tr><td>仿真 vs 真机（实测）</td><td colspan="2">${fmt(a.sim_vs_real, 4)} ${a.unit}</td></tr>` : ""}</table>
        ${chartBox(axis, [["cmd", "命令", "--c5"], ["real", "真机实测", "--c1"], ["sim", "仿真实测", "--c4"], ["model_current", "当前模型", "--c3"], ["model_fitted", "拟合模型", "--c2"]].filter(([k]) => a.plot[k]))}</div>`);
    }
  }
  const notes = (base?.notes || []).map((n) => `<div class="muted small">⚠ ${esc(n)}</div>`).join("");
  const anyFit = base && Object.values(base.axes || {}).some((a) => a.fitted !== undefined && a.fitted !== null);
  $("#ana-base").innerHTML = base ? `<h3>底盘 / 升降响应</h3>${notes}<div class="axis-cards">${cards.join("")}</div>
    ${anyFit ? `<div class="actions"><button class="btn" id="ana-preview">预览修改</button><button class="btn primary" id="ana-apply">写入 ${esc(r.sysid_file)}</button>
      <span class="muted small">写入后重启仿真生效；原文件备份在录制目录中。</span></div><pre class="log diff" id="ana-diff" hidden></pre>` : ""}` : "";
  if (base) for (const [axis, a] of Object.entries(base.axes || {})) if (a.plot) drawChart(axis, a.plot);
  // joints
  const j = r.joints || {};
  $("#ana-joints").innerHTML = `<h3>关节：仿真 vs 真机（${j.duration ? j.duration + " s" : ""}）</h3>${(j.notes || []).map((n) => `<div class="muted small">⚠ ${esc(n)}</div>`).join("")}
    ${j.joints?.length ? `<div class="table-wrap"><table class="tbl" id="ana-jtable"><tr><th>关节</th><th>#</th><th>运动范围</th><th>偏差(均值)</th><th>RMS</th><th>最大</th><th>时间差 ms</th><th>相关</th><th>真机跟踪 RMS</th><th>仿真跟踪 RMS</th></tr>
      ${j.joints.map((x, k) => `<tr class="click" data-j="${k}"><td>${esc(x.name)}</td><td>${x.index}</td><td>${fmt(x.range)}</td><td class="${Math.abs(x.bias) > 0.02 ? "hi" : ""}">${fmt(x.bias, 4)}</td><td>${fmt(x.rms, 4)}</td><td>${fmt(x.max, 4)}</td><td>${fmt(x.lag_ms, 0)}</td><td>${fmt(x.corr)}</td><td>${fmt(x.track_real, 4)}</td><td>${fmt(x.track_sim, 4)}</td></tr>`).join("")}</table></div>
      <div class="muted small">偏差 = 仿真 − 真机（rad）；时间差 > 0 表示仿真滞后于真机。点击一行查看曲线。关节误差仅作报告，不会自动修改仿真参数。</div>
      ${chartBox("joint", [["cmd", "命令", "--c5"], ["real", "真机", "--c1"], ["sim", "仿真", "--c4"]])}` : ""}`;
  if (j.joints?.length) { selectJoint(0); }
  $("#ana-panel").scrollIntoView({ behavior: "smooth", block: "start" });
}
function selectJoint(k) {
  $$("#ana-jtable tr[data-j]").forEach((tr) => tr.classList.toggle("sel", +tr.dataset.j === k));
  drawChart("joint", S.analysis.joints.joints[k].plot);
}
$("#ana-joints").addEventListener("click", (e) => { const tr = e.target.closest("tr[data-j]"); if (tr) selectJoint(+tr.dataset.j); });
$("#ana-base").addEventListener("click", (e) => {
  const axes = () => $$("[data-apply]:checked").map((c) => c.dataset.apply);
  if (e.target.id === "ana-preview") guarded(e.target, async () => {
    const r = await api("/api/calib/apply", { id: S.analysis.id, axes: axes(), dry_run: true });
    $("#ana-diff").hidden = false; $("#ana-diff").textContent = r.diff || "（没有变化）";
  });
  if (e.target.id === "ana-apply") guarded(e.target, async () => {
    const ax = axes();
    if (!ax.length) throw new Error("请勾选要写入的轴");
    if (!confirm(`把 ${ax.join(", ")} 的拟合参数写入 ${S.analysis.sysid_file}？\n（原文件会备份到录制目录；重启仿真后生效）`)) return;
    const r = await api("/api/calib/apply", { id: S.analysis.id, axes: ax });
    $("#ana-diff").hidden = false; $("#ana-diff").textContent = r.diff;
    toast(`已写入 ${r.file}，重启仿真后生效`, "ok");
  });
});

function chartBox(key, series) {
  return `<div class="legend">${series.map(([, n, c]) => `<span><i style="background:var(${c})"></i>${n}</span>`).join("")}</div>
    <canvas class="chart" id="chart-${key}" data-series='${JSON.stringify(series)}'></canvas>`;
}
function drawChart(key, plot) {
  const cv = document.getElementById("chart-" + key); if (!cv || !plot) return;
  const series = JSON.parse(cv.dataset.series).filter(([k]) => plot[k]);
  const dpr = window.devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
  cv.width = W * dpr; cv.height = H * dpr;
  const g = cv.getContext("2d"); g.scale(dpr, dpr);
  const css = getComputedStyle(document.documentElement);
  const t = plot.t; if (!t?.length) return;
  let lo = Infinity, hi = -Infinity;
  series.forEach(([k]) => plot[k].forEach((v) => { if (v !== null) { lo = Math.min(lo, v); hi = Math.max(hi, v); } }));
  if (!isFinite(lo)) return;
  if (hi - lo < 1e-6) { hi += 0.5; lo -= 0.5; }
  const pad = (hi - lo) * 0.08; lo -= pad; hi += pad;
  const L = 44, R = 8, T = 6, B = 20, x = (v) => L + (v - t[0]) / (t[t.length - 1] - t[0] || 1) * (W - L - R), y = (v) => T + (hi - v) / (hi - lo) * (H - T - B);
  g.font = "10px system-ui"; g.fillStyle = css.getPropertyValue("--muted"); g.strokeStyle = css.getPropertyValue("--border"); g.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const v = lo + (hi - lo) * i / 4, yy = y(v);
    g.beginPath(); g.moveTo(L, yy); g.lineTo(W - R, yy); g.stroke(); g.fillText(v.toFixed(2), 2, yy + 3);
  }
  const tEnd = t[t.length - 1];
  for (let i = 0; i <= 5; i++) { const tv = t[0] + (tEnd - t[0]) * i / 5; g.fillText(tv.toFixed(0) + "s", x(tv) - 8, H - 5); }
  series.forEach(([k, , c]) => {
    g.strokeStyle = css.getPropertyValue(c).trim(); g.lineWidth = k === "cmd" ? 1 : 1.6; g.setLineDash(k === "cmd" || k === "model_current" ? [4, 3] : []);
    g.beginPath(); let pen = false;
    plot[k].forEach((v, i) => { if (v === null) { pen = false; return; } if (!pen) { g.moveTo(x(t[i]), y(v)); pen = true; } else g.lineTo(x(t[i]), y(v)); });
    g.stroke();
  });
  g.setLineDash([]);
}

/* ====================================================================== agent page */
async function loadAgent() {
  try {
    const [info, tools, st] = await Promise.all([api("/api/agent/info"), api("/api/agent/tools"), api("/api/settings")]);
    S.agentInfo = info; S.tools = tools;
    $("#a-claude").textContent = info.claude_cmd;
    $("#a-json").textContent = JSON.stringify(info.json_config, null, 2);
    $("#a-curl").textContent = `curl -s ${info.url}/api/agent/call -H 'Content-Type: application/json' -d '{"name":"list_tasks","arguments":{"robot":"g1d"}}'`;
    $("#a-allow-real").checked = !!st.agent.allow_real_control;
    $("#a-max-lin").value = st.agent.real_max_linear; $("#a-max-ang").value = st.agent.real_max_angular; $("#a-max-dur").value = st.agent.real_max_duration;
    const cur = $("#a-tool").value;
    $("#a-tool").innerHTML = tools.map((t) => `<option value="${t.name}">${t.name}</option>`).join("");
    if (cur) $("#a-tool").value = cur;
    showToolDesc();
  } catch (e) { toast(e.message, "err"); }
}
function showToolDesc() {
  const t = S.tools.find((x) => x.name === $("#a-tool").value); if (!t) return;
  $("#a-desc").textContent = t.description;
  const ex = {};
  Object.entries(t.inputSchema.properties || {}).forEach(([k, v]) => { if (v.default !== undefined) ex[k] = v.default; else if ((t.inputSchema.required || []).includes(k)) ex[k] = v.type === "object" ? {} : v.type === "array" ? [] : ""; });
  $("#a-args").value = JSON.stringify(ex, null, 1);
}
$("#a-tool").onchange = showToolDesc;
$("#a-call").onclick = (e) => guarded(e.currentTarget, async () => {
  let args; try { args = JSON.parse($("#a-args").value || "{}"); } catch { throw new Error("参数不是合法 JSON"); }
  $("#a-result").textContent = "…"; $("#a-img").hidden = true;
  try {
    const r = await api("/api/agent/call", { name: $("#a-tool").value, arguments: args, source: "ui" });
    if (r && r.image_base64) { $("#a-img").src = "data:image/jpeg;base64," + r.image_base64; $("#a-img").hidden = false; delete r.image_base64; }
    $("#a-result").textContent = JSON.stringify(r, null, 1);
  } catch (err) { $("#a-result").textContent = `错误 ${err.code || ""}${err.requestId ? " (request " + err.requestId + ")" : ""}\n${err.message}`; }
});
async function saveAgentSettings() {
  if ($("#a-allow-real").checked && !$("#a-allow-real").dataset.ok) {
    if (!confirm("允许 Agent 驱动真机底盘 / 升降（DDS 域 0）？\n速度与时长受下方上限限制；关节命令始终不会发给真机。")) { $("#a-allow-real").checked = false; return; }
  }
  await api("/api/settings", { agent: { allow_real_control: $("#a-allow-real").checked, real_max_linear: Number($("#a-max-lin").value), real_max_angular: Number($("#a-max-ang").value), real_max_duration: Number($("#a-max-dur").value) } });
  toast("已保存", "ok");
}
["#a-allow-real", "#a-max-lin", "#a-max-ang", "#a-max-dur"].forEach((s) => $(s).addEventListener("change", () => guarded(null, saveAgentSettings)));
function renderAgentLog(log) {
  $("#a-log").innerHTML = "<tr><th>时间</th><th class=\"l\">来源</th><th class=\"l\">工具</th><th class=\"l\">结果</th></tr>" + log.slice().reverse().map((l) =>
    `<tr><td>${new Date(l.time * 1000).toLocaleTimeString()}</td><td class="l">${esc(l.source)}</td><td class="mono l">${esc(l.tool)}</td><td class="l ${l.ok ? "" : "hi"}" style="white-space:normal">${esc(l.summary)}</td></tr>`).join("");
}

/* ====================================================================== init */
(async function init() {
  try { S.cat = await api("/api/catalog"); } catch (e) { toast("无法连接 launcher: " + e.message, "err"); return; }
  S.opts = { ...S.cat.launch };
  renderFilters(); renderTasks(); renderProfiles(); fillCalibSelects(); excitationPreview();
  let tab = "launch", task = null;
  try { tab = localStorage.getItem("launcher_tab") || "launch"; task = localStorage.getItem("launcher_task"); } catch {}
  const hash = new URLSearchParams(location.hash.slice(1));  // deep links: #tab=calib&task=Isaac-...&robot=g1d
  if (hash.get("tab")) tab = hash.get("tab");
  if (hash.get("task")) task = hash.get("task");
  if (hash.get("robot") && S.cat.robots[hash.get("robot")]?.count) { S.filter.robot = hash.get("robot"); renderFilters(); renderTasks(); }
  await poll();
  if (S.sim?.task) task = S.sim.task;
  if (task && S.cat.tasks.some((t) => t.id === task)) selectTask(task, true);
  if (hash.get("rec")) tab = "calib";
  showTab(tab);
  if (hash.get("rec")) {  // #rec=<recording id>: open its analysis
    const rid = hash.get("rec");
    guarded(null, async () => renderAnalysis(await api(`/api/calib/analysis/${encodeURIComponent(rid)}`).catch(() => api("/api/calib/analyze", { id: rid }))));
  }
})();
