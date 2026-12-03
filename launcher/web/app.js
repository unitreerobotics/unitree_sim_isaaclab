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
  if (!j.ok) { const e = new Error(j.error || `HTTP ${r.status}`); e.code = j.code; e.requestId = j.request_id; e.details = j.details; throw e; }
  return j.data;
}

function toast(msg, kind = "") {
  const el = document.createElement("div");
  el.className = "toast " + kind;
  el.textContent = msg;
  $("#toast").appendChild(el);
  setTimeout(() => el.remove(), kind === "err" ? 7000 : 3500);
}
/* persistent status while a long job runs (a toast disappears after 3.5 s): returns the function that removes it */
function busy(msg) {
  const el = document.createElement("div");
  el.className = "toast";
  const t0 = Date.now();
  const tick = () => { el.textContent = `${msg}（已 ${Math.round((Date.now() - t0) / 1000)} s）`; };
  tick();
  const iv = setInterval(tick, 1000);
  $("#toast").appendChild(el);
  return () => { clearInterval(iv); el.remove(); };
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
  const robots = robotOrder().map((k) => [k, c.robots[k]]).filter(([, v]) => v.count);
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
const ROBOT_FIRST = ["r1a7d", "g1d", "h2d", "r17a"];  // shown first (task list, robot dropdown), then the rest as listed
function robotOrder() {
  const keys = Object.keys(S.cat.robots || {});
  return [...ROBOT_FIRST.filter((k) => keys.includes(k)), ...keys.filter((k) => !ROBOT_FIRST.includes(k))];
}
function filteredTasks() {
  const f = S.filter, q = f.q.toLowerCase();
  // grouped by robot (robotOrder, unrecognised last), the newest task first within a robot
  const order = robotOrder();
  const rank = (t) => { const i = order.indexOf(t.robot); return i < 0 ? order.length : i; };
  return S.cat.tasks.filter((t) => matchRobot(t, f.robot) && matchEe(t, f.ee) &&
    (!f.scene || t.scene === f.scene) && (!q || (t.id + t.scene_label).toLowerCase().includes(q)))
    .sort((a, b) => rank(a) - rank(b) || (b.created || 0) - (a.created || 0) || a.id.localeCompare(b.id));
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
  $("#btn-start").disabled = !!(S.starting || t.needs_choice || t.unsupported_robot || S.sim?.external?.length);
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
  // the launch page starts teleoperation in real time only (also when older saved options / history say otherwise)
  o.mode = "teleop";
  o.sim_api_mode = "realtime";
  for (const k of ["file_path", "generate_data_dir", "modify_light", "modify_camera", "rerun_log", "r1a7d_gear"]) delete o[k];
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
$("#btn-start").onclick = (e) => {
  // renderSim() (polled every second) re-enables the button, so a flag - not only btn.disabled - keeps a second
  // click from sending another /api/sim/start while the first one is still in flight.
  if (S.starting) return;
  S.starting = true;
  const btn = e.currentTarget, label = btn.textContent;
  btn.textContent = "⏳ 正在提交启动 …";  // immediate feedback: the click was received
  return guarded(btn, startSim).finally(() => { S.starting = false; btn.textContent = label; renderSim(); });
};
async function startSim() {
  let st;
  try { st = await api("/api/sim/start", { task: S.task, options: readOpts() }); }
  catch (e) {
    if (e.details?.port_conflict?.length) { showPortConflict(e.details.port_conflict, "启动前检查发现端口被占用，仿真未启动"); return; }
    throw e;
  }
  S.sim = st; S.logSince = 0; $("#sim-log").textContent = "";
  toast("正在启动仿真 …", "ok"); renderSim(); poll();
  S.cat.history = [{ task: S.task, options: S.opts }].concat((S.cat.history || []).filter((h) => h.task !== S.task));
  renderFilters();
}
$("#btn-stop-ext").onclick = (e) => guarded(e.currentTarget, async () => {
  const ext = S.sim?.external || [];
  if (!confirm(`停止这些不是由本工具启动的仿真？\n${ext.map((p) => "PID " + p.pid + "  " + p.cmd).join("\n")}\n（发送 Ctrl+C，等同在其终端按 Ctrl+C）`)) return;
  await api("/api/sim/stop_external", { pids: ext.map((p) => p.pid) });
  toast("已发送停止信号", "ok");
});
$("#btn-stop").onclick = (e) => guarded(e.currentTarget, async () => { await api("/api/sim/stop", {}); toast("正在停止仿真 …"); });

/* ---------------------------------------------------------------- port in use (launcher/ports.py) */
const PORT_KIND = { orphan_image_server: "遗留的图像服务", own_sim: "本工具的仿真", external_sim: "其它仿真",
  ephemeral: "其它程序的连接（临时端口）", other: "其它程序" };
function showPortConflict(conflicts, intro) {
  S.portConflict = conflicts;
  $("#port-title").textContent = "端口被占用：" + conflicts.map((c) => c.port).join(", ");
  $("#port-intro").textContent = intro || "";
  $("#port-note").textContent = "";
  $("#port-body").innerHTML = conflicts.map((c) => `<div class="port-item">
    <div class="port-h"><b class="mono">${c.port}</b><span class="muted">${esc(c.purpose || "")}</span></div>
    ${(c.holders || []).map((h) => `<div class="port-holder">
      <div class="port-h"><span class="port-kind ${esc(h.kind)}">${esc(PORT_KIND[h.kind] || h.kind)}</span>
        <b>${esc(h.name)}</b><span class="mono small">PID ${h.pid ?? "?"}</span>
        ${h.user ? `<span class="muted small">用户 ${esc(h.user)}</span>` : ""}
        ${h.started ? `<span class="muted small">启动于 ${esc(h.started)}</span>` : ""}
        <span class="muted small">${esc(h.status || "")} ${esc(h.local || "")}${h.remote ? " ⇄ " + esc(h.remote) : ""}</span></div>
      <div class="mono small muted">${esc(h.cmd || "")}</div>
      <div class="small">${esc(h.advice || "")}</div>
      ${h.can_kill ? `<div class="actions" style="justify-content:flex-start"><button class="btn small danger" data-port-kill="${h.pid}">结束该进程（PID ${h.pid}）</button></div>` : ""}
    </div>`).join("") || '<div class="muted small">占用者已经不在了，可以重新启动。</div>'}
  </div>`).join("");
  if (!$("#port-dialog").open) $("#port-dialog").showModal();
}
$("#port-body").addEventListener("click", (e) => {
  const b = e.target.closest("[data-port-kill]"); if (!b) return;
  guarded(b, async () => {
    const pid = Number(b.dataset.portKill);
    if (!confirm(`结束 PID ${pid}（之前仿真遗留的图像服务进程）？`)) return;
    const r = await api("/api/sim/port_kill", { pid, options: readOpts() });
    toast(`已结束 PID ${pid}`, "ok");
    if (r.port_conflict.length) showPortConflict(r.port_conflict, "仍有端口被占用");
    else { $("#port-note").textContent = "端口已全部空闲，可以启动仿真"; $("#port-body").innerHTML = ""; }
  });
});
$("#port-recheck").onclick = (e) => guarded(e.currentTarget, async () => {
  const r = await api("/api/sim/port_check", { options: readOpts() });
  if (r.port_conflict.length) showPortConflict(r.port_conflict, "重新检查：仍被占用");
  else { $("#port-body").innerHTML = ""; $("#port-note").textContent = "端口已全部空闲，可以启动仿真"; }
});
$("#port-copy").onclick = () => copyText((S.portConflict || []).map((c) => `ss -tanp | grep ':${c.port}\\b'`).join("\n"));
$("#port-close").onclick = $("#port-ok").onclick = () => $("#port-dialog").close();

function renderSim() {
  const s = S.sim; if (!s) return;
  // the simulator failed on a port in use (seen in its log): who holds it, once per occurrence
  if (s.port_conflict && s.port_conflict.seq !== S.portSeq) {
    S.portSeq = s.port_conflict.seq;
    showPortConflict([s.port_conflict], "仿真启动失败：端口已被占用（Address already in use）");
  }
  const pill = $("#pill-sim");
  const dot = $(".dot", pill);
  dot.className = "dot " + (s.running ? (s.phase === "running" ? "ok" : "warn") : (s.phase === "failed" ? "bad" : ""));
  $("span", pill).textContent = s.running ? `${s.phase_label} · ${s.task}` : (s.job ? `${s.phase_label}` : "仿真未运行");
  $("#btn-start").hidden = !!s.running; $("#btn-stop").hidden = !s.running;
  const cur = S.cat?.tasks.find((x) => x.id === S.task);
  $("#btn-start").disabled = !!(S.starting || s.external?.length || cur?.needs_choice || cur?.unsupported_robot);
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
    const build = (st.jobs || []).find((j) => j.running);
    if (build && build.id !== S.buildJob) attachBuild(build);
  } catch (e) {
    $("span", $("#pill-sim")).textContent = "launcher 未连接";
    $(".dot", $("#pill-sim")).className = "dot bad";
  } finally { polling = false; }
}
setInterval(poll, 1000);
setInterval(() => refreshCam(), 1000);

function renderDdsPill() {
  const d = S.dds, pill = $("#pill-dds");
  $("#calib-estop").hidden = !d?.connected;  // the e-stop buttons: only while connected (they act on the DDS link)
  if (!d?.connected) { $(".dot", pill).className = "dot"; $("span", pill).textContent = "DDS 未连接"; $("#btn-estop").hidden = true; return; }
  const sides = Object.keys((S.snapshot || {}).sides || {});
  const real = d.config?.real_iface ? ` · 真机 域0 (${d.config.real_iface})` : "";
  $(".dot", pill).className = "dot ok";
  $("span", pill).textContent = `${robotLabel(d.config.robot)} · 仿真 域1${real}${d.recording ? " · ● 录制中" : ""}`;
  $("#btn-estop").hidden = false;
  void sides;
}
// every e-stop button (header, calibration page, arm excitation): at once, no confirmation
document.addEventListener("click", (e) => {
  if (!e.target.closest("[data-estop]")) return;
  // the state changes at once on the page (before the reply): no stop button, the e-stop shown
  ARM.estopAt = Date.now();
  if (S.dds?.activities?.arm_excite) { S.dds.activities.arm_excite.estop = true; S.dds.activities.arm_excite.phase = "急停：原地保持"; armRender(S.dds); }
  guarded(null, async () => {
    await api("/api/dds/cmd", { cmd: "estop" });
    toast("已急停：停止本工具的所有命令（手臂原地保持后缓慢释放，底盘零速度）", "ok");
    poll();
  });
});

function onDdsEvent(ev) {
  if (ev.event === "record_stopped" && ev.purpose !== "replay") {
    if (ARM.autoRec && ev.dir?.endsWith(ARM.autoRec)) { const id = ARM.autoRec; ARM.autoRec = null; autoAnalyze(id); }
    else { toast("录制已保存", "ok"); loadRecordings(); }
  }
  if (ev.event === "replay_done") { toast(ev.error ? "回放失败: " + ev.error : ev.stopped ? "回放已停止" : "回放完成，可以分析了", ev.error ? "err" : "ok"); loadRecordings(); }
  if (ev.event === "arm_excite_done") {
    const r = ev.info?.result || {};
    ARM.runResult = r;
    ARM.lastResult = "上次结果：" + Object.entries(r).map(([k, v]) => `${k === "real" ? "真机" : "仿真"} ${ARM_REASON[v] || v}`).join("，") + (ev.error ? `；错误：${ev.error}` : "");
    toast(ev.error ? "手臂激励失败: " + ev.error : ARM.lastResult, ev.error || Object.values(r).some((v) => !["done", "real_abort"].includes(v)) ? "err" : "ok");
    loadRecordings();
  }
  if (ev.event === "excite_done") toast(ev.error ? "激励失败: " + ev.error : ev.stopped ? "激励已停止" : "激励完成", ev.error ? "err" : "ok");
  if (ev.event === "estop") toast("急停已执行");
  if (ev.event === "estop_set") poll();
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
// "G1-D · Dex1": robot + end effector without the descriptive words of the end effector label ("夹爪", "灵巧手", ...)
const eeShort = (e) => eeLabel(e).replace(/\s*[\u4e00-\u9fff]+/g, "").trim() || e;
function profileLabel(key) { const p = S.cat.usd_profiles[key]; return p ? `${robotLabel(p.robot)} · ${eeShort(p.end_effector)}` : key; }
function renderProfiles() {
  const p = S.cat.usd_profiles, groups = {};
  for (const [k, v] of Object.entries(p)) (groups[v.robot] = groups[v.robot] || []).push(k);  // grouped by robot
  $("#b-robots").innerHTML = Object.values(groups).map((keys) => keys.map((k) =>
    `<label class="msel-opt"><input type="checkbox" value="${k}">${esc(profileLabel(k))}</label>`).join("")).join('<div class="msel-sep"></div>');
  robotsSummary();
}
function robotsSummary() {
  const keys = $$("#b-robots input:checked").map((c) => c.value);
  $("#b-robots-sum").textContent = keys.length ? keys.map(profileLabel).join("，") : "请选择";
  $("#b-robots-sum").classList.toggle("muted", !keys.length);
}
$("#b-robots-btn").onclick = () => { $("#b-robots").hidden = !$("#b-robots").hidden; };
document.addEventListener("click", (e) => { if (!e.target.closest("#b-robots-wrap")) $("#b-robots").hidden = true; });
document.addEventListener("keydown", (e) => { if (e.key === "Escape") $("#b-robots").hidden = true; });
$("#b-robots").addEventListener("change", () => {
  robotsSummary(); buildIds(); $("#b-robots-btn").classList.remove("invalid");
  if (S.pickPoses) pickNote();
});
function buildIds() {
  const name = $("#b-name").value.trim();
  const keys = $$("#b-robots input:checked").map((c) => c.value);
  $("#b-ids").textContent = name && keys.length ? keys.map((k) => `Isaac-${name}-${S.cat.usd_profiles[k].suffix}-Joint`).join(", ") : "—";
}
$("#b-name").addEventListener("input", () => { $("#b-name").classList.remove("invalid"); buildIds(); });
// robot pose: automatic (RobotBase marker / best work surface place) or picked in the scene (S.pickPoses, per robot)
function poseModeSync() {
  setSeg($("#b-pose-mode"), S.pickPoses ? "pick" : "auto");
  if (!S.pickPoses) $("#b-pose-note").textContent = "";
}
function pickNote() {
  const sel = $$("#b-robots input:checked").map((c) => c.value), P = S.pickPoses;
  const picked = sel.filter((k) => P[k]), miss = sel.filter((k) => !P[k]);
  $("#b-pose-note").textContent = (S.pickInfo || "已在场景中选择位姿") + "：" +
    picked.map((k) => `${profileLabel(k)} (${P[k].x.toFixed(2)}, ${P[k].y.toFixed(2)}, ${P[k].yaw}°)`).join("；") +
    (miss.length ? `；${miss.map(profileLabel).join("、")} 未选择，自动放置` : "") + "。再次点击“在场景中选择…”可重新选择。";
}
$("#b-pose-mode").addEventListener("click", (e) => {
  const b = e.target.closest("button[data-v]"); if (!b) return;
  if (b.dataset.v === "auto") { S.pickPoses = null; poseModeSync(); return; }
  setSeg($("#b-pose-mode"), "pick");
  guarded(b, pickOpen).then(() => { if (!$("#pk-dialog").open) poseModeSync(); });  // could not open: back
});
bindSeg($("#b-dome-mode"), (v) => { $("#b-dome-opts").hidden = v !== "on"; });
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
    pose_mode: S.pickPoses ? "manual" : "auto", poses: S.pickPoses || undefined,
    ...lightParams(), check: $("#b-check").checked, scene_check: $("#b-scene-check").checked, scene_repair: $("#b-scene-repair").checked, force: $("#b-force").checked,
  };
}
function lightParams() {
  const mode = segValue($("#b-dome-mode"));
  const p = { scene_lights: $("#b-scene-lights").value.trim(), ambient_light: $("#b-ambient").value.trim(), robot_metallic: $("#b-metallic").checked };
  if (mode === "on") Object.assign(p, { dome_light: $("#b-dome").value.trim(), dome_color: $("#b-dome-color").value });
  else if (mode === "off") p.dome_light = 0;
  return p;
}
function checkLight(p) {
  const bad = (v) => v === "" || !(Number(v) >= 0);
  if (bad(p.scene_lights)) throw new Error("场景灯光强度倍数必须是不小于 0 的数字（1 = 保持原样，0 = 关闭）");
  if (bad(p.ambient_light)) throw new Error("渲染器环境光强度必须是不小于 0 的数字（1 = 默认，0 = 关闭）");
  if (p.dome_light !== undefined && bad(String(p.dome_light))) throw new Error("请填写穹顶光强度（不小于 0 的数字）");
  if (Number(p.dome_light) === 0 && p.dome_light !== undefined && Number(p.scene_lights) === 0 && Number(p.ambient_light) === 0)
    throw new Error("穹顶光、场景灯光和环境光都关闭了，场景会是全黑的。请至少保留一种光源");
}
/* network sub-assets of the scene (http(s) URLs in the USD): what the analysis found, as a prompt */
function remoteBox(rm, ask) {
  const hosts = Object.entries(rm.hosts || {}).map(([h, n]) => `${esc(h)}（${n}）`).join("、");
  return `<div class="warn-box"><b>⚠ 这个场景需要从网络下载子资产</b>
    <div class="small">场景引用了 ${rm.count} 个网络上的子资产（来自 ${hosts}${rm.count > (rm.examples || []).length ? "" : ""}），它们依赖的文件（子层、材质、贴图）也会一并下载。
      下载后保存在本地（<code>data/launcher/remote_cache</code> 和场景目录），任务之后离线可用；需要本机能访问这些地址，资产较大时可能要几分钟。</div>
    ${(rm.examples || []).length ? `<div class="mono small muted">${rm.examples.map(esc).join("<br>")}${rm.count > rm.examples.length ? "<br>…" : ""}</div>` : ""}
    ${(rm.unsupported || []).length ? `<div class="small hi">${rm.unsupported.length} 个 omniverse:// 等地址无法下载（需要 Nucleus 服务器），这些物体不会出现在任务中。</div>` : ""}
    ${ask ? '<div class="actions"><button class="btn primary" id="b-allow-dl">下载并生成任务</button></div>'
      : '<div class="small">点击“生成任务”时会再次确认后下载。分析结果（地面、站位推荐）未包含这些子资产。</div>'}</div>`;
}
$("#b-result").addEventListener("click", (e) => { if (e.target.id === "b-allow-dl") runBuild(e.target, "generate", { allow_download: true }); });
const BUILD_BTNS = ["#b-analyze", "#b-generate"];
const BUILD_LABEL = { analyze: "分析中 …", generate: "生成中 …" };
// while an analysis / generation runs: the buttons stay disabled (also across page reloads: poll() re-attaches)
function setBuildBusy(action) {
  S.buildBusy = action || null;
  for (const sel of BUILD_BTNS) {
    const b = $(sel); if (!b) continue;
    b.dataset.label ??= b.textContent;
    b.disabled = !!action;
    b.textContent = action && sel === `#b-${action}` ? "⏳ " + BUILD_LABEL[action] : b.dataset.label;
  }
  const dl = $("#b-allow-dl"); if (dl) dl.disabled = !!action;
}
function renderBuildStage(r) {
  const st = r.meta?.stage || {}, box = $("#b-progress-box");
  box.hidden = false;
  const elapsed = Math.max(0, Math.round((r.ended || Date.now() / 1000) - r.started));
  const t = `${Math.floor(elapsed / 60)}:${String(elapsed % 60).padStart(2, "0")}`;
  const pct = r.running ? (st.pct ?? 2) : 100;
  const bar = $("#b-progress");
  bar.style.width = pct + "%";
  bar.style.background = r.running ? "var(--accent)" : r.returncode === 0 ? "var(--ok, var(--accent))" : "var(--muted)";
  $("#b-stage").textContent = r.running ? `${st.label || "进行中"} · 已用时 ${t}` : `用时 ${t}`;
}
async function runBuild(btn, action, extra) {
  if (S.buildBusy) { toast("已有分析 / 生成任务在进行中，请等它结束或先停止", "err"); return; }
  await guarded(btn, async () => {
    const params = { ...buildParams(), ...(extra || {}) };
    if (!params.robots.length) {
      $("#b-robots-btn").classList.add("invalid"); $("#b-robots").hidden = false; $("#b-robots-btn").focus();
      throw new Error("请至少选择一个机器人 + 末端执行器");
    }
    if (!params.name) {
      $("#b-name").classList.add("invalid"); $("#b-name").focus();
      throw new Error("请填写任务名（必填）");
    }
    checkLight(params);
    // the analysis of this scene found network sub-assets: confirm the download right away
    if (action === "generate" && !params.allow_download && S.buildRemote?.usd === params.usd && S.buildRemote.count) {
      if (!confirm(`这个场景需要从网络下载 ${S.buildRemote.count} 个子资产（来自 ${Object.keys(S.buildRemote.hosts || {}).join("、")}）及其依赖文件。\n下载后保存在本地，之后离线可用。\n\n下载并生成任务？`)) return;
      params.allow_download = true;
    }
    setBuildBusy(action);  // right away: a second click while the request is on its way is ignored
    let job;
    try { job = await api(`/api/task/${action}`, params); } catch (e) { setBuildBusy(null); throw e; }
    toast(action === "generate" ? "开始生成任务 …" : "开始分析场景 …", "ok");
    attachBuild(job);
  });
}
function attachBuild(job) {
  if (S.buildJob === job.id && S.buildBusy) return;  // already followed (poll() and runBuild() may both get here)
  S.buildJob = job.id; S.buildSince = 0; $("#b-log").textContent = ""; $("#b-result").innerHTML = "";
  $("#b-stop").hidden = false;
  setBuildBusy(job.meta?.action || "generate");
  renderBuildStage(job);
  followBuild();
}
$("#b-analyze").onclick = (e) => runBuild(e.currentTarget, "analyze");
$("#b-generate").onclick = (e) => runBuild(e.currentTarget, "generate");
$("#b-stop").onclick = (e) => S.buildJob && guarded(e.currentTarget, async () => {
  if (!confirm("停止当前的分析 / 生成？（已写入的文件不会回滚，可重新生成并勾选覆盖）")) return;
  await api(`/api/job/${S.buildJob}/stop`, {}); $("#b-job-state").textContent = "正在停止 …";
});
async function followBuild() {
  const id = S.buildJob;
  while (S.buildJob === id) {
    const r = await api(`/api/job/${id}/log?since=${S.buildSince}`).catch(() => null);
    if (!r) { if (S.buildJob === id) setBuildBusy(null); break; }
    r.lines = r.lines.filter((l) => !l.startsWith("STAGE_JSON "));
    renderBuildStage(r);
    if (r.lines.length) { const pre = $("#b-log"); pre.textContent += (pre.textContent ? "\n" : "") + r.lines.join("\n"); pre.scrollTop = pre.scrollHeight; }
    S.buildSince = r.next;
    $("#b-job-state").textContent = r.running ? "运行中 …" : r.returncode === 0 ? "完成"
      : r.returncode === 3 && r.meta.remote?.count ? "等待确认下载" : `失败（返回码 ${r.returncode}）`;
    if (!r.running) {
      $("#b-stop").hidden = true;
      setBuildBusy(null);
      const res = r.meta.result, rm = r.meta.remote, rd = r.meta.remote_done;
      if (rm) S.buildRemote = { ...rm, usd: r.meta.params?.usd };
      if (r.meta.action === "generate" && r.returncode === 3 && rm?.count && !rm.allowed) {  // stopped before downloading
        $("#b-result").innerHTML = remoteBox(rm, true);
      } else if (res) {
        const checks = r.meta.checks || {};
        $("#b-result").innerHTML = `<div class="result-card"><b>已生成 ${res.tasks.length} 个任务</b>
          ${res.tasks.map((t) => `<div class="task-row"><span class="mono small">${esc(t)}</span><button class="btn small primary" data-goto="${esc(t)}">去启动 →</button></div>
            ${(checks[t] || []).map((c) => `<div class="small ${/fail|!/i.test(c) ? "hi" : "muted"}">${esc(c)}</div>`).join("")}`).join("")}
          ${rd ? `<div class="small ${rd.failed.length || rd.left.length ? "hi" : "muted"}" style="margin-top:6px">网络子资产：已下载 / 复用 ${rd.files} 个文件（${rd.mb} MB）${rd.failed.length ? `；${rd.failed.length} 个下载失败：${rd.failed.slice(0, 3).map(esc).join("、")}` : ""}${rd.left.length ? `；仍有 ${rd.left.length} 个网络引用未能本地化` : ""}</div>` : ""}
          ${res.self_contained === false ? `<div class="small hi" style="margin-top:6px">⚠ 场景副本仍从 ${esc(res.scene_dir)}/ 以外加载 ${res.outside.length} 个文件：${res.outside.slice(0, 3).map(esc).join("、")}</div>`
            : res.self_contained ? `<div class="small muted" style="margin-top:6px">✓ 场景资源完整：所用文件都在 <code>${esc(res.scene_dir)}/</code> 中，拷贝该目录即可在其他机器使用</div>` : ""}
          ${(res.missing_assets || []).length ? `<div class="small hi">⚠ USD 引用了 ${res.missing_assets.length}+ 个本机不存在的资产（无法拷贝），如 ${esc(res.missing_assets[0])}</div>` : ""}
          <div class="muted small" style="margin-top:6px">调整机器人站位：编辑 <code>${esc(res.spec)}:${res.spec_line}</code>（pos / yaw_deg / joint_pos），保存后重启仿真即可。</div></div>`;
        S.cat = await api("/api/catalog"); renderFilters(); renderTasks();
      } else if (r.returncode !== 0 && !r.stop_requested) {
        const all = $("#b-log").textContent.split("\n");
        const msg = all.filter((l) => l.startsWith("[create_usd_task]") || /Error|error:/.test(l)).pop() || all.pop();
        const pose = /free floor spot|--robot-pose/.test(msg);
        $("#b-result").innerHTML = `<div class="warn-box"><b>失败</b><div class="mono small">${esc(msg)}</div>${pose ? '<div class="small">请在第 3 步点击“在场景中选择…”放置机器人，或在 USD 中放置名为 RobotBase 的 prim。</div>' : ""}</div>`;
      } else if (r.meta.action === "analyze" && r.returncode === 0) {
        $("#b-result").innerHTML = (rm?.count ? remoteBox(rm, false) : "") + '<div class="muted">分析完成（未写入任何文件）。确认无误后点击“生成任务”。</div>';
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
  sel.innerHTML = Object.entries(S.cat.profiles.robots).filter(([, v]) => v.calib).map(([k, v]) => `<option value="${k}">${esc(v.label)}${v.mobile ? "（移动底盘）" : ""}</option>`).join("");
  sel.onchange = () => {
    const r = S.cat.profiles.robots[sel.value];
    const ees = S.cat.robots[sel.value]?.end_effectors?.length ? S.cat.robots[sel.value].end_effectors : r.end_effectors;
    $("#c-ee").innerHTML = (ees.length ? "" : '<option value="">（无 / 未配置）</option>') + ees.map((e) => `<option value="${e}">${esc(eeLabel(e))}</option>`).join("");
    $("#c-ee").onchange = () => { if (typeof armLoadPlan === "function") armLoadPlan(); };
    if (typeof armLoadPlan === "function") armLoadPlan();
  };
}
async function loadIfaces() {
  try {
    const [nics, st] = await Promise.all([api("/api/net/interfaces"), api("/api/settings")]);
    const cur = S.dds?.config?.real_iface ?? st.real.interface;
    $("#c-iface").innerHTML = '<option value="">（未选择）</option>' + nics.map((n) =>
      `<option value="${esc(n.name)}">${esc(n.name)} ${n.ipv4.length ? n.ipv4.join(", ") : ""}${n.up ? "" : "（未连接）"}</option>`).join("");
    $("#c-iface").value = cur || "";
    // mirror the active connection (also one made by an agent); not connected: the running simulation's robot
    const cfg = S.dds?.connected ? S.dds.config
      : S.sim?.running && S.sim.robot ? { robot: S.sim.robot, end_effector: S.sim.end_effector || "" } : null;
    const hashRobot = !cfg?.robot && new URLSearchParams(location.hash.slice(1)).get("arm_robot");  // deep link
    const want = cfg?.robot || hashRobot || st.real.robot || "g1d";  // calibration: G1-D / R1-A7-D / H2-D only
    $("#c-robot").value = S.cat.profiles.robots[want]?.calib ? want : "g1d"; $("#c-robot").onchange();
    $("#c-ee").value = (cfg ? cfg.end_effector : st.real.end_effector) || $("#c-ee").value;
  } catch (e) { toast(e.message, "err"); }
}
$("#c-connect").onclick = (e) => guarded(e.currentTarget, async () => {
  if (!$("#c-iface").value) throw new Error("请选择连接真机的网卡");
  await api("/api/dds/connect", { robot: $("#c-robot").value, end_effector: $("#c-ee").value, real_iface: $("#c-iface").value });
  toast("已连接", "ok"); poll();
});
$("#c-disconnect").onclick = (e) => guarded(e.currentTarget, async () => { await api("/api/dds/disconnect", {}); S.snapshot = null; poll(); });
let lastConnKey = null;
function renderCalibLive() {
  const d = S.dds || {}, snap = d.connected ? S.snapshot : null;
  const key = d.connected ? JSON.stringify(d.config) : "";
  if (key !== lastConnKey) { lastConnKey = key; loadIfaces(); }
  $("#c-disconnect").hidden = !d.connected;
  $("#c-connect").textContent = d.connected ? "重新连接" : "连接";
  renderConnStatus(d, snap);
  const robotSel = d.config?.robot || $("#c-robot").value;
  armRender(d);
  const eeSel = d.connected ? d.config?.end_effector || "" : $("#c-ee").value || "";
  // connected but the plan is still from the typical pose: load it from the measured pose (again every 5 s while the
  // measured pose cannot be planned, e.g. a collision: the operator may be changing the pose)
  const wantMeasured = d.connected && ARM.plan?.start_source !== "measured" && snap?.sides?.real?.lowstate
    && Date.now() - (ARM.loadedAt || 0) > (ARM.plan?.warning ? 5000 : 0);
  if (!ARM.plan || ARM.plan.robot !== robotSel || (eeSel && ARM.plan.end_effector !== eeSel) || wantMeasured) armLoadPlan();
  // replay into the simulator: waiting for the calibration environment / progress
  const rp = (d.activities || {}).replay;
  $$("[data-replay-progress]").forEach((el) => {
    const id = el.dataset.replayProgress;
    el.textContent = rp && rp.dir?.endsWith(id) ? `回放 ${Math.round(rp.progress * 100)}%`
      : S.replayWait === id && S.sim?.running ? `启动仿真 … ${S.sim.phase_label || ""}` : "";
  });
  if (rp && S.replayWait && rp.dir?.endsWith(S.replayWait)) S.replayWait = null;
}
/* one status line: the real robot's data, its lift, other programs commanding it */
function renderConnStatus(d, snap) {
  const el = $("#c-status");
  if (!d.connected) { el.innerHTML = '<span class="muted">未连接</span>'; return; }
  const real = snap?.sides?.real;
  if (!real) { el.innerHTML = '<span class="muted">连接中 …</span>'; return; }
  const ls = real.topics?.["rt/lowstate"] || {};
  const live = ls.age !== null && ls.age !== undefined && ls.age < 1.0;
  const parts = [live ? `<span class="ok">● 真机数据正常</span> <span class="muted">rt/lowstate ${ls.hz} Hz</span>`
    : '<span class="hi">● 没有收到真机 rt/lowstate（网卡是否正确？机器人是否开机？）</span>'];
  if (real.base?.height !== undefined) parts.push(`<span class="muted">升降 ${fmt(real.base.height, 3)} m</span>`);
  const busy = Object.entries(real.topics || {}).filter(([, v]) => v.kind === "cmd" && v.writers).map(([t]) => t);
  if (busy.length) parts.push(`<span class="hi">⚠ 其它程序正在发 ${busy.map(esc).join("、")}（unirobot / 遥操作？），激励前请关闭</span>`);
  el.innerHTML = parts.join(" · ");
}

/* ---------------------------------------------------------------------- ② arm excitation (G1-D / R1-A7-D / H2-D) */
const ARM = { plan: null, t: 0, playing: false, speed: 4, last: 0, loading: null, sel: null, view: null, models: {}, modelRobot: null };
function armRobot() {
  if (S.dds?.connected) return S.dds.config?.robot;
  return $("#c-robot").value;
}
function armEe() {  // the end effector: its URDF gives the hand masses / meshes of the plan and the 3D model
  if (S.dds?.connected) return S.dds.config?.end_effector || "";
  return $("#c-ee").value || "";
}
function armJointsSel() { return $$("#arm-joints input:checked").map((c) => Number(c.value)); }
async function armLoadPlan(runJoints) {
  const robot = armRobot();
  const ok = !!S.cat?.profiles?.robots?.[robot]?.calib;
  $("#arm-panel").hidden = !ok;
  if (!ok) return;
  const ee = armEe();
  // while an excitation runs: the joints / scale it runs with (the 3D view follows that plan, not the checkboxes)
  const scale = runJoints ? runJoints.scale : Number(segValue($("#arm-scale")));
  const joints = runJoints ? runJoints.joints : $$("#arm-joints input").length ? armJointsSel() : null;
  const key = JSON.stringify([robot, ee, scale, joints, S.dds?.connected]);
  if (ARM.loading === key) return;
  ARM.loading = key;
  const seq = ARM.seq = (ARM.seq || 0) + 1;  // only the latest request is used (an older, slower one may answer later)
  try {
    const p = await api("/api/calib/arm_plan", { robot, end_effector: ee || null, scale, joints });
    if (seq !== ARM.seq) return;
    ARM.plan = p; ARM.t = Math.min(ARM.t, p.duration); ARM.loadedAt = Date.now();
    const hp = new URLSearchParams(location.hash.slice(1));  // deep link: #tab=calib&arm_robot=h2d&arm_t=40
    if (hp.get("arm_t") && !ARM.hashT) { ARM.hashT = true; ARM.t = Math.min(p.duration, Number(hp.get("arm_t")) || 0); }
    if (!$$("#arm-joints input").length || ARM.sel !== robot) {
      ARM.sel = robot;  // options from the robot's URDF: arm pairs 0..6 (on by default), then waist / head (off by default)
      $("#arm-joints").innerHTML = (p.joint_options || []).map((o) => o.index === null
        ? `<label class="arm-waist muted" title="${esc(o.reason || "")}"><input type="checkbox" disabled>${esc(o.label)}</label>`
        : `<label${o.index >= 7 ? ' class="arm-waist"' : ""} data-index="${o.index}"><input type="checkbox" value="${o.index}" ${o.index < 7 ? "checked" : ""}>${esc(o.label)}</label>`).join("");
      const sel = armJointsSel();
      if (JSON.stringify([...p.joints].sort()) !== JSON.stringify([...sel].sort()) && p.joints.some((k) => !sel.includes(k))) { ARM.loading = null; return armLoadPlan(); }
    }
    $$("#arm-joints label[data-index]").forEach((lab) => { const r = p.ranges[lab.dataset.index]; lab.title = r !== undefined ? `范围 ±${r.toFixed(2)} rad` : "未选择"; });
    const warn = [p.warning, ...(p.notes || [])].filter(Boolean);
    $("#arm-warn").hidden = !warn.length; $("#arm-warn").innerHTML = warn.map((w) => `<div>⚠ ${esc(w)}</div>`).join("");
    $$(".arm-radius").forEach((el) => { el.textContent = p.safe_radius; });
    $("#arm-sum").textContent = `${p.label} · 时长约 ${Math.round(p.duration / 6) / 10} 分钟 · 最大速度 ${p.max_speed} rad/s · 升降 ${p.lift} m · 安全半径 ${p.safe_radius} m`;
    $("#arm-src").textContent = p.start_source === "measured" ? "当前实测姿态" : "典型的手臂自然下垂姿态（连接真机后改为实测姿态）";
    // keep the ticks when the plan is reloaded (only a larger safe radius asks for the area again)
    const ticked = new Set($$("#arm-checklist input:checked").map((c) => c.dataset.ck));
    if (ARM.ckRadius !== undefined && p.safe_radius > ARM.ckRadius) ticked.delete("area");
    ARM.ckRadius = p.safe_radius;
    $("#arm-checklist").innerHTML = '<b>真机安全检查（每次开始前逐项确认）</b>' + Object.entries(p.checklist).map(([k, v]) =>
      `<label><input type="checkbox" data-ck="${k}"${ticked.has(k) ? " checked" : ""}><span>${esc(v)}${k === "area" ? `（安全半径 <b>${p.safe_radius}</b> m）` : ""}</span></label>`).join("");
    armUiState(); armDraw(); armEnsureView(robot, p.end_effector);
  } catch (e) { if (seq === ARM.seq) $("#arm-seg").textContent = e.message; } finally { if (seq === ARM.seq) ARM.loading = null; }
}
function armUiState() {
  const dry = $("#arm-dry").checked;
  $("#arm-checklist").hidden = dry;
  $("#arm-debug-wrap").hidden = !ARM.plan?.motion_service;
}
async function armEnsureView(robot, ee) {  // the 3D view (launcher/web/arm3d.js, three.js) with the robot's URDF model
  if (!window.Arm3D) await new Promise((r) => window.addEventListener("arm3d-ready", r, { once: true }));
  if (!ARM.view) ARM.view = new window.Arm3D($("#arm-3d"));
  const key = `${robot}|${ee || ""}`;
  if (ARM.modelKey === key) return;
  ARM.modelRobot = robot; ARM.modelKey = key; ARM.viewRadius = null;
  $("#arm-loading").hidden = false; $("#arm-loading").textContent = "正在加载机器人模型 …";
  try {
    const m = ARM.models[key] || (ARM.models[key] = await api("/api/calib/arm_model", { robot, end_effector: ee || null }));
    if (ARM.modelKey !== key) return;
    ARM.view.setModel(m); $("#arm-loading").hidden = true;
    ARM.view.view(segValue($("#arm-camera")) || "front");
  } catch (e) { $("#arm-loading").textContent = "模型加载失败：" + e.message; ARM.modelRobot = null; ARM.modelKey = null; }
  armDraw();
}
function armDraw() {
  const p = ARM.plan; if (!p) return;
  const fi = Math.min(p.q.length - 1, Math.max(0, Math.floor(ARM.t * p.fps)));
  const seg = p.segments.find((s) => s.t0 <= ARM.t && ARM.t < s.t1) || p.segments[p.segments.length - 1];
  if (ARM.view && ARM.modelRobot === p.robot) {
    if (ARM.viewRadius !== p.safe_radius) { ARM.view.setSafeRadius(p.safe_radius); ARM.viewRadius = p.safe_radius; }
    ARM.view.setJoints({ ...p.fixed, ...Object.fromEntries(p.names.map((n, i) => [n, p.q[fi][i]])) });
    const hl = seg && seg.joint !== null && seg.kind !== "move" ? p.highlight[String(seg.joint)] || [] : [];
    if (JSON.stringify(hl) !== ARM.hl) { ARM.view.setHighlight(hl); ARM.hl = JSON.stringify(hl); }
  }
  $("#arm-time").value = Math.round(ARM.t / p.duration * 1000);
  $("#arm-clock").textContent = `${ARM.t.toFixed(1)} / ${p.duration.toFixed(0)} s`;
  const order = [...new Set(p.segments.filter((s) => s.joint !== null).map((s) => s.joint))];
  const jn = seg && seg.joint !== null ? `（关节 ${order.indexOf(seg.joint) + 1} / ${order.length}）` : "";
  $("#arm-seg").textContent = seg ? seg.label + jn : "";
}
function armTick(ts) {
  const dt = ARM.last ? (ts - ARM.last) / 1000 : 0; ARM.last = ts;
  const act = S.dds?.activities?.arm_excite;
  const runKey = act?.joints ? JSON.stringify([act.joints, act.scale]) : null;
  if (runKey && ARM.plan && ARM.runKey !== runKey && (JSON.stringify(act.joints) !== JSON.stringify(ARM.plan.joints) || act.scale !== ARM.plan.scale)) {
    ARM.runKey = runKey;  // once per run
    armLoadPlan({ joints: act.joints, scale: act.scale });  // the preview is not the running plan: load the running one
  }
  if (act && ARM.plan) { ARM.t = Math.min(ARM.plan.duration, act.elapsed || 0); armDraw(); }  // follow the running excitation
  else if (ARM.playing && ARM.plan) {
    ARM.t += dt * ARM.speed;
    if (ARM.t >= ARM.plan.duration) { ARM.t = ARM.plan.duration; ARM.playing = false; $("#arm-play").textContent = "▶ 播放"; }
    armDraw();
  }
  requestAnimationFrame(armTick);
}
requestAnimationFrame(armTick);
$("#arm-play").onclick = () => {
  if (!ARM.plan) return;
  if (!ARM.playing && ARM.t >= ARM.plan.duration) ARM.t = 0;
  ARM.playing = !ARM.playing; $("#arm-play").textContent = ARM.playing ? "❚❚ 暂停" : "▶ 播放";
};
$("#arm-time").addEventListener("input", (e) => { if (ARM.plan) { ARM.t = e.target.value / 1000 * ARM.plan.duration; armDraw(); } });
bindSeg($("#arm-speed"), (v) => { ARM.speed = Number(v); });
bindSeg($("#arm-scale"), () => armLoadPlan());
$("#arm-joints").addEventListener("change", () => armLoadPlan());
$("#arm-dry").addEventListener("change", armUiState);
bindSeg($("#arm-camera"), (v) => ARM.view?.view(v));
$("#arm-debug").onclick = (e) => guarded(e.currentTarget, async () => {
  if (!confirm("让 R1-A7-D 进入调试模式（释放运控服务 ai）？\n\n进入后手臂会卸力下垂，请先扶住手臂；之后需要重启机器人才能恢复正常运控。")) return;
  const r = await api("/api/calib/motion_release", { confirm: true });
  toast(r.released ? "已进入调试模式" : (r.note || "机器人已处于调试模式"), "ok");
});
$("#arm-start").onclick = (e) => guarded(e.currentTarget, async () => {
  if (!S.dds?.connected) throw new Error("请先连接");
  const p = ARM.plan; if (!p) throw new Error("动作规划未加载");
  if (!S.dds.config?.real_iface) throw new Error("未连接真机：请选择连接真机的网卡后重新连接");
  const dry = $("#arm-dry").checked;
  const checklist = Object.fromEntries($$("#arm-checklist input").map((c) => [c.dataset.ck, c.checked]));
  if (!dry) {
    if (!Object.values(checklist).every(Boolean)) throw new Error("请逐项勾选真机安全检查");
    if (!confirm(`即将让真机手臂自动运动约 ${Math.round(p.duration)} 秒（幅度 ${Math.round(p.scale * 100)}%，最大速度 ${p.max_speed} rad/s）。\n\n`
      + `⚠ 请再次确认：机器人周围 ${p.safe_radius} m 内无人、无障碍物，急停在手边并有人看护。\n运动中可随时按“停止”（保持后回到起始姿态再释放）或“急停”（原地保持后缓慢释放）。\n\n确认开始？`)) return;
  } else if (!confirm("演练：完整运行检查与计时，但不向真机发送任何命令。继续？")) return;
  const started = await api("/api/calib/arm_excite", { dry_run: dry, confirm_real: true, checklist, scale: p.scale, joints: armJointsSel(), label: "arm-excite" });
  ARM.autoRec = dry ? null : started.recording?.id || null;  // analysed automatically once saved (autoAnalyze)
  ARM.runResult = null;
  $$("#arm-checklist input").forEach((c) => { c.checked = false; });  // confirmed again next time
  toast("手臂激励开始（自动录制）", "ok"); poll();
});
$("#arm-stop").onclick = () => guarded(null, () => api("/api/dds/cmd", { cmd: "stop_activity", name: "arm_excite" }));
const ARM_REASON = { done: "完成", stop: "已停止", estop: "急停", deviation: "关节偏离过大（碰撞 / 受阻？）", limit: "关节接近限位", speed: "关节速度超限", stale: "关节数据中断", conflict: "检测到其它程序在发 rt/lowcmd", real_abort: "真机中止，仿真随之停止" };
function armRender(d) {
  const act = (d.activities || {}).arm_excite;
  const est = !!act?.estop;  // e-stopped: holding / releasing, nothing to stop any more
  $("#arm-start").hidden = !!act; $("#arm-stop").hidden = !act || est; $("#arm-estop").hidden = !act || est;
  $("#arm-progress").classList.toggle("estop", est);
  if (!act) { $("#arm-progress").textContent = ARM.lastResult || ""; return; }
  const lines = [`${est ? "⚠ 已急停 · " : ""}${act.phase || ""}${act.dry_run ? "（演练）" : ""}`, !est && act.segment ? `动作：${act.segment}` : "",
    act.total ? `进度：${act.elapsed ?? 0} / ${act.total} s` : ""];
  if (act.real_dev !== undefined) lines.push(`真机最大跟踪误差：${act.real_dev} rad`);
  if (act.real_dev_joint) lines.push(`${act.real_result === "limit" ? "接近限位" : "偏离过大"}：${act.real_dev_joint}`);
  $("#arm-progress").textContent = lines.filter(Boolean).join("\n");
}

function armNotes(n) {  // "arm excitation, scale 0.5, joints [0, 1], targets [...]" -> "50% · 2 个关节"
  const sc = /scale ([\d.]+)/.exec(n), j = /joints \[([^\]]*)\]/.exec(n);
  return [sc ? `${Math.round(Number(sc[1]) * 100)}%` : "", j ? `${j[1].split(",").filter((x) => x.trim()).length} 个关节` : ""].filter(Boolean).join(" · ");
}
async function loadRecordings() {
  // the arm excitations that ran (an aborted start leaves a recording without arm_excite.json)
  try { S.recs = (await api("/api/calib/recordings")).filter((r) => String(r.mode || "").startsWith("arm_excite_real") && r.has_arm); } catch { return; }
  $("#rec-table").innerHTML = "<tr><th>录制</th><th>机器人</th><th>内容</th><th>时长</th><th>仿真数据</th><th></th></tr>" + (S.recs.map((r) => `
    <tr><td><span class="mono">${esc(r.id.slice(0, 15).replace("_", " "))}</span></td>
      <td>${esc(robotLabel(r.robot))}</td><td>${esc(armNotes(r.notes || ""))}${r.mode === "arm_excite_real_dry" ? " · 演练" : ""}</td>
      <td>${r.duration ? Math.round(r.duration) + " s" : "—"}</td><td>${r.has_sim ? (r.sim_source === "replay" ? "回放" : "有") : "—"}</td>
      <td><span class="muted small" data-replay-progress="${esc(r.id)}"></span>
        ${r.has_real && r.mode === "arm_excite_real" ? `<button class="btn small" data-act="replay" data-id="${esc(r.id)}" title="把录到的真机命令按原时序发给校准空场景（没有运行时自动启动）并录下仿真响应">回放到仿真</button>` : ""}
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
      if (r.starting) { S.replayWait = id; toast(`正在启动校准空场景 ${r.starting}，就绪后自动回放（约 1–3 分钟）`, "ok"); }
      else toast(`开始回放到仿真（${r.sim_task}）`, "ok");
    }
    if (b.dataset.act === "analyze") {
      const rec = S.recs.find((r) => r.id === id);
      let res = null;
      if (rec.has_analysis) res = await api(`/api/calib/analysis/${encodeURIComponent(id)}`).catch(() => null);
      if (!res) { const done = busy("正在分析录制"); try { res = await api("/api/calib/analyze", { id }); } finally { done(); } }
      renderAnalysis(res); loadRecordings();
    }
  });
});

/* ---------------------------------------------------------------- analysis */
function renderAnalysis(r) {
  S.analysis = r;
  $("#ana-panel").hidden = false;
  $("#ana-id").textContent = r.id;
  $("#ana-note").textContent = r.sysid_file ? `仿真参数文件 ${r.sysid_file}` : "";
  // joints
  const j = r.joints || {};
  $("#ana-joints").innerHTML = !j.joints?.length ? "" : `<h3>验证：仿真 vs 真机（回放）（${j.duration ? j.duration + " s" : ""}）</h3>${(j.notes || []).map((n) => `<div class="muted small">⚠ ${esc(n)}</div>`).join("")}
    ${j.joints?.length ? `<div class="table-wrap"><table class="tbl" id="ana-jtable"><tr><th>关节</th><th>#</th><th>运动范围</th><th>偏差(均值)</th><th>RMS</th><th>最大</th><th>时间差 ms</th><th>相关</th><th>真机跟踪 RMS</th><th>仿真跟踪 RMS</th></tr>
      ${j.joints.map((x, k) => `<tr class="click" data-j="${k}"><td>${esc(x.name)}</td><td>${x.index}</td><td>${fmt(x.range)}</td><td class="${Math.abs(x.bias) > 0.02 ? "hi" : ""}">${fmt(x.bias, 4)}</td><td>${fmt(x.rms, 4)}</td><td>${fmt(x.max, 4)}</td><td>${fmt(x.lag_ms, 0)}</td><td>${fmt(x.corr)}</td><td>${fmt(x.track_real, 4)}</td><td>${fmt(x.track_sim, 4)}</td></tr>`).join("")}</table></div>
      <div class="muted small">偏差 = 仿真 − 真机（rad）；时间差 > 0 表示仿真滞后。点击一行查看曲线。</div>
      ${chartBox("joint", [["cmd", "命令", "--c5"], ["real", "真机", "--c1"], ["sim", "仿真", "--c4"]])}` : ""}`;
  if (j.joints?.length) { selectJoint(0); }
  renderArmFit(r);
  $("#ana-panel").scrollIntoView({ behavior: "smooth", block: "start" });
}
const ARM_P = [["delay_ms", "延迟 ms", 1], ["armature", "转子惯量 kg·m²", 4], ["viscous", "粘性 N·m·s/rad", 3], ["coulomb", "库仑 N·m", 3],
  ["static", "静摩擦 N·m", 3], ["bias", "偏置 N·m", 3], ["gravity_scale", "重力比例", 3]];
function renderArmFit(r) {  // joint identification of an arm excitation (launcher/arm_fit.py)
  const a = r.arm;
  if (!a || a.error) { $("#ana-arm").innerHTML = a?.error ? `<div class="muted small">${esc(a.error)}</div>` : ""; return; }
  const real = a.sides?.real?.joints || {}, sim = a.sides?.sim?.joints || {}, ap = a.apply || {};
  const names = Object.keys(real).length ? Object.keys(real) : Object.keys(sim);
  const row = (n) => {
    const p = real[n] || {}, s = sim[n] || {}, w = ap[n] || {};
    const note = (k) => k === "gravity_scale" && p.gravity_identified === false ? '<span class="muted small">（未辨识）</span>'
      : k === "delay_ms" && p.delay_source === "fit" ? '<span class="muted small" title="tau_est 与重建力矩不一致，延迟由模型残差确定（与粘性摩擦耦合）">（残差）</span>'
      : k === "delay_ms" && p.delay_ms < 0 ? '<span class="muted small" title="状态数据比其时间戳旧；写入仿真按 0">（按 0 写入）</span>' : "";
    return `<tr><td>${esc(n.replace("_joint", ""))}</td>${ARM_P.map(([k, , d]) => `<td>${fmt(p[k], d)}${note(k)}</td>`).join("")}
      <td>${fmt(p.r2, 3)}</td></tr>`;
  };
  $("#ana-arm").innerHTML = `<h3>手臂关节辨识（相对 URDF 刚体模型）</h3>
    <div class="muted small">${esc(a.apply_note || "")}</div>
    <div class="table-wrap"><table class="tbl"><tr><th>关节</th>${ARM_P.map(([, l]) => `<th>${l}</th>`).join("")}<th>R²</th></tr>${names.map(row).join("")}</table></div>
    ${Object.keys(ap).length ? `<div class="actions"><button class="btn" id="ana-arm-preview">预览修改</button><button class="btn primary" id="ana-arm-apply">写入仿真参数</button>
      <span class="muted small">验证：写入后对这段录制点“回放到仿真”，再分析</span></div>
      <pre class="log diff" id="ana-arm-diff" hidden></pre>` : '<div class="muted small">没有真机数据</div>'}`;
}
/* after a real arm excitation: analyse the recording, then offer to write the identified parameters */
async function autoAnalyze(id) {
  toast("激励结束，录制已保存，开始自动分析", "ok");
  loadRecordings();
  let res;
  const done = busy("正在分析录制（长录制首次约 2–3 分钟，之后有缓存）");
  try { res = await api("/api/calib/analyze", { id }); } catch (e) { done(); toast("自动分析失败：" + e.message, "err"); return; }
  done();
  renderAnalysis(res); loadRecordings();
  const a = res.arm || {}, ap = a.apply || {}, real = a.sides?.real?.joints || {};
  const box = document.createElement("div");
  box.id = "ana-auto";
  if (a.error || !Object.keys(ap).length) {
    box.className = "warn-box small";
    box.innerHTML = `<div>自动分析完成，但没有可写入的结果${a.error ? "：" + esc(a.error) : "（没有真机关节数据）"}。</div>`;
  } else {
    const r2 = Object.values(real).map((p) => p.r2).filter((v) => v !== undefined && v !== null);
    const mean = r2.length ? r2.reduce((x, y) => x + y, 0) / r2.length : null;
    const low = Object.entries(real).filter(([, p]) => p.r2 !== undefined && p.r2 < 0.3).map(([n]) => n.replace("_joint", ""));
    const rr = ARM.runResult?.real;
    const partial = rr && rr !== "done";
    box.className = "ask-box";
    box.innerHTML = `<div><b>自动分析完成：是否把辨识结果写入仿真配置 ${esc(res.sysid_file || "")}？</b></div>
      <div class="small">辨识了 ${Object.keys(ap).length} 个关节，平均 R² ${fmt(mean, 2)}${low.length ? `；拟合较差（R² < 0.3）：${esc(low.join("、"))}` : ""}。
        ${partial ? `<span class="hi">激励没有完整完成（${esc(ARM_REASON[rr] || rr)}），结果可能不完整。</span>` : ""}参数见下表；原文件会备份到录制目录，重启仿真后生效。</div>
      <div class="actions"><button class="btn primary" id="ana-auto-yes">写入配置</button><button class="btn" id="ana-auto-no">暂不写入</button></div>`;
  }
  $("#ana-arm").prepend(box);
  $("#ana-panel").scrollIntoView({ behavior: "smooth", block: "start" });
}
$("#ana-arm").addEventListener("click", (e) => {
  if (e.target.id === "ana-auto-no") { $("#ana-auto")?.remove(); toast("没有写入；之后可以在分析结果中随时写入", "ok"); }
  if (e.target.id === "ana-auto-yes") guarded(e.target, async () => {
    const r = await api("/api/calib/apply", { id: S.analysis.id, axes: ["arm"] });
    $("#ana-auto")?.remove();
    $("#ana-arm-diff").hidden = false; $("#ana-arm-diff").textContent = r.diff || "（没有变化）";
    toast(`已写入 ${r.file}，重启仿真后生效`, "ok");
  });
  if (e.target.id === "ana-arm-preview") guarded(e.target, async () => {
    const r = await api("/api/calib/apply", { id: S.analysis.id, axes: ["arm"], dry_run: true });
    $("#ana-arm-diff").hidden = false; $("#ana-arm-diff").textContent = r.diff || "（没有变化）";
  });
  if (e.target.id === "ana-arm-apply") guarded(e.target, async () => {
    if (!confirm(`把手臂关节的辨识参数写入 ${S.analysis.sysid_file}？\n（原文件会备份到录制目录；重启仿真后生效）`)) return;
    const r = await api("/api/calib/apply", { id: S.analysis.id, axes: ["arm"] });
    $("#ana-arm-diff").hidden = false; $("#ana-arm-diff").textContent = r.diff;
    toast(`已写入 ${r.file}，重启仿真后生效`, "ok");
  });
});
function selectJoint(k) {
  $$("#ana-jtable tr[data-j]").forEach((tr) => tr.classList.toggle("sel", +tr.dataset.j === k));
  drawChart("joint", S.analysis.joints.joints[k].plot);
}
$("#ana-joints").addEventListener("click", (e) => { const tr = e.target.closest("tr[data-j]"); if (tr) selectJoint(+tr.dataset.j); });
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
    // a launcher started before the Codex fields existed still answers without them: build them from the same paths
    const cj = info.json_config?.mcpServers?.["unitree-sim"];
    $("#a-codex").textContent = info.codex_cmd ?? (info.claude_cmd || "").replace("claude mcp add", "codex mcp add");
    $("#a-codex-toml").textContent = info.codex_toml ?? (cj ? `[mcp_servers.unitree-sim]\ncommand = ${JSON.stringify(cj.command)}\nargs = ${JSON.stringify(cj.args)}` : "");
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
  renderFilters(); renderTasks(); renderProfiles(); fillCalibSelects();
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

/* ====================================================================== scene pose picker (create task, step 3) */
// Top view + masks of tools/usd_task/topview.py; world (x, y) <-> image pixel: u = (x - x0) / res, v = (y1 - y) / res
const PK = { meta: null, url: "", top: null, masks: null, surf: null, layers: {}, robots: [], kinds: [],
  view: { s: 1, ox: 0, oy: 0 }, pose: null, cand: null, drag: null, hover: null };
const PK_PROBLEM = { base: "底盘碰撞", body: "身体碰撞", floor: "不在地面上", arms: "手臂两侧空间不足", reach: "台面上方有障碍，手臂会碰到" };
const pkKind = (key) => PK.meta.profiles[key]?.kind;
const pkLabel = (key) => profileLabel(key);
const pkScoreColor = (sc, ok) => !ok ? "#dc2626" : sc >= 60 ? "#16a34a" : sc >= 35 ? "#d97706" : "#6b7280";

function pkImg(src) {
  return new Promise((res, rej) => { const i = new Image(); i.onload = () => res(i); i.onerror = () => rej(new Error("无法加载 " + src)); i.src = src; });
}
function pkPixels(img) {
  const c = document.createElement("canvas"); c.width = img.width; c.height = img.height;
  const g = c.getContext("2d", { willReadFrequently: true }); g.drawImage(img, 0, 0);
  return g.getImageData(0, 0, img.width, img.height).data;
}
function pkLayer(fn) {  // overlay canvas from a per-pixel color function
  const { width: w, height: h } = PK.meta, c = document.createElement("canvas"); c.width = w; c.height = h;
  const g = c.getContext("2d"), d = g.createImageData(w, h);
  for (let i = 0; i < w * h; i++) { const col = fn(i); if (col) d.data.set(col, i * 4); }
  g.putImageData(d, 0, 0); return c;
}

async function pickOpen() {
  const usd = $("#b-usd").value.trim();
  if (!usd) throw new Error("请先在第 1 步选择场景 USD");
  const robots = $$("#b-robots input:checked").map((c) => c.value);
  if (!robots.length) throw new Error("请先在第 2 步选择机器人");
  PK.robots = robots; PK.cand = null; PK.pose = null;
  $("#pk-cands").innerHTML = ""; $("#pk-status").innerHTML = "";
  $("#pk-dialog").showModal();
  await pkLoad(usd, false);
}
async function pkLoad(usd, refresh) {
  // errors are shown in the dialog: the toasts are hidden behind the modal dialog
  try { await pkLoadInner(usd, refresh); } catch (e) {
    $("#pk-state").innerHTML = `<span class="hi">${esc(e.message)}</span>`;
    $("#pk-status").innerHTML = `<div class="r bad">${esc(e.message)}</div>`;
  }
}
async function pkLoadInner(usd, refresh) {
  PK.meta = null; pkDraw();
  $("#pk-state").textContent = "正在分析场景 …";
  let r = await api("/api/task/topview", { usd, refresh });
  while (!r.ready) {
    const j = await api(`/api/job/${r.job}/log?since=0`);
    if (!j.running) {
      if (j.returncode !== 0) throw new Error("场景分析失败（日志：/api/job/" + r.job + "/log）：" + (j.lines.filter((l) => /Error|error/.test(l)).pop() || j.lines.pop() || ""));
      r = await api("/api/task/topview", { usd });
      break;
    }
    $("#pk-state").textContent = "正在分析场景 … " + (j.lines.filter((l) => l.startsWith("[topview]")).pop() || "");
    await sleep(700);
  }
  const v = `?v=${r.key}-${Date.now()}`;
  const [top, masks, surf, occ0, occ1] = await Promise.all(["top.png", "masks.png", "surf.png", "occ0.png", "occ1.png"].map((f) => pkImg(r.url + f + v)));
  Object.assign(PK, { meta: r.meta, url: r.url, top, masks: pkPixels(masks), surf: pkPixels(surf), occ0: pkPixels(occ0), occ1: pkPixels(occ1) });
  PK.kinds = [...new Set(PK.robots.map(pkKind).filter(Boolean))];
  const m = PK.meta, n = m.width * m.height;
  PK.layers.surf = pkLayer((i) => PK.surf[i * 4] > 0 ? [60, 200, 90, 90] : null);
  PK.layers.obst = pkLayer((i) => PK.masks[i * 4 + 1] > 127 ? [240, 60, 60, 150] : PK.masks[i * 4] > 127 ? [250, 160, 40, 130] : null);
  $("#pk-state").textContent = `${m.width}×${m.height} 像素，${m.res} m/像素，分析用时 ${m.stats.seconds} s` + (n ? "" : "");
  // what the analysis wants the user to know (missing assets, no colliders, floor moved, ...; topview.warnings)
  const warns = m.warnings || [];
  $("#pk-state").title = [...(m.missing_assets?.examples || []), ...(m.visual_only?.examples || [])].join("\n");
  if (warns.length) $("#pk-state").innerHTML = esc($("#pk-state").textContent)
    + warns.map((w) => `<br><span class="hi">⚠ ${esc(w)}</span>`).join("");
  pkFit(); pkRenderCands();
  // start from the current manual pose of the form, else the best candidate
  const best = pkCands().find((c) => c.ok);
  const prev = S.pickPoses && PK.robots.map((k) => S.pickPoses[k]).find(Boolean);
  if (prev) pkSetPose(prev);  // the pose picked before
  else if (best) pkSelectCand(best.c);
  else if (m.marker) pkSetPose(m.marker);
  else pkSetPose({ x: m.origin[0] + m.width * m.res / 2, y: m.origin[1] - m.height * m.res / 2, yaw: 0 });
}

/* ---- geometry */
function pkW2S(x, y) { const m = PK.meta, v = PK.view; return [v.ox + ((x - m.origin[0]) / m.res) * v.s, v.oy + ((m.origin[1] - y) / m.res) * v.s]; }
function pkS2W(sx, sy) { const m = PK.meta, v = PK.view; return [m.origin[0] + ((sx - v.ox) / v.s) * m.res, m.origin[1] - ((sy - v.oy) / v.s) * m.res]; }
function pkPx(x, y) { const m = PK.meta; return [Math.round((x - m.origin[0]) / m.res - 0.5), Math.round((m.origin[1] - y) / m.res - 0.5)]; }
function pkRectPts(x, y, yawDeg, [[a0, a1], [b0, b1]], margin) {
  const c = Math.cos(yawDeg * Math.PI / 180), s = Math.sin(yawDeg * Math.PI / 180), out = [], st = PK.meta.res;
  for (let a = a0 - margin; a <= a1 + margin + 1e-9; a += st)
    for (let b = b0 - margin; b <= b1 + margin + 1e-9; b += st) out.push([x + c * a - s * b, y + s * a + c * b]);
  return out;
}
function pkBand(z0, z1) {  // height slab bit mask of [z0, z1] as [bits 0..23, bits 24..35]
  const A = PK.meta.arm, a = Math.max(0, Math.floor(z0 / A.slab)), b = Math.min(A.n_slabs - 1, Math.floor(z1 / A.slab));
  let lo = 0, hi = 0;
  for (let k = a; k <= b; k++) { if (k < 24) lo |= 1 << k; else hi |= 1 << (k - 24); }
  return [lo, hi];
}
function pkOcc(i) { const a = PK.occ0, b = PK.occ1; return [a[i] | (a[i + 1] << 8) | (a[i + 2] << 16), b[i] | (b[i + 1] << 8) | (b[i + 2] << 16)]; }
function pkArmRoom(x, y, yaw, dist, z) {  // same as topview.Maps.arm_room: [problems, free fraction over the surface]
  const m = PK.meta, A = m.arm, out = [], zz = z == null ? m.ref_surface_z : z;
  const zone = (rect) => {
    const pts = pkRectPts(x, y, yaw, rect, 0), idx = [];
    for (const [wx, wy] of pts) { const [u, v] = pkPx(wx, wy); if (u >= 0 && v >= 0 && u < m.width && v < m.height) idx.push((v * m.width + u) * 4); }
    return { idx, inside: idx.length / Math.max(1, pts.length) };
  };
  const side = zone([[A.x0, z == null ? dist + A.over_depth : dist - A.edge_gap], [-A.half_width, A.half_width]]);
  const [bl, bh] = pkBand(zz - A.below, zz + A.above);
  if (side.inside < 0.99 || side.idx.some((i) => { const [l, h] = pkOcc(i); return (l & bl) || (h & bh); })) out.push("arms");
  if (z == null) return [out, 1];
  const over = zone([[dist, dist + A.over_depth], [-A.over_half_width, A.over_half_width]]);
  const free = over.idx.length ? over.idx.filter((i) => {  // per pixel from the slab above its own surface (topview)
    const zp0 = PK.surf[i] / 100, zp = zp0 > 0 && zp0 <= z + A.same_level ? Math.max(zp0, z) : z;
    const [ol, oh] = pkBand((Math.floor((zp + (A.surf_eps ?? 0)) / A.slab) + 1) * A.slab, z + A.over_above), [l, h] = pkOcc(i);
    return !(l & ol) && !(h & oh);
  }).length / over.idx.length * over.inside : 0;
  if (free < A.over_free_min) out.push("reach");
  return [out, free];
}
function pkEdgeAhead(kind, x, y, yaw) {  // distance from the robot root to the first work surface straight ahead, or null
  const m = PK.meta, k = m.kinds[kind], c = Math.cos(yaw * Math.PI / 180), s = Math.sin(yaw * Math.PI / 180);
  for (let t = 0; t <= k.edge + 0.3; t += m.res) {
    let hit = 0;
    for (const b of [-0.2, -0.1, 0, 0.1, 0.2]) {
      const [u, v] = pkPx(x + c * t - s * b, y + s * t + c * b);
      if (u >= 0 && v >= 0 && u < m.width && v < m.height && PK.surf[(v * m.width + u) * 4] > 0) hit++;
    }
    if (hit >= 3) return t;
  }
  return null;
}
function pkProblems(kind, x, y, yaw, dist, z) {  // same test as tools/usd_task/topview.py Maps.problems
  const m = PK.meta, k = m.kinds[kind], out = [];
  const sample = (rect) => {
    const pts = pkRectPts(x, y, yaw, rect, m.margin); let inside = 0; const idx = [];
    for (const [wx, wy] of pts) { const [u, v] = pkPx(wx, wy); if (u >= 0 && v >= 0 && u < m.width && v < m.height) { inside++; idx.push((v * m.width + u) * 4); } }
    return { idx, inside: inside / Math.max(1, pts.length) };
  };
  const b = sample(k.base);
  if (b.inside < 0.99 || b.idx.some((i) => PK.masks[i] > 127)) out.push("base");
  if (b.inside >= 0.99 && b.idx.filter((i) => PK.masks[i + 2] > 127).length / Math.max(1, b.idx.length) < 0.9) out.push("floor");
  const t = sample(k.body);
  if (t.inside < 0.99 || t.idx.some((i) => PK.masks[i + 1] > 127)) out.push("body");
  return out.concat(pkArmRoom(x, y, yaw, dist ?? k.edge, z)[0]);
}
function pkSurfaceAhead(kind, x, y, yaw, dist) {  // median work surface height in front of the robot (m) or null
  const m = PK.meta, k = m.kinds[kind], zs = [], d = dist ?? k.edge;
  for (const [wx, wy] of pkRectPts(x, y, yaw, [[d, d + m.reach], [-0.3, 0.3]], 0)) {
    const [u, v] = pkPx(wx, wy);
    if (u >= 0 && v >= 0 && u < m.width && v < m.height) { const z = PK.surf[(v * m.width + u) * 4]; if (z > 0) zs.push(z); }
  }
  if (zs.length < 10) return null;
  zs.sort((a, b) => a - b); return zs[zs.length >> 1] / 100;
}
function pkLift(kind, z) {  // same as topview.lift_for: lift joints for work height z
  const m = PK.meta, k = m.kinds[kind], j = { ...k.joints }, L = k.lift;
  let left = z - m.ref_surface_z;
  for (let it = 0; it < 2 && L.length && Math.abs(left) > 1e-6; it++) {
    const free = L.filter(([n, lo, hi]) => lo + 1e-9 < j[n] + left / L.length && j[n] + left / L.length < hi - 1e-9);
    const T = free.length ? free : L, share = left / T.length;
    for (const [n, lo, hi] of T) { const q = Math.min(Math.max(j[n] + share, lo), hi); left -= q - j[n]; j[n] = q; }
  }
  for (const n in j) j[n] = Math.round(j[n] * 1000) / 1000;
  return { joint_pos: j, residual: Math.round(left * 1000) / 1000 };
}

/* ---- poses */
function pkPoses() {  // {robot key: {x, y, yaw, joint_pos, problems, surface_z, residual}}
  const out = {};
  for (const key of PK.robots) {
    const kind = pkKind(key); if (!kind) continue;
    if (PK.cand) {
      const p = PK.cand.poses[kind], dist = PK.meta.kinds[kind].edge + (p.back || 0);
      out[key] = { x: p.x, y: p.y, yaw: p.yaw, joint_pos: p.joint_pos, problems: p.problems || [], surface_z: PK.cand.surface_z, residual: p.residual,
        dist, arm_free: p.arm_free };
    } else if (PK.pose) {
      const { x, y, yaw } = PK.pose, edge = pkEdgeAhead(kind, x, y, yaw);
      const z = edge !== null ? pkSurfaceAhead(kind, x, y, yaw, edge) : null, dist = edge ?? PK.meta.kinds[kind].edge;
      const lift = z !== null ? pkLift(kind, z) : { joint_pos: { ...PK.meta.kinds[kind].joints }, residual: null };
      const [, arm_free] = pkArmRoom(x, y, yaw, dist, z);
      out[key] = { x, y, yaw, ...lift, problems: pkProblems(kind, x, y, yaw, dist, z), surface_z: z, dist, arm_free, edge };
    }
  }
  return out;
}
function pkCands() {
  const show = $("#pk-show-bad").checked;
  return PK.meta.candidates.map((c) => {
    const ps = PK.kinds.map((k) => c.poses[k]).filter(Boolean);
    return { c, ok: ps.length > 0 && ps.every((p) => p.ok), score: ps.length ? Math.min(...ps.map((p) => p.score)) : 0 };
  }).filter((e) => e.ok || show).sort((a, b) => (b.ok - a.ok) || (b.score - a.score));
}
function pkRenderCands() {
  const list = pkCands();
  $("#pk-cands").innerHTML = list.map(({ c, ok, score }) => {
    const what = c.type === "surface" ? `台面 ${c.surface_z.toFixed(2)} m · 进深 ${Math.round(c.coverage * 100)}%` + (c.objects ? ` · ${c.objects} 个物体` : "")
      : `开阔地面 · 周围 ${Math.max(...PK.kinds.map((k) => c.poses[k]?.clearance || 0)).toFixed(1)} m 无障碍`;
    return `<div class="pk-cand ${ok ? "" : "bad"} ${PK.cand === c ? "on" : ""}" data-id="${c.id}"><span class="num" style="background:${pkScoreColor(score, ok)}">${c.id}</span><span>${what}</span><span class="sc">${ok ? score : "不可用"}</span></div>`;
  }).join("") || '<div class="muted small">没有找到合适的站位，请在图上手动放置。</div>';
}
function pkSelectCand(c) { PK.cand = c; PK.pose = null; pkSync(); }
function pkSetPose(p) { PK.cand = null; PK.pose = { x: +(+p.x).toFixed(3), y: +(+p.y).toFixed(3), yaw: Math.round(((+p.yaw % 360) + 540) % 360 - 180) }; pkSync(); }
function pkSync() {
  const poses = pkPoses(), first = poses[PK.robots.find((k) => poses[k])];
  if (first && document.activeElement?.closest?.("#pk-dialog .row3") == null) {
    $("#pk-x").value = first.x; $("#pk-y").value = first.y; $("#pk-yaw").value = first.yaw;
  }
  $("#pk-status").innerHTML = PK.robots.map((key) => {
    const p = poses[key]; if (!p) return `<div class="r bad">${esc(pkLabel(key))}：场景分析中没有该机器人</div>`;
    const ok = !p.problems.length;
    const lift = Object.entries(p.joint_pos || {}).map(([j, q]) => `${j} ${q}`).join("，");
    let h = p.surface_z != null ? `前方台面 ${p.surface_z.toFixed(2)} m，距台面边缘 ${p.dist.toFixed(2)} m` : "前方没有工作台面";
    if (p.surface_z != null && p.arm_free != null) h += `，台面上方 ${Math.round(p.arm_free * 100)}% 空闲`;
    if (p.residual != null && Math.abs(p.residual) > 0.05) h += `（超出升降范围 ${p.residual > 0 ? "偏高" : "偏低"} ${Math.abs(p.residual * 100).toFixed(0)} cm）`;
    return `<div class="r ${ok ? "ok" : "bad"}"><b>${esc(pkLabel(key))}</b> ${ok ? "✔ 可用" : "✘ " + p.problems.map((q) => PK_PROBLEM[q] || q).join("、")}
      <div class="muted">位置 (${p.x.toFixed(2)}, ${p.y.toFixed(2)})，朝向 ${p.yaw}° · ${h}${lift ? "<br>升降：" + esc(lift) : ""}</div></div>`;
  }).join("");
  pkRenderCands(); pkDraw();
}

/* ---- view */
function pkFit() {
  const c = $("#pk-canvas"), m = PK.meta; if (!m) return;
  const W = c.clientWidth, H = c.clientHeight, s = Math.min(W / m.width, H / m.height) * 0.96;
  PK.view = { s, ox: (W - m.width * s) / 2, oy: (H - m.height * s) / 2 }; pkDraw();
}
function pkDraw() {
  const c = $("#pk-canvas"), dpr = window.devicePixelRatio || 1, W = c.clientWidth, H = c.clientHeight;
  if (c.width !== Math.round(W * dpr) || c.height !== Math.round(H * dpr)) { c.width = Math.round(W * dpr); c.height = Math.round(H * dpr); }
  const g = c.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
  const m = PK.meta; if (!m) return;
  const v = PK.view;
  g.save(); g.translate(v.ox, v.oy); g.scale(v.s, v.s); g.imageSmoothingEnabled = v.s < 2;
  g.drawImage(PK.top, 0, 0);
  if ($("#pk-show-surf").checked) g.drawImage(PK.layers.surf, 0, 0);
  if ($("#pk-show-obst").checked) g.drawImage(PK.layers.obst, 0, 0);
  g.restore();
  const arrow = (x, y, yaw, len, col, w) => {
    const [sx, sy] = pkW2S(x, y), a = yaw * Math.PI / 180, ex = sx + Math.cos(a) * len, ey = sy - Math.sin(a) * len;
    g.strokeStyle = col; g.lineWidth = w; g.beginPath(); g.moveTo(sx, sy); g.lineTo(ex, ey);
    const h = Math.max(5, len * 0.35);
    for (const d of [2.6, -2.6]) { g.moveTo(ex, ey); g.lineTo(ex + Math.cos(a + d) * h, ey - Math.sin(a + d) * h); }
    g.stroke();
  };
  if (m.marker) { const [sx, sy] = pkW2S(m.marker.x, m.marker.y); g.fillStyle = "#f59e0b"; g.font = "bold 12px sans-serif"; g.fillText("RobotBase", sx + 6, sy - 6); arrow(m.marker.x, m.marker.y, m.marker.yaw, 18, "#f59e0b", 2); }
  // candidates (at the pose of the first selected robot)
  const k0 = pkKind(PK.robots[0]);
  for (const { c, ok, score } of pkCands()) {
    const p = c.poses[k0] || Object.values(c.poses)[0], [sx, sy] = pkW2S(p.x, p.y), col = pkScoreColor(score, ok);
    if (c === PK.cand) continue;
    arrow(p.x, p.y, p.yaw, 16, col, 2);
    g.fillStyle = col; g.beginPath(); g.arc(sx, sy, 9, 0, 7); g.fill();
    g.fillStyle = "#fff"; g.font = "bold 11px sans-serif"; g.textAlign = "center"; g.textBaseline = "middle"; g.fillText(c.id, sx, sy);
    g.textAlign = "start"; g.textBaseline = "alphabetic";
  }
  // footprints of the current pose: base (filled) + upper body (dashed), per robot kind
  const poses = pkPoses(), drawn = new Set();
  for (const key of PK.robots) {
    const p = poses[key], kind = pkKind(key); if (!p || drawn.has(kind)) continue; drawn.add(kind);
    const k = m.kinds[kind], ok = !p.problems.length, col = ok ? "#22c55e" : "#ef4444";
    const rect = ([[a0, a1], [b0, b1]]) => {
      const c = Math.cos(p.yaw * Math.PI / 180), s = Math.sin(p.yaw * Math.PI / 180);
      g.beginPath();
      [[a0, b0], [a1, b0], [a1, b1], [a0, b1]].forEach(([a, b], i) => { const [sx, sy] = pkW2S(p.x + c * a - s * b, p.y + s * a + c * b); i ? g.lineTo(sx, sy) : g.moveTo(sx, sy); });
      g.closePath();
    };
    rect(k.base); g.fillStyle = ok ? "rgba(34,197,94,.25)" : "rgba(239,68,68,.3)"; g.fill(); g.strokeStyle = col; g.lineWidth = 2; g.setLineDash([]); g.stroke();
    rect(k.body); g.setLineDash([4, 3]); g.lineWidth = 1.5; g.stroke(); g.setLineDash([]);
    // arm room: beside the arms (orange) and over the work surface (cyan)
    const A = m.arm, armBad = p.problems.includes("arms"), reachBad = p.problems.includes("reach");
    rect([[A.x0, p.surface_z == null ? p.dist + A.over_depth : p.dist - A.edge_gap], [-A.half_width, A.half_width]]);
    g.setLineDash([2, 3]); g.lineWidth = 1.5; g.strokeStyle = armBad ? "#ef4444" : "#f59e0b"; g.stroke();
    if (p.surface_z != null) { rect([[p.dist, p.dist + A.over_depth], [-A.over_half_width, A.over_half_width]]); g.strokeStyle = reachBad ? "#ef4444" : "#38bdf8"; g.stroke(); }
    g.setLineDash([]); g.strokeStyle = col;
    arrow(p.x, p.y, p.yaw, Math.max(24, 0.7 / m.res * v.s), col, 3);
  }
}

/* ---- interaction */
function pkHitCand(sx, sy) {
  const k0 = pkKind(PK.robots[0]);
  for (const { c } of pkCands()) { const p = c.poses[k0] || Object.values(c.poses)[0], [x, y] = pkW2S(p.x, p.y); if (Math.hypot(x - sx, y - sy) <= 11) return c; }
  return null;
}
(() => {
  const cv = $("#pk-canvas");
  const pos = (e) => { const r = cv.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
  cv.addEventListener("contextmenu", (e) => e.preventDefault());
  cv.addEventListener("pointerdown", (e) => {
    if (!PK.meta) return;
    const [sx, sy] = pos(e); cv.setPointerCapture(e.pointerId);
    if (e.button !== 0 || e.shiftKey) { PK.drag = { mode: "pan", sx, sy, ox: PK.view.ox, oy: PK.view.oy }; return; }
    const c = pkHitCand(sx, sy);
    if (c) { pkSelectCand(c); PK.drag = null; return; }
    const [x, y] = pkS2W(sx, sy), yaw = PK.cand ? PK.cand.poses[pkKind(PK.robots[0])]?.yaw ?? 0 : PK.pose?.yaw ?? 0;
    pkSetPose({ x, y, yaw }); PK.drag = { mode: "pose", sx, sy, x, y };
  });
  cv.addEventListener("pointermove", (e) => {
    const d = PK.drag; if (!d) return;
    const [sx, sy] = pos(e);
    if (d.mode === "pan") { PK.view.ox = d.ox + sx - d.sx; PK.view.oy = d.oy + sy - d.sy; pkDraw(); }
    else if (Math.hypot(sx - d.sx, sy - d.sy) > 6) pkSetPose({ x: d.x, y: d.y, yaw: Math.atan2(-(sy - d.sy), sx - d.sx) * 180 / Math.PI });
  });
  cv.addEventListener("pointerup", () => { PK.drag = null; });
  cv.addEventListener("wheel", (e) => {
    if (!PK.meta) return; e.preventDefault();
    const [sx, sy] = pos(e), f = e.deltaY < 0 ? 1.18 : 1 / 1.18, v = PK.view;
    const s = Math.min(Math.max(v.s * f, 0.05), 40), r = s / v.s;
    PK.view = { s, ox: sx - (sx - v.ox) * r, oy: sy - (sy - v.oy) * r }; pkDraw();
  }, { passive: false });
  $("#pk-dialog").addEventListener("keydown", (e) => {
    if (!PK.meta || e.target.closest("input") || !/^[qe]$/i.test(e.key)) return;
    const p = pkPoses()[PK.robots[0]]; if (!p) return;
    pkSetPose({ x: p.x, y: p.y, yaw: p.yaw + (e.key.toLowerCase() === "q" ? 15 : -15) });
  });
  ["#pk-x", "#pk-y", "#pk-yaw"].forEach((s) => $(s).addEventListener("change", () => pkSetPose({ x: $("#pk-x").value, y: $("#pk-y").value, yaw: $("#pk-yaw").value })));
  ["#pk-show-surf", "#pk-show-obst"].forEach((s) => $(s).addEventListener("change", pkDraw));
  $("#pk-show-bad").addEventListener("change", () => { pkRenderCands(); pkDraw(); });
  $("#pk-cands").addEventListener("click", (e) => { const el = e.target.closest("[data-id]"); if (el) pkSelectCand(PK.meta.candidates.find((c) => c.id === +el.dataset.id)); });
  $("#pk-fit").onclick = pkFit;
  window.addEventListener("resize", () => { if ($("#pk-dialog").open) pkDraw(); });
  $("#pk-close").onclick = $("#pk-cancel").onclick = () => $("#pk-dialog").close();
  $("#pk-refresh").onclick = (e) => { $("#pk-status").innerHTML = ""; guarded(e.currentTarget, () => pkLoad($("#b-usd").value.trim(), true)); };
  $("#pk-ok").onclick = () => {
    const poses = pkPoses(), keys = Object.keys(poses);
    if (!keys.length) { toast("请先在图上放置机器人或选择推荐站位", "err"); return; }
    const bad = keys.filter((k) => poses[k].problems.length);
    if (bad.length && !confirm(`${bad.map(pkLabel).join("、")} 的位姿有碰撞或不在地面上，仍然使用？`)) return;
    S.pickPoses = Object.fromEntries(keys.map((k) => [k, { x: poses[k].x, y: poses[k].y, yaw: poses[k].yaw, joint_pos: poses[k].joint_pos }]));
    S.pickInfo = (PK.cand ? `已选择推荐站位 #${PK.cand.id}` : "已在场景中选择位姿") +
      (keys.some((k) => poses[k].surface_z != null) ? "（升降柱按前方台面高度设置）" : "");
    $("#pk-dialog").close();
    pickNote();
  };
  $("#pk-dialog").addEventListener("close", poseModeSync);  // cancelled without a pick: back to automatic
  $("#b-usd").addEventListener("input", () => { S.pickPoses = null; poseModeSync(); });  // poses belong to a scene
})();
