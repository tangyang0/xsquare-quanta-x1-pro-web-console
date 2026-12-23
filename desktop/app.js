"use strict";
const $ = (id) => document.getElementById(id);
let token = "",
  side = 1,
  focusCam = 0,
  state = {},
  timer,
  waiting = false,
  pending = false;
const names = ["正面相机", "左腕相机", "右腕相机"];
const cameras = names.map((name, i) => {
  const view = document.createElement("div");
  view.className = "view offline" + (i ? "" : " main");
  view.innerHTML = '<img alt="' + name + '"><span>' + name + "</span>";
  view.tabIndex = 0;
  view.setAttribute("role", "button");
  view.setAttribute("aria-label", "切换到" + name);
  view.onkeydown = (e) => {
    if (e.key === "Enter" || e.key === " ") {
      e.preventDefault();
      view.click();
    }
  };
  view.onclick = () => {
    focusCam = i;
    $("snap").disabled = !state.cams?.[i];
    cameras.forEach((v, k) => v.classList.toggle("main", k === i));
  };
  $("views").append(view);
  return view;
});
const rows = Array.from({ length: 6 }, (_, i) => {
  const row = document.createElement("div");
  row.className = "joint";
  row.innerHTML =
    "<span>J" +
    (i + 1) +
    '</span><div class="track"><b></b></div><output>—</output><button data-move>−</button><button data-move>+</button>';
  row.querySelectorAll("button").forEach((b, j) => {
    b.setAttribute("aria-label", "J" + (i + 1) + (j ? " 增加" : " 减少"));
    b.onclick = () => {
      const d = (j ? 1 : -1) * parseFloat($("step").value);
      move(
        "step",
        "J" + (i + 1) + " " + (d > 0 ? "+" : "") + d + "°，停在新位置",
        d,
        i + 1,
      );
    };
  });
  $("joints").append(row);
  return row;
});
function toast(msg, kind = "") {
  $("toast").className = kind;
  $("toast").textContent = msg;
  $("toast").hidden = false;
  clearTimeout(timer);
  if (kind === "running") return;
  timer = setTimeout(() => ($("toast").hidden = true), 4500);
}
async function api(op, job) {
  const r = await fetch("/api", {
    method: "POST",
    headers: { "Content-Type": "application/json", "X-Session": token },
    body: JSON.stringify({ op, job }),
    signal: AbortSignal.timeout(
      op === "move" ? 150000 : op === "check" ? 40000 : 22000,
    ),
  });
  const result = await r.json();
  if (!r.ok)
    throw Object.assign(Error(result.error || "请求未确认"), {
      rejected: r.status === 409,
    });
  return result;
}
function confirmJob(title, msg, fn) {
  $("heading").textContent = title;
  $("message").textContent = msg;
  $("dialog").showModal();
  $("yes").onclick = async () => {
    $("dialog").close();
    try {
      await fn();
    } catch (e) {
      toast(e.message);
    }
  };
}
$("no").onclick = () => $("dialog").close();
function move(kind, text, value, joint) {
  const job = { kind, side: side ? "right" : "left", value, joint };
  confirmJob(
    (side ? "右臂" : "左臂") + " · " + text,
    "请确认运动范围内无人、无障碍，现场有人看护物理急停。动作完成后将释放 SDK 控制权。",
    async () => {
      pending = true;
      render();
      try {
        toast("执行中…", "running");
        const result = await api("move", job);
        toast(result.message || "执行结果未确认", result.status || "unknown");
      } catch (e) {
        toast(
          e.rejected
            ? "执行失败 · " + e.message
            : "执行结果未确认，请检查连接和设备位置",
          e.rejected ? "failed" : "unknown",
        );
      } finally {
        pending = false;
      }
    },
  );
}
const opening = $("opening"),
  target = $("target");
let targetEdited = false;
opening.oninput = () => {
  targetEdited = true;
  target.value = opening.valueAsNumber.toFixed(3);
};
target.oninput = () => {
  targetEdited = true;
  if (target.validity.valid) opening.value = target.value;
};
$("set").onclick = () => {
  if (!$("target").reportValidity()) return;
  const v = Number($("target").value);
  move("grip", "夹爪目标 " + v + " rad", v);
};
$("zero").onclick = () => move("zero", "J1–J6 回到 0°，另一臂和夹爪保持不变");
$("claim").onclick = async () => {
  if (token) {
    await stop("release");
    return;
  }
  confirmJob(
    "开启网页控制",
    "此页将独占网页操作席位。开启本身不会移动机械臂。切换标签页或断开连接将退出控制。",
    async () => {
      token = (await api("claim")).token;
    },
  );
};
async function stop(op) {
  $("diagnosis").close();
  $("dialog").close();
  try {
    await api(op);
    toast(op === "estop" ? "SDK 已确认急停请求" : "网页控制已退出");
  } catch (e) {
    toast("请求未确认，请检查现场 · " + e.message);
  } finally {
    token = "";
    render();
  }
}
$("stop").onclick = () => stop("stop");
$("estop").onclick = $("dialogStop").onclick = () => stop("estop");
window.addEventListener("keydown", (e) => {
  if (e.key === "Escape" && !e.repeat) {
    if ($("diagnosis").open && !state.busy && !pending) return;
    e.preventDefault();
    stop("stop");
  }
});
document.addEventListener("visibilitychange", () => {
  if (document.hidden && token) stop("release");
});
setInterval(async () => {
  if (token && !waiting) {
    waiting = true;
    try {
      await api("ping");
    } catch (e) {
      token = "";
      toast("控制连接中断");
    } finally {
      waiting = false;
    }
  }
}, 1000);
const diag = $("diagnosis"),
  report = $("report");
$("diagClose").onclick = () => diag.close();
$("diagStop").onclick = () => stop("stop");
$("diagEStop").onclick = () => stop("estop");
function showReport(r) {
  report.replaceChildren();
  function add(tag, text, cls = "") {
    const el = document.createElement(tag);
    el.className = cls;
    el.textContent = text;
    report.append(el);
    return el;
  }
  function row(label, value) {
    const line = add("div", "", "diagRow");
    for (const text of [label, value]) {
      const span = document.createElement("span");
      span.textContent = text;
      line.append(span);
    }
  }
  const labels = {
    left_arm: "左臂",
    right_arm: "右臂",
    left_gripper: "左夹爪",
    right_gripper: "右夹爪",
    front: "正面",
    left: "左腕",
    right: "右腕",
    depth: "深度",
    left_arm_joint: "左臂关节",
    right_arm_joint: "右臂关节",
    safety: "安全控制器",
  };
  const level = r.issues.length ? "warn" : r.notices.length ? "info" : "ok";
  add(
    "strong",
    (r.issues.length ? r.issues.length + " 项待核查" : "未发现阻塞项") +
      " · " +
      r.notices.length +
      " 条提示",
    "summary " + level,
  );
  add("p", r.sampled + " · 只读采样 · " + r.version, "sub");
  for (const [items, cls] of [
    [r.issues, "warn"],
    [r.notices, "info"],
  ]) {
    for (const item of items)
      add(
        "p",
        item.replace(/^[a-z_]+/, (key) => labels[key] || key),
        cls,
      );
  }
  const codes = (v) =>
    Array.isArray(v) && v.length === 0 ? "无" : (JSON.stringify(v) ?? "未知");
  add("h3", "运行与安全");
  row("工作模式", r.mode + " · 左臂 " + r.states[0] + " / 右臂 " + r.states[1]);
  row("控制权", r.occupied ? "已占用" : "空闲");
  row("运动开关", r.enabled ? "已开启" : "已关闭");
  row("急停", r.estop === false ? "未触发" : r.estop ? "已触发" : "未知");
  row("全局告警", codes(r.faults));
  row("活动错误码", codes(r.active_errors));
  row(
    "MoveIt 当前姿态",
    r.service === true
      ? "检查通过"
      : r.service === false
        ? "未通过"
        : "服务不可用",
  );
  add("h3", "双臂与夹爪");
  for (const side of ["left", "right"]) {
    const [q, g] = r.arms[side],
      label = side === "left" ? "左" : "右";
    row(
      label + "臂 J1–J6",
      q.map((x) => ((x * 180) / Math.PI).toFixed(2) + "°").join("  "),
    );
    row(label + "夹爪", g.toFixed(5) + " rad");
  }
  if (r.spacing_mm != null) row("基座间距", r.spacing_mm.toFixed(1) + " mm");
  if (r.tool_xyz)
    row(
      "工具偏移 XYZ",
      r.tool_xyz.map((x) => (x * 1000).toFixed(2)).join(" / ") + " mm",
    );
  add("h3", "相机反馈");
  for (const k of ["front", "left", "right", "depth"])
    row(labels[k], r.frames.includes(k) ? "已收到新帧" : "未收到新帧");
  add("h3", "电机与组件");
  for (const k of ["left_arm", "right_arm", "left_gripper", "right_gripper"]) {
    const m = r.motors[k],
      u = r.units[k];
    row(
      labels[k],
      "SDK " +
        (r.components[k] ?? "未知") +
        " · " +
        (m ? "电机级别 " + m[0] + "，错误码 " + m[1].join("/") : "无电机反馈") +
        " · " +
        (u ? "单元状态 " + u[0] + "，错误数 " + u[1] : "无单元反馈"),
    );
  }
  add("h3", "控制器");
  for (const [k, v] of Object.entries(r.controllers))
    row(labels[k] || k, v ?? "未发现");
  add("p", "检查结果仅代表采样时刻，无法判断人员或临时障碍物的位置。", "sub");
}
$("check").onclick = $("retry").onclick = async () => {
  if (!diag.open) diag.showModal();
  if ($("retry").disabled) return;
  $("retry").disabled = true;
  report.textContent = "正在读取设备、关节和相机反馈…";
  report.scrollTop = 0;
  try {
    showReport(await api("check"));
  } catch (e) {
    report.textContent = "诊断未完成 · " + e.message;
  } finally {
    $("retry").disabled = false;
  }
};
async function fullscreen(el) {
  try {
    if (document.fullscreenElement === el) await document.exitFullscreen();
    else if (el.requestFullscreen) await el.requestFullscreen();
    else toast("此浏览器不支持全屏");
  } catch (e) {
    toast(e.message);
  }
}
$("workspace").onclick = () => fullscreen(document.documentElement);
$("expand").onclick = () => fullscreen(cameras[focusCam]);
document.addEventListener("fullscreenchange", () => {
  $("workspace").textContent = document.fullscreenElement
    ? "退出全屏"
    : "控制台全屏";
});
$("snap").onclick = () => {
  const a = document.createElement("a");
  a.href = "/" + focusCam;
  a.download = names[focusCam] + "-" + Date.now() + ".jpg";
  a.click();
};
function selectSide(index) {
  if (side === index) return;
  side = index;
  targetEdited = false;
  target.value = "";
  opening.value = "0";
  render();
}
$("left").onclick = () => selectSide(0);
$("right").onclick = () => selectSide(1);
function render() {
  const s = state.status,
    q = state.q,
    connected = s && q;
  const mine = !!token && state.mine;
  $("net").textContent = !connected
    ? "连接中断"
    : s.estop
      ? "已急停"
      : s.faults.length
        ? "设备告警"
        : "在线";
  $("net").className = connected && !s.estop && !s.faults.length ? "ok" : "";
  $("info").textContent = s
    ? s.version +
      "　 /　" +
      (s.busy ? "控制权占用" : s.mode === "idle" ? "空闲" : s.mode)
    : "等待设备反馈";
  $("claim").textContent = mine
    ? "退出控制"
    : state.claimed
      ? "控制中"
      : "开启控制";
  $("claim").disabled =
    !mine && !!(state.claimed || state.reason || !connected);
  $("mode").textContent =
    state.busy || pending ? "执行中" : mine ? "已解锁" : "只读";
  $("count").textContent = (state.cams || []).filter(Boolean).length + " / 3";
  $("snap").disabled = !state.cams?.[focusCam];
  $("expand").disabled = !!state.busy || mine || !state.cams?.[focusCam];
  $("expand").title = mine ? "请先退出控制以保持急停可见" : "放大当前相机";
  $("clock").textContent = new Date().toLocaleTimeString("zh-CN", {
    hour12: false,
  });
  $("left").classList.toggle("on", !side);
  $("right").classList.toggle("on", !!side);
  $("zero").textContent = side ? "右臂回零" : "左臂回零";
  $("tcp").innerHTML = ["X", "Y", "Z"]
    .map(
      (k, i) =>
        "<div>TCP " +
        k +
        " · mm<b>" +
        (q ? state.tcp[side][i].toFixed(1) : "—") +
        "</b></div>",
    )
    .join("");
  rows.forEach((r, i) => {
    const angle = q ? (q[side * 6 + i] * 180) / Math.PI : 0;
    r.querySelector("output").textContent = q ? angle.toFixed(2) + "°" : "—";
    r.querySelector("b").style.left =
      Math.max(0, Math.min(100, 50 + angle / 3.6)) + "%";
  });
  if (
    !targetEdited &&
    q &&
    document.activeElement !== target &&
    document.activeElement !== opening
  ) {
    const actual = q[12 + side];
    opening.value = actual;
    target.value =
      actual > Number(opening.max) ? "" : opening.valueAsNumber.toFixed(3);
  }
  $("gap").textContent = q ? q[12 + side].toFixed(4) + " rad" : "—";
  $("percent").textContent = q
    ? Math.max(0, (q[12 + side] / 1.526) * 100).toFixed(1) + "%"
    : "";
  document
    .querySelectorAll("[data-move]")
    .forEach(
      (b) =>
        (b.disabled =
          !mine || !!state.reason || state.busy || pending || !connected),
    );
  $("hint").textContent = state.busy
    ? "动作执行中 · Esc 请求停止"
    : state.reason || "0 闭合 · 上限 0.31 rad · 点击设定后确认";
  const log = state.history?.join("\n") || "暂无操作";
  if ($("history").textContent !== log) $("history").textContent = log;
  cameras.forEach((v, i) => {
    if (!state.cams?.[i]) v.classList.add("offline");
  });
}
async function update() {
  try {
    const r = await fetch("/state", {
      headers: { "X-Session": token },
      signal: AbortSignal.timeout(1800),
    });
    state = await r.json();
  } catch {
    state = { reason: "本地服务连接中断" };
    token = "";
  }
  render();
  setTimeout(update, 400);
}
update();
cameras.forEach((view, i) => {
  const img = view.querySelector("img");
  function load() {
    if (document.hidden || !state.cams?.[i]) return setTimeout(load, 300);
    img.src = "/" + i + "?t=" + Date.now();
  }
  img.onload = () => {
    view.classList.toggle("offline", !state.cams?.[i]);
    setTimeout(load, 130);
  };
  img.onerror = () => {
    view.classList.add("offline");
    setTimeout(load, 500);
  };
  load();
});
