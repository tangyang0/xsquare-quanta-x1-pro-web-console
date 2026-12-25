"use strict";
const $ = (id) => document.getElementById(id);
let token = "",
  side = 1,
  focusCam = 0,
  state = {},
  timer,
  owner = null,
  pending = false;
const { deg } = window.armAngles;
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
const sliderBounds = (lo, hi) => [
  Math.ceil((lo * 1800) / Math.PI) / 10,
  Math.floor((hi * 1800) / Math.PI) / 10,
];
const rows = Array.from({ length: 6 }, (_, i) => {
  const row = document.createElement("div");
  row.className = "joint";
  row.innerHTML =
    "<span>J" +
    (i + 1) +
    '</span><div class="angleTrack"><input class="track" type="range" step="0.1" data-move disabled><div class="ends"><span></span><span></span></div></div><output>—</output><button data-move>−</button><button data-move>+</button>';
  const slider = row.querySelector("input");
  slider.setAttribute("aria-label", "J" + (i + 1) + " 目标角度");
  if (i === 0)
    slider.title = "向内转动可能靠近主相机立柱，滑块范围仅表示单轴限位";
  slider.oninput = () => {
    row.classList.add("preview");
    row.querySelector("output").textContent =
      slider.valueAsNumber.toFixed(1) + "°";
  };
  slider.onpointercancel = () => row.classList.remove("preview");
  slider.onchange = () => {
    row.classList.remove("preview");
    if (!slider.disabled)
      move(
        "angle",
        "J" + (i + 1) + " 目标 " + slider.value + "°",
        slider.valueAsNumber,
        i + 1,
      );
  };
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
["X", "Y", "Z", "RX", "RY", "RZ"].forEach((axis, i) => {
  const row = document.createElement("div");
  row.className = "joint jog";
  const rotation = i >= 3;
  row.classList.toggle("translation", !rotation);
  const unit = rotation ? "°" : " mm";
  const label = rotation ? "绕 " + axis[1] + " 轴旋转" : "沿 " + axis + " 轴平移";
  const presets = rotation ? [0.5, 1, 2] : [1, 2, 5];
  row.innerHTML = `<b>${axis}</b><span>${rotation ? "旋转" : "平移"}</span>
    <label class="jogStep"><input type="number" inputmode="decimal" required
      min="0.1" step="any" value="${presets[0]}" list="steps-${axis}"
      aria-label="${axis} 步长" title="自定义步长，最小 0.1${unit}">
      <datalist id="steps-${axis}">${presets.map(v => `<option value="${v}"></option>`).join("")}</datalist>
      <span>${unit}</span></label>
    <button data-move disabled>−</button><button data-move disabled>+</button>`;
  const step = row.querySelector("input");
  row.querySelectorAll("button").forEach((button, k) => {
    const direction = rotation ? (k ? "正向" : "负向") : ["后前", "右左", "下上"][i][k];
    if (!rotation) button.textContent = direction;
    button.setAttribute("aria-label", axis + " " + direction);
    button.onclick = () => {
      if (!step.validity.valid) return toast("请输入至少 0.1" + unit + " 的步长");
      const value = (k ? 1 : -1) * step.valueAsNumber;
      const hold = rotation ? "保持末端位置" : "保持末端姿态";
      move("tcp", label + (rotation ? "" : " · 向" + direction) + " " + (k ? "+" : "") +
        value + unit + "，" + hold, value, axis);
    };
  });
  $("joints").append(row);
});
function switchMode(tcp) {
  $("joints").classList.toggle("tcpMode", tcp);
  $("step").hidden = tcp;
  $("stepLabel").textContent = tcp ? "平移 / 旋转" : "步长";
  for (const [id, selected] of [["tcpMode", tcp], ["jointMode", !tcp]]) {
    $(id).classList.toggle("on", selected);
    $(id).setAttribute("aria-pressed", String(selected));
  }
  rows.forEach(row => row.classList.remove("preview"));
  render();
}
$("jointMode").onclick = () => switchMode(false);
$("tcpMode").onclick = () => switchMode(true);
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
  const job = {
    kind,
    side: kind === "zero" ? "both" : side ? "right" : "left",
    value,
    ...(kind === "tcp" ? { axis: joint } : { joint }),
  };
  confirmJob(
    (kind === "zero" ? "双臂" : side ? "右臂" : "左臂") + " · " + text,
    (state.environmentCount === 0 ? "自碰撞检查不包含周围物体，请确认运动间隙。\n" : "") +
      "请确认运动范围内无人、无障碍，现场有人看护物理急停。切换标签页仍保持接管，离开设备前请退出控制。",
    async () => {
      pending = true;
      render();
      try {
        toast("准备连接…", "running");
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
const fullStroke = 1.526;
const normalized = (angle) => Math.max(0, Math.min(1, angle / fullStroke));
const displayOpening = (angle) => normalized(angle).toFixed(3);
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
  move("opening", "夹爪开度 " + v, v);
};
$("zero").onclick = () =>
  move("zero", "先左臂后右臂，全部关节回到 0°，夹爪保持不变");
function disconnect() {
  const socket = owner;
  owner = null;
  token = "";
  state.mine = false;
  if (socket) socket.close();
}
$("claim").onclick = async () => {
  if (owner) {
    if (token) await stop("release");
    else {
      disconnect();
      render();
    }
    return;
  }
  const socket = new WebSocket(
    (location.protocol === "https:" ? "wss://" : "ws://") +
      location.host +
      "/control",
  );
  owner = socket;
  render();
  socket.onopen = () => {
    if (owner === socket) socket.send("claim");
  };
  socket.onmessage = (event) => {
    if (owner !== socket) return;
    const reply = JSON.parse(event.data);
    if (!reply.token) {
      disconnect();
      toast(reply.error || "接管未确认");
      render();
      return;
    }
    token = reply.token;
    state.mine = true;
    state.retained = false;
    render();
    toast("正在申请控制权…");
  };
  socket.onclose = () => {
    if (owner !== socket) return;
    disconnect();
    render();
    toast("控制连接已关闭，已回到只读模式");
  };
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
    disconnect();
    render();
  }
}
$("recover").onclick = () => {
  confirmJob(
    "整机使能 / 恢复",
    "确认现场已排除急停原因。恢复只解除原厂急停状态，不会自动移动、回零或恢复之前的动作。",
    async () => {
      try {
        await api("recover");
        toast("急停恢复请求已完成，请等待状态更新");
      } catch (e) {
        toast("急停恢复失败 · " + e.message, "failed");
      }
    },
  );
};
$("stop").onclick = () => stop("stop");
$("estop").onclick = $("dialogStop").onclick = () => stop("estop");
window.addEventListener("keydown", (e) => {
  if (e.key === "Escape" && !e.repeat) {
    if ($("diagnosis").open && !state.busy && !pending) return;
    e.preventDefault();
    stop("stop");
  }
});
// Background tabs keep their existing socket. Closing the document releases it.
window.addEventListener("pagehide", disconnect);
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
  const summary = r.issues.length
    ? r.issues.length + " 项设备状态待核查"
    : "设备状态未见异常";
  add("strong", summary, "summary " + (r.issues.length ? "warn" : "ok"));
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
  add("h3", "运动检查");
  if (state.environmentCount === 0) row("检查范围", "仅机器人自身及双臂之间，不含环境障碍物");
  row(
    "当前姿态",
    r.service === true
      ? "通过"
      : r.service === false
        ? "未通过"
        : "检查服务不可用",
  );
  if (r.service !== true)
    add(
      "p",
      r.service === false
        ? "当前姿态未通过模型检查。请核对关节反馈和障碍物间隙。"
        : "未能连接机器人上的碰撞检查程序。",
      "warn",
    );
  add("h3", "运行与安全");
  row("工作模式", r.mode + " · 左臂 " + r.states[0] + " / 右臂 " + r.states[1]);
  row("控制权", r.occupied ? "已占用" : "空闲");
  row("运动开关", r.enabled ? "已开启" : "已关闭");
  row("急停", r.estop === false ? "未触发" : r.estop ? "已触发" : "未知");
  row("全局告警", codes(r.faults));
  row("活动错误码", codes(r.active_errors));
  add("h3", "双臂与夹爪");
  for (const side of ["left", "right"]) {
    const [q, g] = r.arms[side],
      label = side === "left" ? "左" : "右";
    row(label + "臂 J1–J6", q.map((x) => deg(x).toFixed(2) + "°").join("  "));
    row(label + "夹爪开度", displayOpening(g));
  }
  if (r.spacing_mm != null) row("基座间距", r.spacing_mm.toFixed(1) + " mm");
  if (r.tool_xyz)
    row(
      "工具偏移 XYZ",
      r.tool_xyz.map((x) => (x * 1000).toFixed(2)).join(" / ") + " mm",
    );
  if (r.modelLimits && state.limits) {
    add("h3", "关节范围 · 网页可设 / 原厂模型");
    const values = r.modelLimits.map((arm, k) =>
      arm.map(([low, high], i) => {
        const [lo, hi] = state.limits[k];
        return (
          sliderBounds(lo[i], hi[i])
            .map((x) => x + "°")
            .join(" 至 ") +
          "　/　" +
          [low, high].map((x) => Number(deg(x).toFixed(2)) + "°").join(" 至 ")
        );
      }),
    );
    values[0].forEach((v, i) => {
      if (v === values[1][i]) row("双臂 J" + (i + 1), v);
      else {
        row("左臂 J" + (i + 1), v);
        row("右臂 J" + (i + 1), values[1][i]);
      }
    });
    add(
      "p",
      "角度相对关节零位。当前碰撞模型未包含主相机支架，J1 内转时请另行核对间隙。",
      "sub",
    );
  }
  add("h3", "相机反馈");
  for (const k of ["front", "left", "right", "depth"])
    row(labels[k], r.frames.includes(k) ? "已收到新帧" : "未收到新帧");
  add("h3", "电机与组件");
  for (const k of ["left_arm", "right_arm", "left_gripper", "right_gripper"]) {
    const m = r.motors[k],
      u = r.units[k];
    row(
      labels[k],
      (r.ignored.includes(k)
        ? ""
        : "SDK " + (r.components[k] ?? "未知") + " · ") +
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
  rows.forEach((row) => row.classList.remove("preview"));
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
  $("claim").textContent = owner
    ? state.retained || state.busy
      ? "退出控制"
      : "取消申请"
    : state.claimed
      ? "控制中"
      : "开启控制";
  $("claim").disabled =
    !owner && !!(state.claimed || state.reason || !connected);
  $("recover").disabled = !connected || !!state.claimed || !!state.busy || s?.estop !== true;
  $("recover").title = s?.estop === true ? "解除原厂急停，不会自动运动" : "当前未检测到急停";
  $("mode").textContent =
    state.busy || pending
      ? state.phase || "准备中"
      : mine
        ? state.retained
          ? "已接管"
          : "申请控制权"
        : "只读";
  $("count").textContent = (state.cams || []).filter(Boolean).length + " / 3";
  $("snap").disabled = !state.cams?.[focusCam];
  $("expand").disabled = !!state.busy || mine || !state.cams?.[focusCam];
  $("expand").title = mine ? "请先退出控制以保持急停可见" : "放大当前相机";
  $("clock").textContent = new Date().toLocaleTimeString("zh-CN", {
    hour12: false,
  });
  $("left").classList.toggle("on", !side);
  $("right").classList.toggle("on", !!side);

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
    const angle = q ? deg(q[side * 6 + i]) : 0;
    const slider = r.querySelector("input");
    if (!q || !mine) r.classList.remove("preview");
    if (r.classList.contains("preview")) return;
    r.querySelector("output").textContent = q ? angle.toFixed(2) + "°" : "—";
    if (state.limits) {
      const [lo, hi] = state.limits[side];
      [slider.min, slider.max] = sliderBounds(lo[i], hi[i]);
      const ends = r.querySelector(".ends");
      ends.firstElementChild.textContent = slider.min + "°";
      ends.lastElementChild.textContent = slider.max + "°";
      slider.value = angle;
    }
  });
  if (
    !targetEdited &&
    q &&
    document.activeElement !== target &&
    document.activeElement !== opening
  ) {
    const actual = Number(normalized(q[12 + side]).toFixed(3));
    opening.value = actual;
    target.value =
      actual > Number(opening.max) ? "" : opening.valueAsNumber.toFixed(3);
  }
  $("gap").textContent = q ? displayOpening(q[12 + side]) : "—";
  document
    .querySelectorAll("[data-move]")
    .forEach(
      (b) =>
        (b.disabled =
          !mine ||
          !state.retained ||
          !!state.reason ||
          state.busy ||
          pending ||
          !connected),
    );
  if (pending && state.phase && $("toast").className === "running")
    $("toast").textContent = state.phase + "…";
  $("hint").textContent =
    mine && !state.retained && !state.busy
      ? "正在申请控制权，可随时取消"
      : state.busy
        ? (state.phase || "执行中") + " · Esc 请求停止"
        : state.reason ||
          (mine
            ? "后台仍保持接管 · 离开前请退出控制"
            : "0 闭合 · 1 全开 · 点击设定后确认");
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
    const next = await r.json();
    if (
      next.mine &&
      next.retained &&
      !state.retained &&
      !state.busy &&
      !pending
    )
      toast("已接管双臂");
    state = next;
  } catch {
    state = { reason: "状态更新中断", mine: !!token };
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
