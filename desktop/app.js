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
function toast(msg) {
  $("toast").textContent = msg;
  $("toast").hidden = false;
  clearTimeout(timer);
  timer = setTimeout(() => ($("toast").hidden = true), 4500);
}
async function api(op, job) {
  const r = await fetch("/api", {
    method: "POST",
    headers: { "Content-Type": "application/json", "X-Session": token },
    body: JSON.stringify({ op, job }),
    signal: AbortSignal.timeout(op === "check" ? 40000 : 22000),
  });
  const result = await r.json();
  if (!r.ok) throw Error(result.error || "请求未确认");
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
        await api("move", job);
        toast("已提交，执行结果见操作记录");
      } finally {
        pending = false;
      }
    },
  );
}
$("set").onclick = () => {
  if (!$("target").value || !$("target").reportValidity()) return;
  const v = Number($("target").value);
  move("grip", "夹爪目标 " + v + " rad", v);
};
$("close").onclick = () => move("grip", "夹爪闭合至 0 rad", 0);
$("open").onclick = () => move("full-open", "夹爪全开至 1.526 rad");
$("lift").onclick = () => move("first-lift", "向上移动 5 mm");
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
for (const id of ["scale", "check"]) {
  $(id).onclick = async () => {
    const b = $(id),
      label = b.textContent;
    b.disabled = true;
    b.textContent = id === "check" ? "预检中…" : "采样中…";
    try {
      await api(id);
      toast("已完成，请查看" + (id === "check" ? "操作记录" : "秤读数"));
    } catch (e) {
      toast(e.message);
    } finally {
      b.disabled = false;
      b.textContent = label;
    }
  };
}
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
$("left").onclick = () => {
  side = 0;
  render();
};
$("right").onclick = () => {
  side = 1;
  render();
};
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
  $("mode").textContent = state.busy ? "执行中" : mine ? "已解锁" : "只读";
  $("count").textContent = (state.cams || []).filter(Boolean).length + " / 3";
  $("snap").disabled = !state.cams?.[focusCam];
  $("expand").disabled = !!state.busy || mine || !state.cams?.[focusCam];
  $("expand").title = mine ? "请先退出控制以保持急停可见" : "放大当前相机";
  $("clock").textContent = new Date().toLocaleTimeString("zh-CN", {
    hour12: false,
  });
  $("left").classList.toggle("on", !side);
  $("right").classList.toggle("on", !!side);
  $("trials").style.display = side ? "flex" : "none";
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
    : state.reason || "常规开度 0–0.31 rad · 百分比按电机角度估算";
  const log = state.history?.join("\n") || "暂无操作";
  if ($("history").textContent !== log) $("history").textContent = log;
  if (!state.scale) {
    $("weight").textContent = "— g";
    $("scaleTime").textContent = "24 帧采样 · 请保持秤屏点亮、位置固定";
  } else {
    const m = state.scale.match(/估读 ([-\d.]+) g/);
    $("weight").textContent = m ? m[1] + " g" : "读数未确认";
    $("scaleTime").textContent =
      state.scale.slice(0, 8) + " 采样 · 两位小数估读，需核对单位与符号";
  }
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
