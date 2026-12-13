// 운영 콘솔: rosbridge(WebSocket)로 미션 서버 · AI 에이전트와 통신
const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
$("url").value = params.get("ws") || `ws://${location.hostname || "localhost"}:9090`;

let ros = null;
let busy = false;
const services = {};

function service(name) {
  if (!services[name]) services[name] = new ROSLIB.Service({ ros, name, serviceType: "std_srvs/srv/Trigger" });
  return services[name];
}

// Trigger 서비스 호출 → Promise<{success, message}>
function trigger(name) {
  return new Promise((resolve) => {
    service(name).callService(new ROSLIB.ServiceRequest({}),
      (res) => resolve(res),
      (err) => resolve({ success: false, message: String(err) }));
  });
}

function connect() {
  if (ros) ros.close();
  Object.keys(services).forEach((k) => delete services[k]);
  ros = new ROSLIB.Ros({ url: $("url").value });
  setConn("연결 중…", "");
  ros.on("connection", () => { setConn("연결됨", "on"); subscribe(); });
  ros.on("error", () => setConn("연결 오류", "off"));
  ros.on("close", () => setConn("연결 끊김", "off"));
}

function setConn(text, cls) {
  $("conn-state").textContent = text;
  $("conn-state").className = `pill ${cls}`;
}

function subscribe() {
  new ROSLIB.Topic({ ros, name: "/mission/status", messageType: "std_msgs/msg/String", throttle_rate: 200 })
    .subscribe((m) => renderStatus(JSON.parse(m.data)));
  new ROSLIB.Topic({ ros, name: "/agent/event", messageType: "std_msgs/msg/String" })
    .subscribe((m) => renderAgentEvent(JSON.parse(m.data)));
}

// ------------------------------------------------------------ 상태
let stepsBuilt = false;
const STATE_TEXT = { idle: "대기", running: "실행 중", estop: "비상 정지" };

function renderStatus(s) {
  $("mode").textContent = s.mode === "mock" ? "MOCK" : "실기";
  $("state").textContent = STATE_TEXT[s.state] || s.state;
  $("state").className = `pill ${s.state}`;
  $("step").textContent = s.step ? `${s.step} (${s.step_elapsed ?? 0}s)` : "";
  busy = s.state !== "idle";

  const pose = s.pose || {};
  const rows = [["위치", pose.at ?? "-"], ["x, y", pose.x != null ? `${pose.x}, ${pose.y}` : "-"]];
  if (pose.arm) rows.push(["팔", pose.arm]);
  if (pose.holding != null) rows.push(["캔 들고 있음", pose.holding ? "예" : "아니오"]);
  $("pose").innerHTML = rows.map(([k, v]) => `<dt>${k}</dt><dd>${esc(v)}</dd>`).join("");

  if (!stepsBuilt) buildSteps(s.steps);
  document.querySelectorAll(".steps button").forEach((b) => {
    b.disabled = busy;
    b.classList.toggle("active", b.dataset.step === s.step);
  });
  $("run-all").disabled = busy;

  $("history").innerHTML = s.history.slice().reverse().map((h) =>
    `<tr><td>${new Date(h.t * 1000).toLocaleTimeString()}</td><td>${h.step}</td>` +
    `<td class="${h.ok ? "ok" : "bad"}">${h.ok ? "성공" : "실패"}</td><td>${h.sec}s</td><td>${esc(h.msg)}</td></tr>`).join("");
}

function buildSteps(steps) {
  $("steps").innerHTML = "";
  steps.forEach(({ name, info }) => {
    const b = document.createElement("button");
    b.dataset.step = name;
    b.innerHTML = `${name}<small>${esc(info)}</small>`;
    b.onclick = () => runService(`/mission/step/${name}`);
    $("steps").appendChild(b);
  });
  stepsBuilt = true;
}

async function runService(name) {
  const res = await trigger(name);
  if (!res.success) addLog(`${name}: ${res.message}`, "error");
}

// ------------------------------------------------------------ 에이전트
function renderAgentEvent(e) {
  switch (e.type) {
    case "user": addLog(`나: ${e.text}`, "user"); break;
    case "text": addLog(e.text, ""); break;
    case "tool": addLog(`▶ ${e.name}${e.reason ? ` — ${e.reason}` : ""}`, "tool"); break;
    case "result": addLog(`  ${e.ok ? "✔" : "✘"} ${e.message}`, e.ok ? "result" : "error"); break;
    case "approval_request":
      $("approval").hidden = false;
      $("approval").dataset.id = e.id;
      $("approval-text").textContent = `승인 필요: ${e.name} — ${e.reason || ""} `;
      break;
    case "approval_closed": $("approval").hidden = true; break;
    case "done": addLog(`■ ${e.text || "완료"}`, "done"); break;
    case "error": addLog(`오류: ${e.text}`, "error"); break;
  }
}

function addLog(text, cls) {
  const li = document.createElement("li");
  li.className = cls;
  li.textContent = text;
  $("agent-log").appendChild(li);
  $("agent-log").scrollTop = $("agent-log").scrollHeight;
}

function publish(name, data) {
  new ROSLIB.Topic({ ros, name, messageType: "std_msgs/msg/String" }).publish({ data });
}

function answerApproval(approve) {
  publish("/agent/approval", JSON.stringify({ id: $("approval").dataset.id, approve }));
  $("approval").hidden = true;
}

// ------------------------------------------------------------ 버튼
$("connect").onclick = connect;
$("estop").onclick = async () => {
  // 서비스와 별개로 /cmd_vel 0 도 직접 보낸다 (미션 서버가 죽어 있어도 바퀴는 멈추게)
  new ROSLIB.Topic({ ros, name: "/cmd_vel", messageType: "geometry_msgs/msg/Twist" })
    .publish({ linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } });
  publish("/agent/cancel", "estop");
  await runService("/mission/stop");
};
$("resume").onclick = () => runService("/mission/resume");
$("run-all").onclick = () => runService("/mission/run_all");
$("agent-form").onsubmit = (ev) => {
  ev.preventDefault();
  const text = $("agent-input").value.trim();
  if (!text) return;
  publish("/agent/command", text);
  $("agent-input").value = "";
};
$("approve").onclick = () => answerApproval(true);
$("reject").onclick = () => answerApproval(false);

function esc(s) {
  return String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
}

connect();
