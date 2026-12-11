import { drawChart } from "./chart.js";

const form = document.querySelector("#controls");
const fields = form.elements;
const chart = document.querySelector("#chart");
const legend = document.querySelector("#legend");
const runButton = document.querySelector("#run");
const exportButton = document.querySelector("#export");
const notice = document.querySelector("#notice");
const chartButtons = document.querySelectorAll("[data-chart]");
const motorModes = {
  dc: { label: "DC · PID", target: 600, limit: 1500, unit: "rpm" },
  stepper: { label: "Step · 마이크로스텝", target: 90, limit: 360, unit: "°" },
  bldc: { label: "BLDC · FOC", target: 600, limit: 1000, unit: "rpm" },
};
const transportNames = { can: "가상 CAN", rs485: "가상 RS-485" };
const scenarioNames = { normal: "정상 구동", overcurrent: "과전류", overvoltage: "과전압" };

let lastResult;
let activeChart = "response";

function show(id, value) {
  document.querySelector(id).textContent = value;
}

function setMotorDefaults() {
  const settings = motorModes[fields.motor.value];
  fields.target.value = settings.target;
  fields.target.min = -settings.limit;
  fields.target.max = settings.limit;
  show("#target-label", settings.unit === "°" ? "목표 위치" : "목표 속도");
  show("#target-unit", settings.unit);
}

function setFaultControl() {
  const normal = fields.scenario.value === "normal";
  document.querySelector("#reset-field").hidden = normal;
  fields.reset.disabled = normal;
  if (normal) fields.reset.checked = false;
}

function rowFor(event) {
  const row = document.createElement("tr");
  row.dataset.kind = event.kind;
  const descriptions = {
    command: "목표 명령 전송",
    ack: "목표 명령 수락",
    fault: scenarioNames[event.detail] + " 보호 · 출력 차단",
    reset: "리셋 · 구동 재개",
    reset_rejected: "리셋 거부",
  };
  const frameId = event.frame_id === null ? "" : "ID 0x" + event.frame_id.toString(16).toUpperCase() + "  /  ";
  for (const value of [event.time_s.toFixed(3) + " s", descriptions[event.kind], frameId + (event.frame_hex ?? "—")]) {
    const cell = document.createElement("td");
    cell.textContent = value;
    row.append(cell);
  }
  return row;
}

function renderChart() {
  if (!lastResult) return;
  drawChart(chart, legend, lastResult, activeChart);
  const fault = lastResult.events.find((event) => event.kind === "fault");
  const reset = lastResult.events.find((event) => event.kind === "reset");
  const dashed = activeChart === "response" ? " · 점선은 목표값" : "";
  const stateNote = fault
    ? fault.time_s.toFixed(2) + " s에 출력 차단" + (reset ? " · " + reset.time_s.toFixed(2) + " s에 구동 재개" : "")
    : "0.25 s에 목표 명령 적용" + dashed;
  const limited = lastResult.summary.voltage_limit_hit;
  const limitNote = activeChart === "voltage" && limited !== null
    ? (limited ? " · FOC 전압 제한 작동" : " · FOC 전압 제한 도달 없음") : "";
  const note = stateNote + limitNote;
  show("#chart-note", note);
  chart.setAttribute("aria-label", motorModes[lastResult.config.motor].label + " 시뮬레이션 그래프 · " + note);
}

function display(result) {
  const { config, summary, events } = result;
  const mode = motorModes[config.motor];
  const actual = config.motor === "stepper" ? summary.final_position_deg : summary.final_speed_rpm;
  const format = (value, unit) => value.toFixed(2) + " " + unit;
  const state = document.querySelector("#metric-state");

  lastResult = result;
  show("#result-context", [mode.label, transportNames[config.transport], scenarioNames[config.scenario]].join(" / "));
  show("#metric-target", format(config.target, mode.unit));
  show("#metric-actual", format(actual, mode.unit));
  show("#metric-current", format(summary.peak_current_a, "A"));
  state.textContent = summary.drive_enabled ? "구동 가능" : "출력 차단";
  state.classList.toggle("state-fault", !summary.drive_enabled);
  document.querySelector("#event-body").replaceChildren(...events.map(rowFor));
  exportButton.disabled = false;
  renderChart();
}

async function run(event) {
  event.preventDefault();
  if (runButton.disabled) return;
  const request = {
    motor: fields.motor.value,
    target: fields.target.valueAsNumber,
    duration_s: fields.duration.valueAsNumber,
    transport: fields.transport.value,
    scenario: fields.scenario.value,
    reset: fields.reset.checked,
  };
  runButton.disabled = true;
  notice.textContent = "";
  document.querySelector(".results").setAttribute("aria-busy", "true");
  try {
    const response = await fetch("/api/run", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(request),
    });
    const result = await response.json();
    if (!response.ok) {
      notice.textContent = result.error;
      return;
    }
    display(result);
  } catch {
    notice.textContent = "실행 결과를 가져올 수 없습니다. 로컬 서버 상태를 확인하세요.";
  } finally {
    runButton.disabled = false;
    document.querySelector(".results").removeAttribute("aria-busy");
  }
}

function saveCsv() {
  if (!lastResult) return;
  const { config, samples } = lastResult;
  const header = [
    "time_s", "target_" + config.target_unit, "speed_rpm", "position_deg", "commanded_position_deg",
    "bus_voltage_v", "drive_voltage_v", "phase_a_a", "phase_b_a", "phase_c_a", "id_a", "iq_a",
    "measured_current_a", "drive_enabled", "voltage_limited",
  ];
  const rows = samples.map((s) => [
    s.time_s, s.target, s.speed_rpm, s.position_deg, s.commanded_position_deg,
    s.bus_voltage_v, s.drive_voltage_v, s.phase_current_a[0], s.phase_current_a[1], s.phase_current_a[2],
    s.dq_current_a?.[0], s.dq_current_a?.[1], s.measured_current_a, Number(s.drive_enabled),
    s.voltage_limited === null ? null : Number(s.voltage_limited),
  ]);
  const csv = [header, ...rows].map((row) => row.join(",")).join("\n") + "\n";
  const download = document.createElement("a");
  download.href = URL.createObjectURL(new Blob([csv], { type: "text/csv;charset=utf-8" }));
  download.download = [config.motor, config.transport, config.scenario].join("-") + ".csv";
  download.click();
  setTimeout(() => URL.revokeObjectURL(download.href), 1000);
}

form.addEventListener("submit", run);
form.addEventListener("change", (event) => {
  if (event.target.name === "motor") setMotorDefaults();
  if (event.target.name === "scenario") setFaultControl();
});
for (const button of chartButtons) {
  button.addEventListener("click", () => {
    activeChart = button.dataset.chart;
    for (const tab of chartButtons) {
      tab.setAttribute("aria-pressed", String(tab === button));
    }
    renderChart();
  });
}
exportButton.addEventListener("click", saveCsv);
new ResizeObserver(renderChart).observe(chart);
setFaultControl();
form.requestSubmit();
