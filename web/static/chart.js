const palette = {
  cyan: "#68e1da",
  yellow: "#ffc47b",
  violet: "#c6abff",
  blue: "#8cb9ff",
};

function series(label, color, value, dashed = false) {
  return { label, color, value, dashed };
}

function currentSeries(mode) {
  if (mode === "dc") {
    return [series("전기자", "cyan", (s) => s.phase_current_a[0])];
  }
  if (mode === "stepper") {
    return [
      series("A상", "cyan", (s) => s.phase_current_a[0]),
      series("B상", "violet", (s) => s.phase_current_a[1]),
    ];
  }
  return [
    series("d축", "violet", (s) => s.dq_current_a[0]),
    series("q축", "cyan", (s) => s.dq_current_a[1]),
  ];
}

function chartDefinition(config, view) {
  if (view === "current") {
    return {
      unit: "A",
      lines: [
        ...currentSeries(config.motor),
        series("보호 입력", "yellow", (s) => s.measured_current_a),
        series("보호 한계", "blue", () => config.current_limit_a, true),
      ],
    };
  }
  if (view === "voltage") {
    return {
      unit: "V",
      lines: [
        series("구동 전압", "cyan", (s) => s.drive_voltage_v),
        series("버스 전압", "yellow", (s) => s.bus_voltage_v, true),
      ],
    };
  }
  if (config.motor === "stepper") {
    return {
      unit: "°",
      lines: [
        series("모델 위치", "cyan", (s) => s.position_deg),
        series("목표 위치", "yellow", (s) => s.target, true),
        series("마이크로스텝 명령", "violet", (s) => s.commanded_position_deg),
      ],
    };
  }
  return {
    unit: "rpm",
    lines: [
      series("모델 속도", "cyan", (s) => s.speed_rpm),
      series("목표 속도", "yellow", (s) => s.target, true),
    ],
  };
}

function legendFor(legend, lines) {
  const keys = lines.map((line) => {
    const label = document.createElement("span");
    const sample = document.createElement("i");
    sample.className = [line.color, line.dashed ? "dashed" : ""].join(" ");
    label.append(sample, line.label);
    return label;
  });
  legend.replaceChildren(...keys);
}

function axisRange(samples, lines) {
  let low = 0;
  let high = 0;
  for (const line of lines) {
    for (const sample of samples) {
      const value = line.value(sample);
      low = Math.min(low, value);
      high = Math.max(high, value);
    }
  }
  const ideal = (high - low || 1) / 5;
  const power = 10 ** Math.floor(Math.log10(ideal));
  const step = ([1, 2, 2.5, 5, 10].find((n) => n * power >= ideal) || 10) * power;
  return { min: Math.floor(low / step) * step, max: Math.ceil((high || step) / step) * step, step };
}

function stroke(context, color, x0, y0, x1, y1) {
  context.strokeStyle = color;
  context.beginPath();
  context.moveTo(x0, y0);
  context.lineTo(x1, y1);
  context.stroke();
}

function drawAxes(context, limits, plot, duration, unit) {
  const { left, top, width, height } = plot;
  const x = (time) => left + (time / duration) * width;
  const y = (value) => top + height - ((value - limits.min) / (limits.max - limits.min)) * height;

  context.font = "11px ui-monospace, monospace";
  context.textBaseline = "middle";
  context.textAlign = "right";
  context.fillStyle = "#bed3e6";
  for (let tick = Math.round(limits.min / limits.step); tick <= Math.round(limits.max / limits.step); tick++) {
    const value = tick * limits.step;
    stroke(context, tick === 0 ? "#61839c" : "#294961", left, y(value), left + width, y(value));
    context.fillText(Number(value.toPrecision(5)), left - 7, y(value));
  }
  context.textAlign = "left";
  context.fillText(unit, left, top - 12);

  const intervals = width < 410 ? 4 : 6;
  context.textAlign = "center";
  for (let i = 0; i <= intervals; i++) {
    const time = (i / intervals) * duration;
    const tx = x(time);
    stroke(context, "#34546d", tx, top, tx, top + height);
    context.fillText(time.toFixed(2), tx, top + height + 16);
  }
  context.textAlign = "right";
  context.fillText("s", left + width + 23, top + height + 16);
  return { x, y };
}

export function drawChart(canvas, legend, result, view) {
  const { config, samples, events } = result;
  const { unit, lines } = chartDefinition(config, view);
  legendFor(legend, lines);

  const bounds = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(bounds.width * dpr);
  canvas.height = Math.round(bounds.height * dpr);
  const context = canvas.getContext("2d");
  context.scale(dpr, dpr);
  const plot = { left: 46, top: 22, width: bounds.width - 76, height: bounds.height - 51 };
  if (plot.width <= 0 || plot.height <= 0) return;

  const duration = samples.at(-1).time_s;
  const { x, y } = drawAxes(context, axisRange(samples, lines), plot, duration, unit);
  const fault = events.find((event) => event.kind === "fault");
  if (fault) {
    const reset = events.find((event) => event.kind === "reset");
    context.fillStyle = "rgba(229, 118, 92, .15)";
    context.fillRect(x(fault.time_s), plot.top, x(reset?.time_s ?? duration) - x(fault.time_s), plot.height);
    context.setLineDash([3, 4]);
    stroke(context, "#edaa96", x(fault.time_s), plot.top, x(fault.time_s), plot.top + plot.height);
    context.setLineDash([]);
  }

  for (const line of lines) {
    context.strokeStyle = palette[line.color];
    context.lineWidth = line.dashed ? 1.5 : 2;
    context.setLineDash(line.dashed ? [5, 4] : []);
    context.beginPath();
    for (const [index, sample] of samples.entries()) {
      const value = y(line.value(sample));
      if (index === 0) context.moveTo(x(sample.time_s), value);
      else context.lineTo(x(sample.time_s), value);
    }
    context.stroke();
  }
  context.setLineDash([]);
}
