const config = {
  brokerHost: "localhost",
  brokerPort: 9001,
  eid: "rfa482"
};

const values = {
  heartRate: "--",
  signalQuality: "--",
  posture: "--",
  motion: "--",
  status: "No device data",
  ecgFiltered: 0,
  accelX: 0,
  accelY: 0,
  accelZ: 0
};

const ecgSeries = [];
const accelXSeries = [];
const accelYSeries = [];
const accelZSeries = [];
const maxPoints = 120;

function pushSample(series, value) {
  series.push(Number(value) || 0);
  if (series.length > maxPoints) {
    series.shift();
  }
}

function setText(id, value) {
  document.getElementById(id).textContent = value;
}

function updateMetrics() {
  setText("heart-rate", values.heartRate);
  setText("signal-quality", values.signalQuality);
  setText("posture", values.posture);
  setText("motion", values.motion);
  setText("device-status", values.status);
  setText("eid-value", config.eid);
  setText("ecg-latest", String(values.ecgFiltered));
  setText("accel-latest", `${values.accelX}/${values.accelY}/${values.accelZ} mg`);
}

function drawSeries(canvasId, seriesList, colors) {
  const canvas = document.getElementById(canvasId);
  const ctx = canvas.getContext("2d");
  const width = canvas.width;
  const height = canvas.height;

  ctx.clearRect(0, 0, width, height);
  ctx.strokeStyle = "rgba(31, 42, 46, 0.14)";
  ctx.lineWidth = 1;

  for (let y = 1; y < 4; y += 1) {
    const yPos = (height / 4) * y;
    ctx.beginPath();
    ctx.moveTo(0, yPos);
    ctx.lineTo(width, yPos);
    ctx.stroke();
  }

  seriesList.forEach((series, index) => {
    if (!series.length) {
      return;
    }
    const maxAbs = Math.max(...series.map((value) => Math.abs(value)), 1);
    ctx.beginPath();
    ctx.lineWidth = 2.5;
    ctx.strokeStyle = colors[index];
    series.forEach((value, pointIndex) => {
      const x = (pointIndex / Math.max(series.length - 1, 1)) * width;
      const y = height / 2 - (value / maxAbs) * (height * 0.38);
      if (pointIndex === 0) {
        ctx.moveTo(x, y);
      } else {
        ctx.lineTo(x, y);
      }
    });
    ctx.stroke();
  });
}

function redraw() {
  updateMetrics();
  drawSeries("ecg-canvas", [ecgSeries], ["#b9472f"]);
  drawSeries("accel-canvas", [accelXSeries, accelYSeries, accelZSeries], ["#b9472f", "#1b7083", "#718f47"]);
}

function buildTopicMap() {
  const base = config.eid;
  return {
    [`${base}/heartRate`]: (payload) => { values.heartRate = payload; },
    [`${base}/signalQuality`]: (payload) => { values.signalQuality = payload; },
    [`${base}/posture`]: (payload) => { values.posture = payload; },
    [`${base}/motion`]: (payload) => { values.motion = payload; },
    [`${base}/status`]: (payload) => { values.status = payload; },
    [`${base}/ecgFiltered`]: (payload) => {
      values.ecgFiltered = payload;
      pushSample(ecgSeries, payload);
    },
    [`${base}/accelX`]: (payload) => {
      values.accelX = payload;
      pushSample(accelXSeries, payload);
    },
    [`${base}/accelY`]: (payload) => {
      values.accelY = payload;
      pushSample(accelYSeries, payload);
    },
    [`${base}/accelZ`]: (payload) => {
      values.accelZ = payload;
      pushSample(accelZSeries, payload);
    }
  };
}

function connect() {
  const topicMap = buildTopicMap();
  const client = mqtt.connect(`ws://${config.brokerHost}:${config.brokerPort}/mqtt`);

  client.on("connect", () => {
    setText("connection-state", "Connected");
    Object.keys(topicMap).forEach((topic) => client.subscribe(topic));
  });

  client.on("reconnect", () => {
    setText("connection-state", "Reconnecting");
  });

  client.on("error", () => {
    setText("connection-state", "Error");
  });

  client.on("message", (topic, payload) => {
    const handler = topicMap[topic];
    if (handler) {
      handler(payload.toString());
      redraw();
    }
  });
}

redraw();
connect();
