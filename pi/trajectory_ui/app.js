"use strict";

const element = (id) => document.getElementById(id);
const tracking = element("tracking");
const detection = element("detection");
const rim = element("rim-confirmed");
const recordRun = element("record-run");
const start = element("start");
const stop = element("stop");
const connect = element("connect");
const notice = element("notice");
const video = element("stream");
const cameraMessage = element("camera-message");
const videoContext = video.getContext("2d");
const modeButtons = [...document.querySelectorAll("[data-mode]")];
const pathFields = [...tracking.querySelectorAll("[data-path-mode]")];
const modes = {
  balance: {
    title: "Center balancing",
    start: "Start balancing",
    rms: "Center RMS",
    hint: "Controller settings apply live.",
  },
  square: {
    title: "Square tracking",
    start: "Start square",
    rms: "Square RMS",
    path: "Square path",
    hint: "Square side changes apply before a run. Lap time and controller settings apply live.",
  },
  triangle: {
    title: "Triangle tracking",
    start: "Start triangle",
    rms: "Triangle RMS",
    path: "A → B → C → center",
    hint: "Set the scheme and waypoint radius before a run. Time changes apply on the next move. In Jump, this is the minimum hold.",
  },
};
const owner = crypto.randomUUID();
let model;
let generation;
let boardBusy = false;
let startBusy = false;
let modeBusy = false;
let operating = false;
let previousMessage;
let statusDisconnected = false;
let lastFrame = -Infinity;
let frameTag;

async function request(action, payload) {
  const options = payload === undefined ? {} : {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  };
  const response = await fetch(`/api/${action}`, { ...options, signal: AbortSignal.timeout(12000) });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error ?? "The dashboard request failed.");
  return result;
}

function message(text) {
  notice.textContent = text;
  notice.hidden = !text;
}

function check(id, text, state) {
  const item = element(id);
  item.textContent = text;
  item.className = state;
}

function fill(form, values, force = false) {
  for (const [name, value] of Object.entries(values)) {
    const field = form.elements[name];
    if (force || (!field.dataset.edited && document.activeElement !== field)) {
      field.value = value ?? "";
    }
  }
}

function drawButtons() {
  const locked = !model || statusDisconnected || model.armed || boardBusy || startBusy || modeBusy;
  for (const button of modeButtons) button.disabled = locked;
  recordRun.disabled = locked;
  connect.disabled = locked || !model?.geometry_ok || !rim.checked;
  start.disabled = locked || !model?.can_start || !rim.checked;
  stop.disabled = !model?.armed && !startBusy && !operating;
}

function drawPreview() {
  const problem = model?.camera ?? (performance.now() - lastFrame > 1200 ? "Preview reconnecting…" : "");
  cameraMessage.textContent = problem;
  cameraMessage.hidden = !problem;
  video.hidden = Boolean(problem);
}

async function updatePreview() {
  const started = performance.now();
  try {
    const headers = frameTag ? { "If-None-Match": frameTag } : {};
    const response = await fetch("/api/frame", { headers, cache: "no-store", signal: AbortSignal.timeout(800) });
    if (response.status === 200) {
      const frame = await createImageBitmap(await response.blob());
      try {
        if (video.width !== frame.width) video.width = frame.width;
        if (video.height !== frame.height) video.height = frame.height;
        videoContext.drawImage(frame, 0, 0);
      } finally {
        frame.close();
      }
      frameTag = response.headers.get("ETag");
      lastFrame = performance.now();
    } else if (response.status === 204) {
      frameTag = undefined;
    }
  } catch {
    // Retry after a network or decode failure without holding up the controls.
  } finally {
    drawPreview();
    setTimeout(updatePreview, Math.max(0, 100 - (performance.now() - started)));
  }
}

function draw(state) {
  const changedMode = model?.mode !== state.mode;
  model = state;
  const { settings, telemetry } = state;
  const captureNote = element("capture-note");
  const captureText = state.capture_note ?? "";
  if (captureNote.textContent !== captureText) captureNote.textContent = captureText;
  captureNote.hidden = !captureText;
  const mode = modes[state.mode];
  if (changedMode) {
    for (const field of tracking.querySelectorAll("input, select")) delete field.dataset.edited;
    tracking.querySelector("output").textContent = "";
    for (const button of modeButtons) button.setAttribute("aria-pressed", button.dataset.mode === state.mode);
    element("mode-title").textContent = mode.title;
    document.title = `Stewart Platform · ${mode.title}`;
    element("settings-title").textContent = mode.path ? "Tracking settings" : "Balancing gains";
    element("settings-hint").textContent = mode.hint;
    element("rms-label").textContent = mode.rms;
    element("path-legend").hidden = !mode.path;
    element("path-label").textContent = mode.path ?? "";
    start.textContent = mode.start;
    for (const field of pathFields) field.hidden = field.dataset.pathMode !== state.mode;
  }
  element("mode").textContent = state.running ? (telemetry?.phase ?? "Starting") :
    state.armed ? "Waiting for ball" : "Preview";
  element("mode").classList.toggle("active", state.armed);
  element("fps").textContent = state.fps ? `${state.fps.toFixed(1)} capture fps` : "— capture fps";
  drawPreview();
  if (generation !== state.camera_generation || state.camera || !state.geometry_ok) {
    rim.checked = false;
    generation = state.camera_generation;
  }
  rim.disabled = state.armed || Boolean(state.camera) || !state.geometry_ok;
  const frameCheck = state.camera ? state.camera :
    !state.geometry_ok ? "Frame size or rim bounds differ from calibration" :
    state.fps < 24 ? "Waiting for at least 24 camera fps" : "Frame size and rate match";
  check("calibration", frameCheck, state.geometry_ok && state.fps >= 24 ? "ok" : "issue");
  const tags = state.tags_visible;
  check("tags", tags ? "AprilTags 27, 33 and 45 visible" : "Waiting for AprilTags 27, 33 and 45", tags ? "ok" : "");
  check("board", state.board_message, state.board_ready ? "ok" : "");
  const ballStatus = state.ball_ready ? "Ball steady in the start ring" :
    state.running ? (state.ball_mm ? "Ball detected" : "Ball out of view") :
    `Set the ball within ${state.start_radius_mm.toFixed(0)} mm of center`;
  check("ball-ready", ballStatus, state.ball_ready || (state.running && state.ball_mm) ? "ok" : "");

  if (statusDisconnected || state.message !== previousMessage) {
    message(state.message);
    previousMessage = state.message;
    statusDisconnected = false;
  }
  element("ball-position").textContent = state.ball_mm ? `${state.ball_mm.map((v) => v.toFixed(1)).join(" / ")} mm` : "—";
  element("error").textContent = telemetry?.error_mm == null ? "—" : `${telemetry.error_mm.toFixed(1)} mm`;
  element("rms").textContent = telemetry?.rms_mm == null ? "—" : `${telemetry.rms_mm.toFixed(1)} mm`;
  element("servo").textContent = telemetry ? `${telemetry.offsets_us.join(" / ")} µs` : "—";
  element("saturation").hidden = !telemetry?.saturated;

  tracking.elements.side_mm.max = state.max_side_mm;
  tracking.elements.waypoint_mm.max = state.max_waypoint_mm;
  for (const field of pathFields) field.querySelector("input, select").disabled = field.hidden;
  if (state.running && state.mode === "square") tracking.elements.side_mm.disabled = true;
  if (state.running && state.mode === "triangle") tracking.elements.waypoint_mm.disabled = true;
  if (state.armed && state.mode === "triangle") tracking.elements.scheme.disabled = true;
  tracking.querySelector("button").disabled = false;
  fill(tracking, settings, changedMode);
  detection.querySelector("fieldset").disabled = state.detection === null || Boolean(state.camera);
  if (state.detection) {
    const { exposure, lower_hsv: low, upper_hsv: high } = state.detection;
    fill(detection, { exposure, low_h: low[0], low_s: low[1], low_v: low[2],
      high_h: high[0], high_s: high[1], high_v: high[2] });
  }
  if (!state.armed && !startBusy) operating = false;
  drawButtons();
}

async function poll() {
  try {
    draw(await request("status"));
  } catch {
    statusDisconnected = true;
    message("Dashboard connection lost. The plate will return to level if the connection stays down.");
    drawButtons();
  } finally {
    setTimeout(poll, 350);
  }
}

rim.addEventListener("change", drawButtons);
for (const button of modeButtons) {
  button.addEventListener("click", async () => {
    if (button.dataset.mode === model.mode) return;
    modeBusy = true;
    drawButtons();
    try {
      draw(await request("mode", { mode: button.dataset.mode }));
      message("");
    } catch (error) {
      message(error.message);
    } finally {
      modeBusy = false;
      drawButtons();
    }
  });
}
connect.addEventListener("click", async () => {
  boardBusy = true;
  drawButtons();
  message("Checking firmware levels and saved tilt calibration…");
  try {
    draw(await request("connect", {}));
    message("");
  } catch (error) {
    message(error.message);
  } finally {
    boardBusy = false;
    drawButtons();
  }
});

start.addEventListener("click", async () => {
  startBusy = operating = true;
  drawButtons();
  message("");
  try {
    draw(await request("start", { owner, mode: model.mode, rim_confirmed: rim.checked, record: recordRun.checked }));
  } catch (error) {
    operating = false;
    message(error.message);
  } finally {
    startBusy = false;
    drawButtons();
  }
});

stop.addEventListener("click", async () => {
  operating = false;
  try {
    await request("stop", {});
  } catch (error) {
    message(error.message);
  }
});

setInterval(() => {
  if (operating) request("heartbeat", { owner }).catch(() => {});
}, 400);

window.addEventListener("pagehide", () => {
  if (operating) navigator.sendBeacon("/api/stop", new Blob(["{}"], { type: "application/json" }));
});

function liveForm(form, action, payload) {
  form.addEventListener("input", (event) => {
    event.target.dataset.edited = "true";
    form.querySelector("output").textContent = "";
  });
  form.addEventListener("submit", async (event) => {
    event.preventDefault();
    const output = form.querySelector("output");
    const fields = [...form.querySelectorAll("input, select")];
    const previousValues = fields.map((field) => field.value);
    try {
      const values = Object.fromEntries(fields.filter((field) => !field.disabled).map(
        (field) => [field.name, field.tagName === "SELECT" ? field.value : field.valueAsNumber],
      ));
      const state = await request(action, payload(values));
      fields.forEach((field, i) => {
        if (field.value === previousValues[i]) delete field.dataset.edited;
      });
      draw(state);
      output.classList.remove("problem");
      output.textContent = "Applied";
    } catch (error) {
      output.classList.add("problem");
      output.textContent = error.message;
    }
  });
}

liveForm(tracking, "settings", (values) => ({ ...values, mode: model.mode }));
liveForm(detection, "detection", ({ exposure, low_h, low_s, low_v, high_h, high_s, high_v }) => ({
  exposure, lower_hsv: [low_h, low_s, low_v], upper_hsv: [high_h, high_s, high_v],
}));

poll();
updatePreview();
