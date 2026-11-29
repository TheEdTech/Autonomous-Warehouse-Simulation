"use strict";

const byId = (id) => document.getElementById(id);
const steps = [...document.querySelectorAll("#mission-steps li")];
const statusNames = {
  starting: "Starting", ready: "Ready", queued: "Queued", running: "In progress",
  complete: "Parked", error: "Stopped", offline: "Offline",
};
let state = null;
let submitting = false;
let previousControls = "";
const selection = { station: null, row: "back", rack: null, level: null, slot: null };
const phoneLayout = window.matchMedia("(max-width: 600px)");

function rackName(rack) {
  return rack.id === "wall_rack_0" ? `Rack ${rack.number} · Center` : `Rack ${rack.number}`;
}

function rowName(rack) {
  return rack.row === "back" ? "Back row" : "Front row";
}

function routeLabel({ station, rack, level, slot }) {
  const destination = state.racks.find((item) => item.id === rack);
  const box = state.stations.find((item) => item.id === station);
  return `Box ${box.number} → ${rowName(destination)} · ${rackName(destination)} · Level ${level} · Slot ${slot}`;
}

function clearSlot() {
  selection.level = selection.slot = null;
}

function button(label, cssClass, pressed, disabled, action) {
  const item = document.createElement("button");
  item.className = cssClass;
  item.type = "button";
  item.textContent = label;
  item.disabled = disabled;
  item.setAttribute("aria-pressed", String(pressed));
  item.addEventListener("click", action);
  return item;
}

function renderRackMap(racks, ready) {
  if (!racks.length) return;
  const positions = racks.map((rack) => Math.round(rack.position));
  const first = Math.min(...positions);
  const columns = Math.max(...positions) - first + 3;
  for (const row of ["back", "front"]) {
    const control = byId(row + "-row");
    control.disabled = !ready;
    control.setAttribute("aria-pressed", String(selection.row === row));
  }
  const track = byId("rack-track");
  track.style.gridTemplateColumns = `repeat(${columns}, minmax(0, 1fr))`;
  const rowRacks = racks.filter((rack) => rack.row === selection.row).sort((a, b) => a.number - b.number);
  track.setAttribute("aria-label", selection.row === "back" ? "Back row racks" : "Front row racks");
  track.replaceChildren(...rowRacks.map((rack) => {
    const tile = button(String(rack.number), "rack-tile", rack.id === selection.rack, !ready, () => {
      if (selection.rack === rack.id) return;
      selection.rack = rack.id;
      clearSlot();
      renderControls();
      byId("rack-" + rack.id)?.focus();
    });
    tile.id = "rack-" + rack.id;
    tile.style.gridColumn = `${Math.round(rack.position) - first + 1} / span 3`;
    tile.setAttribute("aria-label", `${rowName(rack)}, ${rackName(rack)}`);
    if (rack.id === "wall_rack_0") {
      const marker = document.createElement("span");
      marker.className = "rack-center";
      marker.textContent = "Center";
      tile.append(marker);
    }
    return tile;
  }));
}

function renderControls() {
  if (!state) {
    byId("start").disabled = true;
    return;
  }
  const ready = !submitting && ["ready", "complete"].includes(state.status);
  const racks = state.racks;
  const rowRacks = racks.filter((rack) => rack.row === selection.row);
  const fallback = rowRacks.find((rack) => rack.id === "wall_rack_0") || rowRacks[0];
  if (!rowRacks.some((rack) => rack.id === selection.rack)) {
    selection.rack = fallback?.id ?? null;
    clearSlot();
  }
  if (!state.stations.some((station) => station.id === selection.station && station.available)) {
    selection.station = null;
  }
  const slots = state.slots.filter((slot) => slot.rack === selection.rack);
  if (!slots.some((slot) => slot.level === selection.level && slot.slot === selection.slot && slot.available)) {
    clearSlot();
  }
  const complete = selection.station !== null && selection.slot !== null;
  byId("start").disabled = !ready || !complete;
  byId("start").textContent = submitting ? "Sending mission…" : "Start mission";
  const summary = complete ? routeLabel(selection) : "Choose an available box and shelf slot.";
  if (byId("selection").textContent !== summary) byId("selection").textContent = summary;
  const key = JSON.stringify([ready, state.stations, racks, slots, selection]);
  if (key === previousControls) return;
  previousControls = key;

  renderRackMap(racks, ready);
  const destination = racks.find((rack) => rack.id === selection.rack);
  byId("slot-destination").textContent = destination
    ? `${rowName(destination)} · ${rackName(destination)}` : "Waiting for racks";
  const orderedStations = [...state.stations].sort((a, b) =>
    Math.ceil(b.number / 2) - Math.ceil(a.number / 2) || a.number - b.number);
  byId("stations").replaceChildren(...orderedStations.map((station) => {
    const tile = button(`Box ${station.number}`, "station", station.id === selection.station,
      !ready || !station.available, () => {
      selection.station = station.id;
      renderControls();
      byId("station-" + station.id)?.focus();
    });
    tile.id = "station-" + station.id;
    tile.dataset.box = station.number;
    const icon = document.createElement("span");
    icon.className = "box-icon";
    icon.setAttribute("aria-hidden", "true");
    tile.prepend(icon);
    if (!station.available) {
      const status = document.createElement("span");
      status.className = "station-status";
      status.textContent = "Empty";
      tile.append(status);
    }
    return tile;
  }));

  const levels = [...new Set(slots.map((slot) => slot.level))].sort((a, b) => b - a);
  byId("slot-grid").replaceChildren(...levels.map((level) => {
    const row = document.createElement("tr");
    const heading = document.createElement("th");
    heading.scope = "row";
    heading.textContent = `Level ${level}`;
    row.append(heading);
    for (const slot of slots.filter((item) => item.level === level).sort((a, b) => a.slot - b.slot)) {
      const cell = document.createElement("td");
      const picked = selection.level === level && selection.slot === slot.slot;
      const label = !slot.reachable ? "Out of reach" : slot.occupied ? "Occupied" : picked ? "Selected" : "Available";
      const css = "slot" + (!slot.reachable ? " unreachable" : slot.occupied ? " occupied" : "");
      const tile = button(label, css, picked, !ready || !slot.available, () => {
        selection.level = level;
        selection.slot = slot.slot;
        renderControls();
        byId(`slot-${level}-${slot.slot}`)?.focus();
      });
      tile.id = `slot-${level}-${slot.slot}`;
      tile.setAttribute("aria-label", `Level ${level}, slot ${slot.slot}, ${label}`);
      cell.append(tile);
      row.append(cell);
    }
    return row;
  }));
}

function renderStatus(status, detail, phase, job) {
  const unit = byId("unit-status");
  unit.dataset.status = status;
  unit.textContent = statusNames[status];
  const description = byId("mission-detail");
  if (description.textContent !== detail) description.textContent = detail;
  const route = byId("mission-route");
  route.hidden = !job;
  if (job) route.textContent = routeLabel(job);
  const phaseIndex = steps.findIndex((item) => item.dataset.phase === phase);
  steps.forEach((item, index) => {
    item.classList.toggle("done", status === "complete" || index < phaseIndex);
    item.classList.toggle("active", status !== "complete" && index === phaseIndex);
    if (status !== "complete" && index === phaseIndex) item.setAttribute("aria-current", "step");
    else item.removeAttribute("aria-current");
  });
}

async function refreshState() {
  try {
    const response = await fetch("/api/state", { cache: "no-store", signal: AbortSignal.timeout(3000) });
    if (!response.ok) throw new Error("Dashboard is offline");
    state = await response.json();
    renderStatus(state.status, state.detail, state.phase, state.job);
    renderControls();
  } catch {
    if (state) state.status = "offline";
    renderStatus("offline", "Waiting for the local simulation", null, null);
    renderControls();
  }
}

for (const row of ["front", "back"]) {
  byId(row + "-row").addEventListener("click", () => {
    if (selection.row === row) return;
    selection.row = row;
    selection.rack = null;
    clearSlot();
    renderControls();
  });
}

for (const view of ["dispatch", "cameras"]) {
  byId("show-" + view).addEventListener("click", () => {
    document.body.dataset.mobileView = view;
    for (const tab of ["dispatch", "cameras"]) {
      byId("show-" + tab).setAttribute("aria-pressed", String(view === tab));
    }
    window.scrollTo(0, 0);
  });
}
byId("dispatch").addEventListener("submit", async (event) => {
  event.preventDefault();
  if (byId("start").disabled) return;
  const error = byId("dispatch-error");
  error.hidden = true;
  submitting = true;
  renderControls();
  const { station, rack, level, slot } = selection;
  try {
    const response = await fetch("/api/mission", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ station, rack, level, slot }),
      signal: AbortSignal.timeout(4000),
    });
    if (!response.ok) {
      const result = await response.json();
      throw new Error(result.error || "The mission could not be started.");
    }
  } catch (problem) {
    error.textContent = problem.message;
    error.hidden = false;
  } finally {
    await refreshState();
    submitting = false;
    renderControls();
  }
});

function watchCamera(name) {
  const image = byId(name + "-image");
  const video = byId(name + "-video");
  const indicator = byId(name + "-status");
  let displayed = null;
  let streaming = false;
  let retryAfter = 0;

  function clear() {
    streaming = false;
    image.removeAttribute("src");
    if (displayed) URL.revokeObjectURL(displayed);
    displayed = null;
  }

  function status(live, label) {
    image.hidden = !live;
    video.classList.toggle("has-image", live);
    indicator.classList.toggle("live", live);
    indicator.textContent = label;
  }

  image.addEventListener("error", () => {
    if (!streaming) return;
    clear();
    retryAfter = Date.now() + 5000;
    status(false, "Reconnecting");
  });

  async function update() {
    try {
      if (document.hidden || document.body.dataset.shareOpen === "true" ||
          (phoneLayout.matches && document.body.dataset.mobileView !== "cameras")) {
        if (streaming || displayed) clear();
        status(false, "Paused");
        return;
      }

      const config = state?.camera;
      const feed = config?.feeds?.[name];
      const profile = byId("camera-profile");
      if (profile) {
        profile.textContent = config?.stream
          ? `${config.quality.toUpperCase()} · ${config.height}p · ${config.fps} FPS target`
          : "Economy · 180p";
      }
      if (config?.stream && state.status !== "offline" && Date.now() >= retryAfter) {
        if (!feed?.fresh) {
          if (streaming || displayed) clear();
          status(false, "Waiting");
          return;
        }
        if (!streaming) {
          clear();
          streaming = true;
          image.src = "/api/stream/" + name;
        }
        status(true, `Live · ${feed.fps.toFixed(1)} FPS source`);
        return;
      }
      if (streaming) clear();
      // Economy and temporary recovery use the existing snapshot API.
      const response = await fetch("/api/camera/" + name, {cache: "no-store", signal: AbortSignal.timeout(3000)});
      const live = response.status === 200;
      const next = live ? URL.createObjectURL(await response.blob()) : null;
      if (next) image.src = next;
      else image.removeAttribute("src");
      if (displayed) URL.revokeObjectURL(displayed);
      displayed = next;
      status(live, live ? (config?.stream ? "Live · fallback" : "Live") : "Waiting");
    } catch {
      clear();
      status(false, "Offline");
    } finally {
      window.setTimeout(update, 180);
    }
  }
  update();
}

async function pollStatus() {
  await refreshState();
  window.setTimeout(pollStatus, 600);
}

pollStatus();
watchCamera("driving");
watchCamera("fork");
