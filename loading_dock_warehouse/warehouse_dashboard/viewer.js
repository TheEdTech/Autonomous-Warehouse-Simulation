(() => {
  const el = (id) => document.getElementById(id);
  const token = location.pathname.startsWith("/view/") ? location.pathname.slice(6) : null;
  const remote = location.protocol === "https:";
  async function request(path, options = {}, timeout = 4000) {
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), timeout);
    try { return await fetch(path, { ...options, signal: controller.signal }); }
    finally { clearTimeout(timer); }
  }
  let active = !token;
  const displayed = {};
  function clearCamera(name, status) {
    el(name + "-image").hidden = true;
    el(name + "-image").removeAttribute("src");
    if (displayed[name]) URL.revokeObjectURL(displayed[name]);
    displayed[name] = null;
    el(name + "-video").classList.remove("has-image");
    el(name + "-status").classList.remove("live");
    el(name + "-status").textContent = status;
  }
  function ended() {
    active = false;
    el("viewer-join").hidden = true;
    el("viewer-feed").hidden = true;
    el("viewer-ended").hidden = false;
    for (const name of ["driving", "fork"]) clearCamera(name, "Ended");
  }
  if (token) {
    el("viewer-join").hidden = false;
    el("viewer-join").addEventListener("submit", async (event) => {
      event.preventDefault();
      el("join-button").disabled = true;
      el("join-error").hidden = true;
      try {
        const response = await request("/api/viewer/join", {
          method: "POST", headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ token, name: el("viewer-name").value.trim() })
        }, remote ? 8000 : 4000);
        if (response.status === 403) { ended(); return; }
        if (!response.ok) {
          const data = await response.json().catch(() => ({}));
          throw new Error(data.error || "Unable to join. Check your connection and try again.");
        }
        location.replace("/viewer");
      } catch (problem) {
        el("join-error").textContent = problem.message;
        el("join-error").hidden = false;
        el("join-button").disabled = false;
      }
    });
    return;
  }
  async function status() {
    if (!active) return;
    try {
      if (document.hidden) return;
      const response = await request("/api/viewer/state", { cache: "no-store" }, remote ? 7000 : 3500);
      if (response.status === 403) { ended(); return; }
      if (!response.ok) throw new Error();
      const state = await response.json();
      if (!active) return;
      el("viewer-feed").hidden = false;
      el("live-status").textContent = state.status === "running" || state.status === "queued" ? "Mission active" :
        state.status === "complete" || state.status === "ready" ? "Ready" : "Connected";
      el("viewer-detail").textContent = state.detail;
      const steps = [...el("viewer-steps").children];
      const index = steps.findIndex((step) => step.dataset.phase === state.phase);
      steps.forEach((step, i) => {
        step.classList.toggle("done", state.status === "complete" || i < index);
        step.classList.toggle("active", state.status !== "complete" && i === index);
      });
    } catch {
      if (active) {
        el("viewer-feed").hidden = false;
        el("live-status").textContent = "Offline";
        el("viewer-detail").textContent = "Waiting for the warehouse connection.";
      }
    } finally {
      if (active) setTimeout(status, 900);
    }
  }
  async function camera(name) {
    if (!active) return;
    try {
      if (document.hidden) return;
      const response = await request("/api/viewer/camera/" + name, { cache: "no-store" }, remote ? 7000 : 3500);
      if (response.status === 403) { ended(); return; }
      if (!active) return;
      if (response.status !== 200) { clearCamera(name, response.status === 204 ? "Waiting" : "Offline"); return; }
      const blob = await response.blob();
      if (!active) return;
      const image = el(name + "-image");
      const next = URL.createObjectURL(blob);
      image.src = next;
      if (displayed[name]) URL.revokeObjectURL(displayed[name]);
      displayed[name] = next;
      image.hidden = false;
      el(name + "-video").classList.add("has-image");
      el(name + "-status").classList.add("live");
      el(name + "-status").textContent = "Live";
    } catch {
      if (active) clearCamera(name, "Offline");
    } finally {
      if (active) setTimeout(() => camera(name), remote ? 400 : 250);
    }
  }
  status();
  camera("driving");
  camera("fork");
})();
