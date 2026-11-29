(() => {
  const el = (id) => document.getElementById(id);
  let opened = false, busy = false, revision = 0, invitation = null, relay = false, internet = false;
  let scopeChosen = false;
  const date = (seconds) => new Date(seconds * 1000).toLocaleTimeString([], { hour: "2-digit", minute: "2-digit" });
  function error(message = "") {
    el("share-error").textContent = message;
    el("share-error").hidden = !message;
  }
  function controls() {
    const scope = el("invite-scope").value;
    el("create-invitation").disabled = busy || !(scope === "internet" ? internet : relay);
    el("invite-scope").disabled = busy;
    el("scope-description").textContent = scope === "internet" ?
      "Guests can watch on mobile data or another Wi-Fi using an encrypted guest link." :
      "Local guests must be on your Wi-Fi. Run warehouse_phone.py --internet to enable remote access.";
    el("revoke-invitation").disabled = busy;
    el("create-invitation").textContent = invitation ? "Replace QR code" : "Create QR code";
  }
  function render(data) {
    relay = data.relay_available;
    internet = !!data.internet_available;
    el("invite-scope").options[1].disabled = !internet;
    if (!scopeChosen) el("invite-scope").value = data.scope || (internet ? "internet" : "local");
    if (!internet && el("invite-scope").value === "internet") el("invite-scope").value = "local";
    el("relay-note").textContent = internet ? "Internet viewer ready. HTTPS · read-only guests." :
      relay ? "Wi-Fi relay connected. Internet viewing is not active." :
      "Start warehouse_phone.py in Windows PowerShell to enable sharing.";
    el("active-invitation").hidden = !data.link;
    if (data.link !== invitation) {
      invitation = data.link;
      el("invite-link").value = invitation || "";
      if (invitation) el("invite-qr").src = "/api/share/qr?v=" + Math.floor(data.expires_at);
      else el("invite-qr").removeAttribute("src");
      el("copy-link").textContent = "Copy";
    }
    if (invitation) {
      el("invitation-access").textContent = data.scope === "internet" ? "Internet · HTTPS · Read-only" : "Wi-Fi · Read-only";
      const seconds = Math.max(0, Math.ceil(data.expires_at - Date.now() / 1000));
      el("invite-expiry").textContent = "Expires at " + date(data.expires_at) +
        " · " + Math.floor(seconds / 60) + "m " + seconds % 60 + "s left";
    }
    el("viewer-count").textContent = data.viewers_online + " viewer" + (data.viewers_online === 1 ? "" : "s") + " online";
    const list = el("device-list");
    list.replaceChildren();
    el("devices-empty").hidden = !!data.devices.length;
    for (const device of data.devices) {
      const card = document.createElement("li");
      card.className = "device-card";
      const info = document.createElement("div");
      const name = document.createElement("strong");
      name.textContent = device.name;
      const about = document.createElement("p");
      about.className = "muted";
      about.textContent = device.type + " · " + (device.access === "operator" ? "Operator" :
        "Read-only guest · " + (device.connection === "internet" ? "Internet" : "Wi-Fi"));
      const time = document.createElement("p");
      time.className = "muted";
      time.textContent = "Connected " + date(device.connected_at) + " · Seen " + date(device.last_seen);
      info.append(name, about, time);
      const status = document.createElement("span");
      status.className = "device-state" + (device.online ? " online" : "");
      status.textContent = device.online ? "● Online" : "○ Offline";
      card.append(info, status);
      if (device.access === "viewer") {
        const button = document.createElement("button");
        button.className = "danger";
        button.type = "button";
        button.textContent = "Disconnect";
        button.disabled = busy;
        button.addEventListener("click", () => change("/api/share/disconnect", { id: device.id }));
        card.append(button);
      }
      list.append(card);
    }
    controls();
  }
  async function refresh() {
    const seenRevision = revision;
    try {
      const response = await fetch("/api/share", { cache: "no-store", signal: AbortSignal.timeout(3500) });
      if (!response.ok) throw new Error("Could not load sharing status.");
      const data = await response.json();
      if (seenRevision === revision) render(data);
    } catch {
      if (seenRevision === revision) {
        relay = false;
        internet = false;
        el("relay-note").textContent = "Sharing status unavailable. Waiting for the dashboard.";
        controls();
      }
    }
  }
  async function change(path, data) {
    if (busy) return;
    busy = true;
    revision++;
    controls();
    error();
    try {
      const response = await fetch(path, {
        method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(data),
        signal: AbortSignal.timeout(4000)
      });
      if (!response.ok) {
        const result = await response.json().catch(() => ({}));
        throw new Error(result.error || "Could not update the invitation.");
      }
    } catch (problem) { error(problem.message); }
    finally {
      busy = false;
      revision++;
      await refresh();
      controls();
    }
  }
  function show(value) {
    opened = value;
    document.body.dataset.shareOpen = String(value);
    el("sharing-panel").hidden = !value;
    el("open-sharing").setAttribute("aria-expanded", String(value));
    window.scrollTo(0, 0);
    if (value) refresh();
  }
  el("open-sharing").addEventListener("click", () => show(!opened));
  el("close-sharing").addEventListener("click", () => show(false));
  el("invite-form").addEventListener("submit", (event) => {
    event.preventDefault();
    change("/api/share/create", { minutes: Number(el("invite-minutes").value), scope: el("invite-scope").value });
  });
  el("invite-scope").addEventListener("change", () => { scopeChosen = true; controls(); });
  el("revoke-invitation").addEventListener("click", () => change("/api/share/revoke", {}));
  el("copy-link").addEventListener("click", async () => {
    const field = el("invite-link");
    field.focus();
    field.select();
    field.setSelectionRange(0, field.value.length);
    try {
      if (navigator.clipboard) await navigator.clipboard.writeText(field.value);
      else if (!document.execCommand("copy")) throw new Error();
      el("copy-link").textContent = "Copied";
    } catch { el("copy-link").textContent = "Select & copy"; }
  });
  async function poll() {
    if (opened && !busy && !document.hidden) await refresh();
    setTimeout(poll, 1500);
  }
  poll();
})();
