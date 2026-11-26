(() => {
  const $ = (id) => document.getElementById(id);
  let state = null;
  let busy = false;
  let streamSession = null;
  let frameUrl = null;
  let noticeTimer = null;
  let fill = false;

  const feed = $("feed");
  const grid = $("tofGrid");
  for (let i = 0; i < 64; i++) {
    const cell = document.createElement("span");
    cell.className = "tof-cell";
    if ([27, 28, 35, 36].includes(i)) cell.classList.add("tof-middle");
    grid.append(cell);
  }

  function notify(text, hold = false) {
    clearTimeout(noticeTimer);
    $("notice").textContent = text;
    $("notice").hidden = !text;
    if (text && !hold) noticeTimer = setTimeout(() => ($("notice").hidden = true), 6500);
  }

  async function api(path, body = {}) {
    const res = await fetch("/api/" + path, {
      method: "POST",
      headers: { "Content-Type": "application/json", "X-CyberDuck": "1" },
      body: JSON.stringify(body),
      signal: AbortSignal.timeout(20000),
    });
    const data = await res.json().catch(() => ({}));
    if (!res.ok) throw Error(data.error || "请求失败");
    return data;
  }

  async function act(path, body) {
    if (busy) return;
    busy = true;
    render();
    try {
      state = await api(path, body);
      notify("");
      render();
    } catch (e) {
      notify(e.message || String(e));
    } finally {
      busy = false;
      render();
    }
  }

  // 激光 / 灯环：乐观更新，不阻塞其它按钮
  async function actFast(path, body, optimistic) {
    if (state && optimistic) {
      state = { ...state, ...optimistic(state) };
      render();
    }
    try {
      state = await api(path, body);
      notify("");
      render();
    } catch (e) {
      notify(e.message || String(e));
      try {
        const res = await fetch("/api/status");
        if (res.ok) state = await res.json();
      } catch {}
      render();
    }
  }

  function syncUrlHints() {
    const url = `${location.protocol}//${location.host}/`;
    $("hintUrl").textContent = url;
    $("configUrl").textContent = url;
  }

  function render() {
    const s = state;
    const cam = s?.camera;
    const spk = s?.speaker;
    const led = s?.led;
    const laser = s?.laser;

    if (s) {
      $("link").classList.add("online");
      $("link").replaceChildren(document.createElement("i"), document.createTextNode("小鸭在线"));
    } else {
      $("link").classList.remove("online");
      $("link").replaceChildren(document.createElement("i"), document.createTextNode("正在连接"));
    }

    const camRunning = !!cam?.running;
    const camReady = !!cam?.ready;
    $("videoStats").textContent = camRunning
      ? camReady
        ? `摄像头实时 · ${cam.fps || 0} fps`
        : "摄像头启动中"
      : "摄像头已关闭";
    document.querySelector(".camera-controls").dataset.state = camRunning ? "running" : "ready";
    $("startCamera").disabled = busy || camRunning;
    $("stopCamera").disabled = busy || !camRunning;
    $("snapshot").disabled = !camReady;
    $("cameraPlaceholder").hidden = camReady;
    feed.hidden = !camReady;
    document.querySelector(".reticle").hidden = !camReady;
    syncStream();

    const laserOn = !!laser?.running;
    $("lightOn").disabled = busy || laserOn;
    $("lightOff").disabled = busy || !laserOn;
    $("lightState").textContent = laserOn ? "激光：已打开" : "激光：关闭";
    $("laserQuick").textContent = laserOn ? "关闭激光" : "打开激光";
    $("laserQuick").classList.toggle("stop", laserOn);

    $("speakerTest").disabled = busy || !!spk?.busy;
    $("spkStop").disabled = busy || !spk?.busy;
    $("speakerVolumeValue").textContent = (spk?.volume ?? 100) + "%";
    $("voiceState").textContent = spk?.busy
      ? `播放中 · ${spk.tag || ""}`
      : spk?.error
        ? spk.error
        : "扬声器空闲";
    if (document.activeElement !== $("volume")) {
      $("volume").value = spk?.volume ?? 100;
      $("volumeLabel").textContent = (spk?.volume ?? 100) + "%";
    }

    const ledOn = !!led?.running && led.effect !== "off";
    $("ledQuick").setAttribute("aria-checked", String(ledOn));
    $("ledQuick").textContent = ledOn ? `灯环 · ${led.effect}` : "灯环";
    $("periChip").textContent = laserOn || ledOn ? "外设工作中" : "外设就绪";
    $("telemetry").textContent = [
      camRunning ? "摄像头开" : "摄像头关",
      laserOn ? "激光开" : "激光关",
      ledOn ? `灯效 ${led.effect}` : "灯环关",
    ].join(" · ");

    if (led?.effects && !$("ledEffects").dataset.ready) {
      $("ledEffects").innerHTML = led.effects
        .map((e) => `<button type="button" data-effect="${e.id}">${e.name}</button>`)
        .join("");
      $("ledEffects").dataset.ready = "1";
    }
    [...$("ledEffects").querySelectorAll("button")].forEach((b) => {
      b.disabled = busy;
      b.classList.toggle("active", led?.effect === b.dataset.effect);
    });
    if (document.activeElement !== $("ledBright")) {
      $("ledBright").value = led?.brightness ?? 64;
      $("ledBrightLabel").textContent = String(led?.brightness ?? 64);
    }

    [...document.querySelectorAll("[data-duck-sound]")].forEach((b) => {
      b.disabled = busy || !!spk?.busy;
      b.setAttribute("aria-pressed", String(!!spk?.busy && spk.tag === b.dataset.duckSound));
    });
  }

  function stopStream() {
    const s = streamSession;
    streamSession = null;
    if (s) {
      clearTimeout(s.timer);
      clearTimeout(s.timeout);
      s.abort?.abort();
    }
    feed.removeAttribute("src");
    if (frameUrl) {
      URL.revokeObjectURL(frameUrl);
      frameUrl = null;
    }
  }

  function startStream() {
    if (streamSession) return;
    const s = { seq: 0, abort: null, timer: null, timeout: null, errors: 0 };
    streamSession = s;
    const next = async () => {
      if (streamSession !== s) return;
      const started = performance.now();
      const ctrl = new AbortController();
      s.abort = ctrl;
      s.timeout = setTimeout(() => ctrl.abort(), 4000);
      let waitMs = 0;
      try {
        const res = await fetch("/api/camera/frame?after=" + s.seq, {
          cache: "no-store",
          signal: ctrl.signal,
        });
        clearTimeout(s.timeout);
        s.timeout = null;
        if (streamSession !== s) return;
        if (res.status === 204) s.errors = 0;
        else if (res.ok) {
          const seq = Number(res.headers.get("X-Frame-Seq"));
          if (Number.isFinite(seq) && seq > 0) s.seq = seq;
          const blob = await res.blob();
          if (streamSession !== s) return;
          const url = URL.createObjectURL(blob);
          const prev = frameUrl;
          frameUrl = url;
          feed.src = url;
          if (prev) URL.revokeObjectURL(prev);
          s.errors = 0;
          waitMs = Math.max(0, 1000 / 15 - (performance.now() - started));
        } else throw Error("HTTP " + res.status);
      } catch {
        clearTimeout(s.timeout);
        s.timeout = null;
        if (streamSession !== s) return;
        s.errors++;
        waitMs = Math.min(1000, 150 * s.errors);
      } finally {
        if (s.abort === ctrl) s.abort = null;
      }
      if (streamSession === s) {
        if (waitMs > 0) s.timer = setTimeout(next, waitMs);
        else next();
      }
    };
    next();
  }

  function syncStream() {
    const want = !!state?.camera?.running && !document.hidden;
    if (want && !streamSession) startStream();
    if (!want && streamSession) stopStream();
  }

  // ---- bindings ----
  $("startCamera").onclick = () => act("camera/start");
  $("stopCamera").onclick = () => act("camera/stop");
  $("lightOn").onclick = () =>
    actFast("laser/start", {}, (s) => ({ laser: { ...s.laser, running: true, error: "" } }));
  $("lightOff").onclick = () =>
    actFast("laser/stop", {}, (s) => ({ laser: { ...s.laser, running: false, error: "" } }));
  $("laserQuick").onclick = () => {
    const on = !!state?.laser?.running;
    actFast(on ? "laser/stop" : "laser/start", {}, (s) => ({
      laser: { ...s.laser, running: !on, error: "" },
    }));
  };
  $("speakerTest").onclick = () => act("speaker/play", { tag: "greet" });
  $("spkStop").onclick = () => act("speaker/stop");
  $("ledOff").onclick = () =>
    actFast("led/set", { effect: "off", brightness: +$("ledBright").value }, (s) => ({
      led: { ...s.led, effect: "off" },
    }));
  $("ledQuit").onclick = () =>
    actFast("led/stop", {}, (s) => ({ led: { ...s.led, running: false, effect: "off" } }));
  $("ledToggle").onclick = () => $("ledMenu").classList.toggle("open");
  $("ledQuick").onclick = () => $("ledMenu").classList.toggle("open");
  $("ledEffects").onclick = (e) => {
    const btn = e.target.closest("button[data-effect]");
    if (!btn) return;
    const effect = btn.dataset.effect;
    const brightness = +$("ledBright").value;
    actFast("led/set", { effect, brightness }, (s) => ({
      led: { ...s.led, running: true, effect, brightness },
    }));
  };
  $("duckCalls").onclick = (e) => {
    const btn = e.target.closest("[data-duck-sound]");
    if (!btn) return;
    act("speaker/play", { tag: btn.dataset.duckSound });
  };

  $("volume").oninput = () => {
    $("volumeLabel").textContent = $("volume").value + "%";
    $("speakerVolumeValue").textContent = $("volume").value + "%";
  };
  $("volume").onchange = () => act("speaker/volume", { volume: +$("volume").value });
  $("speakerVolume").onclick = () => $("config").showModal();
  $("ledBright").oninput = () => ($("ledBrightLabel").textContent = $("ledBright").value);

  $("fit").onclick = () => {
    fill = !fill;
    feed.classList.toggle("fill", fill);
    $("fit").setAttribute("aria-pressed", String(fill));
    $("fit").textContent = fill ? "适应画面" : "填满画面";
  };

  $("snapshot").onclick = async () => {
    try {
      const res = await fetch("/api/camera/frame");
      if (!res.ok) throw Error("画面尚未就绪");
      const url = URL.createObjectURL(await res.blob());
      const a = document.createElement("a");
      a.href = url;
      a.download = "cyberduck-" + Date.now() + ".jpg";
      a.click();
      setTimeout(() => URL.revokeObjectURL(url), 2000);
    } catch (e) {
      notify(e.message);
    }
  };

  $("clean").onclick = () => {
    document.body.dataset.hud = "video";
    $("restoreHud").hidden = false;
  };
  $("restoreHud").onclick = () => {
    document.body.dataset.hud = "all";
    $("restoreHud").hidden = true;
  };
  $("settings").onclick = () => $("config").showModal();
  $("closeConfig").onclick = () => $("config").close();
  $("full").onclick = async () => {
    try {
      if (!document.fullscreenElement) {
        await document.documentElement.requestFullscreen();
        $("full").setAttribute("aria-pressed", "true");
        $("fullLabel").textContent = "退出";
      } else {
        await document.exitFullscreen();
        $("full").setAttribute("aria-pressed", "false");
        $("fullLabel").textContent = "全屏";
      }
    } catch (e) {
      notify(e.message || "全屏失败");
    }
  };

  $("tofToggle").onclick = () => {
    const panel = $("tofPanel");
    const collapsed = panel.classList.toggle("is-collapsed");
    $("tofBody").hidden = collapsed;
    $("tofToggle").textContent = collapsed ? "展开" : "收起";
    $("tofToggle").setAttribute("aria-expanded", String(!collapsed));
  };
  $("openDepth").onclick = () => {
    $("tofPanel").classList.remove("is-collapsed");
    $("tofBody").hidden = false;
    $("tofToggle").textContent = "收起";
  };

  async function poll() {
    try {
      const res = await fetch("/api/status", { signal: AbortSignal.timeout(5000) });
      if (!res.ok) throw Error();
      state = await res.json();
      render();
    } catch {
      state = null;
      render();
      $("link").replaceChildren(document.createElement("i"), document.createTextNode("连接中断"));
    } finally {
      setTimeout(poll, 800);
    }
  }

  // measure HUD for ToF overlay
  function layoutHud() {
    const top = document.querySelector(".top");
    const bottom = document.querySelector(".bottom");
    const root = $("cockpit");
    if (top) root.style.setProperty("--hud-top", top.offsetHeight + 8 + "px");
    if (bottom) root.style.setProperty("--hud-bottom", bottom.offsetHeight + 8 + "px");
  }
  window.addEventListener("resize", layoutHud);
  document.addEventListener("visibilitychange", syncStream);
  window.addEventListener("pagehide", stopStream);

  syncUrlHints();
  layoutHud();
  poll();
  setTimeout(layoutHud, 300);
})();
