(() => {
  'use strict';

  const TIERS = ['Auto', 'Ultra', 'High', 'Medium', 'Low', 'Eco'];
  const SPEEDS = [0.5, 0.75, 1.0, 1.25, 1.5];
  const SW_RE = /swiftshader|llvmpipe|software|basic render|softpipe|lavapipe/i;
  const CN_WV_RE = /MicroMessenger|QQ\/|TIM\/|BiliApp|BytedanceWebview|aweme|Quark|UCBrowser|baiduboxapp|HuaweiBrowser|ArkWeb/i;
  const MOB_UA_RE = /Android|iPhone|iPad|iPod|HarmonyOS|OpenHarmony|Mobile/i;

  const HOST_MOBILE = 1, HOST_LOW_SPEC = 2, HOST_SEVERE_MEM = 4, HOST_CN_WEBVIEW = 8, HOST_SOFTWARE = 16;

  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas');

  let Module = null, api = null, ready = false;
  let catalog = null;
  let currentModelId = null;
  let currentMotionId = 'idle';
  let currentVmdCache = new Map(); // url -> Uint8Array
  let textureBitmapCache = new Map(); // url -> ImageBitmap | HTMLImageElement
  let audioEl = null;
  let audioMuted = false;
  let speedIdx = 2; // 1.0x
  let isDarkTheme = false;
  let isBusy = false;
  let isScrubbing = false;
  let drsScale = 1.0;
  let lowFpsStreak = 0;
  let toastTimer = 0;

  function showToast(msg, ms = 2400) {
    const el = $('toast');
    if (!el) return;
    el.textContent = msg;
    el.hidden = false;
    if (toastTimer) clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { el.hidden = true; }, ms);
  }

  function setProgress(frac, stage, bytesText) {
    const pct = Math.max(0, Math.min(100, Math.round(frac * 100)));
    $('progress-fill').style.width = `${pct}%`;
    $('progress-pct').textContent = `${pct}%`;
    if (stage !== undefined) $('loading-stage').textContent = stage;
    if (bytesText !== undefined) $('loading-bytes').textContent = bytesText;
  }

  function showError(msg) {
    const el = $('loading-error');
    el.textContent = msg;
    el.hidden = false;
    $('loading-stage').textContent = '無法啟動 3D 渲染核心';
  }

  function fmtTime(sec) {
    const s = Math.max(0, Math.floor(sec || 0));
    const m = Math.floor(s / 60);
    const r = s % 60;
    return `${String(m).padStart(2, '0')}:${String(r).padStart(2, '0')}`;
  }

  function fmtMB(b) {
    return `${(b / 1048576).toFixed(2)} MB`;
  }

  function detectHostFlags() {
    const ua = navigator.userAgent || '';
    const coarse = !!window.matchMedia?.('(pointer: coarse)').matches;
    const minSide = Math.min(window.screen?.width || 9999, window.screen?.height || 9999);
    const isMobile = MOB_UA_RE.test(ua) || (navigator.maxTouchPoints > 1 && (coarse || minSide <= 840));
    const isCnWv = CN_WV_RE.test(ua);
    const mem = Number(navigator.deviceMemory) || 0;
    const cores = Number(navigator.hardwareConcurrency) || 0;

    let flags = 0;
    if (isMobile) flags |= HOST_MOBILE;
    if (isCnWv) flags |= HOST_CN_WEBVIEW;
    if ((mem > 0 && mem <= 4) || (cores > 0 && cores <= 4)) flags |= HOST_LOW_SPEC;
    if (mem > 0 && mem <= 3) flags |= HOST_SEVERE_MEM;

    // Quick software renderer pre-probe so WebGL2 antialias matches Robin-in-C optimization
    try {
      const probe = document.createElement('canvas');
      const gl = probe.getContext('webgl2');
      if (gl) {
        const ext = gl.getExtension('WEBGL_debug_renderer_info');
        const rend = ext ? gl.getParameter(ext.UNMASKED_RENDERER_WEBGL) : gl.getParameter(gl.RENDERER);
        if (SW_RE.test(String(rend || ''))) flags |= HOST_SOFTWARE;
        gl.getExtension('WEBGL_lose_context')?.loseContext();
      }
    } catch {}
    return { flags, isMobile };
  }

  const host = detectHostFlags();

  /* Zero-copy streaming gzip download directly into WASM linear memory */
  async function fetchGzToWasm(url, hintBytes, onProgress) {
    const res = await fetch(url);
    if (!res.ok) throw new Error(`下載失敗 HTTP ${res.status}: ${url}`);
    const total = parseInt(res.headers.get('content-length') || '0', 10) || hintBytes || 1;
    let netGot = 0;

    let ptr = 0, cap = 0, got = 0;
    const ensureCap = (need) => {
      if (need <= cap && ptr) return;
      const next = Module._malloc(need);
      if (!next) throw new Error('WebAssembly 記憶體不足');
      if (ptr) {
        if (got > 0) Module.HEAPU8.copyWithin(next, ptr, ptr + got);
        Module._free(ptr);
      }
      ptr = next;
      cap = need;
    };

    ensureCap(Math.max(Math.round(total * 2.1), 1048576));

    const isGz = /\.gz(\?|$)/i.test(url);
    if (isGz && typeof DecompressionStream === 'function' && res.body?.pipeThrough) {
      let stream = res.body;
      if (typeof TransformStream === 'function') {
        stream = stream.pipeThrough(new TransformStream({
          transform(chunk, ctrl) {
            netGot += chunk.byteLength;
            if (onProgress) onProgress(Math.min(1, netGot / total), netGot, total);
            ctrl.enqueue(chunk);
          },
        }));
      }
      const reader = stream.pipeThrough(new DecompressionStream('gzip')).getReader();
      for (;;) {
        const { done, value } = await reader.read();
        if (done) break;
        if (got + value.byteLength > cap) {
          ensureCap(Math.max(got + value.byteLength, Math.round(cap * 1.4)));
        }
        Module.HEAPU8.set(value, ptr + got);
        got += value.byteLength;
      }
      return { ptr, len: got };
    }

    const buf = new Uint8Array(await res.arrayBuffer());
    if (onProgress) onProgress(1, buf.byteLength, buf.byteLength);
    ensureCap(buf.byteLength);
    Module.HEAPU8.set(buf, ptr);
    return { ptr, len: buf.byteLength };
  }

  async function fetchGzBytes(url) {
    if (currentVmdCache.has(url)) return currentVmdCache.get(url);
    const res = await fetch(url);
    if (!res.ok) throw new Error(`HTTP ${res.status}: ${url}`);
    let out;
    if (/\.gz(\?|$)/i.test(url) && typeof DecompressionStream === 'function' && res.body?.pipeThrough) {
      const ds = res.body.pipeThrough(new DecompressionStream('gzip'));
      out = new Uint8Array(await new Response(ds).arrayBuffer());
    } else {
      out = new Uint8Array(await res.arrayBuffer());
    }
    currentVmdCache.set(url, out);
    return out;
  }

  async function loadImageCached(url, maxDim) {
    const key = `${url}@${maxDim}`;
    if (textureBitmapCache.has(key)) return textureBitmapCache.get(key);
    const res = await fetch(url);
    if (!res.ok) throw new Error(`貼圖載入失敗: ${url}`);
    const blob = await res.blob();
    let img;
    if (typeof createImageBitmap === 'function') {
      const raw = await createImageBitmap(blob, { imageOrientation: 'none', premultiplyAlpha: 'none', colorSpaceConversion: 'none' });
      if (maxDim > 0 && (raw.width > maxDim || raw.height > maxDim)) {
        const scale = maxDim / Math.max(raw.width, raw.height);
        const tw = Math.max(1, Math.round(raw.width * scale));
        const th = Math.max(1, Math.round(raw.height * scale));
        img = await createImageBitmap(raw, { resizeWidth: tw, resizeHeight: th, resizeQuality: 'high' });
        raw.close();
      } else {
        img = raw;
      }
    } else {
      img = await new Promise((resolve, reject) => {
        const el = new Image();
        const objUrl = URL.createObjectURL(blob);
        el.onload = () => { URL.revokeObjectURL(objUrl); resolve(el); };
        el.onerror = (e) => { URL.revokeObjectURL(objUrl); reject(e); };
        el.src = objUrl;
      });
    }
    textureBitmapCache.set(key, img);
    return img;
  }

  function resizeCanvas() {
    if (!ready || !api) return;
    const rect = canvas.getBoundingClientRect();
    const cssW = Math.max(1, Math.round(rect.width));
    const cssH = Math.max(1, Math.round(rect.height));
    const maxDpr = Math.min(window.devicePixelRatio || 1, api.maxDpr());
    let w = Math.max(1, Math.round(cssW * maxDpr * drsScale));
    let h = Math.max(1, Math.round(cssH * maxDpr * drsScale));
    const maxPx = api.maxPixels();
    if (maxPx > 0 && w * h > maxPx) {
      const s = Math.sqrt(maxPx / (w * h));
      w = Math.max(1, Math.round(w * s));
      h = Math.max(1, Math.round(h * s));
    }
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
      api.resize(w, h);
    }
  }

  function stopAudio() {
    if (audioEl) {
      audioEl.pause();
      audioEl.currentTime = 0;
    }
  }

  function syncAudioWithVmd(forcePlay = false, seekTo = null) {
    if (!audioEl || !ready || api.getMotionMode() !== 2) return;
    const paused = api.getPaused() !== 0;
    const rate = SPEEDS[speedIdx];
    if (Math.abs(audioEl.playbackRate - rate) > 0.001) audioEl.playbackRate = rate;
    audioEl.muted = audioMuted;
    if (seekTo !== null && Number.isFinite(seekTo)) {
      audioEl.currentTime = Math.max(0, seekTo);
    }
    if (paused) {
      if (!audioEl.paused) audioEl.pause();
    } else if (audioEl.paused && forcePlay) {
      audioEl.play().catch(() => {});
    }
  }

  async function loadModelById(modelId, isInitial = false) {
    if (isBusy) return;
    const model = catalog.models.find((m) => m.id === modelId);
    if (!model) return;
    isBusy = true;
    updateCardStates();

    const loadingScreen = $('loading-screen');
    if (isInitial) {
      loadingScreen.classList.remove('hidden');
      setProgress(0.08, `正在下載模型：${model.name}`, '');
    } else {
      showToast(`正在切換模型：${model.name}`, 4000);
    }

    try {
      const { ptr, len } = await fetchGzToWasm(model.pack, model.packBytes, (f, got, tot) => {
        if (isInitial) setProgress(0.10 + f * 0.48, `串流載入模型封包：${model.name}`, `${fmtMB(got)} / ${fmtMB(tot)}`);
      });

      const rect = canvas.getBoundingClientRect();
      const dpr = Math.min(window.devicePixelRatio || 1, 2.0);
      const cw = Math.max(1, Math.round(rect.width * dpr));
      const ch = Math.max(1, Math.round(rect.height * dpr));
      canvas.width = cw;
      canvas.height = ch;

      if (isInitial) setProgress(0.62, '正在建立 WebGL2 著色器與 GPU 骨骼紋理...', '');
      const rc = api.loadModel(ptr, len, cw, ch);
      if (rc !== 0) {
        Module._free(ptr);
        throw new Error(api.lastErr() || `模型初始化失敗 (code ${rc})`);
      }

      ready = true;
      currentModelId = model.id;
      resizeCanvas();

      // Upload WebP textures (in parallel batches, cached across form swaps!)
      const nTex = api.texCount();
      const maxTex = api.maxTexDim();
      let doneTex = 0;
      const tasks = [];
      for (let i = 0; i < nTex; i++) {
        const file = api.texFile(i);
        if (!file) continue;
        const srgb = api.texIsSrgb(i);
        const isToon = api.texIsToon(i);
        tasks.push(
          loadImageCached(file, isToon ? 0 : maxTex).then((img) => {
            window.__c2UploadImg = img;
            api.uploadTexImg(i, srgb, isToon);
            window.__c2UploadImg = null;
            doneTex++;
            if (isInitial) {
              setProgress(0.65 + (doneTex / Math.max(1, nTex)) * 0.34,
                          `上傳高解析 WebP 材質 (${doneTex}/${nTex})`, '');
            }
          })
        );
      }
      await Promise.all(tasks);

      $('active-model-label').textContent = model.name;
      $('model-stats').textContent = `${(api.modelTris() / 1000).toFixed(1)}k 三角面 · ${api.modelBones()} 骨骼`;
      refreshHardwareInfo();

      if (isInitial) {
        setProgress(1, '就緒', '');
        setTimeout(() => loadingScreen.classList.add('hidden'), 180);
      } else {
        // Re-apply active motion onto the newly loaded model seamlessly!
        isBusy = false;
        await selectMotionById(currentMotionId, false);
        showToast(`已切換至 ${model.name}`);
        updateCardStates();
        return;
      }
    } catch (err) {
      console.error(err);
      if (isInitial) showError(err.message || String(err));
      else showToast(`切換失敗：${err.message || err}`, 3500);
    } finally {
      isBusy = false;
      updateCardStates();
    }
  }

  async function selectMotionById(motionId, userTriggered = true) {
    if (!ready || isBusy) return;
    const mot = catalog.motions.find((m) => m.id === motionId);
    if (!mot) return;

    currentMotionId = mot.id;
    updateCardStates();
    $('dock-motion-name').textContent = mot.name;

    if (mot.type === 'proc') {
      stopAudio();
      $('timeline-wrap').hidden = true;
      $('btn-audio').hidden = true;
      api.setMotionMode(mot.preset === 1 ? 1 : 0);
      api.setPaused(0);
      updatePlayIcon();
      return;
    }

    if (mot.type === 'vmd') {
      isBusy = true;
      updateCardStates();
      if (userTriggered) showToast(`正在載入動作：${mot.name}`, 2500);
      try {
        const [vmdBytes, facBytes] = await Promise.all([
          fetchGzBytes(mot.vmd),
          mot.fac ? fetchGzBytes(mot.fac) : Promise.resolve(null),
        ]);
        const vPtr = Module._malloc(vmdBytes.byteLength);
        Module.HEAPU8.set(vmdBytes, vPtr);
        let fPtr = 0, fLen = 0;
        if (facBytes) {
          fPtr = Module._malloc(facBytes.byteLength);
          Module.HEAPU8.set(facBytes, fPtr);
          fLen = facBytes.byteLength;
        }
        const rc = api.loadVmd(vPtr, vmdBytes.byteLength, fPtr, fLen);
        Module._free(vPtr);
        if (fPtr) Module._free(fPtr);
        if (rc !== 0) throw new Error(api.lastErr() || 'VMD 解析失敗');

        const dur = api.getDuration();
        $('timeline-slider').max = String(dur > 0 ? dur : 30);
        $('timeline-slider').value = '0';
        $('timeline-text').textContent = `00:00 / ${fmtTime(dur)}`;
        $('timeline-wrap').hidden = false;

        if (mot.audio) {
          if (!audioEl || !audioEl.src.endsWith(mot.audio)) {
            stopAudio();
            audioEl = new Audio(mot.audio);
            audioEl.loop = true;
            audioEl.preload = 'auto';
          }
          audioEl.currentTime = 0;
          audioEl.playbackRate = SPEEDS[speedIdx];
          audioEl.muted = audioMuted;
          $('btn-audio').hidden = false;
          if (userTriggered) audioEl.play().catch(() => {});
        } else {
          stopAudio();
          $('btn-audio').hidden = true;
        }
        api.setPaused(0);
        updatePlayIcon();
      } catch (err) {
        console.error(err);
        showToast(`動作載入失敗：${err.message || err}`, 3200);
      } finally {
        isBusy = false;
        updateCardStates();
      }
    }
  }

  async function loadLocalVmdFile(file) {
    if (!ready || !file) return;
    try {
      const buf = new Uint8Array(await file.arrayBuffer());
      const ptr = Module._malloc(buf.byteLength);
      Module.HEAPU8.set(buf, ptr);
      const rc = api.loadVmd(ptr, buf.byteLength, 0, 0);
      Module._free(ptr);
      if (rc !== 0) throw new Error(api.lastErr() || '非標準 VMD 檔案');
      stopAudio();
      currentMotionId = '__local__';
      updateCardStates();
      const label = file.name.replace(/\.vmd$/i, '');
      $('dock-motion-name').textContent = label;
      const dur = api.getDuration();
      $('timeline-slider').max = String(dur > 0 ? dur : 10);
      $('timeline-slider').value = '0';
      $('timeline-wrap').hidden = false;
      $('btn-audio').hidden = true;
      api.setPaused(0);
      updatePlayIcon();
      showToast(`已載入本機動作：${label}`);
    } catch (err) {
      showToast(`無法讀取 VMD：${err.message || err}`, 3200);
    }
  }

  function updatePlayIcon() {
    if (!ready) return;
    const paused = api.getPaused() !== 0;
    $('icon-pause').hidden = paused;
    $('icon-play').hidden = !paused;
  }

  function refreshHardwareInfo() {
    if (!ready) return;
    const tier = api.getTier();
    $('tier-badge').textContent = TIERS[tier] || 'Auto';
    $('gpu-info').textContent = api.gpuInfo();
  }

  function updateCardStates() {
    document.querySelectorAll('[data-model-id]').forEach((el) => {
      el.classList.toggle('active', el.dataset.modelId === currentModelId);
      el.disabled = isBusy;
    });
    document.querySelectorAll('[data-motion-id]').forEach((el) => {
      el.classList.toggle('active', el.dataset.motionId === currentMotionId);
      el.disabled = isBusy;
    });
  }

  function renderCatalogUI() {
    const mList = $('model-list');
    mList.innerHTML = '';
    catalog.models.forEach((m) => {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'item-card';
      btn.dataset.modelId = m.id;
      btn.innerHTML = `
        <div>
          <div class="item-card-title">${m.name}</div>
          <div class="item-card-sub">${m.subtitle}</div>
        </div>
        <span class="item-tag">${m.tag}</span>
      `;
      btn.addEventListener('click', () => {
        if (m.id !== currentModelId) loadModelById(m.id, false);
      });
      mList.appendChild(btn);
    });

    const motList = $('motion-list');
    motList.innerHTML = '';
    catalog.motions.forEach((mot) => {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'item-card';
      btn.dataset.motionId = mot.id;
      const badge = mot.type === 'vmd' ? `${Math.round(mot.duration)}s VMD` : '即時';
      btn.innerHTML = `
        <div>
          <div class="item-card-title">${mot.name}</div>
          <div class="item-card-sub">${mot.subtitle}</div>
        </div>
        <span class="item-tag">${badge}</span>
      `;
      btn.addEventListener('click', () => selectMotionById(mot.id, true));
      motList.appendChild(btn);
    });
    updateCardStates();
  }

  function setupInteractions() {
    // Open panel by default on desktop/tablet, collapsed on mobile for full-screen view
    const openByDefault = window.innerWidth > 900;
    document.body.classList.toggle('panel-open', openByDefault);
    $('btn-panel-toggle').setAttribute('aria-expanded', String(openByDefault));

    const togglePanel = (force) => {
      const next = force !== undefined ? force : !document.body.classList.contains('panel-open');
      document.body.classList.toggle('panel-open', next);
      $('btn-panel-toggle').setAttribute('aria-expanded', String(next));
    };

    $('btn-panel-toggle').addEventListener('click', () => togglePanel());
    $('btn-panel-close').addEventListener('click', () => togglePanel(false));
    $('panel-handle').addEventListener('click', () => togglePanel(false));

    // Tabs
    document.querySelectorAll('.tab-btn').forEach((btn) => {
      btn.addEventListener('click', () => {
        document.querySelectorAll('.tab-btn').forEach((b) => {
          b.classList.toggle('active', b === btn);
          b.setAttribute('aria-selected', String(b === btn));
        });
        document.querySelectorAll('.tab-pane').forEach((p) => {
          p.classList.toggle('active', p.id === `tab-${btn.dataset.tab}`);
        });
      });
    });

    // Theme Toggle (Light Studio Ivory <-> Dark Gallery Charcoal)
    $('btn-theme').addEventListener('click', () => {
      isDarkTheme = !isDarkTheme;
      document.body.classList.toggle('theme-dark', isDarkTheme);
      const meta = document.querySelector('meta[name="theme-color"]');
      if (meta) meta.content = isDarkTheme ? '#181a1e' : '#eae7e1';
      if (ready) api.setBgDark(isDarkTheme ? 1.0 : 0.0);
    });

    // Camera Presets & Reset
    $('btn-reset-cam').addEventListener('click', () => {
      if (ready) api.preset(0);
    });

    document.querySelectorAll('#cam-presets .seg-btn').forEach((btn) => {
      btn.addEventListener('click', () => {
        document.querySelectorAll('#cam-presets .seg-btn').forEach((b) => b.classList.toggle('active', b === btn));
        if (ready) api.preset(Number(btn.dataset.preset));
      });
    });

    // Expression Presets
    document.querySelectorAll('#expr-presets .seg-btn').forEach((btn) => {
      btn.addEventListener('click', () => {
        document.querySelectorAll('#expr-presets .seg-btn').forEach((b) => b.classList.toggle('active', b === btn));
        if (ready) api.setOption(8, Number(btn.dataset.expr));
      });
    });

    $('btn-blink-now').addEventListener('click', () => {
      if (ready) api.setOption(9, 1);
    });

    // Quality Tier Buttons
    document.querySelectorAll('#tier-grid .seg-btn').forEach((btn) => {
      btn.addEventListener('click', () => {
        document.querySelectorAll('#tier-grid .seg-btn').forEach((b) => b.classList.toggle('active', b === btn));
        if (ready) {
          drsScale = 1.0;
          lowFpsStreak = 0;
          api.setTier(Number(btn.dataset.tier));
          resizeCanvas();
          refreshHardwareInfo();
        }
      });
    });

    // Lighting Sliders
    const updateLight = () => {
      if (ready) api.setLight(Number($('light-yaw').value), Number($('light-pitch').value));
    };
    $('light-yaw').addEventListener('input', updateLight);
    $('light-pitch').addEventListener('input', updateLight);

    // Feature Toggles
    document.querySelectorAll('.toggle-item input[data-opt]').forEach((cb) => {
      cb.addEventListener('change', () => {
        if (ready) api.setOption(Number(cb.dataset.opt), cb.checked ? 1 : 0);
      });
    });

    // Playback Dock Controls
    $('btn-play').addEventListener('click', () => {
      if (!ready) return;
      const next = api.getPaused() ? 0 : 1;
      api.setPaused(next);
      updatePlayIcon();
      syncAudioWithVmd(next === 0);
    });

    $('btn-audio').addEventListener('click', () => {
      audioMuted = !audioMuted;
      $('icon-vol-on').hidden = audioMuted;
      $('icon-vol-off').hidden = !audioMuted;
      if (audioEl) {
        audioEl.muted = audioMuted;
        if (!audioMuted && ready && api.getMotionMode() === 2 && !api.getPaused()) {
          audioEl.play().catch(() => {});
        }
      }
    });

    $('btn-speed').addEventListener('click', () => {
      speedIdx = (speedIdx + 1) % SPEEDS.length;
      const sp = SPEEDS[speedIdx];
      $('btn-speed').textContent = `${sp.toFixed(sp % 1 === 0 ? 1 : 2)}x`;
      if (ready) api.setSpeed(sp);
      if (audioEl) audioEl.playbackRate = sp;
    });

    const slider = $('timeline-slider');
    slider.addEventListener('pointerdown', () => { isScrubbing = true; });
    slider.addEventListener('input', () => {
      if (!ready) return;
      const t = Number(slider.value);
      api.seek(t);
      $('timeline-text').textContent = `${fmtTime(t)} / ${fmtTime(api.getDuration())}`;
      if (audioEl) audioEl.currentTime = t;
    });
    const endScrub = () => { isScrubbing = false; };
    slider.addEventListener('pointerup', endScrub);
    slider.addEventListener('change', endScrub);

    // Local VMD Upload & Drag-and-Drop
    $('btn-upload-vmd').addEventListener('click', () => $('input-vmd').click());
    $('input-vmd').addEventListener('change', (e) => {
      const f = e.target.files?.[0];
      if (f) loadLocalVmdFile(f);
      e.target.value = '';
    });

    const dropOverlay = $('drop-overlay');
    let dragDepth = 0;
    window.addEventListener('dragenter', (e) => {
      e.preventDefault();
      dragDepth++;
      dropOverlay.hidden = false;
    });
    window.addEventListener('dragover', (e) => e.preventDefault());
    window.addEventListener('dragleave', () => {
      dragDepth = Math.max(0, dragDepth - 1);
      if (dragDepth === 0) dropOverlay.hidden = true;
    });
    window.addEventListener('drop', (e) => {
      e.preventDefault();
      dragDepth = 0;
      dropOverlay.hidden = true;
      const f = e.dataTransfer?.files?.[0];
      if (f && /\.vmd$/i.test(f.name)) loadLocalVmdFile(f);
      else if (f) showToast('請拖曳 .vmd 格式的動作檔案');
    });

    // Pointer / Mouse / Multi-touch Orbit, Pan, Pinch-Zoom, Double-Tap Reset
    const pointers = new Map();
    let lastPinchDist = 0;
    let lastMid = null;
    let lastTapTime = 0;

    canvas.addEventListener('contextmenu', (e) => e.preventDefault());
    canvas.addEventListener('pointerdown', (e) => {
      canvas.setPointerCapture(e.pointerId);
      pointers.set(e.pointerId, { x: e.clientX, y: e.clientY, btn: e.button });
      if (pointers.size === 2) {
        const pts = [...pointers.values()];
        lastPinchDist = Math.hypot(pts[1].x - pts[0].x, pts[1].y - pts[0].y);
        lastMid = { x: (pts[0].x + pts[1].x) * 0.5, y: (pts[0].y + pts[1].y) * 0.5 };
      } else if (pointers.size === 1) {
        const now = performance.now();
        if (now - lastTapTime < 280 && ready) api.preset(0);
        lastTapTime = now;
      }
    });

    canvas.addEventListener('pointermove', (e) => {
      if (!ready || !pointers.has(e.pointerId)) return;
      const prev = pointers.get(e.pointerId);
      const dx = e.clientX - prev.x;
      const dy = e.clientY - prev.y;
      prev.x = e.clientX;
      prev.y = e.clientY;

      if (pointers.size === 1) {
        if (prev.btn === 2 || prev.btn === 1 || e.shiftKey) {
          api.pan(dx, dy, canvas.clientHeight);
        } else {
          api.orbit(dx, dy);
        }
      } else if (pointers.size === 2) {
        const pts = [...pointers.values()];
        const dist = Math.hypot(pts[1].x - pts[0].x, pts[1].y - pts[0].y);
        const mid = { x: (pts[0].x + pts[1].x) * 0.5, y: (pts[0].y + pts[1].y) * 0.5 };
        if (lastPinchDist > 0) api.zoom((dist - lastPinchDist) * 0.032);
        if (lastMid) api.pan(mid.x - lastMid.x, mid.y - lastMid.y, canvas.clientHeight);
        lastPinchDist = dist;
        lastMid = mid;
      }
    });

    const endPointer = (e) => {
      pointers.delete(e.pointerId);
      if (pointers.size < 2) { lastPinchDist = 0; lastMid = null; }
    };
    canvas.addEventListener('pointerup', endPointer);
    canvas.addEventListener('pointercancel', endPointer);

    canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      if (ready) api.zoom(-Math.sign(e.deltaY) * Math.min(2.2, Math.abs(e.deltaY) * 0.012 + 0.35));
    }, { passive: false });

    // Keyboard Shortcuts
    window.addEventListener('keydown', (e) => {
      if (!ready || e.target?.tagName === 'INPUT') return;
      if (e.code === 'Space') {
        e.preventDefault();
        $('btn-play').click();
      } else if (e.key === 'r' || e.key === 'R') {
        api.preset(0);
      } else if (e.key === 'F1') { e.preventDefault(); api.preset(0); }
      else if (e.key === 'F2') { e.preventDefault(); api.preset(1); }
      else if (e.key === 'F3') { e.preventDefault(); api.preset(2); }
      else if (e.key === 'F4') { e.preventDefault(); api.preset(3); }
    });

    // Resize, Visibility & WebGL Context Recovery
    window.addEventListener('resize', resizeCanvas);
    document.addEventListener('visibilitychange', () => {
      if (api) api.setHidden(document.hidden ? 1 : 0);
      if (document.hidden && audioEl && !audioEl.paused) audioEl.pause();
      else if (!document.hidden) syncAudioWithVmd(true);
    });
    canvas.addEventListener('webglcontextlost', (e) => {
      e.preventDefault();
      if (api) api.setContextLost(1);
      showToast('WebGL 環境暫時中斷，正在恢復...', 4000);
    });
    canvas.addEventListener('webglcontextrestored', () => {
      if (api) api.setContextLost(0);
      if (currentModelId) loadModelById(currentModelId, false);
    });
  }

  function startTelemetryLoop() {
    /* Smooth 60Hz audio-master sync: when music is playing, gently align VMD time to audio clock
     * WITHOUT ever seeking audioEl.currentTime (zero audio buffer flush, zero stutter!). */
    function audioSyncTick() {
      if (ready && api && !document.hidden && !isScrubbing &&
          api.getMotionMode() === 2 && api.getPaused() === 0 &&
          audioEl && !audioEl.paused && audioEl.readyState >= 2) {
        const dur = api.getDuration();
        const at = dur > 0 ? (audioEl.currentTime % dur) : audioEl.currentTime;
        const vt = api.getTime();
        if (Math.abs(at - vt) > 0.035) {
          api.syncTime(at);
        }
      }
      requestAnimationFrame(audioSyncTick);
    }
    requestAnimationFrame(audioSyncTick);

    setInterval(() => {
      if (!ready || !api || document.hidden) return;
      const fps = Math.round(api.fps());
      $('fps-val').textContent = fps > 0 ? String(fps) : '--';

      if (api.getMotionMode() === 2 && !isScrubbing) {
        const t = api.getTime();
        const dur = api.getDuration();
        if (dur > 0) {
          $('timeline-slider').value = String(t);
          $('timeline-text').textContent = `${fmtTime(t)} / ${fmtTime(dur)}`;
        }
      }

      // Gentle dynamic resolution watchdog on mobile if sustained < 24 FPS
      if (host.isMobile && fps > 0 && fps < 24 && drsScale > 0.72) {
        lowFpsStreak++;
        if (lowFpsStreak >= 4) {
          drsScale = Math.max(0.72, drsScale - 0.12);
          lowFpsStreak = 0;
          resizeCanvas();
        }
      } else {
        lowFpsStreak = 0;
      }
    }, 250);
  }

  async function boot() {
    setupInteractions();
    setProgress(0.03, '載入資源目錄與 C11 WASM 核心...', '');
    try {
      const [catRes, mod] = await Promise.all([
        fetch('assets/catalog.json?v=20261229v3').then((r) => {
          if (!r.ok) throw new Error('無法讀取 catalog.json');
          return r.json();
        }),
        createC2Module({
          locateFile: (p) => (p.endsWith('.wasm') ? `${p}?v=20261229v3` : p),
        }),
      ]);
      catalog = catRes;
      Module = mod;
      api = {
        setHostFlags:   Module.cwrap('c2_web_set_host_flags', null, ['number']),
        setHidden:      Module.cwrap('c2_web_set_hidden', null, ['number']),
        loadModel:      Module.cwrap('c2_web_load_model', 'number', ['number', 'number', 'number', 'number']),
        texCount:       Module.cwrap('c2_web_tex_count', 'number', []),
        texFile:        Module.cwrap('c2_web_tex_file', 'string', ['number']),
        texIsSrgb:      Module.cwrap('c2_web_tex_is_srgb', 'number', ['number']),
        texIsToon:      Module.cwrap('c2_web_tex_is_toon', 'number', ['number']),
        uploadTexImg:   Module.cwrap('c2_web_upload_tex_img', 'number', ['number', 'number', 'number']),
        loadVmd:        Module.cwrap('c2_web_load_vmd', 'number', ['number', 'number', 'number', 'number']),
        setMotionMode:  Module.cwrap('c2_web_set_motion_mode', null, ['number']),
        getMotionMode:  Module.cwrap('c2_web_get_motion_mode', 'number', []),
        setPaused:      Module.cwrap('c2_web_set_paused', null, ['number']),
        getPaused:      Module.cwrap('c2_web_get_paused', 'number', []),
        setSpeed:       Module.cwrap('c2_web_set_speed', null, ['number']),
        seek:           Module.cwrap('c2_web_seek', null, ['number']),
        syncTime:       Module.cwrap('c2_web_sync_time', null, ['number']),
        getTime:        Module.cwrap('c2_web_get_time', 'number', []),
        getDuration:    Module.cwrap('c2_web_get_duration', 'number', []),
        setContextLost: Module.cwrap('c2_web_set_context_lost', null, ['number']),
        resize:         Module.cwrap('c2_web_resize', null, ['number', 'number']),
        setTier:        Module.cwrap('c2_web_set_tier', null, ['number']),
        getTier:        Module.cwrap('c2_web_get_tier', 'number', []),
        maxDpr:         Module.cwrap('c2_web_max_dpr', 'number', []),
        maxPixels:      Module.cwrap('c2_web_max_pixels', 'number', []),
        maxTexDim:      Module.cwrap('c2_web_max_tex_dim', 'number', []),
        gpuInfo:        Module.cwrap('c2_web_gpu_info', 'string', []),
        lastErr:        Module.cwrap('c2_web_last_err', 'string', []),
        fps:            Module.cwrap('c2_web_fps', 'number', []),
        orbit:          Module.cwrap('c2_web_orbit', null, ['number', 'number']),
        pan:            Module.cwrap('c2_web_pan', null, ['number', 'number', 'number']),
        zoom:           Module.cwrap('c2_web_zoom', null, ['number']),
        preset:         Module.cwrap('c2_web_preset', null, ['number']),
        setLight:       Module.cwrap('c2_web_set_light', null, ['number', 'number']),
        setBgDark:      Module.cwrap('c2_web_set_bg_dark', null, ['number']),
        setOption:      Module.cwrap('c2_web_set_option', null, ['number', 'number']),
        modelVerts:     Module.cwrap('c2_web_model_verts', 'number', []),
        modelTris:      Module.cwrap('c2_web_model_tris', 'number', []),
        modelBones:     Module.cwrap('c2_web_model_bones', 'number', []),
      };

      api.setHostFlags(host.flags);
      renderCatalogUI();
      await loadModelById(catalog.models[0].id, true);
      startTelemetryLoop();
    } catch (err) {
      console.error(err);
      showError(err.message || String(err));
    }
  }

  boot();
})();
