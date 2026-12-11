// app.js — caracterización de un motor de rueda del rover (servida por motor_web.py desde la PC)
"use strict";

const $ = id => document.getElementById(id);
const J = "MOTOR";
let S = {};            // Estado (linea ST del ESP32)
let CONN = { connected: false, mcu: false };
let PARAMS = {};
let lastRun = null;    // Ultimo analisis mostrado
let lastDesign = null;   // Diseno del PID de posicion
let lastDesignV = null;  // Diseno del PI de velocidad
let designKind = "pos";  // Cual muestra el grafico "Diseño"

// ------------------------------------------------------------------ utilidades
async function api(path, body) {
  const opt = body === undefined ? {} : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) };
  const r = await fetch(path, opt);
  const j = await r.json().catch(() => ({}));
  if (!r.ok || j.error) throw new Error(j.error || r.statusText);
  return j;
}
let toastT;
function toast(msg, err = false) {
  const t = $("toast");
  t.textContent = msg;
  t.className = "toast show" + (err ? " err" : "");
  clearTimeout(toastT);
  toastT = setTimeout(() => (t.className = "toast"), err ? 5000 : 2500);
}
async function cmd(line) {
  try { await api("/api/cmd", { line }); } catch (e) { toast(e.message, true); }
}
const fmt = (v, d = 2) => (v === undefined || v === null || v === "" || !Number.isFinite(+v) ? "—" : (+v).toFixed(d));
// Numeros escritos por el usuario: acepta coma o punto decimal. Un valor invalido NO se manda: avisa y corta.
function parseNum(s) {
  const t = String(s ?? "").trim().replace(",", ".");
  return /^[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?$/.test(t) ? Number(t) : NaN;
}
document.addEventListener("input", e => e.target.classList && e.target.classList.remove("bad"));
function num(id) {
  const el = $(id), v = parseNum(el.value);
  if (!Number.isFinite(v)) {
    el.classList.add("bad");
    toast(`Valor inválido: "${el.value}"`, true);
    throw new Error(`Valor inválido en ${id}: ${el.value}`);
  }
  el.classList.remove("bad");
  return v;
}
const P = () => PARAMS[J] || {};

// ------------------------------------------------------------------ conexion y eventos
async function loadPorts() {
  const ports = await api("/api/ports");
  const sel = $("port"), cur = sel.value;
  sel.innerHTML = ports.map(p => `<option value="${p.dev}">${p.dev} — ${p.desc}</option>`).join("");
  if (cur) sel.value = cur;
}
$("btnConn").onclick = async () => {
  try {
    if (CONN.connected) await api("/api/disconnect", {});
    else await api("/api/connect", { port: $("port").value });
  } catch (e) { toast(e.message, true); }
};
function setConn(c) {
  CONN = c;
  $("pPort").classList.toggle("ok", !!c.connected);
  $("pMcu").classList.toggle("ok", !!c.mcu);
  $("btnConn").textContent = c.connected ? "Desconectar" : "Conectar";
  if (c.connected && c.port) $("port").value = c.port;
}

function startEvents() {
  const es = new EventSource("/api/events");
  es.addEventListener("conn", e => setConn(JSON.parse(e.data)));
  es.addEventListener("state", e => { S = JSON.parse(e.data); onState(); });
  es.addEventListener("log", e => addLog(JSON.parse(e.data)));
  es.addEventListener("ev", e => onEvent(JSON.parse(e.data)));
  es.onerror = () => setConn({ connected: false, mcu: false });
}
setInterval(() => fetch("/api/ping", { method: "POST" }).catch(() => {}), 300);

// ------------------------------------------------------------------ STOP y teclas
$("btnStop").onclick = () => cmd("STOP");
document.addEventListener("keydown", e => {
  const typing = ["INPUT", "SELECT", "TEXTAREA"].includes(document.activeElement.tagName);
  if (e.key === "Escape" || (e.key === " " && !typing)) { e.preventDefault(); cmd("STOP"); }
  if ((e.key === "m" || e.key === "M") && !typing && S.test === "running") { e.preventDefault(); cmd("MARK"); }
});

// ------------------------------------------------------------------ pestanas
let PAGE = "step";
document.querySelectorAll(".tab").forEach(b => (b.onclick = () => {
  document.querySelectorAll(".tab").forEach(x => x.classList.toggle("sel", x === b));
  document.querySelectorAll(".page").forEach(p => p.classList.toggle("sel", p.id === "pg-" + b.dataset.p));
  PAGE = b.dataset.p;
  if (PAGE === "params") renderParams();
  if (PAGE === "pid" || PAGE === "vel" || PAGE === "step") loadGains();
  if ($("plotSrc").value === "live") drawPlot();
}));

// ------------------------------------------------------------------ pruebas
function startTest(armId, line) {
  if (!$(armId).checked) return toast("Confirmar primero que la rueda está libre y la zona despejada", true);
  $(armId).checked = false;   // Hay que volver a confirmar para la proxima
  cmd(line);
}
$("btnStep").onclick = () => {
  try { startTest("sArm", `TEST STEP ${num("sU")} ${num("sDur")} ${num("sTrav")} ${$("sAfter").value}`); }
  catch (e) { /* valor invalido: ya avisado */ }
};
$("btnRamp").onclick = () => {
  try { startTest("rArm", `TEST RAMP ${num("rU")} ${num("rMs")} ${num("rTrav")}`); }
  catch (e) { /* valor invalido */ }
};
// Lo mismo que recorta el firmware (mt_test_start): |u| <= TEST_UCAP y la escalera entra en el buffer (8000 x 8 ms)
function rampDur() {
  let u = parseNum($("rU").value), ms = parseNum($("rMs").value);
  if (!Number.isFinite(u) || !Number.isFinite(ms)) { $("rDur").textContent = ""; return; }
  const cap = P().TEST_UCAP ?? 60, notes = [];
  if (u === 0) u = cap;
  if (ms <= 0) ms = 100;
  u = Math.abs(u);
  if (u > cap) { notes.push(`u máx se recorta a TEST_UCAP = ${cap} %`); u = cap; }
  const steps = 4 * Math.ceil(u), maxMs = 8000 * 8 - 300;
  if (steps * ms > maxMs) {
    const ms2 = Math.floor(maxMs / steps);
    notes.push(`${fmt(ms, 0)} ms por 1 % no entra en los 64 s del buffer: se usan ${ms2} ms`);
    ms = ms2;
  }
  $("rDur").textContent = `Dura ≈ ${(steps * ms / 1000).toFixed(1)} s (0 → ${fmt(u, 0)} % en ${(u * ms / 1000).toFixed(1)} s).` +
    (notes.length ? ` Ojo: ${notes.join("; ")}.` : "");
}
$("rU").oninput = $("rMs").oninput = rampDur;
rampDur();
$("btnVStep").onclick = () => {
  try { startTest("vsArm", `TEST VEL_STEP ${num("vsStep")} ${num("vsDur")} ${$("vsProf").value}`); }
  catch (e) { /* valor invalido */ }
};
$("btnCpr").onclick = () => {
  try { startTest("cArm", `TEST CPR ${num("cU")} ${num("cT")} ${num("cTrav")} ${num("cMarks")}`); }
  catch (e) { /* valor invalido */ }
};
$("btnVal").onclick = () => {
  try {
    const step = num("vStep"), dur = num("vDur");
    startTest("vArm", `TEST PID_STEP ${step} ${dur} ${$("vProf").value}`);
  } catch (e) { /* valor invalido */ }
};
$("btnAbort").onclick = () => cmd("TESTABORT");
$("btnMark").onclick = () => cmd("MARK");
$("btnZero").onclick = () => cmd("ZERO");
$("btnFetch").onclick = fetchTest;

async function fetchTest() {
  try {
    toast("Descargando datos de la prueba…");
    const r = await api("/api/test/fetch", {});
    showAnalysis(r.analysis);
    loadRuns();
  } catch (e) { toast(e.message, true); }
}

async function loadRuns() {
  try {
    const runs = await api("/api/runs");
    $("runs").innerHTML = runs.map(r => `<option>${r}</option>`).join("");
  } catch (e) { /* sin runs */ }
}
$("btnRun").onclick = async () => {
  if (!$("runs").value) return;
  try { showAnalysis(await api("/api/run?name=" + encodeURIComponent($("runs").value))); }
  catch (e) { toast(e.message, true); }
};

function showAnalysis(a) {
  lastRun = a;
  $("resCard").hidden = false;
  $("resName").textContent = a.name || "";
  $("resTxt").textContent = a.resumen || "";
  const rows = Object.entries(a.resultado || {}).filter(([k]) => k !== "puntos")
    .map(([k, v]) => `<tr><th>${k}</th><td>${Array.isArray(v) ? v.join(", ") : v ?? "—"}</td></tr>`);
  $("resTbl").innerHTML = rows.join("");
  const sug = Object.entries(a.sugerido || {}).filter(([k]) => k !== "_modelo");
  const mdl = (a.sugerido || {})._modelo;
  $("resSug").textContent = [...sug.map(([k, v]) => `${k} = ${v}`), mdl ? "modelo: " + JSON.stringify(mdl) : ""]
    .filter(Boolean).join("   ");
  $("resSugBox").hidden = !sug.length && !mdl;
  $("plotSrc").value = "run";
  drawPlot();
}
$("btnApplySug").onclick = async () => {
  if (!lastRun) return;
  const vals = {};
  for (const [k, v] of Object.entries(lastRun.sugerido || {})) {
    if (k === "_modelo") vals.modelo = v; else vals[k] = v;
  }
  try {
    const r = await api("/api/params", { push: true, [J]: vals });
    PARAMS = r.params; toast("Parámetros aplicados y enviados"); updateModelTxt(); loadGains();
  } catch (e) { toast(e.message, true); }
};

function onEvent(ev) {
  const n = ev.name;
  if (n === "test_done" || n === "test_aborted") {
    const why = { stall: "bloqueo: |u| ≥ STALL_U sin cuentas durante 1 s (subir STALL_U o revisar la rueda)",
                  user: "abortada por el usuario", stop: "STOP", pc: "la PC dejó de responder" };
    // El motivo llega con el siguiente ST: esperar un poco antes de avisar
    setTimeout(() => {
      const w = why[S.test_motivo];
      toast(`Prueba ${n === "test_done" ? "terminada" : "ABORTADA"}` + (n !== "test_done" && w ? `: ${w}` : ""),
            n !== "test_done");
    }, 300);
    setTimeout(() => { if ($("tAuto").checked && (S.test_n || 0) > 0) fetchTest(); }, 400);
  } else if (n === "fault") toast("PID cortado por bloqueo: motor frenado", true);
  else if (n === "done") toast("Llegó al objetivo");
  else if (n === "pc_timeout") toast("El ESP32 no recibió nada de la PC: STOP", true);
}

// ------------------------------------------------------------------ LAZO CERRADO
function loadGains() {
  const p = P();
  $("gKP").value = p.KP ?? ""; $("gKI").value = p.KI ?? ""; $("gKD").value = p.KD ?? "";
  $("dUmax").value = p.U_MAX ?? 60;
  const m = p.modelo || {};
  $("mK").value = m.K ?? ""; $("mTau").value = m.tau ?? ""; $("mU0").value = m.u0 ?? 0;
  $("vgKP").value = p.VKP ?? ""; $("vgKI").value = p.VKI ?? ""; $("vgAcc").value = p.VACC ?? ""; $("vgN").value = p.VEL_N ?? "";
  $("vdUmax").value = p.U_MAX ?? 60;
  updateModelTxt();
  renderFF();
  rampDur();
}
function renderFF() {
  const p = P();
  const on = p.FF_ON !== false;
  const b = $("btnFF");
  b.textContent = `Prealimentación: ${on ? "ACTIVA" : "DESACTIVADA"}`;
  b.className = "b fix " + (on ? "go" : "");
  const zero = !(p.KFF_V > 0);
  $("ffTxt").textContent = `KFF_V ${p.KFF_V ?? "—"} · KFF_A ${p.KFF_A ?? "—"}` +
    (on ? (zero ? "  (KFF_V = 0: no hace nada; correr STEP y Aplicar sugeridos)" : "") : "  (se manda 0 al ESP32)");
  $("btnFF2").textContent = b.textContent; $("btnFF2").className = b.className;
  $("ffTxt2").textContent = `KFF_V ${p.KFF_V ?? "—"} %·s/° · DEADBAND ${p.DEADBAND ?? "—"} %` +
    (on ? (zero ? "  (KFF_V = 0: solo el PI)" : "") : "  (KFF_V se manda 0)");
  $("vgTxt").textContent = `U_MAX ${p.U_MAX ?? "—"} %`;
  $("gTxt").textContent = `VMAX ${p.VMAX ?? "—"} °/s · ACCEL ${p.ACCEL ?? "—"} °/s² · U_MAX ${p.U_MAX ?? "—"} %`;
  const prof = $("vProf").value === "1";
  $("vHint").textContent = !prof ? "Escalón puro: la referencia salta y vref = 0, la prealimentación NO actúa."
    : on && !zero ? "Con perfil y prealimentación activa." : "Con perfil, sin prealimentación.";
}
$("btnFF").onclick = $("btnFF2").onclick = async () => {
  const on = P().FF_ON !== false;
  try {
    PARAMS = (await api("/api/params", { push: true, [J]: { FF_ON: !on } })).params;
    renderFF(); toast(`Prealimentación ${!on ? "activada" : "desactivada"}`);
  } catch (e) { toast(e.message, true); }
};
$("vProf").onchange = renderFF;
function updateModelTxt() {
  const m = P().modelo || {};
  const t = m.K && m.tau ? `K=${m.K} τ=${m.tau}s u0=${m.u0 ?? 0}%` : "sin modelo (correr STEP)";
  $("mdlTxt").textContent = t; $("mdlTxt1").textContent = t; $("mdlTxt2").textContent = t;
}
async function setGains(kp, ki, kd, extra = {}) {
  const r = await api("/api/params", { push: true, [J]: { KP: kp, KI: ki, KD: kd, ...extra } });
  PARAMS = r.params;
}
$("btnPid").onclick = async () => {
  try { await setGains(num("gKP"), num("gKI"), num("gKD")); toast("Ganancias enviadas"); }
  catch (e) { toast(e.message, true); }
};
function modelFromInputs() {
  return { K: num("mK"), tau: num("mTau"), u0: num("mU0") };
}
$("btnSaveModel").onclick = async () => {
  try {
    const m = modelFromInputs();
    PARAMS = (await api("/api/params", { [J]: { modelo: m } })).params;
    updateModelTxt(); toast("Modelo guardado");
  } catch (e) { toast(e.message, true); }
};
$("btnDesign").onclick = async () => {
  try {
    toast("Diseñando (simulación de la planta identificada)…");
    const d = await api("/api/design", { ...modelFromInputs(), step: num("dStep"), os_max: num("dOs"), u_max: num("dUmax") });
    lastDesign = d; designKind = "pos";
    const m = d.metricas || {};
    $("dRes").textContent = `Kp = ${d.KP}   Ki = ${d.KI}   Kd = ${d.KD}   (DEADBAND ${d.DEADBAND} %)\n` +
      `Prealimentación del perfil: KFF_V = ${d.KFF_V}   KFF_A = ${d.KFF_A}\n` +
      `Simulado: sobrepico ${m.sobrepico_pct} %, establecimiento ${m.t_establecimiento_s} s, subida ${m.t_subida_s} s`;
    $("btnUseGains").hidden = false;
    $("plotSrc").value = "design";
    drawPlot();
  } catch (e) { toast(e.message, true); }
};
$("btnUseGains").onclick = async () => {
  if (!lastDesign) return;
  try {
    await setGains(lastDesign.KP, lastDesign.KI, lastDesign.KD,
      { DEADBAND: lastDesign.DEADBAND, U_MAX: num("dUmax"), KFF_V: lastDesign.KFF_V, KFF_A: lastDesign.KFF_A,
        modelo: lastDesign.modelo });
    loadGains(); toast("Ganancias del diseño enviadas");
  } catch (e) { toast(e.message, true); }
};

// ------------------------------------------------------------------ VELOCIDAD
const WHEEL_D = 0.060;   // Diametro de la rueda trasera [m]
function velHint() {
  const v = parseNum($("vcTarget").value);
  $("vcRpm").textContent = Number.isFinite(v) ? (v / 6).toFixed(1) : "—";
  $("vcMps").textContent = Number.isFinite(v) ? (v / 360 * Math.PI * WHEEL_D).toFixed(3) : "—";
}
$("vcSlider").oninput = () => { $("vcTarget").value = $("vcSlider").value; velHint(); };
$("vcTarget").oninput = () => { const v = parseNum($("vcTarget").value); if (Number.isFinite(v)) $("vcSlider").value = v; velHint(); };
velHint();
$("btnVelGo").onclick = () => {
  try {
    const v = num("vcTarget");
    if (S.modo !== "vel") {
      if (!$("vcArm").checked) return toast("Confirmar primero que la rueda está libre y la zona despejada", true);
      $("vcArm").checked = false;
    }
    cmd(`VEL ${v}`);
  } catch (e) { /* valor invalido */ }
};
$("btnVelStop").onclick = () => cmd("VEL 0");
$("btnVgSend").onclick = async () => {
  try {
    const r = await api("/api/params", { push: true, [J]: { VKP: num("vgKP"), VKI: num("vgKI"), VACC: num("vgAcc"), VEL_N: num("vgN") } });
    PARAMS = r.params; toast("Ganancias de velocidad enviadas");
  } catch (e) { toast(e.message, true); }
};
$("btnVDesign").onclick = async () => {
  try {
    toast("Diseñando el PI de velocidad…");
    const d = await api("/api/design_vel", { ...modelFromInputs(), step: num("vdStep"), os_max: num("vdOs"), u_max: num("vdUmax") });
    lastDesignV = d; designKind = "vel";
    const m = d.metricas || {};
    $("vdRes").textContent = `VKP = ${d.VKP}   VKI = ${d.VKI}   (KFF_V ${d.KFF_V}, DEADBAND ${d.DEADBAND} %)\n` +
      `Simulado: sobrepico ${m.sobrepico_pct} %, subida ${m.t_subida_s} s, establecimiento ${m.t_establecimiento_s} s, ` +
      `ruido de u ${m.ruido_u_pct} %`;
    $("btnVUse").hidden = false;
    $("plotSrc").value = "design";
    drawPlot();
  } catch (e) { toast(e.message, true); }
};
$("btnVUse").onclick = async () => {
  if (!lastDesignV) return;
  try {
    const vals = { VKP: lastDesignV.VKP, VKI: lastDesignV.VKI, DEADBAND: lastDesignV.DEADBAND, U_MAX: num("vdUmax"),
      modelo: lastDesignV.modelo };
    if (lastDesignV.KFF_V > 0) vals.KFF_V = lastDesignV.KFF_V;
    PARAMS = (await api("/api/params", { push: true, [J]: vals })).params;
    loadGains(); toast("Ganancias de velocidad enviadas");
  } catch (e) { toast(e.message, true); }
};

// ------------------------------------------------------------------ PARAMETROS
const PDESC = {
  CPR: "cuentas x4 por vuelta de rueda (1980)", GEAR: "reducción externa motor → rueda", ENC_SIGN: "±1",
  MOTOR_SIGN: "±1", KP: "% por grado", KI: "% por grado·s", KD: "% por grado/s", U_MAX: "saturación PID [%]",
  DEADBAND: "compensación zona muerta [%]", TOL: "tolerancia [°]", VMAX: "perfil [°/s] (0 = escalón)",
  ACCEL: "perfil [°/s²]", TEST_UCAP: "tope de |u| en STEP y CPR [%]", SLEW: "variación máx de u en CPR [%/s]",
  SETTLE_MS: "tiempo en tolerancia [ms]", STALL_U: "bloqueo: |u| ≥ esto sin cuentas 1 s",
  KFF_V: "prealim. u += KFF_V·vref [% por °/s] (= 1/K; 0 = sin FF)", KFF_A: "prealim. u += KFF_A·aref [% por °/s²] (= τ/K)",
  VKP: "PI de velocidad [% por °/s]", VKI: "PI de velocidad [% por °]", VACC: "rampa de la referencia de velocidad [°/s²] (0 = escalón)",
  VEL_N: "ventana de la velocidad medida [× 8 ms]",
};
function renderParams() {
  const p = P();
  $("prTbl").innerHTML = "<tr><th>Nombre</th><th>Valor</th><th>Descripción</th></tr>" +
    Object.entries(p).filter(([, v]) => typeof v === "number")
      .map(([k, v]) => `<tr><th>${k}</th><td><input type="text" inputmode="decimal" data-p="${k}" value="${v}"></td><td class="mut">${PDESC[k] || ""}</td></tr>`).join("");
  $("prAuto").checked = !!(PARAMS.config && PARAMS.config.enviar_al_conectar);
  const m = p.modelo;
  $("prModel").textContent = m && Object.keys(m).length ? "Modelo identificado: " + JSON.stringify(m) : "";
}
async function saveParams(push) {
  const vals = {}, bad = [];
  document.querySelectorAll("#prTbl [data-p]").forEach(i => {
    const v = parseNum(i.value);
    i.classList.toggle("bad", !Number.isFinite(v));
    if (Number.isFinite(v)) vals[i.dataset.p] = v; else bad.push(i.dataset.p);
  });
  if (bad.length) return toast(`Valores inválidos: ${bad.join(", ")} (no se mandó nada)`, true);
  try { const r = await api("/api/params", { push, [J]: vals }); PARAMS = r.params; toast(push ? "Guardados y enviados" : "Guardados"); }
  catch (e) { toast(e.message, true); }
}
$("btnPrSave").onclick = () => saveParams(false);
$("btnPrPush").onclick = () => saveParams(true);
$("btnPushAll").onclick = async () => { try { await api("/api/params/push", {}); toast("Enviando todos los parámetros…"); } catch (e) { toast(e.message, true); } };
$("btnNvs").onclick = () => { if (confirm("¿Guardar los parámetros actuales en la NVS del ESP32?")) cmd("PARAMSAVE"); };
$("prAuto").onchange = async () => {
  try { const r = await api("/api/params", { config: { enviar_al_conectar: $("prAuto").checked } }); PARAMS = r.params; }
  catch (e) { toast(e.message, true); }
};

// ------------------------------------------------------------------ REGISTRO
function addLog(it) {
  const d = document.createElement("div");
  d.className = it.kind;
  d.textContent = `${it.t} ${it.kind.padEnd(4)} ${it.text}`;
  const L = $("log");
  const atEnd = L.scrollTop + L.clientHeight >= L.scrollHeight - 20;
  L.appendChild(d);
  while (L.childNodes.length > 600) L.removeChild(L.firstChild);
  if (atEnd) L.scrollTop = L.scrollHeight;
  if (it.kind === "ERR") toast(it.text, true);
}
$("btnCmd").onclick = () => { const v = $("cmd").value.trim(); if (v) { cmd(v); $("cmd").value = ""; } };
$("cmd").onkeydown = e => { if (e.key === "Enter") $("btnCmd").onclick(); };

// ------------------------------------------------------------------ estado
const HIST = { t: [], deg: [], ref: [], u: [], vel: [], vref: [] };
const velCtx = () => S.modo === "vel" || (S.modo === "test" && S.test_tipo === "VEL_STEP");
const posCtx = () => S.modo === "pos" || (S.modo === "test" && S.test_tipo === "PID_STEP");
function onState() {
  const closed = posCtx(), vclosed = velCtx();
  $("lDeg").textContent = fmt(S.deg, 2);
  $("lRpm").textContent = Number.isFinite(+S.vel) ? `${(+S.vel).toFixed(0)} · ${(S.vel / 6).toFixed(1)}` : "—";
  $("lCnt").textContent = S.cnt ?? "—";
  $("lU").textContent = fmt(S.u, 1);
  $("lRefL").textContent = vclosed ? "Ref. vel. [°/s]" : "Referencia [°]";
  $("lErrL").textContent = vclosed ? "Error [°/s]" : "Error [°]";
  $("lRef").textContent = vclosed ? fmt(S.vref, 1) : closed ? fmt(S.ref, 2) : "—";
  $("lErr").textContent = vclosed ? fmt(S.vref - S.vel, 1) : closed ? fmt(S.obj - S.deg, 2) : "—";
  // Control de velocidad
  $("vcMode").textContent = S.modo === "vel" ? "girando" : S.modo ? `modo ${S.modo}` : "—";
  $("vcObj").textContent = vclosed ? fmt(S.vobj, 1) : "—";
  $("vcRef").textContent = vclosed ? fmt(S.vref, 1) : "—";
  $("vcMeas").textContent = fmt(S.vel, 1);
  $("vcErr").textContent = vclosed ? fmt(S.vref - S.vel, 1) : "—";
  $("mMode").textContent = S.modo ? `modo ${S.modo}` : "—";
  // Prueba
  $("tState").textContent = S.test ? `${S.test} ${S.test_tipo && S.test_tipo !== "NONE" ? S.test_tipo : ""}` : "—";
  $("tN").textContent = S.test_n ?? 0;
  $("tMarks").textContent = S.test_marcas ?? 0;
  $("tReason").textContent = S.test_motivo || "—";
  const running = S.test === "running";
  for (const id of ["btnStep", "btnRamp", "btnCpr", "btnVal", "btnVStep", "btnVelGo"]) $(id).disabled = running;
  $("btnMark").disabled = !(running && S.test_tipo === "CPR");
  // Encoder
  $("cMk").textContent = S.test_tipo === "CPR" ? S.test_marcas ?? 0 : 0;
  $("cCnt").textContent = S.cnt ?? "—";
  const cpr = (P().CPR || 0) * (P().GEAR || 1);
  $("cRev").textContent = cpr && Number.isFinite(+S.cnt) ? (S.cnt / cpr).toFixed(3) : "—";
  // Historia para el grafico en vivo
  const now = performance.now() / 1000;
  HIST.t.push(now); HIST.deg.push(+S.deg); HIST.u.push(+S.u); HIST.vel.push(+S.vel);
  HIST.ref.push(closed ? +S.ref : NaN);
  HIST.vref.push(vclosed ? +S.vref : NaN);
  while (HIST.t.length && now - HIST.t[0] > 15) for (const a of Object.values(HIST)) a.shift();
  if ($("plotSrc").value === "live") drawPlot();
}

// ------------------------------------------------------------------ grafico
const plot = new Plot($("plot"));
$("plotSrc").onchange = drawPlot;
function drawPlot() {
  const src = $("plotSrc").value;
  if (src === "design" && designKind === "vel" && lastDesignV) {
    const s = lastDesignV.sim, step = parseNum($("vdStep").value);
    $("plotTitle").textContent = `PI de velocidad simulado: VKP=${lastDesignV.VKP} VKI=${lastDesignV.VKI}`;
    return plot.set({ xlabel: "t [s]", ylabel: "°/s", ylabelR: "u %", series: [
      { name: "ω sim", x: s.t, y: s.y, color: "#c084fc" },
      { name: "referencia", x: [0, s.t[s.t.length - 1]], y: [step, step], color: "#8c99ad", dash: [4, 4] },
      { name: "u", x: s.t, y: s.u, color: "#f5a524", axis: "R", width: 1 }] });
  }
  if (src === "design" && lastDesign) {
    const s = lastDesign.sim;
    $("plotTitle").textContent = `PID de posición simulado: Kp=${lastDesign.KP} Ki=${lastDesign.KI} Kd=${lastDesign.KD}`;
    const step = parseNum($("dStep").value);
    return plot.set({ xlabel: "t [s]", ylabel: "°", ylabelR: "u %", series: [
      { name: "θ sim", x: s.t, y: s.y, color: "#4cc3ff" },
      { name: "referencia", x: [0, s.t[s.t.length - 1]], y: [step, step], color: "#8c99ad", dash: [4, 4] },
      { name: "u", x: s.t, y: s.u, color: "#f5a524", axis: "R", width: 1 }] });
  }
  if (src === "run" && lastRun) {
    const s = lastRun.series, tipo = lastRun.tipo;
    $("plotTitle").textContent = `${tipo} · ${lastRun.name || ""}`;
    const uS = { name: "u", x: s.t, y: s.u, color: "#f5a524", axis: "R", width: 1 };
    if (tipo === "VEL_STEP" || tipo === "RAMP") {
      const series = [{ name: "ω", x: s.t, y: s.vel, color: "#c084fc" }];
      if (tipo === "VEL_STEP") series.push({ name: "ref", x: s.t, y: s.ref, color: "#8c99ad", dash: [4, 4] });
      if (s.sim_t) series.push({ name: "simulado", x: s.sim_t, y: s.sim_vel, color: "#22c55e", dash: [5, 4] });
      series.push(uS);
      return plot.set({ xlabel: "t [s]", ylabel: "°/s", ylabelR: "u %", series });
    }
    const series = [{ name: "θ", x: s.t, y: s.deg, color: "#4cc3ff" }];
    if (tipo === "PID_STEP") series.push({ name: "ref", x: s.t, y: s.ref, color: "#8c99ad", dash: [4, 4] });
    if (s.ajuste_t) series.push({ name: "ajuste", x: s.ajuste_t, y: s.ajuste_deg, color: "#22c55e", dash: [5, 4] });
    if (s.sim_t) series.push({ name: "simulado", x: s.sim_t, y: s.sim_deg, color: "#22c55e", dash: [5, 4] });
    series.push(uS);
    return plot.set({ xlabel: "t [s]", ylabel: "°", ylabelR: "u %", series });
  }
  const t0 = HIST.t.length ? HIST.t[HIST.t.length - 1] : 0;
  const x = HIST.t.map(t => t - t0);
  const uS = { name: "u", x, y: HIST.u, color: "#f5a524", axis: "R", width: 1 };
  if (PAGE === "vel" || velCtx()) {
    $("plotTitle").textContent = "En vivo · velocidad (15 s)";
    return plot.set({ xlabel: "t [s]", ylabel: "°/s", ylabelR: "u %", xrange: [-15, 0], series: [
      { name: "ω", x, y: HIST.vel, color: "#c084fc" },
      { name: "vref", x, y: HIST.vref, color: "#22c55e", dash: [5, 4] }, uS] });
  }
  $("plotTitle").textContent = "En vivo · posición (15 s)";
  plot.set({ xlabel: "t [s]", ylabel: "°", ylabelR: "u %", xrange: [-15, 0], series: [
    { name: "θ", x, y: HIST.deg, color: "#4cc3ff" },
    { name: "ref", x, y: HIST.ref, color: "#22c55e", dash: [5, 4] }, uS] });
}

// ------------------------------------------------------------------ inicio
(async function init() {
  await loadPorts().catch(() => {});
  try {
    const st = await api("/api/state");
    setConn(st); S = st.state || {}; PARAMS = st.params || {};
    (st.log || []).forEach(addLog);
    loadGains(); onState();
  } catch (e) { toast("Sin servidor: " + e.message, true); }
  startEvents();
  loadRuns();
  setInterval(() => { if (!CONN.connected) loadPorts().catch(() => {}); }, 5000);
})();
