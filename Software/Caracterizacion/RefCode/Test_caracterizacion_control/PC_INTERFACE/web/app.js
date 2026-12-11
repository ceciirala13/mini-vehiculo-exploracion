// app.js — interfaz web del R1 (servida por r1_web.py desde la PC, sin WiFi de las placas)
"use strict";

const $ = id => document.getElementById(id);
let S = {};            // Estado (lineas ST + SX del HOST)
let CONN = { connected: false, links: {} };
let PARAMS = {};
let LIMITS = {};
let lastRun = null;    // Ultimo analisis mostrado
let prevTest = { state: null, id: null };
let lastDesign = null;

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
const fmt = (v, d = 2) => (v === undefined || v === null || !Number.isFinite(+v) ? "—" : (+v).toFixed(d));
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
  $("pHost").classList.toggle("ok", c.connected);
  $("pMain").classList.toggle("ok", !!(c.links && c.links.MAIN));
  $("pAux").classList.toggle("ok", !!(c.links && c.links.AUX));
  $("btnConn").textContent = c.connected ? "Desconectar" : "Conectar";
  if (c.connected && c.port) $("port").value = c.port;
}

function startEvents() {
  const es = new EventSource("/api/events");
  es.addEventListener("conn", e => setConn(JSON.parse(e.data)));
  es.addEventListener("state", e => { S = JSON.parse(e.data); onState(); });
  es.addEventListener("log", e => addLog(JSON.parse(e.data)));
  es.addEventListener("limits", e => { LIMITS = JSON.parse(e.data); applyLimits(); });
  es.addEventListener("ev", e => onEvent(JSON.parse(e.data)));
  es.onerror = () => setConn({ connected: false, links: {} });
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
let PAGE = "control";
document.querySelectorAll(".tab").forEach(b => (b.onclick = () => {
  document.querySelectorAll(".tab").forEach(x => x.classList.toggle("sel", x === b));
  document.querySelectorAll(".page").forEach(p => p.classList.toggle("sel", p.id === "pg-" + b.dataset.p));
  PAGE = b.dataset.p;
  if (PAGE === "params") renderParams();
  if (PAGE === "pos") loadGains();
  if (PAGE === "tests") loadRuns();
}));

// ------------------------------------------------------------------ CONTROL
const DC = [["BASE", "base"], ["HOMBRO", "hombro"]];
$("dcCards").innerHTML = DC.map(([J, k]) => `
  <div class="card"><h3>${J[0] + J.slice(1).toLowerCase()} · DC lazo abierto <em id="m_${k}">—</em></h3>
    <div class="grid4">
      <div class="stat"><span>Ángulo</span><b id="a_${k}">—</b></div>
      <div class="stat"><span>Cuentas</span><b id="c_${k}">—</b></div>
      <div class="stat"><span>u [%]</span><b id="u_${k}">—</b></div>
      <div class="stat"><span>PWM pedido</span><b id="sv_${k}">0</b></div>
    </div>
    <input type="range" id="s_${k}" min="-100" max="100" step="1" value="0" style="margin-top:8px">
    <div class="row"><button class="b go" data-apply="${J}">Aplicar PWM</button>
      <button class="b red fix" data-brake="${J}">Frenar</button>
      <button class="b fix" data-zero="${k}">0</button></div>
  </div>`).join("");
DC.forEach(([J, k]) => { $("s_" + k).oninput = () => ($("sv_" + k).textContent = $("s_" + k).value); });
document.querySelectorAll("[data-apply]").forEach(b => (b.onclick = () => {
  const k = b.dataset.apply === "BASE" ? "base" : "hombro";
  cmd(`${b.dataset.apply} ${$("s_" + k).value}`);
}));
document.querySelectorAll("[data-brake]").forEach(b => (b.onclick = () => cmd(`${b.dataset.brake} 0`)));
document.querySelectorAll("[data-zero]").forEach(b => (b.onclick = () => {
  $("s_" + b.dataset.zero).value = 0; $("sv_" + b.dataset.zero).textContent = "0";
}));

const ST = [["CODO", "codo", "°", "°/s", 30], ["CARRITO", "carrito", "mm", "mm/s", 50]];
$("stCards").innerHTML = ST.map(([J, k, u, v, sp]) => `
  <div class="card"><h3>${J[0] + J.slice(1).toLowerCase()} · stepper <em id="mv_${k}"></em></h3>
    <div class="grid4">
      <div class="stat"><span>Posición</span><b id="a_${k}">—</b></div>
      <div class="stat"><span>Objetivo</span><b id="o_${k}">—</b></div>
      <div class="stat"><span>Pasos</span><b id="p_${k}">—</b></div>
      <div><div class="lbl">Vel [${v}]</div><input type="text" inputmode="decimal" id="v_${k}" value="${sp}" step="any"></div>
    </div>
    <div class="row"><input type="text" inputmode="decimal" id="t_${k}" value="0" step="any" title="${u}">
      <button class="b go fix" data-abs="${J}">Ir (abs)</button>
      <button class="b fix" data-rel="${J}" data-s="-1">− rel</button>
      <button class="b fix" data-rel="${J}" data-s="1">+ rel</button></div>
    <div class="row"><button class="b" data-run="${J}" data-s="-1">◀ girar</button>
      <button class="b red" data-run="${J}" data-s="0">■</button>
      <button class="b" data-run="${J}" data-s="1">girar ▶</button></div>
  </div>`).join("");
const stKey = J => (J === "CODO" ? "codo" : "carrito");
document.querySelectorAll("[data-abs]").forEach(b => (b.onclick = async () => {
  const k = stKey(b.dataset.abs);
  await cmd(`VEL ${b.dataset.abs} ${num("v_" + k)}`);
  cmd(`${b.dataset.abs} ${num("t_" + k)}`);
}));
document.querySelectorAll("[data-rel]").forEach(b => {
  if (!b.dataset.s) return;
  b.onclick = async () => {
    const k = stKey(b.dataset.rel);
    await cmd(`VEL ${b.dataset.rel} ${num("v_" + k)}`);
    cmd(`${b.dataset.rel} REL ${b.dataset.s * Math.abs(num("t_" + k))}`);
  };
});
document.querySelectorAll("[data-run]").forEach(b => (b.onclick = () => {
  const k = stKey(b.dataset.run);
  cmd(`RUN ${b.dataset.run} ${b.dataset.s * num("v_" + k)}`);
}));
$("btnZero").onclick = () => { if (confirm("¿Fijar la pose actual como cero de todas las juntas?")) cmd("ZERO"); };
$("btnTool").onclick = () => cmd(`TOOL ${S.tool ? 0 : 1}`);
$("btnPump").onclick = () => cmd(`PUMP ${S.pump ? 0 : 1}`);

function applyLimits() {
  const L = LIMITS[$("pJoint").value];
  if (L) { $("pSlider").min = L[0]; $("pSlider").max = L[1]; }
}

// ------------------------------------------------------------------ PRUEBAS
const TESTS = {
  DIR: { d: "Pulso +u y −u. Verifica el sentido del encoder (ENC_SIGN) y que el motor responda.",
    a: [["u [%]", 15], ["pulso [ms]", 300], ["recorrido máx [°]", 90]] },
  RAMP: { d: "Escalera 0 → +u → 0 → −u → 0 de a 1 %. Zona muerta (u de arranque y de parada) en ambos sentidos.",
    a: [["u máx [%]", 30], ["ms por 1 %", 100], ["recorrido máx [°]", 180]] },
  VELMAP: { d: "Niveles de u (ida y vuelta). Velocidad de régimen vs u: ganancia K y zona muerta.",
    a: [["u máx [%]", 40], ["paso [%]", 10], ["recorrido máx [°]", 360], ["ms por nivel", 1000]] },
  STEP: { d: "Escalón de u a lazo abierto (Tm = 8 ms). Ajuste K/(s(τs+1)) como en el informe. No pasa por SLEW.",
    a: [["u [%] (±)", 20], ["duración [ms]", 1000], ["recorrido máx [°]", 360], ["después: 0 freno, 1 libre", 0]] },
  CPR: { d: "Giro lento constante. Apretar MARCA (o M) cada vez que pasa la marca del eje: cuentas por vuelta. Los flancos del FC también quedan marcados.",
    a: [["u [%] (±)", 15], ["tiempo máx [s]", 60], ["recorrido máx [°]", 3600], ["marcas para terminar", 0]] },
  PID_STEP: { d: "Escalón de referencia a lazo cerrado con las ganancias vigentes (validación). Con perfil = 1 la referencia sigue VMAX/ACCEL y actúa la prealimentación; con 0 es un escalón puro y la prealimentación no hace nada.",
    a: [["escalón [°]", 10], ["duración [ms]", 4500], ["perfil 0/1 (1 = con prealim.)", 1]] },
};
$("tType").innerHTML = Object.keys(TESTS).map(k => `<option>${k}</option>`).join("");
function renderTestArgs() {
  const t = TESTS[$("tType").value];
  $("tDesc").textContent = t.d;
  $("tArgs").innerHTML = t.a.map(([l, v], i) =>
    `<div><div class="lbl">${l}</div><input type="text" inputmode="decimal" id="ta${i}" value="${v}" step="any"></div>`).join("");
  $("btnMark").disabled = $("tType").value !== "CPR";
}
$("tType").onchange = renderTestArgs;
renderTestArgs();
$("btnTest").onclick = () => {
  if (!$("tArm").checked) return toast("Confirmar primero que el eje está libre y la zona despejada", true);
  const args = TESTS[$("tType").value].a.map((_, i) => num("ta" + i) || 0);
  cmd(`TEST ${$("tJoint").value} ${$("tType").value} ${args.join(" ")}`);
  $("tArm").checked = false;   // Hay que volver a confirmar para la proxima
};
$("btnAbort").onclick = () => cmd("TESTABORT");
$("btnMark").onclick = () => cmd("MARK");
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
  try { showAnalysis(await api("/api/run?name=" + encodeURIComponent($("runs").value))); }
  catch (e) { toast(e.message, true); }
};

function showAnalysis(a) {
  lastRun = a;
  $("resCard").hidden = false;
  $("resName").textContent = a.name || "";
  $("resTxt").textContent = a.resumen || "";
  const rows = Object.entries(a.resultado || {}).filter(([k, v]) => k !== "puntos")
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
  const body = { push: true };
  const vals = {};
  for (const [k, v] of Object.entries(lastRun.sugerido || {})) {
    if (k === "_modelo") vals.modelo = v; else vals[k] = v;
  }
  body[lastRun.joint] = vals;
  try { const r = await api("/api/params", body); PARAMS = r.params; toast("Parámetros aplicados y enviados"); updateModelTxt(); }
  catch (e) { toast(e.message, true); }
};

$("btnSeek").onclick = () => cmd(`SEEK ${$("sJoint").value} ${num("sVel")} ${num("sMax") || 0}`);

function onEvent(ev) {
  const n = ev.name;
  if (n === "test_done" || n === "test_aborted") {
    toast(`Prueba ${n === "test_done" ? "terminada" : "ABORTADA"}`, n !== "test_done");
    setTimeout(() => { if ($("tAuto").checked && (S.test_n || 0) > 0) fetchTest(); }, 400);
  } else if (n.startsWith("fault")) toast(`PID cortado (${n}): bloqueo o FC`, true);
  else if (n.startsWith("done_")) toast(`Llegó al objetivo (${n.slice(5)})`);
  else if (n === "seek_done") toast(`SEEK: FC encontrado (${ev.node})`);
  else if (n === "seek_fail") toast(`SEEK: no encontró el FC (${ev.node})`, true);
  else if (n === "pc_timeout") toast("El HOST no recibió nada de la PC: STOP", true);
  else if (n === "link_lost") toast(`Enlace perdido con ${ev.node}`, true);
}

// ------------------------------------------------------------------ POSICION
const pj = () => ($("pJoint").value === "BASE" ? "base" : "hombro");
$("pJoint").onchange = () => { applyLimits(); loadGains(); };
$("pSlider").oninput = () => ($("pTarget").value = $("pSlider").value);
$("pTarget").oninput = () => { const v = parseNum($("pTarget").value); if (Number.isFinite(v)) $("pSlider").value = v; };
$("btnGo").onclick = () => cmd(`POS ${$("pJoint").value} ${num("pTarget")}`);
document.querySelectorAll("#pg-pos [data-rel]").forEach(b => (b.onclick = () => cmd(`POS ${$("pJoint").value} REL ${b.dataset.rel}`)));

function loadGains() {
  const P = PARAMS[$("pJoint").value] || {};
  $("gKP").value = P.KP ?? ""; $("gKI").value = P.KI ?? ""; $("gKD").value = P.KD ?? "";
  $("dUmax").value = P.U_MAX ?? 60;
  updateModelTxt();
  renderFF();
}
function renderFF() {
  const P = PARAMS[$("pJoint").value] || {};
  const on = P.FF_ON !== false;
  const b = $("btnFF");
  b.textContent = `Prealimentación: ${on ? "ACTIVA" : "DESACTIVADA"}`;
  b.className = "b fix " + (on ? "go" : "");
  const zero = !(P.KFF_V > 0);
  $("ffTxt").textContent = `KFF_V ${P.KFF_V ?? "—"} · KFF_A ${P.KFF_A ?? "—"}` +
    (on ? (zero ? "  (KFF_V = 0: no hace nada; correr STEP o Diseñar)" : "") : "  (se manda 0 al robot)");
  const prof = $("vProf").value === "1";
  $("vHint").textContent = !prof ? "Escalón puro: la referencia salta y vref = 0, la prealimentación NO actúa."
    : on && !zero ? "Con perfil y prealimentación activa." : "Con perfil, sin prealimentación.";
}
$("btnFF").onclick = async () => {
  const j = $("pJoint").value, on = (PARAMS[j] || {}).FF_ON !== false;
  try {
    const body = { push: true }; body[j] = { FF_ON: !on };
    PARAMS = (await api("/api/params", body)).params;
    renderFF(); toast(`Prealimentación ${!on ? "activada" : "desactivada"} (${j})`);
  } catch (e) { toast(e.message, true); }
};
$("vProf").onchange = renderFF;
function updateModelTxt() {
  const m = (PARAMS[$("pJoint").value] || {}).modelo || {};
  $("mdlTxt").textContent = m.K && m.tau ? `K=${m.K} τ=${m.tau}s u0=${m.u0 ?? 0}%` : "sin modelo (correr VELMAP/RAMP y STEP)";
}
async function setGains(j, kp, ki, kd, extra = {}) {
  const body = { push: true };
  body[j] = { KP: kp, KI: ki, KD: kd, ...extra };
  const r = await api("/api/params", body);
  PARAMS = r.params;
}
$("btnPid").onclick = async () => {
  try { await setGains($("pJoint").value, num("gKP"), num("gKI"), num("gKD")); toast("Ganancias enviadas"); }
  catch (e) { toast(e.message, true); }
};
$("btnDesign").onclick = async () => {
  try {
    toast("Diseñando (simulación de la planta identificada)…");
    const d = await api("/api/design", { joint: $("pJoint").value, step: num("dStep"), os_max: num("dOs"), u_max: num("dUmax") });
    lastDesign = d;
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
    await setGains($("pJoint").value, lastDesign.KP, lastDesign.KI, lastDesign.KD,
      { DEADBAND: lastDesign.DEADBAND, U_MAX: num("dUmax"), KFF_V: lastDesign.KFF_V, KFF_A: lastDesign.KFF_A });
    loadGains(); toast("Ganancias del diseño enviadas");
  } catch (e) { toast(e.message, true); }
};
$("btnVal").onclick = () => {
  if (!$("vArm").checked) return toast("Confirmar que la zona está despejada", true);
  $("vArm").checked = false;
  cmd(`TEST ${$("pJoint").value} PID_STEP ${num("vStep")} ${num("vDur")} ${$("vProf").value}`);
};

// ------------------------------------------------------------------ PARAMETROS
const PDESC = {
  CPR: "cuentas x4 por vuelta del eje de salida", GEAR: "reducción externa motor → junta", ENC_SIGN: "±1",
  MOTOR_SIGN: "±1", KP: "% por grado", KI: "% por grado·s", KD: "% por grado/s", U_MAX: "saturación PID [%]",
  DEADBAND: "compensación zona muerta [%]", TOL: "tolerancia [°]", VMAX: "perfil [°/s] (0 = escalón)",
  ACCEL: "perfil [°/s²]", GRAV: "u += GRAV·cos(θ+OFS) [%]", GRAV_OFS: "[°]", TEST_UCAP: "tope en pruebas [%]",
  SLEW: "variación máx de u [%/s]", HOLD_LINK: "1 = sostener sin enlace", SETTLE_MS: "tiempo en tolerancia [ms]",
  STALL_U: "bloqueo: |u| ≥ esto sin cuentas 1 s", FC_STOP: "1 = FC corta pruebas y PID", MM_PER_REV: "avance por vuelta [mm]",
  KFF_V: "prealim. u += KFF_V·vref [% por °/s] (= 1/K; 0 = sin FF)", KFF_A: "prealim. u += KFF_A·aref [% por °/s²] (= τ/K)",
};
function renderParams() {
  const j = $("prJoint").value, P = PARAMS[j] || {};
  $("prTbl").innerHTML = "<tr><th>Nombre</th><th>Valor</th><th>Descripción</th></tr>" +
    Object.entries(P).filter(([k, v]) => typeof v === "number")
      .map(([k, v]) => `<tr><th>${k}</th><td><input type="text" inputmode="decimal" step="any" data-p="${k}" value="${v}"></td><td class="mut">${PDESC[k] || ""}</td></tr>`).join("");
  $("prAuto").checked = !!(PARAMS.config && PARAMS.config.enviar_al_conectar);
  const m = P.modelo;
  $("prModel").textContent = m && Object.keys(m).length ? "Modelo identificado: " + JSON.stringify(m) : "";
}
$("prJoint").onchange = renderParams;
async function saveParams(push) {
  const j = $("prJoint").value, vals = {};
  const bad = [];
  document.querySelectorAll("#prTbl [data-p]").forEach(i => {
    const v = parseNum(i.value);
    i.classList.toggle("bad", !Number.isFinite(v));
    if (Number.isFinite(v)) vals[i.dataset.p] = v; else bad.push(i.dataset.p);
  });
  if (bad.length) return toast(`Valores inválidos: ${bad.join(", ")} (no se mandó nada)`, true);
  const body = { push };
  body[j] = vals;
  try { const r = await api("/api/params", body); PARAMS = r.params; toast(push ? "Guardados y enviados" : "Guardados"); }
  catch (e) { toast(e.message, true); }
}
$("btnPrSave").onclick = () => saveParams(false);
$("btnPrPush").onclick = () => saveParams(true);
$("btnPushAll").onclick = async () => { try { await api("/api/params/push", {}); toast("Enviando todos los parámetros…"); } catch (e) { toast(e.message, true); } };
$("btnNvs").onclick = () => { if (confirm("¿Guardar los parámetros actuales en la NVS de MAIN y AUX?")) cmd("PARAMSAVE"); };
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
const HIST = { t: [], deg: [], ref: [], u: [] };
let histJoint = "base";
function focusJoint() {
  if (PAGE === "pos") return pj();
  if (PAGE === "tests") return $("tJoint").value === "BASE" ? "base" : "hombro";
  return histJoint;
}
function onState() {
  for (const [, k] of DC) {
    $("a_" + k).textContent = fmt(S[k]) + "°";
    $("c_" + k).textContent = S["cnt_" + k] ?? "—";
    $("u_" + k).textContent = fmt(S["u_" + k], 1);
    $("m_" + k).textContent = S["modo_" + k] || "—";
  }
  $("a_codo").textContent = fmt(S.codo); $("o_codo").textContent = fmt(S.codo_obj); $("p_codo").textContent = S.pasos_codo ?? "—";
  $("a_carrito").textContent = fmt(S.carrito); $("o_carrito").textContent = fmt(S.carrito_obj); $("p_carrito").textContent = S.pasos_carrito ?? "—";
  $("mv_codo").textContent = S.mov_codo ? "moviéndose" : "";
  $("mv_carrito").textContent = S.mov_carrito ? "moviéndose" : "";
  $("refTxt").textContent = S.ref_main && S.ref_aux ? "con cero" : "sin cero (solo PWM y relativos)";
  for (const f of ["base", "hombro", "codo", "c1", "c2", "ventosa"]) $("fc_" + f).classList.toggle("on", !!S["fc_" + f]);
  $("btnTool").textContent = "Herramienta: " + (S.tool ? "ON" : "OFF");
  $("btnTool").classList.toggle("go", !!S.tool);
  $("btnPump").textContent = "Bomba: " + (S.pump ? "ON" : "OFF");
  $("btnPump").classList.toggle("go", !!S.pump);
  // Prueba
  $("tState").textContent = S.test ? `${S.test} ${S.test_tipo || ""}` : "—";
  $("tN").textContent = S.test_n ?? 0;
  $("tMarks").textContent = S.test_marcas ?? 0;
  $("tReason").textContent = S.test_motivo || "—";
  const running = S.test === "running";
  $("btnTest").disabled = running;
  $("btnMark").disabled = !(running && S.test_tipo === "CPR");
  $("seekCodo").textContent = S.seek_codo ?? "—";
  $("seekCart").textContent = S.seek_carrito ?? "—";
  // Posicion
  const k = pj();
  $("pDeg").textContent = fmt(S[k], 3);
  $("pRef").textContent = S["modo_" + k] === "pos" || S["modo_" + k] === "test" ? fmt(S["ref_" + k], 3) : "—";
  $("pErr").textContent = S["modo_" + k] === "pos" ? fmt(S["obj_" + k] - S[k], 3) : "—";
  $("pU").textContent = fmt(S["u_" + k], 1);
  $("pMode").textContent = S["modo_" + k] || "—";
  // Historia para el grafico en vivo
  const fj = focusJoint();
  if (fj !== histJoint) { histJoint = fj; for (const a of Object.values(HIST)) a.length = 0; }
  const now = performance.now() / 1000;
  HIST.t.push(now); HIST.deg.push(+S[fj]); HIST.u.push(+S["u_" + fj]);
  HIST.ref.push(S["modo_" + fj] === "pos" || S["modo_" + fj] === "test" ? +S["ref_" + fj] : NaN);
  while (HIST.t.length && now - HIST.t[0] > 15) for (const a of Object.values(HIST)) a.shift();
  if ($("plotSrc").value === "live") drawPlot();
  // 3D
  arm.set(+S.carrito || 0, +S.base || 0, +S.hombro || 0, +S.codo || 0);
  $("h_cart").textContent = fmt(S.carrito, 0); $("h_base").textContent = fmt(S.base, 1);
  $("h_hombro").textContent = fmt(S.hombro, 1); $("h_codo").textContent = fmt(S.codo, 1);
}

// ------------------------------------------------------------------ grafico
const plot = new Plot($("plot"));
$("plotSrc").onchange = drawPlot;
function drawPlot() {
  const src = $("plotSrc").value;
  if (src === "design" && lastDesign) {
    const s = lastDesign.sim;
    $("plotTitle").textContent = `Diseño simulado: Kp=${lastDesign.KP} Ki=${lastDesign.KI} Kd=${lastDesign.KD}`;
    const step = num("dStep");
    return plot.set({ xlabel: "t [s]", ylabel: "°", ylabelR: "u %", series: [
      { name: "θ sim", x: s.t, y: s.y, color: "#4cc3ff" },
      { name: "referencia", x: [0, s.t[s.t.length - 1]], y: [step, step], color: "#8c99ad", dash: [4, 4] },
      { name: "u", x: s.t, y: s.u, color: "#f5a524", axis: "R", width: 1 }] });
  }
  if (src === "run" && lastRun) {
    const s = lastRun.series;
    $("plotTitle").textContent = `${lastRun.tipo} · ${lastRun.joint} · ${lastRun.name || ""}`;
    if (s.mapa && s.mapa.length) {
      return plot.set({ xlabel: "u [%]", ylabel: "ω [°/s]", series: [
        { name: "régimen", x: s.mapa.map(p => p[0]), y: s.mapa.map(p => p[1]), color: "#4cc3ff", dots: true }] });
    }
    const series = [
      { name: "θ", x: s.t, y: s.deg, color: "#4cc3ff" },
      { name: "u", x: s.t, y: s.u, color: "#f5a524", axis: "R", width: 1 }];
    if (s.ajuste_t) series.push({ name: "ajuste", x: s.ajuste_t, y: s.ajuste_deg, color: "#22c55e", dash: [5, 4] });
    if (s.sim_t) series.push({ name: "simulado", x: s.sim_t, y: s.sim_deg, color: "#22c55e", dash: [5, 4] });
    if (lastRun.tipo === "RAMP" || lastRun.tipo === "VELMAP" || lastRun.tipo === "DIR")
      series.push({ name: "ω", x: s.t, y: s.vel, color: "#c084fc", width: 1 });
    return plot.set({ xlabel: "t [s]", ylabel: lastRun.tipo === "RAMP" ? "° · °/s" : "°", ylabelR: "u %", series });
  }
  $("plotTitle").textContent = `En vivo · ${histJoint} (15 s)`;
  const t0 = HIST.t.length ? HIST.t[HIST.t.length - 1] : 0;
  const x = HIST.t.map(t => t - t0);
  plot.set({ xlabel: "t [s]", ylabel: "°", ylabelR: "u %", xrange: [-15, 0], series: [
    { name: "θ", x, y: HIST.deg, color: "#4cc3ff" },
    { name: "ref", x, y: HIST.ref, color: "#22c55e", dash: [5, 4] },
    { name: "u", x, y: HIST.u, color: "#f5a524", axis: "R", width: 1 }] });
}

// ------------------------------------------------------------------ 3D
const arm = (() => {
  const c = $("c3d");
  if (!window.THREE) return { set() {} };
  let R;
  try { R = new THREE.WebGLRenderer({ canvas: c, antialias: true, alpha: true }); }
  catch (e) { return { set() {} }; }
  const scene = new THREE.Scene();
  const cam = new THREE.PerspectiveCamera(40, 1, 0.1, 200);
  scene.add(new THREE.HemisphereLight(0xdfe8ff, 0x1a1f28, 0.9));
  const sun = new THREE.DirectionalLight(0xffffff, 0.9); sun.position.set(5, 10, 7); scene.add(sun);
  const M = (col, metal = 0.4) => new THREE.MeshStandardMaterial({ color: col, metalness: metal, roughness: 0.45 });
  const alu = M(0xb8c0cc, 0.7), dark = M(0x2a313c, 0.3), blue = M(0x2f86c6, 0.3), org = M(0xff7a2f, 0.2);
  const box = (w, h, d, m) => new THREE.Mesh(new THREE.BoxGeometry(w, h, d), m);
  const cyl = (r, h, m) => new THREE.Mesh(new THREE.CylinderGeometry(r, r, h, 32), m);
  const grid = new THREE.GridHelper(14, 28, 0x3a4352, 0x252c37); grid.position.y = -0.01; scene.add(grid);
  const RAIL = 6;
  const rail = box(RAIL + 0.6, 0.12, 0.5, alu); rail.position.y = 0.06; scene.add(rail);
  const cart = new THREE.Group(); scene.add(cart);
  const cb = box(0.8, 0.25, 0.8, dark); cb.position.y = 0.245; cart.add(cb);
  const base = new THREE.Group(); base.position.y = 0.37; cart.add(base);
  const bc = cyl(0.32, 0.5, blue); bc.position.y = 0.25; base.add(bc);
  const sh = new THREE.Group(); sh.position.y = 0.6; base.add(sh);
  sh.add(cyl(0.16, 0.5, dark).rotateX(Math.PI / 2));
  const up = box(2.0, 0.22, 0.22, alu); up.position.x = 1.0; sh.add(up);
  const el = new THREE.Group(); el.position.x = 2.0; sh.add(el);
  el.add(cyl(0.13, 0.4, dark).rotateX(Math.PI / 2));
  const fo = box(1.6, 0.18, 0.18, alu); fo.position.x = 0.8; el.add(fo);
  const tool = cyl(0.1, 0.35, org); tool.rotation.z = Math.PI / 2; tool.position.x = 1.75; el.add(tool);

  const view = { th: 0.7, ph: 1.15, r: 11, tgt: new THREE.Vector3(0, 1.0, 0) };
  function place() {
    cam.position.set(view.tgt.x + view.r * Math.sin(view.ph) * Math.sin(view.th),
      view.tgt.y + view.r * Math.cos(view.ph), view.tgt.z + view.r * Math.sin(view.ph) * Math.cos(view.th));
    cam.lookAt(view.tgt);
  }
  let drag = null;
  c.onpointerdown = e => { drag = [e.clientX, e.clientY]; c.setPointerCapture(e.pointerId); };
  c.onpointerup = () => (drag = null);
  c.onpointermove = e => {
    if (!drag) return;
    view.th -= (e.clientX - drag[0]) * 0.008;
    view.ph = Math.min(1.5, Math.max(0.2, view.ph - (e.clientY - drag[1]) * 0.008));
    drag = [e.clientX, e.clientY];
  };
  c.onwheel = e => { e.preventDefault(); view.r = Math.min(30, Math.max(4, view.r * (1 + Math.sign(e.deltaY) * 0.08))); };
  function frame() {
    const w = c.clientWidth, h = c.clientHeight;
    if (c.width !== w * devicePixelRatio || c.height !== h * devicePixelRatio) {
      R.setPixelRatio(devicePixelRatio); R.setSize(w, h, false); cam.aspect = w / h; cam.updateProjectionMatrix();
    }
    place();
    R.render(scene, cam);
    requestAnimationFrame(frame);
  }
  frame();
  const rad = d => (d * Math.PI) / 180;
  return {
    set(cartMm, b, s, e) {
      cart.position.x = Math.min(1, Math.max(0, cartMm / 1200)) * RAIL - RAIL / 2;
      base.rotation.y = rad(b);
      sh.rotation.z = rad(s);
      el.rotation.z = rad(e);
    },
  };
})();

// ------------------------------------------------------------------ inicio
(async function init() {
  await loadPorts().catch(() => {});
  try {
    const st = await api("/api/state");
    setConn(st); S = st.state || {}; LIMITS = st.limits || {}; PARAMS = st.params || {};
    (st.log || []).forEach(addLog);
    applyLimits(); loadGains(); onState();
  } catch (e) { toast("Sin servidor: " + e.message, true); }
  startEvents();
  loadRuns();
  setInterval(() => { if (!CONN.connected) loadPorts().catch(() => {}); }, 5000);
})();
