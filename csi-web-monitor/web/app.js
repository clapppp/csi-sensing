"use strict";

const get = (id) => document.getElementById(id);
const number = new Intl.NumberFormat("ko-KR");
const KEYMAP = { ArrowLeft: "in", ArrowRight: "ex" };
const FIGURES = ["waveform", "motion"];
let state = null;
let offline = false;
let label = "none";
let records = [];     // 측정 폴더 목록 (최신 먼저): {name, waveform: 수정 시각 또는 null, motion: ...}
let follow = true;    // 목록이 바뀌면 가장 최신 폴더를 따라감 (직접 다른 폴더를 고르면 멈춤)

function copy(id, value) {
  const node = get(id);
  if (node.textContent !== String(value)) node.textContent = value;
}

function badge(id, [text, tone]) {
  const node = get(id);
  node.dataset.tone = tone;
  if (node.lastElementChild.textContent !== text) node.lastElementChild.textContent = text;
}

function timeLabel(seconds) {
  const total = Math.floor(seconds);
  const pad = (value) => String(value).padStart(2, "0");
  return `${pad(Math.floor(total / 60))}:${pad(total % 60)}`;
}

function clockLabel(epoch) {
  // epoch 초 → 현재 시각 (HH:MM:SS)
  const d = new Date(epoch * 1000);
  return [d.getHours(), d.getMinutes(), d.getSeconds()].map((v) => String(v).padStart(2, "0")).join(":");
}

async function post(name, body = {}) {
  try {
    await fetch(`/api/${name}`, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
  } catch {
    offline = true;
  }
}

async function refresh() {
  try {
    const response = await fetch("/api/state", { cache: "no-store" });
    if (!response.ok) throw new Error();
    state = await response.json();
    offline = false;
  } catch {
    offline = true;
  }
  render();
}

function render() {
  const live = state?.connection === "live";
  const run = state?.run;
  const recording = !!state?.recording;
  const blockS = state?.block_s || 60;
  const seconds = run?.seconds || 0;

  badge("connection", offline ? ["서버 연결 끊김", "amber"] : live ? ["수신 중", "green"] : ["수신 대기", "amber"]);
  const rssi = state?.rssi == null ? "—" : String(state.rssi);
  copy("rssi", rssi);
  copy("rssi-small", rssi === "—" ? "—" : `${rssi} dBm`);
  copy("shift", state?.shift == null ? "—" : String(state.shift));
  const change = state?.shift_change;
  copy("shift-change", change ? `${clockLabel(change.time)} (${change.from} → ${change.to})` : "없음");
  const error = offline ? "터미널에서 server.py 실행 상태를 확인하세요." : state?.error || "";
  copy("error", error);
  get("error").hidden = !error;

  badge("phase", recording ? ["기록 중", "green"] : run ? ["종료됨", "neutral"] : ["대기", "neutral"]);
  copy("elapsed", timeLabel(seconds));
  const progress = recording ? Math.floor(seconds % blockS) : 0;
  copy("progress-label", "다음 1분 묶음까지");
  copy("progress-count", `${progress} / ${blockS}초`);
  get("progress").max = blockS;
  get("progress").value = progress;
  get("start").disabled = offline || recording || !live;
  get("stop").disabled = offline || !recording;
  copy("run", run?.name || "—");

  badge("label", [label, label === "in" ? "green" : label === "ex" ? "blue" : "neutral"]);
  copy("samples", run ? number.format(run.samples) : "—");
  copy("blocks", run ? number.format(run.blocks) : "—");
  showFigures();
}

function showFigures() {
  // 고른 측정 폴더의 waveform.png, motion.png. 수정 시각을 주소에 붙여서 바뀐 그림만 다시 받음
  const rec = records.find((r) => r.name === get("records").value);
  copy("result-name", rec?.name || "—");
  const rate = rec?.rate;   // 호흡수 비교 (rate.csv 평균)
  for (const key of ["key", "csi", "error"]) copy(`rate-${key}`, rate?.[key] == null ? "—" : `${rate[key].toFixed(2)} 회/분`);
  copy("rate-error-label", rate?.compared ? `호흡수 오차 (30초 단위 평균, ${rate.compared}/${rate.total}구간)` : "호흡수 오차");
  const measuring = state?.recording && rec?.name === state?.run?.name;
  for (const fig of FIGURES) {
    const img = get(`fig-${fig}`);
    const has = rec?.[fig] != null;
    if (has) {
      const src = `/api/figure?name=${encodeURIComponent(rec.name)}&fig=${fig}&v=${rec[fig]}`;
      if (img.getAttribute("src") !== src) img.src = src;
    }
    img.hidden = !has;
    get(`empty-${fig}`).hidden = has;
    copy(`empty-${fig}`, measuring ? "측정 중입니다. 종료하면 그림이 만들어집니다." : "그림 없음 (1분 묶음이 처리되기 전에 끝난 측정)");
  }
}

async function loadRecords() {
  try {
    records = await (await fetch("/api/records", { cache: "no-store" })).json();
  } catch {
    offline = true;
    return;
  }
  const select = get("records");
  const chosen = select.value;
  select.replaceChildren(...records.map((r) => new Option(r.name + (r.waveform == null ? " (그림 없음)" : ""), r.name)));
  select.value = !follow && records.some((r) => r.name === chosen) ? chosen : records[0]?.name || "";
  showFigures();
}

function setLabel(next) {
  if (next === label) return;   // 누르고 있는 동안 반복되는 keydown 은 무시
  label = next;
  post("label", { label });
  render();
}

window.addEventListener("keydown", (event) => {
  if (!(event.key in KEYMAP)) return;
  event.preventDefault();
  setLabel(KEYMAP[event.key]);
});
window.addEventListener("keyup", (event) => {
  if (event.key in KEYMAP) setLabel("none");
});
window.addEventListener("blur", () => setLabel("none"));   // 키를 누른 채 창을 벗어나면 none 으로

get("start").addEventListener("click", async () => { await post("start"); follow = true; refresh(); loadRecords(); });
get("stop").addEventListener("click", async () => { await post("stop"); follow = true; refresh(); loadRecords(); });   // 종료하면 그림이 저장된 뒤 응답이 옴
get("records").addEventListener("change", () => { follow = get("records").value === records[0]?.name; showFigures(); });

async function poll() {
  await refresh();
  setTimeout(poll, 1000);   // RSSI·측정 시간은 1초마다
}
poll();
loadRecords();
setInterval(loadRecords, 10000);   // 새 측정 폴더·그림이 생기면 반영
