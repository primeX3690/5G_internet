// Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
const pptxgen = require("pptxgenjs");
const React = require("react");
const ReactDOMServer = require("react-dom/server");
const sharp = require("sharp");
const fa = require("react-icons/fa");
const { applyTheme } = require("/mnt/skills/public/pptx/scripts/apply_theme.js");

const THEME = {
  name: "PRIME Aero", headFontFace: "Cambria", bodyFontFace: "Calibri",
  colors: { dk1: "0B1F2A", lt1: "FFFFFF", dk2: "14394B", lt2: "EAF1F5", accent1: "F2A900", accent2: "2A9D8F",
            accent3: "D1495B", accent4: "4F7C99", accent5: "8FB8C8", accent6: "264653", hlink: "2A9D8F", folHlink: "4F7C99" },
};
const pres = new pptxgen();
pres.layout = "LAYOUT_WIDE"; // 13.33 x 7.5
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };
pres.title = "PRIME NTN Engine - Pitch"; pres.author = "Raghavendra Pratap Singh";
const C = pres.SchemeColor;
const X = 0.6, W = 12.13;

async function icon(Comp, hex, px = 256) {
  const svg = ReactDOMServer.renderToStaticMarkup(React.createElement(Comp, { color: "#" + hex, size: String(px) }));
  const buf = await sharp(Buffer.from(svg)).png().toBuffer();
  return "image/png;base64," + buf.toString("base64");
}

pres.defineSlideMaster({ title: "DARK_TITLE", background: { color: C.text1 }, objects: [],
  slideNumber: undefined,
  // title/subtitle placeholders
});
pres.defineSlideMaster({ title: "CONTENT", background: { color: C.background1 }, margin: [0.5, 0.6, 0.5, 0.6],
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: X, y: 0.4, w: W, h: 0.95, fontSize: 34, bold: true, color: C.text1, valign: "middle", margin: 0 }, text: "" } },
    { text: { text: "PRIME  |  Confidential - shared under NDA", options: { x: X, y: 7.05, w: 7, h: 0.3, fontSize: 10, color: C.accent4, margin: 0, isTextBox: true } } },
  ], slideNumber: { x: 12.2, y: 7.05, w: 0.5, h: 0.3, fontSize: 10, color: C.accent4 } });
pres.defineSlideMaster({ title: "DARK_CLOSE", background: { color: C.text1 }, objects: [
  { placeholder: { options: { name: "title", type: "title", x: X, y: 0.5, w: W, h: 0.95, fontSize: 36, bold: true, color: C.background1, valign: "middle", margin: 0 }, text: "" } } ] });

const card = (s, x, y, w, h, name) => s.addShape(pres.ShapeType.roundRect, { x, y, w, h, rectRadius: 0.12, fill: { color: C.background2 }, line: { color: C.background2, width: 0 }, objectName: name });
const circ = async (s, Comp, x, y, d, bg, name) => {
  s.addShape(pres.ShapeType.ellipse, { x, y, w: d, h: d, fill: { color: bg }, line: { color: bg, width: 0 }, objectName: name + " badge" });
  s.addImage({ data: await icon(Comp, "FFFFFF"), x: x + d * 0.25, y: y + d * 0.25, w: d * 0.5, h: d * 0.5, altText: name, objectName: name });
};
const T = (s, text, o) => s.addText(text, Object.assign({ isTextBox: true, margin: 0, color: C.text1, valign: "top" }, o));

(async () => {
  // ---------- 1 title ----------
  pres.addSection({ title: "Intro" });
  let s = pres.addSlide({ masterName: "DARK_TITLE", sectionTitle: "Intro" });
  T(s, "PRIME NTN Engine", { x: X, y: 1.5, w: 9.5, h: 1.2, fontSize: 54, bold: true, color: C.background1, fontFace: "Cambria" });
  T(s, "The AI brain that keeps aerial 5G networks connected when drones fail", { x: X, y: 2.9, w: 8.4, h: 1.3, fontSize: 26, color: C.accent5 });
  T(s, "Tethered and free-flying drone base stations  |  n78, 30 kHz SCS  |  LEO satellites next", { x: X, y: 4.5, w: 9, h: 0.5, fontSize: 16, color: C.background2 });
  T(s, "Raghavendra Pratap Singh, Founder\nPRIME (pre-incorporation)  |  Confidential - shared under NDA only", { x: X, y: 6.0, w: 9, h: 0.8, fontSize: 14, color: C.accent5 });
  s.addImage({ data: await icon(fa.FaBroadcastTower, "F2A900", 512), x: 10.4, y: 1.7, w: 2.2, h: 2.2, altText: "Broadcast tower icon", objectName: "Hero icon" });
  s.addNotes("One-liner: PRIME is a vendor-neutral software layer that sits beside an unmodified 5G gNB and decides handovers and timing/Doppler compensation for aerial base stations. Everything shown is simulation-validated; field validation is the next milestone.");

  // ---------- 2 problem ----------
  pres.addSection({ title: "Opportunity" });
  s = pres.addSlide({ masterName: "CONTENT", sectionTitle: "Opportunity" });
  s.addText("Aerial base stations drop calls without warning", { placeholder: "title" });
  const rows = [
    [fa.FaWind, "Wind and battery", "Gusts raise power draw; a drone can reach cut-off minutes earlier than planned.", C.accent4],
    [fa.FaBolt, "Sudden faults", "Motor, crash and jamming events take a node offline with little or no precursor.", C.accent3],
    [fa.FaExchangeAlt, "Reactive handover", "Standard A3 events react only after the serving signal is already gone.", C.accent2],
    [fa.FaMicrochip, "Tiny flight computers", "Space and drone-grade processors are slow; heavy Python stacks do not fit.", C.accent6],
  ];
  for (let i = 0; i < rows.length; i++) {
    const y = 1.65 + i * 1.12;
    await circ(s, rows[i][0], X, y, 0.75, rows[i][3], rows[i][1]);
    T(s, rows[i][1], { x: X + 1.0, y: y - 0.02, w: 6.2, h: 0.35, fontSize: 20, bold: true });
    T(s, rows[i][2], { x: X + 1.0, y: y + 0.36, w: 6.2, h: 0.6, fontSize: 14 });
  }
  card(s, 8.3, 1.65, 4.43, 4.4, "Demand signal card");
  T(s, "DEMAND SIGNAL", { x: 8.6, y: 1.9, w: 3.9, h: 0.3, fontSize: 12, bold: true, color: C.accent4 });
  T(s, "100 m", { x: 8.6, y: 2.3, w: 3.9, h: 1.0, fontSize: 60, bold: true, color: C.accent6, fontFace: "Cambria" });
  T(s, "An Indian defence innovation (iDEX) challenge asks for gNodeB components on a tethered drone at 100 m to extend coverage without losing cell-edge throughput.", { x: 8.6, y: 3.4, w: 3.9, h: 2.4, fontSize: 14 });
  s.addNotes("Source for the demand signal: iDEX challenge 'Tethered drone mounted B/FWS antenna for extended coverage area' on idex.gov.in (challenge 274). Wind/battery/fault statements describe the failure modes modelled in the PRIME digital twin.");

  // ---------- 3 market ----------
  s = pres.addSlide({ masterName: "CONTENT", sectionTitle: "Opportunity" });
  s.addText("Non-terrestrial 5G is a fast-growing market", { placeholder: "title" });
  const stats = [
    ["$0.56B  >  $2.79B", "Satellite NTN market, 2025 to 2030", "38% CAGR. Defence is the fastest-growing end-use segment.", "MarketsandMarkets"],
    ["$11.9B  >  $45.6B", "5G NTN market (broader scope), 2026 to 2031", "30.8% CAGR; eMBB the largest application. Includes satellites and high-altitude platforms.", "MarketsandMarkets"],
  ];
  for (let i = 0; i < 2; i++) {
    const x = X + i * 6.2;
    card(s, x, 1.65, 5.9, 3.55, "Market card " + (i + 1));
    T(s, stats[i][0], { x: x + 0.35, y: 1.95, w: 5.2, h: 0.9, fontSize: 38, bold: true, color: C.accent6, fontFace: "Cambria", fit: "shrink" });
    T(s, stats[i][1], { x: x + 0.35, y: 2.95, w: 5.2, h: 0.45, fontSize: 18, bold: true });
    T(s, stats[i][2], { x: x + 0.35, y: 3.5, w: 5.2, h: 1.2, fontSize: 14 });
    T(s, "Source: " + stats[i][3] + " (analyst estimate)", { x: x + 0.35, y: 4.75, w: 5.2, h: 0.3, fontSize: 10, color: C.accent4 });
  }
  T(s, "How to read this: analyst scopes differ and are mostly satellite-centric. PRIME sells a software slice of this spend (aerial and NTN fleet intelligence), so our serviceable market is a fraction of these totals. We will size it bottom-up (fleets x nodes x licence) from pilot data.", { x: X, y: 5.5, w: W, h: 1.2, fontSize: 14 });
  s.addNotes("Satellite NTN: USD 0.56B (2025) -> USD 2.79B (2030), 38.0% CAGR, defence fastest-growing segment (MarketsandMarkets). 5G NTN: USD 11.91B (2026) -> USD 45.55B (2031), 30.8% CAGR (MarketsandMarkets press release via PR Newswire). These are third-party estimates with different definitions; do not add them together.");

  // ---------- 4 product ----------
  pres.addSection({ title: "Product" });
  s = pres.addSlide({ masterName: "CONTENT", sectionTitle: "Product" });
  s.addText("A vendor-neutral brain beside an unmodified gNB", { placeholder: "title" });
  const bx = [[X, "5G gNB", "OpenAirInterface or srsRAN\n(unmodified)", C.accent4], [5.05, "gRPC / O-RAN E2", "Measurements in,\ndecisions out", C.accent1], [9.0, "PRIME NTN Engine", "Our IP, separate process", C.accent6]];
  bx.forEach((b, i) => {
    const w = i === 1 ? 3.1 : 3.73;
    s.addShape(pres.ShapeType.roundRect, { x: b[0], y: 1.65, w, h: 1.75, rectRadius: 0.12, fill: { color: b[3] }, line: { color: b[3], width: 0 }, objectName: b[1] + " box" });
    T(s, b[1], { x: b[0] + 0.2, y: 1.8, w: w - 0.4, h: 0.45, fontSize: 20, bold: true, color: i === 1 ? C.text1 : C.background1, align: "center" });
    T(s, b[2], { x: b[0] + 0.2, y: 2.35, w: w - 0.4, h: 0.9, fontSize: 14, color: i === 1 ? C.text1 : C.background1, align: "center" });
  });
  s.addShape(pres.ShapeType.rightArrow, { x: 4.4, y: 2.3, w: 0.6, h: 0.45, fill: { color: C.text2 }, line: { color: C.text2, width: 0 }, objectName: "Arrow 1" });
  s.addShape(pres.ShapeType.rightArrow, { x: 8.2, y: 2.3, w: 0.7, h: 0.45, fill: { color: C.text2 }, line: { color: C.text2, width: 0 }, objectName: "Arrow 2" });
  const mods = [[fa.FaHeartbeat, "Failure-risk model", "Predicts a drone loss 15 s ahead from telemetry"], [fa.FaRobot, "PPO handover policy", "Moves users early, make-before-break"], [fa.FaSatelliteDish, "Doppler / delay engine", "TA, K_offset, residual CFO; LEO-ready"], [fa.FaMicrochip, "C99 / Rust core", "No heap; integer-only build about 19 KB"]];
  for (let i = 0; i < 4; i++) {
    const x = X + i * 3.05;
    card(s, x, 3.85, 2.85, 2.7, "Module card " + (i + 1));
    await circ(s, mods[i][0], x + 0.25, 4.1, 0.7, C.accent2, mods[i][1]);
    T(s, mods[i][1], { x: x + 0.25, y: 4.95, w: 2.4, h: 0.4, fontSize: 16, bold: true });
    T(s, mods[i][2], { x: x + 0.25, y: 5.4, w: 2.4, h: 1.0, fontSize: 14 });
  }
  s.addNotes("Architecture rule: no OAI/srsRAN source is imported or modified; the engine only talks over gRPC/E2. This is a design choice that supports keeping PRIME code a separate work, but it is not a legal guarantee - an IP lawyer must confirm the licence position before commercial use.");

  // ---------- 5 proof ----------
  s = pres.addSlide({ masterName: "CONTENT", sectionTitle: "Product" });
  s.addText("Prototype results: fewer dropped links and handovers", { placeholder: "title" });
  s.addChart(pres.charts.BAR, [{ name: "Radio-link failures per run", labels: ["Reactive A3", "Set-PPO", "Risk AI + anti-PP"], values: [73.9, 58.5, 52.1] }], {
    x: X, y: 1.55, w: 6.6, h: 4.5, barDir: "col", chartColors: [THEME.colors.accent4, THEME.colors.accent2, THEME.colors.accent1],
    showTitle: true, title: "Radio-link failures per run (lower is better)", titleFontSize: 14, titleColor: THEME.colors.dk1, titleFontFace: "+mn-lt",
    showValue: true, dataLabelPosition: "outEnd", dataLabelFontSize: 14, dataLabelColor: THEME.colors.dk1, dataLabelFontFace: "+mn-lt",
    catAxisLabelColor: THEME.colors.dk1, catAxisLabelFontSize: 14, catAxisLabelFontFace: "+mn-lt", valAxisLabelColor: THEME.colors.dk2, valAxisLabelFontSize: 12, valAxisLabelFontFace: "+mn-lt",
    valGridLine: { color: THEME.colors.lt2, size: 0.75 }, catGridLine: { style: "none" }, showLegend: false, valAxisMinVal: 0, valAxisMaxVal: 90 });
  const kp = [["-29%", "link failures and -81% ping-pong handovers (risk-aware + anti-ping-pong) vs reactive A3"], ["55", "automated tests, incl. bit-exact C and Rust vs Python"], ["19 KB", "integer-only C99 core with trained weights, no heap"]];
  kp.forEach((k, i) => {
    const y = 1.55 + i * 1.5;
    T(s, k[0], { x: 7.7, y, w: 2.1, h: 1.0, fontSize: 40, bold: true, color: C.accent6, fontFace: "Cambria", valign: "middle" });
    T(s, k[1], { x: 9.9, y, w: 2.83, h: 1.0, fontSize: 14, valign: "middle" });
  });
  T(s, "Simulation only: 5 drones, 60 users, 3GPP TR 38.811 channel at n78, 8 unseen seeds, synthetic faults. Anti-ping-pong costs about 0.6 points of coverage outage. A hand-tuned rule cuts failures further (29.2) but more than doubles outage (7.2% vs 2.7%). Field validation is the next milestone.", { x: X, y: 6.2, w: W, h: 0.7, fontSize: 12, color: C.accent4 });
  s.addNotes("Numbers from docs/results_v1.txt: a3 RLF 74.2, ppo 67.5, ai-risk 58.9, rule 38.9 (outage 9.15% vs 4.49%). Risk-aware vs A3 = -20.6%. Total outage is about equal across A3/AI/PPO (4.5%); most outage is coverage-limited, which handover cannot fix. PPO is a warm-started imitation + fine-tune, roughly equal to its teacher.");

  // ---------- 6 customers ----------
  pres.addSection({ title: "Business" });
  s = pres.addSlide({ masterName: "CONTENT", sectionTitle: "Business" });
  s.addText("Who will use it", { placeholder: "title" });
  const cu = [[fa.FaShieldAlt, "Defence and security", "Tethered or free-flying tactical networks; iDEX-style challenges and army design bureaus.", C.accent6],
    [fa.FaLifeRing, "Disaster response", "Restore cell coverage after floods and cyclones: state and national relief agencies.", C.accent3],
    [fa.FaBroadcastTower, "Operators and private 5G", "Temporary coverage for events, rural and industrial sites; flying cell-site integrators.", C.accent4],
    [fa.FaPlane, "Drone and tether OEMs", "Bundle fleet intelligence with tethered and multi-rotor platforms. LEO operators later.", C.accent2]];
  for (let i = 0; i < 4; i++) {
    const x = X + (i % 2) * 6.2, y = 1.65 + Math.floor(i / 2) * 2.55;
    card(s, x, y, 5.9, 2.3, "Customer card " + (i + 1));
    await circ(s, cu[i][0], x + 0.3, y + 0.3, 0.8, cu[i][3], cu[i][1]);
    T(s, cu[i][1], { x: x + 1.3, y: y + 0.35, w: 4.3, h: 0.45, fontSize: 20, bold: true });
    T(s, cu[i][2], { x: x + 1.3, y: y + 0.9, w: 4.3, h: 1.2, fontSize: 14 });
  }
  s.addNotes("Customer segments are hypotheses to validate in pilots. The defence demand signal is the iDEX tethered-drone gNodeB challenge; others are inferred from the flying cell-site pilots that Nokia and Optus have publicised.");

  // ---------- 7 competitors ----------
  s = pres.addSlide({ masterName: "CONTENT", sectionTitle: "Business" });
  s.addText("Competitors: big vendors prove demand, leave a gap", { placeholder: "title" });
  const hdr = (t) => ({ text: t, options: { bold: true, color: C.background1, fill: { color: C.text2 }, fontSize: 14 } });
  const cell = (t, b) => ({ text: t, options: { fontSize: 14, color: C.text1, bold: !!b, fill: { color: C.background2 } } });
  s.addTable([
    [hdr("Player"), hdr("What they show"), hdr("Gap PRIME targets")],
    [cell("Ericsson", 1), cell("Tactical 5G on a compact core; counter-drone links at Spain's Atlas 26 exercise (Nov 2026)"), cell("Closed stack; no drone-fleet failure prediction")],
    [cell("Nokia", 1), cell("Flying 5G base station pilot with stc; tethered-drone cell with Optus; Skydweller Navy trial"), cell("Vendor-locked; hardware-first")],
    [cell("Elistair (tethers)", 1), cell("Tethered drones as variable-height antennas for tactical radios"), cell("Platform only; no 5G handover brain")],
    [cell("OAI / srsRAN", 1), cell("Open-source RAN we build on"), cell("RAN only; no fleet-level AI")],
  ], { x: X, y: 1.6, w: W, colW: [2.3, 5.6, 4.23], rowH: [0.45, 0.85, 0.85, 0.7, 0.6], border: { type: "solid", color: THEME.colors.lt1, pt: 2 }, valign: "middle", margin: [0.06, 0.12, 0.06, 0.12], objectName: "Competitor table" });
  T(s, "Our position: a vendor-neutral, India-sovereign software layer that works with open RAN and any drone platform. Main risk: incumbents may bundle similar features, so speed and field data are our moat.", { x: X, y: 5.75, w: W, h: 1.1, fontSize: 16 });
  s.addNotes("Sources: Ericsson press release 24 Nov 2026 (Atlas 26 tactical 5G); Nokia blog 'Nokia and stc... Flying 5G Base Station'; Mobile World Live on Optus+Nokia tethered drone; Defence Blog on US Navy/Skydweller/Nokia trial; Elistair tactical communications page. Competitive claims are limited to what these sources state.");

  // ---------- 8 revenue ----------
  s = pres.addSlide({ masterName: "CONTENT", sectionTitle: "Business" });
  s.addText("How PRIME earns revenue", { placeholder: "title" });
  const rv = [["1", "Pilots and integration", "Paid proof-of-concept with defence labs and integrators (project fees).", C.accent1],
    ["2", "Per-node licence", "Annual software licence per drone or gNB node running the engine.", C.accent2],
    ["3", "Model retraining and support", "Retrain the risk and handover models on each customer's own telemetry.", C.accent4],
    ["4", "LEO / NTN module", "Licence for the satellite timing and Doppler module as customers move to space.", C.accent6]];
  for (let i = 0; i < 4; i++) {
    const x = X + i * 3.05;
    card(s, x, 1.75, 2.85, 3.6, "Revenue card " + (i + 1));
    s.addShape(pres.ShapeType.ellipse, { x: x + 0.25, y: 2.0, w: 0.7, h: 0.7, fill: { color: rv[i][3] }, line: { color: rv[i][3], width: 0 }, objectName: "Step " + rv[i][0] });
    T(s, rv[i][0], { x: x + 0.25, y: 2.0, w: 0.7, h: 0.7, fontSize: 24, bold: true, color: i === 0 ? C.text1 : C.background1, align: "center", valign: "middle" });
    T(s, rv[i][1], { x: x + 0.25, y: 2.95, w: 2.4, h: 0.8, fontSize: 18, bold: true });
    T(s, rv[i][2], { x: x + 0.25, y: 3.85, w: 2.4, h: 1.4, fontSize: 14 });
  }
  T(s, "Pricing is to be validated in pilots. Start with step 1 to earn proof and references, then convert pilots into recurring licences (steps 2 and 3).", { x: X, y: 5.75, w: W, h: 0.9, fontSize: 16 });

  // ---------- 9 roadmap + ask ----------
  pres.addSection({ title: "Close" });
  s = pres.addSlide({ masterName: "DARK_CLOSE", sectionTitle: "Close" });
  s.addText("Roadmap and what we need", { placeholder: "title" });
  const ph = [["Done", "Digital twin, 3GPP channel, risk model, PPO, C99 + Rust core, secure gRPC SDK, LEO and Rel-17 studies", C.accent2], ["Next", "SDR lab test with srsRAN / OAI; real telemetry logs", C.accent1], ["Then", "Field pilot on a tethered drone (n78, 30 kHz SCS)", C.accent5], ["Later", "LEO flight-ready module: link budget, beam handover, full SIB19 stack", C.accent4]];
  ph.forEach((p, i) => {
    const x = X + i * 3.05;
    s.addShape(pres.ShapeType.roundRect, { x, y: 1.75, w: 2.85, h: 2.5, rectRadius: 0.12, fill: { color: C.text2 }, line: { color: C.text2, width: 0 }, objectName: "Phase " + (i + 1) });
    s.addShape(pres.ShapeType.ellipse, { x: x + 0.25, y: 2.0, w: 0.5, h: 0.5, fill: { color: p[2] }, line: { color: p[2], width: 0 }, objectName: "Phase dot " + (i + 1) });
    T(s, p[0], { x: x + 0.95, y: 2.0, w: 1.7, h: 0.5, fontSize: 20, bold: true, color: C.background1, valign: "middle" });
    T(s, p[1], { x: x + 0.25, y: 2.75, w: 2.4, h: 1.4, fontSize: 14, color: C.background2 });
  });
  T(s, "The ask", { x: X, y: 4.65, w: 4, h: 0.45, fontSize: 22, bold: true, color: C.accent1 });
  T(s, "Grant and fellowship support for an SDR test bench (USRP + open RAN), tethered-drone flight tests, and the first two engineers. IP is owned by the founder today and will be assigned to the company at incorporation.", { x: X, y: 5.2, w: 9.2, h: 1.4, fontSize: 16, color: C.background1 });
  s.addImage({ data: await icon(fa.FaRocket, "F2A900", 512), x: 11.0, y: 4.75, w: 1.5, h: 1.5, altText: "Rocket icon", objectName: "Closing icon" });

  await pres.writeFile({ fileName: "PRIME_NTN_Pitch.pptx" });
  await applyTheme("PRIME_NTN_Pitch.pptx", THEME);
  console.log("deck written");
})().catch(e => { console.error(e); process.exit(1); });
