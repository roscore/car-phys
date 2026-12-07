//! DOM side: strings (KO/EN), setup panel, HUD, verdict, compare table, graphs, 2D fallback, downloads.
use crate::fx::Fx;
use cp_core::car;
use cp_core::setup::{AWD, AWD_FRONT, DRIVE, LSD, LSD_LOCK, OPEN, LOCKED};
use cp_core::track::{self, HALF_WIDTH};
use cp_core::{advice, compare, Sim, Verdict, PARAMS, PRESETS};
use wasm_bindgen::{closure::Closure, JsCast, JsValue};
use web_sys::{CanvasRenderingContext2d as C2, Document, HtmlElement};

static STRINGS: &[(&str, &str, &str)] = &[
    ("title", "드리프트 샌드박스", "Drift Sandbox"),
    ("tab_setup", "셋업", "Setup"),
    ("tab_compare", "비교", "Compare"),
    ("tab_graph", "그래프", "Graphs"),
    ("preset", "프리셋", "Preset"),
    ("pin", "A로 고정", "Pin as A"),
    ("unpin", "A 해제", "Unpin A"),
    ("csv", "지난 랩 CSV 저장", "Save last lap CSV"),
    ("speed", "km/h", "km/h"),
    ("drift_angle", "드리프트 각", "Drift angle"),
    ("score", "드리프트 점수", "Drift score"),
    ("lap", "랩", "Lap"),
    ("last", "지난", "Last"),
    ("best", "베스트", "Best"),
    ("thr", "스로틀", "Throttle"),
    ("gear", "기어", "Gear"),
    ("brk", "브레이크", "Brake"),
    ("tip_cam", "카메라 전환 (C)", "Switch camera (C)"),
    ("tip_slip", "타이어 슬립 색상 (초록 그립 → 빨강 미끄러짐)", "Tyre slip colours (green grip → red sliding)"),
    ("tip_arrows", "속도·타이어 힘 화살표", "Velocity & tyre force arrows"),
    ("tip_shot", "스크린샷 저장", "Save screenshot"),
    ("tip_reset", "출발선으로 (R)", "Back to start (R)"),
    ("tip_help", "도움말", "Help"),
    ("tip_lang", "English", "한국어"),
    ("tip_panel", "셋업 패널 열기/닫기", "Toggle setup panel"),
    ("cam_chase", "추적", "Chase"),
    ("cam_top", "위에서", "Top"),
    ("cam_orbit", "궤도", "Orbit"),
    ("cam_incar", "차내", "In-car"),
    ("v_grip", "그립 주행", "Grip"),
    ("v_drift", "드리프트 중", "Drifting"),
    ("v_spin", "스핀", "Spin"),
    ("v_understeer", "언더스티어", "Understeer"),
    ("v_oversteer", "오버스티어", "Oversteer"),
    ("help_title", "드리프트 샌드박스에 오신 걸 환영해요", "Welcome to the Drift Sandbox"),
    ("help_keys", "키보드: W/↑ 가속 · S/↓ 브레이크(멈추면 후진) · A D/← → 조향 · Space 사이드브레이크 · R 리셋 · C 카메라", "Keyboard: W/↑ throttle · S/↓ brake (reverse when stopped) · A D/← → steer · Space handbrake · R reset · C camera"),
    ("help_touch", "터치: 왼쪽 패드를 좌우로 밀어 조향, 오른쪽 버튼으로 가속·브레이크·사이드", "Touch: slide the left pad to steer, right buttons for gas, brake and handbrake"),
    ("help_tip", "팁: 드리프트 머신 FR로 스키드패드(남쪽 원)에서 사이드브레이크를 당겨 보세요. 오른쪽 패널에서 셋업을 바꾸고 'A로 고정'으로 고스트와 비교할 수 있어요.", "Tip: take the Drift machine FR to the skidpad (south circle) and pull the handbrake. Tune the setup on the right and use 'Pin as A' to race a ghost."),
    ("honest", "단순화된 교육·놀이용 모델이며 실제 차량 세팅이나 레이싱 시뮬레이터를 대체하지 않습니다.", "Simplified educational toy model; not a substitute for real vehicle setup work or a racing simulator."),
    ("help_ok", "시작하기", "Let's drive"),
    ("cmp_item", "항목", "Item"),
    ("cmp_a", "A (고정)", "A (pinned)"),
    ("cmp_cur", "현재", "Current"),
    ("cmp_delta", "차이", "Delta"),
    ("cmp_none", "아직 A가 없어요. 셋업을 고른 뒤 'A로 고정'을 누르세요. 셋업을 바꾸면 현재 기록은 새로 시작돼요.", "No A yet. Choose a setup and press 'Pin as A'. Changing the setup restarts the current stats."),
    ("ghost_none", "A에 완주한 랩이 없어 고스트가 없어요. 한 바퀴 돈 뒤 다시 고정하세요.", "A has no completed lap, so there is no ghost. Drive a lap, then pin again."),
    ("ghost_on", "고스트(파란 반투명 차)가 A의 베스트 랩을 달려요.", "The ghost (translucent blue car) drives A's best lap."),
    ("no_lap", "아직 완주한 랩이 없어요", "No completed lap yet"),
    ("pinned", "현재 셋업을 A로 고정했어요", "Current setup pinned as A"),
    ("saved", "저장했어요", "Saved"),
    ("g_speed", "속도 km/h", "Speed km/h"),
    ("g_beta", "드리프트 각 β °", "Drift angle β °"),
    ("g_yaw", "요 레이트 °/s", "Yaw rate °/s"),
    ("g_slip", "슬립각 ° (앞 주황 / 뒤 파랑)", "Slip angle ° (front orange / rear blue)"),
    ("g_gg", "g-g 다이어그램 (가로 횡 g, 세로 종 g)", "g-g diagram (x lateral g, y longitudinal g)"),
    ("t_gas", "가속", "Gas"),
    ("t_brake", "브레이크", "Brake"),
    ("t_hb", "사이드", "E-brake"),
    ("t_steer", "← 조향 →", "← steer →"),
    ("fallback", "WebGL2를 쓸 수 없어 2D 화면으로 보여요", "WebGL2 unavailable: showing a 2D view"),
    ("model", "모델: 4륜 평면 차체 + 단순화된 Pacejka 타이어", "Model: four-wheel planar body + simplified Pacejka tyres"),
];

pub fn tr(key: &str, en: bool) -> &'static str {
    STRINGS.iter().find(|s| s.0 == key).map_or("", |s| if en { s.2 } else { s.1 })
}

pub fn doc() -> Document {
    web_sys::window().and_then(|w| w.document()).expect("document")
}

pub fn el(id: &str) -> Option<HtmlElement> {
    doc().get_element_by_id(id)?.dyn_into().ok()
}

pub fn set_text(id: &str, s: &str) {
    if let Some(e) = el(id) {
        if e.text_content().as_deref() != Some(s) {
            e.set_text_content(Some(s));
        }
    }
}

pub fn toggle_class(id: &str, class: &str, on: bool) {
    if let Some(e) = el(id) {
        let _ = e.class_list().toggle_with_force(class, on);
    }
}

/// Apply language to every element with data-i18n (text) / data-i18n-tip (tooltip + aria-label).
pub fn apply_lang(en: bool) {
    let d = doc();
    if let Some(h) = d.document_element() {
        let _ = h.set_attribute("lang", if en { "en" } else { "ko" });
    }
    d.set_title(&format!("{} · car-phys", tr("title", en)));
    if let Ok(list) = d.query_selector_all("[data-i18n]") {
        for i in 0..list.length() {
            if let Some(e) = list.item(i).and_then(|n| n.dyn_into::<web_sys::Element>().ok()) {
                let k = e.get_attribute("data-i18n").unwrap_or_default();
                e.set_text_content(Some(tr(&k, en)));
            }
        }
    }
    if let Ok(list) = d.query_selector_all("[data-i18n-tip]") {
        for i in 0..list.length() {
            if let Some(e) = list.item(i).and_then(|n| n.dyn_into::<web_sys::Element>().ok()) {
                let k = e.get_attribute("data-i18n-tip").unwrap_or_default();
                let _ = e.set_attribute("data-tip", tr(&k, en));
                let _ = e.set_attribute("aria-label", tr(&k, en));
            }
        }
    }
}

fn fmt_num(v: f64, step: f64) -> String {
    let dec = if step >= 1.0 { 0 } else if step >= 0.1 { 1 } else { 2 };
    format!("{v:.dec$}")
}

/// Build the preset list and one row per parameter (numbers + sliders, or selects).
pub fn build_setup(sim: &Sim, en: bool) {
    let mut h = String::new();
    for (i, p) in PARAMS.iter().enumerate() {
        let label = if en { p.en } else { p.ko };
        let v = sim.setup.0[i];
        if p.options.is_empty() {
            let unit = if p.unit.is_empty() { String::new() } else { format!(" <small>{}</small>", p.unit) };
            let a = format!("data-i=\"{i}\" min=\"{}\" max=\"{}\" step=\"{}\" value=\"{}\"", p.min, p.max, p.step, fmt_num(v, p.step));
            h.push_str(&format!(
                "<div class=\"row\" id=\"row-{k}\"><label for=\"n-{k}\">{label}{unit}</label><input type=\"range\" id=\"r-{k}\" {a} aria-label=\"{label}\"><input type=\"number\" id=\"n-{k}\" {a}></div>",
                k = p.key
            ));
        } else {
            let opts: String = p
                .options
                .iter()
                .enumerate()
                .map(|(j, o)| format!("<option value=\"{j}\"{}>{}</option>", if j == sim.setup.choice(i) { " selected" } else { "" }, if en { o.1 } else { o.0 }))
                .collect();
            h.push_str(&format!("<div class=\"row\" id=\"row-{k}\"><label for=\"n-{k}\">{label}</label><select id=\"n-{k}\" data-i=\"{i}\">{opts}</select></div>", k = p.key));
        }
    }
    if let Some(e) = el("setup-body") {
        e.set_inner_html(&h);
    }
    build_presets(sim, en);
    sync_visibility(sim);
}

/// Preset list; shows a "Custom" entry only when the setup matches no preset.
pub fn build_presets(sim: &Sim, en: bool) {
    if let Some(sel) = el("preset") {
        let opts: String = PRESETS.iter().enumerate().map(|(j, p)| format!("<option value=\"{j}\">{}</option>", if en { p.en } else { p.ko })).collect();
        let cur = PRESETS.iter().position(|p| p.setup == sim.setup);
        sel.set_inner_html(&format!("{}{opts}", if cur.is_none() { format!("<option value=\"-1\" selected>{}</option>", if en { "Custom" } else { "사용자 설정" }) } else { String::new() }));
        if let (Some(c), Ok(s)) = (cur, sel.dyn_into::<web_sys::HtmlSelectElement>()) {
            s.set_value(&c.to_string());
        }
    }
}

/// Write the current value of parameter `i` into both of its controls.
pub fn sync_param(sim: &Sim, i: usize) {
    let p = &PARAMS[i];
    let v = fmt_num(sim.setup.0[i], p.step);
    for prefix in ["r-", "n-"] {
        if let Some(e) = doc().get_element_by_id(&format!("{prefix}{}", p.key)) {
            if let Some(inp) = e.dyn_ref::<web_sys::HtmlInputElement>() {
                if inp.value() != v && doc().active_element().as_ref() != Some(&e) {
                    inp.set_value(&v);
                }
            } else if let Some(s) = e.dyn_ref::<web_sys::HtmlSelectElement>() {
                s.set_value(&sim.setup.choice(i).to_string());
            }
        }
    }
    sync_visibility(sim);
}

fn sync_visibility(sim: &Sim) {
    toggle_class(&format!("row-{}", PARAMS[AWD_FRONT].key), "hidden", sim.setup.choice(DRIVE) != AWD);
    let l = sim.setup.choice(LSD);
    toggle_class(&format!("row-{}", PARAMS[LSD_LOCK].key), "hidden", l == OPEN || l == LOCKED);
}

fn lap_str(t: Option<f64>) -> String {
    match t {
        Some(t) if t.is_finite() => format!("{}:{:04.1}", (t / 60.0).floor() as i64, t.rem_euclid(60.0)),
        _ => "-:--.-".into(),
    }
}

pub struct HudCache {
    verdict: Option<(Verdict, bool, usize)>,
}

impl HudCache {
    pub fn new() -> Self {
        HudCache { verdict: None }
    }
}

pub fn hud(sim: &Sim, en: bool, cache: &mut HudCache) {
    set_text("spd", &format!("{:.0}", sim.kmh()));
    let c = &sim.car;
    set_text("gear", &if c.reversing { "R".to_string() } else { (c.gear + 1).to_string() });
    set_text("rpm-txt", &format!("{:.0} rpm", (c.rpm / 100.0).round() * 100.0));
    if let Some(e) = el("rpm-bar") {
        let _ = e.style().set_property("transform", &format!("scaleX({:.3})", (c.rpm / car::REDLINE).clamp(0.0, 1.0)));
    }
    toggle_class("rpm-box", "red", c.rpm > 6900.0);
    if let Some(e) = el("thr-bar") {
        let _ = e.style().set_property("transform", &format!("scaleX({:.3})", sim.input.throttle));
    }
    if let Some(e) = el("brk-bar") {
        let _ = e.style().set_property("transform", &format!("scaleX({:.3})", sim.input.brake.max(sim.input.handbrake)));
    }
    set_text("beta", &format!("{:.0}°", sim.beta_deg().abs()));
    set_text("score", &format!("{:.0}", sim.drift.score));
    toggle_class("score-box", "on", sim.drift.drifting);
    set_text("lap-cur", &lap_str(sim.lap.current(sim.t)));
    set_text("lap-last", &lap_str(sim.lap.last.map(|l| l.time)));
    set_text("lap-best", &lap_str(sim.lap.best.map(|l| l.time)));
    let sec = |i: usize| {
        let done = match sim.lap.next {
            1 => 0,
            2 => 1,
            _ => 2,
        };
        if sim.lap.start.is_some() && i < done { format!("S{} {:.1}", i + 1, sim.lap.splits[i]) } else { format!("S{} --", i + 1) }
    };
    set_text("sectors", &format!("{} · {} · {}", sec(0), sec(1), sec(2)));
    // Verdict changes rarely: rewrite only on change (verdict, language, setup advice variant).
    let adv = advice(sim.verdict, &sim.setup);
    let variant = adv[2].len();
    let key = (sim.verdict, en, variant);
    if cache.verdict != Some(key) {
        cache.verdict = Some(key);
        let v = sim.verdict.key();
        set_text("v-title", tr(&format!("v_{v}"), en));
        set_text("v-reason", if en { adv[1] } else { adv[0] });
        set_text("v-fix", if en { adv[3] } else { adv[2] });
        if let Some(e) = el("verdict") {
            e.set_class_name(&format!("v-{v}"));
        }
    }
}

pub fn compare_table(sim: &Sim, en: bool) {
    let Some(body) = el("cmp-body") else { return };
    let Some((_, a)) = &sim.pinned else {
        body.set_inner_html(&format!("<p class=\"note\">{}</p>", tr("cmp_none", en)));
        set_text("ghost-note", "");
        return;
    };
    let mut h = format!("<table><tr><th>{}</th><th>{}</th><th>{}</th><th>{}</th></tr>", tr("cmp_item", en), tr("cmp_a", en), tr("cmp_cur", en), tr("cmp_delta", en));
    for r in compare(a, &sim.stats) {
        let f = |v: Option<f64>| match v {
            Some(x) if r.unit == "s" => format!("{x:.2}"),
            Some(x) if r.unit == "g" => format!("{x:.2}"),
            Some(x) => format!("{x:.0}"),
            None => "—".into(),
        };
        let d = match (r.a, r.b) {
            (Some(x), Some(y)) => {
                let dv = y - x;
                if r.unit == "s" || r.unit == "g" { format!("{dv:+.2}") } else { format!("{dv:+.0}") }
            }
            _ => "—".into(),
        };
        let cls = match r.delta_sign() {
            1 => "better",
            -1 => "worse",
            _ => "",
        };
        let unit = if r.unit.is_empty() { String::new() } else { format!(" <small>{}</small>", r.unit) };
        h.push_str(&format!("<tr><td>{}{unit}</td><td>{}</td><td>{}</td><td class=\"{cls}\">{d}</td></tr>", if en { r.en } else { r.ko }, f(r.a), f(r.b)));
    }
    h.push_str("</table>");
    body.set_inner_html(&h);
    set_text("ghost-note", tr(if a.best_path.is_empty() { "ghost_none" } else { "ghost_on" }, en));
}

fn ctx2d(canvas: &web_sys::HtmlCanvasElement) -> Option<C2> {
    canvas.get_context("2d").ok()??.dyn_into().ok()
}

/// Match a canvas' backing size to its CSS size × device pixel ratio (≤ 2). Returns (w, h, dpr).
pub fn fit_canvas(c: &web_sys::HtmlCanvasElement) -> (u32, u32, f64) {
    let dpr = web_sys::window().map_or(1.0, |w| w.device_pixel_ratio()).clamp(1.0, 2.0);
    let (w, h) = ((c.client_width() as f64 * dpr).round().max(1.0) as u32, (c.client_height() as f64 * dpr).round().max(1.0) as u32);
    if c.width() != w || c.height() != h {
        c.set_width(w);
        c.set_height(h);
    }
    (w, h, dpr)
}

/// Rolling 10 s plots and the g-g diagram.
pub fn graphs(sim: &Sim, en: bool) {
    let Some(c) = doc().get_element_by_id("graph").and_then(|e| e.dyn_into::<web_sys::HtmlCanvasElement>().ok()) else { return };
    let (w, h, dpr) = fit_canvas(&c);
    let Some(g) = ctx2d(&c) else { return };
    let (w, h) = (w as f64 / dpr, h as f64 / dpr);
    let _ = g.set_transform(dpr, 0.0, 0.0, dpr, 0.0, 0.0);
    g.clear_rect(0.0, 0.0, w, h);
    g.set_font("11px system-ui, sans-serif");
    let tele = &sim.tele;
    let t1 = tele.back().map_or(0.0, |s| s.t);
    let strips: [(&str, f64, f64, &[(fn(&cp_core::Sample) -> f64, &str)]); 4] = [
        ("g_speed", 0.0, 250.0, &[(|s| s.kmh, "#5ec8ff")]),
        ("g_beta", -90.0, 90.0, &[(|s| s.beta, "#ffb347")]),
        ("g_yaw", -150.0, 150.0, &[(|s| s.r.to_degrees(), "#b18cff")]),
        ("g_slip", -45.0, 45.0, &[(|s| s.af, "#ff9a3c"), (|s| s.ar, "#4fa3ff")]),
    ];
    let sh = ((h - 175.0) / 4.0).clamp(50.0, 90.0);
    for (k, (label, lo, hi, series)) in strips.iter().enumerate() {
        let y0 = k as f64 * sh;
        let ph = sh - 18.0;
        g.set_fill_style_str("rgba(255,255,255,0.04)");
        g.fill_rect(0.0, y0 + 14.0, w, ph);
        g.set_fill_style_str("#9aa4b5");
        let _ = g.fill_text(tr(label, en), 4.0, y0 + 11.0);
        let ymap = |v: f64| y0 + 14.0 + ph * (1.0 - ((v - lo) / (hi - lo)).clamp(0.0, 1.0));
        if *lo < 0.0 {
            g.set_stroke_style_str("rgba(255,255,255,0.15)");
            g.begin_path();
            g.move_to(0.0, ymap(0.0));
            g.line_to(w, ymap(0.0));
            g.stroke();
        }
        for (f, col) in series.iter() {
            g.set_stroke_style_str(col);
            g.set_line_width(1.5);
            g.begin_path();
            for (i, s) in tele.iter().enumerate() {
                let x = w * (1.0 - (t1 - s.t) / cp_core::WINDOW_S);
                let y = ymap(f(s));
                if i == 0 { g.move_to(x, y) } else { g.line_to(x, y) }
            }
            g.stroke();
        }
        if let Some(s) = tele.back() {
            g.set_fill_style_str("#e8ecf3");
            let txt = series.iter().map(|(f, _)| format!("{:.0}", f(s))).collect::<Vec<_>>().join(" / ");
            g.set_text_align("right");
            let _ = g.fill_text(&txt, w - 4.0, y0 + 11.0);
            g.set_text_align("left");
        }
    }
    // g-g diagram: lateral (x) vs longitudinal (y), ±1.5 g.
    let top = 4.0 * sh + 4.0;
    let size = (h - top - 16.0).min(w - 8.0).max(60.0);
    let (cx, cy) = (w / 2.0, top + 14.0 + size / 2.0);
    g.set_fill_style_str("#9aa4b5");
    let _ = g.fill_text(tr("g_gg", en), 4.0, top + 9.0);
    g.set_stroke_style_str("rgba(255,255,255,0.18)");
    g.set_line_width(1.0);
    for r in [0.5, 1.0, 1.5] {
        g.begin_path();
        let _ = g.arc(cx, cy, size / 2.0 * r / 1.5, 0.0, std::f64::consts::TAU);
        g.stroke();
    }
    g.begin_path();
    g.move_to(cx - size / 2.0, cy);
    g.line_to(cx + size / 2.0, cy);
    g.move_to(cx, cy - size / 2.0);
    g.line_to(cx, cy + size / 2.0);
    g.stroke();
    let n = tele.len();
    for (i, s) in tele.iter().enumerate() {
        let a = 0.15 + 0.85 * i as f64 / n.max(1) as f64;
        g.set_fill_style_str(&format!("rgba(94,200,255,{a:.2})"));
        // Screen x: right turn positive lateral g to the right; y: acceleration up.
        let x = cx - s.gy.clamp(-1.5, 1.5) * size / 3.0;
        let y = cy - s.gx.clamp(-1.5, 1.5) * size / 3.0;
        g.fill_rect(x - 1.5, y - 1.5, 3.0, 3.0);
    }
}

/// Top-down 2D view used when WebGL2 is unavailable.
pub fn draw_2d(c: &web_sys::HtmlCanvasElement, sim: &Sim, fx: &Fx) {
    let (w, h, _) = fit_canvas(c);
    let Some(g) = ctx2d(c) else { return };
    let (w, h) = (w as f64, h as f64);
    let a = track::ARENA;
    let k = (w / (a[1] - a[0])).min(h / (a[3] - a[2])) * 0.96;
    let (ox, oy) = (w / 2.0 - k * (a[0] + a[1]) / 2.0, h / 2.0 + k * (a[2] + a[3]) / 2.0);
    let _ = g.set_transform(1.0, 0.0, 0.0, 1.0, 0.0, 0.0);
    g.set_fill_style_str("#3d6a33");
    g.fill_rect(0.0, 0.0, w, h);
    let _ = g.set_transform(k, 0.0, 0.0, -k, ox, oy);
    g.set_stroke_style_str("#2a4fa8");
    g.set_line_width(1.5);
    g.stroke_rect(a[0], a[2], a[1] - a[0], a[3] - a[2]);
    let p = track::PAD;
    g.set_fill_style_str("#585a5e");
    g.fill_rect(p[0], p[2], p[1] - p[0], p[3] - p[2]);
    let path = |g: &C2| {
        g.begin_path();
        for (i, q) in sim.track.pts.iter().enumerate() {
            if i == 0 { g.move_to(q[0], q[1]) } else { g.line_to(q[0], q[1]) }
        }
        g.close_path();
    };
    g.set_line_join("round");
    g.set_stroke_style_str("#d23b2a");
    g.set_line_width(2.0 * (HALF_WIDTH + track::KERB));
    path(&g);
    g.stroke();
    g.set_stroke_style_str("#5d5f63");
    g.set_line_width(2.0 * HALF_WIDTH);
    path(&g);
    g.stroke();
    g.set_stroke_style_str("rgba(10,10,10,0.6)");
    g.set_line_width(0.2);
    g.begin_path();
    for [s0, s1] in &fx.skids {
        g.move_to(s0[0], s0[1]);
        g.line_to(s1[0], s1[1]);
    }
    g.stroke();
    let car = |x: f64, y: f64, yaw: f64, col: &str| {
        let _ = g.set_transform(k, 0.0, 0.0, -k, ox, oy);
        let _ = g.translate(x, y);
        let _ = g.rotate(yaw);
        g.set_fill_style_str(col);
        g.fill_rect(-2.1, -0.9, 4.2, 1.8);
        g.set_fill_style_str("#111");
        g.fill_rect(-0.8, -0.75, 1.4, 1.5);
    };
    if let Some((x, y, yaw)) = sim.ghost() {
        car(x, y, yaw, "rgba(120,170,255,0.5)");
    }
    car(sim.car.x, sim.car.y, sim.car.yaw, "#e0392b");
    let _ = g.set_transform(1.0, 0.0, 0.0, 1.0, 0.0, 0.0);
}

/// Save a blob as a local download (no network).
pub fn download(blob: &web_sys::Blob, name: &str) {
    let Ok(url) = web_sys::Url::create_object_url_with_blob(blob) else { return };
    if let Ok(a) = doc().create_element("a").and_then(|e| e.dyn_into::<web_sys::HtmlAnchorElement>().map_err(JsValue::from)) {
        a.set_href(&url);
        a.set_download(name);
        a.click();
    }
    // Revoke later: some browsers start reading the blob after click() returns.
    let revoke = Closure::once_into_js(move || {
        let _ = web_sys::Url::revoke_object_url(&url);
    });
    if let Some(w) = web_sys::window() {
        let _ = w.set_timeout_with_callback_and_timeout_and_arguments_0(revoke.unchecked_ref(), 4000);
    }
}

pub fn download_text(text: &str, name: &str, mime: &str) {
    let parts = js_sys::Array::of1(&JsValue::from_str(text));
    let opts = web_sys::BlobPropertyBag::new();
    opts.set_type(mime);
    if let Ok(b) = web_sys::Blob::new_with_str_sequence_and_options(&parts, &opts) {
        download(&b, name);
    }
}
