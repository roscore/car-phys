//! car-phys web front end: WebGL2 3D view (2D canvas fallback), keyboard + touch driving,
//! setup panel, compare/ghost, graphs, CSV and screenshots. Everything runs locally.
mod fx;
// Shared renderer / math modules carry helpers this app does not use.
#[allow(dead_code)]
mod gl;
#[allow(dead_code)]
mod math;
mod scene;
mod ui;

use cp_core::{Input, Setup, Sim, PARAMS, PRESETS};
use fx::Fx;
use scene::{Cam, Scene};
use std::cell::RefCell;
use wasm_bindgen::prelude::*;
use wasm_bindgen::JsCast;
use web_sys::{HtmlCanvasElement, KeyboardEvent, PointerEvent};

#[derive(Default)]
struct Keys {
    up: bool,
    down: bool,
    left: bool,
    right: bool,
    space: bool,
}

#[derive(Default)]
struct Touch {
    steer: f64,
    gas: bool,
    brake: bool,
    hb: bool,
}

struct Drag {
    x: f64,
    y: f64,
    pan: bool,
}

#[derive(Clone, Copy, PartialEq)]
enum Tab {
    Setup,
    Compare,
    Graph,
}

struct App {
    sim: Sim,
    fx: Fx,
    gl: Option<(gl::Renderer, Scene)>,
    canvas: HtmlCanvasElement,
    c2d: HtmlCanvasElement,
    keys: Keys,
    touch: Touch,
    throttle: f64,
    en: bool,
    slip_col: bool,
    arrows: bool,
    tab: Tab,
    last_ts: Option<f64>,
    shot: bool,
    drag: Option<Drag>,
    sheet_drag: Option<(f64, f64, bool)>,
    ui_t: f64,
    graph_t: f64,
    toast_t: f64,
    hud: ui::HudCache,
}

thread_local! {
    static APP: RefCell<Option<App>> = const { RefCell::new(None) };
}

/// Run `f` on the app if it exists and is not already borrowed (never panics on re-entry).
fn with_app<R>(f: impl FnOnce(&mut App) -> R) -> Option<R> {
    APP.with(|a| a.try_borrow_mut().ok().and_then(|mut g| g.as_mut().map(f)))
}

fn storage() -> Option<web_sys::Storage> {
    web_sys::window()?.local_storage().ok()?
}

fn listen<E: wasm_bindgen::convert::FromWasmAbi + 'static>(target: &web_sys::EventTarget, ev: &str, f: impl FnMut(E) + 'static) {
    let cb = Closure::<dyn FnMut(E)>::new(f);
    let _ = target.add_event_listener_with_callback(ev, cb.as_ref().unchecked_ref());
    cb.forget();
}

fn on_id<E: wasm_bindgen::convert::FromWasmAbi + 'static>(id: &str, ev: &str, f: impl FnMut(E) + 'static) {
    if let Some(e) = ui::el(id) {
        listen(&e, ev, f);
    }
}

impl App {
    fn input(&self) -> Input {
        let k = &self.keys;
        let t = &self.touch;
        let steer_k = (k.left as i32 - k.right as i32) as f64;
        Input {
            throttle: self.throttle,
            brake: if k.down || t.brake { 1.0 } else { 0.0 },
            steer: (steer_k + t.steer).clamp(-1.0, 1.0),
            handbrake: if k.space || t.hb { 1.0 } else { 0.0 },
        }
    }

    fn toast(&mut self, key: &str) {
        ui::set_text("toast", ui::tr(key, self.en));
        ui::toggle_class("toast", "show", true);
        self.toast_t = 2.2;
    }

    fn set_cam(&mut self, cam: Cam) {
        if let Some((_, s)) = &mut self.gl {
            if cam == Cam::Orbit && s.cam != Cam::Orbit {
                let c = &self.sim.car;
                s.orbit.set_goal(scene::default_orbit(scene::gl_pos(c.x, c.y, 0.0)));
                s.orbit.cur = s.orbit.goal;
            }
            s.cam = cam;
        }
        let key = match cam {
            Cam::Chase => "cam_chase",
            Cam::Top => "cam_top",
            Cam::Orbit => "cam_orbit",
            Cam::InCar => "cam_incar",
        };
        ui::set_text("cam-name", ui::tr(key, self.en));
    }

    fn cycle_cam(&mut self) {
        let cur = self.gl.as_ref().map_or(Cam::Chase, |g| g.1.cam);
        self.set_cam(match cur {
            Cam::Chase => Cam::Top,
            Cam::Top => Cam::Orbit,
            Cam::Orbit => Cam::InCar,
            Cam::InCar => Cam::Chase,
        });
    }

    fn set_lang(&mut self, en: bool) {
        self.en = en;
        ui::apply_lang(en);
        ui::build_setup(&self.sim, en);
        let cam = self.gl.as_ref().map_or(Cam::Chase, |g| g.1.cam);
        self.set_cam(cam);
        self.ui_t = 0.0;
        if let Some(s) = storage() {
            let _ = s.set_item("carphys.lang", if en { "en" } else { "ko" });
        }
    }

    fn set_tab(&mut self, tab: Tab) {
        self.tab = tab;
        for (id, t) in [("setup", Tab::Setup), ("compare", Tab::Compare), ("graph", Tab::Graph)] {
            ui::toggle_class(&format!("tab-{id}"), "hidden", t != tab);
            ui::toggle_class(&format!("tb-{id}"), "active", t == tab);
        }
        self.ui_t = 0.0;
        self.graph_t = 0.0;
    }

    fn reset_car(&mut self) {
        self.sim.reset();
    }

    fn frame(&mut self, ts: f64) {
        let dt = self.last_ts.map_or(1.0 / 60.0, |l| ((ts - l) / 1000.0).clamp(0.0, 0.1));
        self.last_ts = Some(ts);
        // Keyboard throttle ramps (≈0.2 s to full) so taps can feather it.
        let want = if self.keys.up || self.touch.gas { 1.0 } else { 0.0 };
        self.throttle += (want - self.throttle).clamp(-dt * 8.0, dt * 5.0);
        let inp = self.input();
        self.sim.advance(dt, inp);
        self.fx.update(&self.sim, dt as f32);

        let shot_canvas;
        if let Some((r, s)) = &mut self.gl {
            let (w, h, _) = ui::fit_canvas(&self.canvas);
            let view = s.camera(&self.sim, w as f32 / h.max(1) as f32, dt as f32);
            s.draw(r, &self.sim, &self.fx, view, [0, 0, w as i32, h as i32], (self.slip_col, self.arrows));
            shot_canvas = self.canvas.clone();
        } else {
            ui::draw_2d(&self.c2d, &self.sim, &self.fx);
            shot_canvas = self.c2d.clone();
        }
        // Read the canvas in the same frame it was drawn (no preserveDrawingBuffer needed).
        if self.shot {
            self.shot = false;
            let cb = Closure::once_into_js(|b: JsValue| {
                if let Ok(blob) = b.dyn_into::<web_sys::Blob>() {
                    ui::download(&blob, "car-phys.png");
                }
            });
            let _ = shot_canvas.to_blob(cb.unchecked_ref());
            self.toast("saved");
        }

        ui::hud(&self.sim, self.en, &mut self.hud);
        self.ui_t -= dt;
        if self.ui_t <= 0.0 {
            self.ui_t = 0.5;
            if self.tab == Tab::Compare {
                ui::compare_table(&self.sim, self.en);
            }
        }
        self.graph_t -= dt;
        if self.tab == Tab::Graph && self.graph_t <= 0.0 {
            self.graph_t = 1.0 / 15.0;
            ui::graphs(&self.sim, self.en);
        }
        if self.toast_t > 0.0 {
            self.toast_t -= dt;
            if self.toast_t <= 0.0 {
                ui::toggle_class("toast", "show", false);
            }
        }
    }

    /// Test hook: `state` or `drive:<throttle>,<steer>,<brake>,<handbrake>,<seconds>`.
    fn probe(&mut self, name: &str) -> String {
        if name == "state" {
            return self.sim.state_json();
        }
        if let Some(args) = name.strip_prefix("drive:") {
            let v: Vec<f64> = args.split(',').map(|s| s.trim().parse::<f64>().unwrap_or(f64::NAN)).collect();
            if v.len() != 5 || v.iter().any(|x| !x.is_finite()) {
                return "{\"error\":\"expected drive:<throttle>,<steer>,<brake>,<handbrake>,<seconds>\"}".into();
            }
            self.sim.drive(Input { throttle: v[0], steer: v[1], brake: v[2], handbrake: v[3] }, v[4]);
            return self.sim.state_json();
        }
        "{\"error\":\"unknown probe; use state or drive:t,s,b,h,secs\"}".into()
    }
}

fn param_input(e: web_sys::Event) {
    let Some(t) = e.target().and_then(|t| t.dyn_into::<web_sys::Element>().ok()) else { return };
    let Some(i) = t.get_attribute("data-i").and_then(|s| s.parse::<usize>().ok()).filter(|i| *i < PARAMS.len()) else { return };
    let val = if let Some(inp) = t.dyn_ref::<web_sys::HtmlInputElement>() {
        inp.value().parse::<f64>().ok()
    } else {
        t.dyn_ref::<web_sys::HtmlSelectElement>().and_then(|s| s.value().parse::<f64>().ok())
    };
    let Some(v) = val.filter(|v| v.is_finite()) else { return };
    with_app(|a| {
        let mut s = a.sim.setup;
        s.0[i] = v;
        let was_preset = PRESETS.iter().any(|p| p.setup == a.sim.setup);
        a.sim.set_setup(s);
        ui::sync_param(&a.sim, i);
        let is_preset = PRESETS.iter().any(|p| p.setup == a.sim.setup);
        if was_preset != is_preset {
            // Only the preset list changes; rebuilding the rows would kill an active slider drag.
            ui::build_presets(&a.sim, a.en);
        }
    });
    blur_select(&t);
}

/// A focused select would swallow the arrow keys used for driving.
fn blur_select(t: &web_sys::Element) {
    if let Some(s) = t.dyn_ref::<web_sys::HtmlSelectElement>() {
        let _ = s.blur();
    }
}

fn key(e: KeyboardEvent, down: bool) {
    if down && (e.ctrl_key() || e.meta_key() || e.alt_key()) {
        return;
    }
    // Key-ups always count, so a key released while typing never stays held.
    if let Some(t) = e.target().and_then(|t| t.dyn_into::<web_sys::Element>().ok()).filter(|_| down) {
        // Typing into number fields / selects keeps its keys; a focused slider does not steal driving keys.
        let tag = t.tag_name();
        let range = t.get_attribute("type").as_deref() == Some("range");
        if tag == "INPUT" && !range || tag == "SELECT" || tag == "TEXTAREA" {
            return;
        }
    }
    let code = e.code();
    let handled = with_app(|a| {
        let k = &mut a.keys;
        match code.as_str() {
            "KeyW" | "ArrowUp" => k.up = down,
            "KeyS" | "ArrowDown" => k.down = down,
            "KeyA" | "ArrowLeft" => k.left = down,
            "KeyD" | "ArrowRight" => k.right = down,
            "Space" => k.space = down,
            "KeyR" if down && !e.repeat() => a.reset_car(),
            "KeyC" if down && !e.repeat() => a.cycle_cam(),
            _ => return false,
        }
        true
    });
    if handled == Some(true) {
        e.prevent_default();
    }
}

fn setup_events(win: &web_sys::Window) {
    listen(win, "keydown", |e: KeyboardEvent| key(e, true));
    listen(win, "keyup", |e: KeyboardEvent| key(e, false));
    listen(win, "blur", |_: web_sys::Event| {
        with_app(|a| {
            a.keys = Keys::default();
            a.touch = Touch::default();
        });
    });

    // Toolbar.
    on_id("b-cam", "click", |_: web_sys::Event| {
        with_app(|a| a.cycle_cam());
    });
    on_id("b-slip", "click", |_: web_sys::Event| {
        with_app(|a| {
            a.slip_col = !a.slip_col;
            ui::toggle_class("b-slip", "active", a.slip_col);
        });
    });
    on_id("b-arrows", "click", |_: web_sys::Event| {
        with_app(|a| {
            a.arrows = !a.arrows;
            ui::toggle_class("b-arrows", "active", a.arrows);
        });
    });
    on_id("b-shot", "click", |_: web_sys::Event| {
        with_app(|a| a.shot = true);
    });
    on_id("b-reset", "click", |_: web_sys::Event| {
        with_app(|a| a.reset_car());
    });
    on_id("b-help", "click", |_: web_sys::Event| ui::toggle_class("help", "hidden", false));
    on_id("b-help-ok", "click", |_: web_sys::Event| {
        ui::toggle_class("help", "hidden", true);
        if let Some(s) = storage() {
            let _ = s.set_item("carphys.help", "1");
        }
    });
    on_id("b-lang", "click", |_: web_sys::Event| {
        with_app(|a| a.set_lang(!a.en));
    });
    on_id("b-panel", "click", |_: web_sys::Event| {
        if let Some(p) = ui::el("panel") {
            let _ = p.class_list().toggle("collapsed");
        }
    });

    // Panel tabs and actions.
    for (id, tab) in [("tb-setup", Tab::Setup), ("tb-compare", Tab::Compare), ("tb-graph", Tab::Graph)] {
        on_id(id, "click", move |_: web_sys::Event| {
            with_app(|a| a.set_tab(tab));
            // Tapping a tab on the folded bottom sheet opens it.
            if let Some(p) = ui::el("panel") {
                let _ = p.class_list().remove_1("collapsed");
            }
        });
    }
    on_id("setup-body", "input", param_input);
    on_id("setup-body", "change", param_input);
    on_id("preset", "change", |e: web_sys::Event| {
        let sel = e.target().and_then(|t| t.dyn_into::<web_sys::HtmlSelectElement>().ok());
        let v = sel.as_ref().and_then(|s| s.value().parse::<usize>().ok());
        if let Some(s) = &sel {
            let _ = s.blur();
        }
        if let Some(p) = v.and_then(|i| PRESETS.get(i)) {
            with_app(|a| {
                a.sim.set_setup(p.setup);
                ui::build_setup(&a.sim, a.en);
            });
        }
    });
    for id in ["b-pin", "b-pin2"] {
        on_id(id, "click", |_: web_sys::Event| {
            with_app(|a| {
                a.sim.pin();
                a.toast("pinned");
                a.ui_t = 0.0;
            });
        });
    }
    on_id("b-unpin", "click", |_: web_sys::Event| {
        with_app(|a| {
            a.sim.pinned = None;
            a.ui_t = 0.0;
        });
    });
    on_id("b-csv", "click", |_: web_sys::Event| {
        with_app(|a| {
            if a.sim.last_lap.is_empty() {
                a.toast("no_lap");
            } else {
                ui::download_text(&cp_core::csv(&a.sim.last_lap), "car-phys-last-lap.csv", "text/csv");
                a.toast("saved");
            }
        });
    });

    // Bottom sheet handle (mobile portrait): drag to resize, tap to collapse.
    on_id("sheet-handle", "pointerdown", |e: PointerEvent| {
        if let Some(t) = e.target().and_then(|t| t.dyn_into::<web_sys::Element>().ok()) {
            let _ = t.set_pointer_capture(e.pointer_id());
        }
        let h = ui::el("panel").map_or(0.0, |p| p.get_bounding_client_rect().height());
        with_app(|a| a.sheet_drag = Some((e.client_y() as f64, h, false)));
    });
    on_id("sheet-handle", "pointermove", |e: PointerEvent| {
        with_app(|a| {
            if let Some((y0, h0, moved)) = &mut a.sheet_drag {
                let dy = *y0 - e.client_y() as f64;
                if dy.abs() > 4.0 {
                    *moved = true;
                }
                if *moved {
                    let max = web_sys::window().and_then(|w| w.inner_height().ok()).and_then(|v| v.as_f64()).unwrap_or(800.0) * 0.8;
                    let h = (*h0 + dy).clamp(56.0, max);
                    if let Some(r) = ui::doc().document_element().and_then(|e| e.dyn_into::<web_sys::HtmlElement>().ok()) {
                        let _ = r.style().set_property("--sheet-h", &format!("{h:.0}px"));
                    }
                    if let Some(p) = ui::el("panel") {
                        let _ = p.class_list().remove_1("collapsed");
                    }
                }
            }
        });
    });
    for ev in ["pointerup", "pointercancel"] {
        on_id("sheet-handle", ev, |_: PointerEvent| {
            let drag = with_app(|a| a.sheet_drag.take()).flatten();
            let Some(p) = ui::el("panel") else { return };
            if drag.is_some_and(|d| !d.2) {
                let _ = p.class_list().toggle("collapsed");
            } else if drag.is_some() && p.get_bounding_client_rect().height() < 110.0 {
                // Dragged down to the peek: fold it and restore the default open height.
                let _ = p.class_list().add_1("collapsed");
                if let Some(r) = ui::doc().document_element().and_then(|e| e.dyn_into::<web_sys::HtmlElement>().ok()) {
                    let _ = r.style().remove_property("--sheet-h");
                }
            }
        });
    }

    // Touch driving controls.
    let steer = |e: PointerEvent| {
        if let Some(pad) = ui::el("steer-pad") {
            let r = pad.get_bounding_client_rect();
            let x = ((e.client_x() as f64 - r.left()) / r.width().max(1.0)).clamp(0.0, 1.0);
            let s = ((0.5 - x) * 2.4).clamp(-1.0, 1.0);
            with_app(|a| a.touch.steer = s);
            if let Some(k) = ui::el("steer-knob") {
                let _ = k.style().set_property("left", &format!("{:.1}%", x * 100.0));
            }
        }
    };
    on_id("steer-pad", "pointerdown", move |e: PointerEvent| {
        e.prevent_default();
        if let Some(t) = e.current_target().and_then(|t| t.dyn_into::<web_sys::Element>().ok()) {
            let _ = t.set_pointer_capture(e.pointer_id());
        }
        ui::toggle_class("steer-pad", "held", true);
        steer(e);
    });
    on_id("steer-pad", "pointermove", move |e: PointerEvent| {
        if e.buttons() != 0 || e.pointer_type() == "touch" {
            steer(e);
        }
    });
    for ev in ["pointerup", "pointercancel"] {
        on_id("steer-pad", ev, |_: PointerEvent| {
            with_app(|a| a.touch.steer = 0.0);
            ui::toggle_class("steer-pad", "held", false);
            if let Some(k) = ui::el("steer-knob") {
                let _ = k.style().set_property("left", "50%");
            }
        });
    }
    for (id, which) in [("t-gas", 0), ("t-brake", 1), ("t-hb", 2)] {
        let set = move |on: bool| {
            with_app(|a| match which {
                0 => a.touch.gas = on,
                1 => a.touch.brake = on,
                _ => a.touch.hb = on,
            });
            ui::toggle_class(id, "held", on);
        };
        on_id(id, "pointerdown", move |e: PointerEvent| {
            e.prevent_default();
            if let Some(t) = e.current_target().and_then(|t| t.dyn_into::<web_sys::Element>().ok()) {
                let _ = t.set_pointer_capture(e.pointer_id());
            }
            set(true);
        });
        for ev in ["pointerup", "pointercancel", "lostpointercapture"] {
            on_id(id, ev, move |_: PointerEvent| set(false));
        }
    }
    listen(win, "pointerdown", |e: PointerEvent| {
        if e.pointer_type() == "touch" {
            if let Some(b) = ui::doc().body() {
                let _ = b.class_list().add_1("touch");
            }
        }
    });

    // Orbit camera on the 3D canvas: drag rotates (right / shift-drag pans), wheel zooms, double-click resets.
    on_id("gl", "pointerdown", |e: PointerEvent| {
        if let Some(t) = e.target().and_then(|t| t.dyn_into::<web_sys::Element>().ok()) {
            let _ = t.set_pointer_capture(e.pointer_id());
        }
        with_app(|a| {
            if let Some((_, s)) = &mut a.gl {
                if s.cam == Cam::Orbit {
                    s.orbit.held = true;
                    a.drag = Some(Drag { x: e.client_x() as f64, y: e.client_y() as f64, pan: e.button() == 2 || e.shift_key() });
                }
            }
        });
    });
    on_id("gl", "pointermove", |e: PointerEvent| {
        with_app(|a| {
            let Some(d) = &mut a.drag else { return };
            let (dx, dy) = (e.client_x() as f64 - d.x, e.client_y() as f64 - d.y);
            d.x = e.client_x() as f64;
            d.y = e.client_y() as f64;
            let pan = d.pan;
            if let Some((_, s)) = &mut a.gl {
                if pan {
                    let o = s.orbit.cur;
                    let k = o.dist * 0.0015;
                    let (sy, cy) = o.yaw.sin_cos();
                    s.orbit.pan([(-cy * dx as f32 - sy * dy as f32) * k, 0.0, (sy * dx as f32 - cy * dy as f32) * k]);
                } else {
                    s.orbit.rotate(-dx as f32 * 0.006, dy as f32 * 0.005);
                }
            }
        });
    });
    for ev in ["pointerup", "pointercancel"] {
        on_id("gl", ev, |_: PointerEvent| {
            with_app(|a| {
                a.drag = None;
                if let Some((_, s)) = &mut a.gl {
                    s.orbit.held = false;
                }
            });
        });
    }
    on_id("gl", "contextmenu", |e: web_sys::Event| e.prevent_default());
    on_id("gl", "wheel", |e: web_sys::WheelEvent| {
        with_app(|a| {
            if let Some((_, s)) = &mut a.gl {
                if s.cam == Cam::Orbit {
                    s.orbit.zoom((e.delta_y() as f32 * 0.0012).exp());
                }
            }
        });
    });
    on_id("gl", "dblclick", |_: web_sys::Event| {
        with_app(|a| {
            let c = &a.sim.car;
            let p = scene::gl_pos(c.x, c.y, 0.0);
            if let Some((_, s)) = &mut a.gl {
                s.orbit.set_goal(scene::default_orbit(p));
            }
        });
    });
}

fn start_loop() {
    let f = std::rc::Rc::new(RefCell::new(None::<Closure<dyn FnMut(f64)>>));
    let g = f.clone();
    *g.borrow_mut() = Some(Closure::new(move |ts: f64| {
        with_app(|a| a.frame(ts));
        if let (Some(w), Some(cb)) = (web_sys::window(), f.borrow().as_ref()) {
            let _ = w.request_animation_frame(cb.as_ref().unchecked_ref());
        }
    }));
    let first = g.borrow();
    if let (Some(w), Some(cb)) = (web_sys::window(), first.as_ref()) {
        let _ = w.request_animation_frame(cb.as_ref().unchecked_ref());
    }
}

#[wasm_bindgen(start)]
pub fn start() {
    let Some(win) = web_sys::window() else { return };
    let doc = ui::doc();
    let canvas = |id: &str| doc.get_element_by_id(id).and_then(|e| e.dyn_into::<HtmlCanvasElement>().ok());
    let (Some(cv), Some(c2d)) = (canvas("gl"), canvas("c2d")) else { return };
    let sim = Sim::new(Setup::default());
    let gl = gl::Renderer::new(&cv).and_then(|mut r| Scene::new(&mut r, &sim.track).map(|s| (r, s)));
    if gl.is_none() {
        ui::toggle_class("gl", "hidden", true);
        ui::toggle_class("c2d", "hidden", false);
        ui::toggle_class("fallback", "hidden", false);
        ui::toggle_class("b-cam", "hidden", true);
        ui::toggle_class("b-slip", "hidden", true);
        ui::toggle_class("b-arrows", "hidden", true);
    }
    // Korean first; English only when chosen before.
    let en = storage().and_then(|s| s.get_item("carphys.lang").ok().flatten()).is_some_and(|l| l == "en");
    let seen_help = storage().and_then(|s| s.get_item("carphys.help").ok().flatten()).is_some();
    ui::toggle_class("help", "hidden", seen_help);
    // Phones (short landscape, or narrow portrait) start with the panel folded so the track
    // stays visible; on portrait only the sheet's tab header peeks out.
    let dim = |v: Result<JsValue, JsValue>| v.ok().and_then(|v| v.as_f64()).unwrap_or(1000.0);
    let (w, h) = (dim(win.inner_width()), dim(win.inner_height()));
    let small = h <= 500.0 || w <= 700.0 && h > w;
    ui::toggle_class("panel", "collapsed", small);
    let app = App {
        sim,
        fx: Fx::default(),
        gl,
        canvas: cv,
        c2d,
        keys: Keys::default(),
        touch: Touch::default(),
        throttle: 0.0,
        en,
        slip_col: false,
        arrows: false,
        tab: Tab::Setup,
        last_ts: None,
        shot: false,
        drag: None,
        sheet_drag: None,
        ui_t: 0.0,
        graph_t: 0.0,
        toast_t: 0.0,
        hud: ui::HudCache::new(),
    };
    APP.with(|a| *a.borrow_mut() = Some(app));
    with_app(|a| {
        a.set_lang(en);
        a.set_tab(Tab::Setup);
    });
    setup_events(&win);

    let probe = Closure::<dyn FnMut(JsValue) -> JsValue>::new(|name: JsValue| {
        let n = name.as_string().unwrap_or_default();
        JsValue::from_str(&with_app(|a| a.probe(&n)).unwrap_or_else(|| "{\"error\":\"busy\"}".into()))
    });
    let _ = js_sys::Reflect::set(&win, &JsValue::from_str("__carphys_probe"), probe.as_ref());
    probe.forget();
    start_loop();
}
