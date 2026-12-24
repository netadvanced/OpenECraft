//! The routed wires, cables and tubes of the panel layout as solids of the exported scene:
//! round tubes in their colours, laid side by side as the 3D view lays them
//! ([`bundles::lay_out`]), the door closed.

use openecraft_core::analysis::Analysis;
use openecraft_core::export3d::{class_color, EnclosureScene, Solid, WIRE_COLOR};
use openecraft_core::harness::outer_diameter;
use openecraft_core::model::Project;
use openecraft_core::netlist::pin_designation;
use openecraft_core::panel::{self, EnclosureExt, Face, ItemKind, RoutedWire};
use openecraft_core::parts::vec3::{add, dist, path_length, scale, split_at, sub, tube, V3};
use openecraft_core::potentials::Palette;
use openecraft_core::routing3d::bundles::{self, Channel, Way};
use openecraft_core::routing3d::{self, RouteKind, RoutedItem};

/// Cells the lines are gathered in to lay them side by side, mm (as the 3D view does).
const CELL: f32 = 8.0;
/// How far they stay in front of the mounting plate, mm.
const PLATE_CLEAR: f32 = 3.0;
/// Sides of a tube.
const SIDES: usize = 8;
/// Points per quarter turn of its bends.
const STEPS: usize = 4;
/// The least length of the cores where a cable parts in front of a device, mm.
const FAN: f32 = 25.0;

/// A wire, cable or tube on its way, in layout coordinates (y down).
struct Line<'a> {
    name: String,
    colors: Vec<[u8; 3]>,
    /// The enclosure (index) whose node it belongs to.
    enclosure: usize,
    points: Vec<V3>,
    radii: Vec<f32>,
    diameter: f32,
    layer: i32,
    leave: [V3; 2],
    /// It runs in front of the mounting plate only (not to the door).
    on_plate: bool,
    /// The cable whose cores part at its first and last point.
    cores: [Option<&'a RoutedItem>; 2],
}

/// Adds what is routed to the nodes of the enclosures (`scenes`: one per enclosure).
pub fn add_lines(prj: &Project, an: &Analysis, scenes: &mut [EnclosureScene]) {
    let pos = panel::positions(&prj.layout);
    let lines: Vec<Line> = routes(prj, an, &pos).chain(duct_wires(prj, an, &pos)).filter(|l| l.points.len() > 1 && l.diameter > 0.0).collect();
    let laid = lay_out(prj, &pos, &lines);
    for (line, mut path) in lines.iter().zip(laid) {
        let Some((scene, e)) = scenes.get_mut(line.enclosure).zip(prj.layout.enclosures.get(line.enclosure)) else { continue };
        // From layout coordinates to those of the solids of the enclosure (y up).
        let place = |q: V3| {
            let [x, y, z] = sub(q, pos[line.enclosure]);
            [x, e.height - y, z]
        };
        let mut fans = Vec::new();
        for (end, cable) in line.cores.iter().enumerate() {
            let Some(cable) = cable else { continue };
            if end == 0 {
                path.reverse();
            }
            fans.extend(part(prj, an, cable, end, &mut path, line.diameter));
            if end == 0 {
                path.reverse();
            }
        }
        scene.solids.push(solid(&line.name, &line.colors, &path, line.diameter, place));
        scene.solids.extend(fans.into_iter().map(|(name, colors, path, diameter)| solid(&name, &colors, &path, diameter, place)));
    }
}

/// A round tube along `path`; the second of two `colors` runs along it as stripes.
fn solid(name: &str, colors: &[[u8; 3]], path: &[V3], diameter: f32, place: impl Fn(V3) -> V3) -> Solid {
    let path: Vec<V3> = path.iter().map(|q| place(*q)).collect();
    let color = colors.first().copied().unwrap_or(WIRE_COLOR);
    let sides = tube(&path, diameter / 2.0, SIDES);
    let striped = colors.get(1).map(|stripe| sides.iter().map(|(_, side)| if side % (SIDES / 2) == 0 { *stripe } else { color }).collect());
    Solid { name: name.to_string(), color, transparent: false, triangles: sides.into_iter().map(|t| t.0).collect(), colors: striped.unwrap_or_default() }
}

/// The colours of a wire: its own (two of a two-colour code), else that of wires without one.
fn wire_colors(prj: &Project, code: &str) -> Vec<[u8; 3]> {
    let own = Palette::of(prj).parts(code);
    if own.is_empty() { vec![WIRE_COLOR] } else { own }
}

/// The colour code of a core: its name in the cable where that is one (`BN`), else what its
/// connection is set to.
fn core_code<'a>(prj: &Project, core: &'a str, color: &'a str) -> &'a str {
    if Palette::of(prj).parts(core).is_empty() { color } else { core }
}

fn wire_name(w: &RoutedWire) -> String {
    format!("Wire {} {} - {}", w.number, w.from, w.to).replace("  ", " ")
}

/// What is routed through the space: cables, tubes, the cores of stripped cables and the wires
/// routed in 3D, a line for each of their stretches.
fn routes<'a>(prj: &'a Project, an: &'a Analysis, pos: &'a [V3]) -> impl Iterator<Item = Line<'a>> {
    an.routing.items.iter().filter(|it| it.routed()).flat_map(move |it| {
        let look = match (it.kind, it.wire.and_then(|w| an.wiring.get(w)), &it.core) {
            (RouteKind::Wire, Some(w), _) if routing3d::wire_in_3d(&prj.layout, w) => Some((wire_name(w), wire_colors(prj, &w.color), outer_diameter(&w.cross_section))),
            (RouteKind::Wire, _, Some(c)) => Some((format!("Core {} {}", c.cable, c.core), wire_colors(prj, core_code(prj, &c.core, &c.color)), it.diameter)),
            (RouteKind::Wire, ..) => None,
            (RouteKind::Cable, ..) => Some((format!("Cable {}", it.label), vec![class_color(it.class)], it.diameter)),
            (RouteKind::Tube, ..) => Some((format!("Tube {}", it.label), vec![class_color(it.class)], it.diameter)),
        };
        let stretches = if look.is_some() { it.stretches() } else { Vec::new() };
        let last = stretches.len().saturating_sub(1);
        let radii = it.stretch_radii();
        stretches.into_iter().enumerate().filter_map(move |(s, (leg, points))| {
            let (name, colors, diameter) = look.clone()?;
            let at_end = [s == 0, s == last];
            let leave = [0, 1].map(|k| it.ends[k].leave.filter(|_| at_end[k]).map_or([0.0; 3], |d| scale(d, CELL)));
            let cores = [0, 1].map(|k| (at_end[k] && !it.ends[k].cores.is_empty()).then_some(it));
            let mut radii = radii.get(s).copied().unwrap_or_default().to_vec();
            let mut points = points.to_vec();
            if let Some(w) = it.wire.and_then(|w| an.wiring.get(w)) {
                let bend = prj.layout.routing.bend_radius(RouteKind::Wire, diameter);
                for k in (0..2).filter(|&k| at_end[k]) {
                    from_connection_point(&mut points, &mut radii, w, k, pos, bend);
                }
            }
            Some(Line { name, colors, enclosure: leg.or_else(|| it.enclosures.first().copied())?, points, radii, diameter, layer: routing3d::manual::layer(&prj.layout, &it.key), leave, on_plate: true, cores })
        })
    })
}

/// Over a mounting plate with cable ducts the route of a wire ends on the plate behind its
/// connection point: starts (ends, `k` 1) it at the connection point.
fn from_connection_point(points: &mut Vec<V3>, radii: &mut Vec<f32>, w: &RoutedWire, k: usize, pos: &[V3], bend: f32) {
    let (terminal, enclosure) = if k == 0 { (w.terminals.0, w.enclosure) } else { (w.terminals.1, w.last_enclosure()) };
    let Some(at) = terminal.filter(|_| !points.is_empty()).map(|t| add(t, pos[enclosure])) else { return };
    let i = if k == 0 { 0 } else { points.len() - 1 };
    if dist(points[i], at) < 0.5 {
        return;
    }
    radii.resize(points.len(), 0.0);
    radii[i] = bend;
    let i = if k == 0 { 0 } else { points.len() };
    points.insert(i, at);
    radii.insert(i, 0.0);
}

/// The wires that run through the cable ducts and those to the door, which the 3D routing
/// leaves to the wiring.
fn duct_wires<'a>(prj: &'a Project, an: &'a Analysis, pos: &'a [V3]) -> impl Iterator<Item = Line<'a>> {
    let in_cable = |w: &RoutedWire| !w.cable.is_empty() && an.routing.item(&w.cable).is_some_and(|c| c.routed());
    an.wiring.iter().filter(move |w| !routing3d::wire_in_3d(&prj.layout, w) && !w.links_one_device() && !in_cable(w)).map(move |w| {
        let diameter = outer_diameter(&w.cross_section);
        let mut points = duct_way(prj, pos, w, diameter);
        points.dedup_by(|a, b| dist(*a, *b) < 0.5);
        let bend = prj.layout.routing.bend_radius(RouteKind::Wire, diameter);
        Line {
            name: wire_name(w),
            colors: wire_colors(prj, &w.color),
            enclosure: w.enclosure,
            radii: vec![bend; points.len()],
            points,
            diameter,
            layer: routing3d::manual::layer(&prj.layout, &routing3d::wire_key(w)),
            leave: [[0.0; 3]; 2],
            on_plate: w.door == (None, None),
            cores: [None; 2],
        }
    })
}

/// The way of such a wire: from its connection points along the door and round its hinge, or at
/// their height up to the first cable duct, and in between through the ducts.
fn duct_way(prj: &Project, pos: &[V3], w: &RoutedWire, diameter: f32) -> Vec<V3> {
    let layout = &prj.layout;
    if let (true, Some(a), Some(b)) = (w.on_door(), w.door.0, w.door.1) {
        let e = &layout.enclosures[w.enclosure];
        let way = w.door_routes.0.as_ref().map(|r| panel::door_jumper_path(e, a, b, w.axes, r)).unwrap_or_default();
        return way.into_iter().map(|q| add(q, pos[w.enclosure])).collect();
    }
    let stretches = w.stretch_passages();
    let last = stretches.len().saturating_sub(1);
    let mut out = Vec::new();
    for (s, (k, route, entry, exit)) in stretches.into_iter().enumerate() {
        let e = &layout.enclosures[k];
        let z = if route.via_ducts { panel::DUCT_PROFILE.1 / 2.0 } else { panel::RAIL_PROFILE.1 + diameter };
        let plate = e.plate_point(Default::default(), 0.0);
        let mut along: Vec<V3> = route.in_space(z).iter().map(|q| add(plate, *q)).collect();
        let ducts: Vec<(V3, V3)> = e.items.iter().filter(|i| i.kind == ItemKind::Duct && i.face == Face::Plate).map(|i| panel::item_box(e, i)).collect();
        let ends = [(s == 0, w.terminals.0, w.door.0, w.axes.0, &w.door_routes.0), (s == last, w.terminals.1, w.door.1, w.axes.1, &w.door_routes.1)];
        for (end, (_, terminal, door, axis, door_route)) in ends.into_iter().enumerate().filter(|(_, end)| end.0) {
            if end == 1 {
                along.reverse();
            }
            if let (Some(at), Some(route), Some(plate)) = (door, door_route, along.first().copied()) {
                along.splice(0..1, panel::door_path(e, at, axis, route, plate).into_iter().map(|q| q.0));
            } else if let Some(t) = terminal {
                down_in_duct(&mut along, t, &ducts);
            }
            if end == 1 {
                along.reverse();
            }
        }
        out.extend(entry);
        out.extend(along.into_iter().map(|q| add(q, pos[k])));
        out.extend(exit);
    }
    out
}

/// Starts the way `along` the plate at the connection point `t`: at its height up to the first
/// cable duct, down in there; without one straight down.
fn down_in_duct(along: &mut Vec<V3>, t: V3, ducts: &[(V3, V3)]) {
    let inside = |q: &V3| ducts.iter().any(|(lo, hi)| (0..2).all(|i| q[i] >= lo[i] && q[i] <= hi[i]));
    let duct = along.iter().position(inside).unwrap_or(0);
    let Some(first) = along.get(duct).copied() else { return };
    for q in &mut along[..duct] {
        q[2] = t[2];
    }
    along.insert(duct, [first[0], first[1], t[2]]);
    along.insert(0, t);
}

/// The lines beside each other as in the 3D view, bent round their corners.
fn lay_out(prj: &Project, pos: &[V3], lines: &[Line]) -> Vec<Vec<V3>> {
    let mut channels = Vec::new();
    for (e, at) in prj.layout.enclosures.iter().zip(pos).filter(|(e, _)| !e.is_room()) {
        for it in e.items.iter().filter(|i| i.kind == ItemKind::Duct && matches!(i.face, Face::Plate | Face::Door)) {
            // Its inside, between the walls and from the base (on the door in front) to the cover.
            let (mut lo, mut hi) = panel::item_box(e, it);
            let (width, depth) = panel::duct_inside(it);
            let side = (it.w.min(it.h) - width) / 2.0;
            let across = usize::from(it.w >= it.h);
            (lo[across], hi[across]) = (lo[across] + side, hi[across] - side);
            let away = if it.face == Face::Door { -1.0 } else { 1.0 };
            (lo[2], hi[2]) = if it.face == Face::Door { (hi[2] - side - depth, hi[2] - side) } else { (lo[2] + side, lo[2] + side + depth) };
            channels.push(Channel { inside: (add(lo, *at), add(hi, *at)), floor: [0.0, 0.0, away], rim: panel::duct_walls(it).0 - side, wall: side, from_floor: prj.layout.routing.fill_from_floor });
        }
    }
    let ways: Vec<Way> = lines
        .iter()
        .map(|l| {
            // In a cabinet the mounting plate is behind it.
            let e = &prj.layout.enclosures[l.enclosure];
            let front = l.points.iter().map(|q| q[2] - pos[l.enclosure][2] - e.mounting_z()).fold(f32::INFINITY, f32::min) - l.diameter / 2.0 - PLATE_CLEAR;
            let (rest, below) = if e.is_room() || !l.on_plate { ([0.0; 3], f32::INFINITY) } else { ([0.0, 0.0, 1.0], front.max(0.0)) };
            Way { points: &l.points, radii: &l.radii, diameter: l.diameter, rest, below, steps: STEPS, held: false, tied: false, layer: l.layer, leave: l.leave, straight: [0.0; 2] }
        })
        .collect();
    // (`None` only where it is stopped.)
    bundles::lay_out(&ways, CELL, &[], &channels, &[], &|_, _| true).unwrap_or_else(|| lines.iter().map(|l| l.points.clone()).collect())
}

/// A core of a parted cable: name, colours, way and diameter.
type Core = (String, Vec<[u8; 3]>, Vec<V3>, f32);

/// Ends the cable `path` before the device at its last point (the end `end` of the route) and
/// leads its cores from there to their connection points.
fn part(prj: &Project, an: &Analysis, cable: &RoutedItem, end: usize, path: &mut Vec<V3>, diameter: f32) -> Vec<Core> {
    let whole = path_length(path);
    let keep = whole - (3.0 * diameter).max(FAN).min(whole / 2.0);
    let (sheath, _) = split_at(path, keep);
    let Some(tip) = sheath.last().copied() else { return Vec::new() };
    *path = sheath;
    let e = &cable.ends[end];
    let core_diameter = (diameter / (e.cores.len() as f32).sqrt().max(2.0)).max(1.0);
    e.cores
        .iter()
        .enumerate()
        .map(|(i, at)| {
            let pin = e.pins.get(i).map_or("", String::as_str);
            let is_pin = |p| pin_designation(prj, p) == pin;
            let core = an.connections.iter().find(|c| c.cable == cable.key && (is_pin(c.a) || is_pin(c.b)));
            let colors = core.map(|c| Palette::of(prj).parts(core_code(prj, &c.core, &c.color))).filter(|c| !c.is_empty()).unwrap_or_else(|| vec![class_color(cable.class)]);
            let out = e.exits.get(i).map_or(*at, |x| add(*at, scale(*x, 2.0 * core_diameter)));
            (format!("Core {} {}", cable.label, core.map_or(pin, |c| c.core.as_str())), colors, vec![tip, out, *at], core_diameter)
        })
        .collect()
}
