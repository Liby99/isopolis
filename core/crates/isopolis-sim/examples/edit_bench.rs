//! Cost of road edits in a large, busy city: a grid of streets and boulevards
//! with tens of thousands of vehicles, then a few typical edits.
//!
//! `cargo run --release -p isopolis-sim --example edit_bench -- [lines] [vehicles]`

use isopolis_sim::network::{HalfPos, LaneId, LaneMode};
use isopolis_sim::traffic::VehicleKind;
use isopolis_sim::{Command, World};
use std::time::Instant;

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let arg = |i: usize, d: usize| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(d);
    let (lines, target) = (arg(1, 40), arg(2, 50_000));
    let t = Instant::now();
    let mut w = World::grid_city(lines as u32, target);
    println!("grid_city: {:.0} ms", ms(t));
    let t = Instant::now();
    w.rebuild_derived();
    println!("rebuild_derived: {:.0} ms ({} lanes, {} props)", ms(t), w.lanes().lanes.len(), w.props().len());

    let g = w.lanes().clone();
    let seg_lanes: Vec<LaneId> =
        (0..g.lanes.len() as u32).filter(|&l| !g.lane(l).is_connector() && g.lane(l).mode == LaneMode::Car).collect();
    let mut rng = isopolis_sim::geom::Rng::new(3);
    let t = Instant::now();
    for _ in 0..200 {
        for _ in 0..400 {
            if w.traffic.len() >= target {
                break;
            }
            let a = seg_lanes[rng.below(seg_lanes.len() as u64) as usize];
            let b = seg_lanes[rng.below(seg_lanes.len() as u64) as usize];
            let s = g.lane(a).length() * rng.f32();
            w.traffic.try_spawn(&g, a, s, b, VehicleKind::Car, 0, 0.95);
        }
        w.traffic.step(&g, 0.1);
    }
    println!("filled: {} vehicles in {:.0} ms", w.traffic.len(), ms(t));

    {
        use isopolis_sim::network::{LaneGraph, NetworkGeometry, build_props};
        let (net, cat) = (&w.roads, w.catalog());
        let t = Instant::now();
        let geom = NetworkGeometry::build(net, cat);
        let tg = ms(t);
        let t = Instant::now();
        let lanes = LaneGraph::build(net, cat, &geom);
        let tl = ms(t);
        let t = Instant::now();
        let _ = build_props(net, cat, &geom);
        let tp = ms(t);
        let t = Instant::now();
        let mut tr = w.traffic.clone();
        let tc = ms(t);
        let t = Instant::now();
        tr.remap(w.lanes(), &lanes);
        let trm = ms(t);
        let t = Instant::now();
        let _snap = (w.roads.clone(), w.terrain.clone());
        println!(
            "pieces: geometry {tg:.0} ms, lanes {tl:.0} ms, props {tp:.0} ms, traffic clone {tc:.0} ms, remap {trm:.0} ms, snapshot {:.0} ms",
            ms(t)
        );
    }
    let edits: Vec<(&str, Command)> = vec![
        ("speed limit", Command::SetSpeedLimit { from: HalfPos::new(13, 25), to: HalfPos::new(13, 37), kmh: Some(30) }),
        (
            "junction control",
            Command::SetJunctionControl {
                node: HalfPos::new(13, 13),
                control: Some(isopolis_sim::network::JunctionControl::Signals),
            },
        ),
        (
            "new street",
            Command::BuildRoad { from: HalfPos::new(19, 13), to: HalfPos::new(19, 25), preset: "street".into(), curve: None },
        ),
        (
            "upgrade",
            Command::BuildRoad { from: HalfPos::new(13, 25), to: HalfPos::new(13, 37), preset: "one_way".into(), curve: None },
        ),
        (
            "bulldoze",
            Command::Bulldoze {
                rect: isopolis_sim::geom::CellRect::from_corners(
                    isopolis_sim::geom::Cell::new(9, 9),
                    isopolis_sim::geom::Cell::new(9, 11),
                ),
            },
        ),
    ];
    for (name, cmd) in edits {
        let n = w.traffic.len();
        let t = Instant::now();
        let r = w.apply(&cmd);
        println!("{name:>17}: {:6.0} ms  {:?}  vehicles {n} → {}", ms(t), r.map(|o| o.cost), w.traffic.len());
    }
    let t = Instant::now();
    let plan = w.plan_road(HalfPos::new(31, 13), HalfPos::new(31, 25), "street", None);
    println!("{:>17}: {:6.0} ms  error {:?}", "plan_road", ms(t), plan.error);
    let t = Instant::now();
    w.undo();
    println!("{:>17}: {:6.0} ms", "undo", ms(t));
    let t = Instant::now();
    for _ in 0..10 {
        w.step();
    }
    println!("{:>17}: {:6.1} ms/tick", "world step", ms(t) / 10.0);
}
