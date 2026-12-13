//! Traffic stress test: a large grid of streets and avenues, filled with
//! random trips up to a target vehicle count.
//!
//! `cargo run --release -p isopolis-traffic --example stress -- [lines] [vehicles] [seconds]`

use glam::Vec2;
use isopolis_geom::Rng;
use isopolis_network::{HalfPos, LaneGraph, LaneId, LaneMode, NetworkGeometry, Piece, RoadCatalog, RoadNetwork, Shape};
use isopolis_traffic::{Traffic, VehicleKind};
use std::time::Instant;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let arg = |i: usize, d: usize| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(d);
    let (lines, target, seconds) = (arg(1, 40), arg(2, 50_000), arg(3, 120));

    let cat = RoadCatalog::builtin();
    let street = cat.preset_id("street").unwrap();
    let avenue = cat.preset_id("boulevard").unwrap();
    let mut net = RoadNetwork::new();
    let t0 = Instant::now();
    // Lines 6 cells apart; every 4th is a boulevard (width 2: even coordinates).
    let span = 12 * (lines as i32 - 1) + 2;
    for i in 0..lines as i32 {
        let wide = i % 4 == 0;
        let c = 12 * i + if wide { 2 } else { 1 };
        let (lo, hi) = if wide { (2, span + 2) } else { (1, span + 1) };
        let p =
            |a: (i32, i32), b: (i32, i32)| Piece { a: HalfPos::new(a.0, a.1), b: HalfPos::new(b.0, b.1), shape: Shape::Straight };
        let preset = if wide { avenue } else { street };
        net.add_pieces(&[p((lo, c), (hi, c))], preset, |_: Vec2| 0.0).unwrap();
        net.add_pieces(&[p((c, lo), (c, hi))], preset, |_: Vec2| 0.0).unwrap();
    }
    let t_net = t0.elapsed();
    let t1 = Instant::now();
    let geom = NetworkGeometry::build(&net, &cat);
    let t_geom = t1.elapsed();
    let t2 = Instant::now();
    let g = LaneGraph::build(&net, &cat, &geom);
    let t_lanes = t2.elapsed();
    let seg_lanes: Vec<LaneId> =
        (0..g.lanes.len() as u32).filter(|&l| !g.lane(l).is_connector() && g.lane(l).mode == LaneMode::Car).collect();
    let road_km: f32 = seg_lanes.iter().map(|&l| g.lane(l).length()).sum::<f32>() / 1000.0;
    println!(
        "network: {} segments, {} junctions, {} lanes ({} car segment lanes, {road_km:.0} km)\n  \
         build: network {:.0} ms, geometry {:.0} ms, lanes {:.0} ms",
        net.segment_count(),
        g.junctions.len(),
        g.lanes.len(),
        seg_lanes.len(),
        t_net.as_secs_f64() * 1e3,
        t_geom.as_secs_f64() * 1e3,
        t_lanes.as_secs_f64() * 1e3
    );

    let mut rng = Rng::new(7);
    {
        let tr = Instant::now();
        let mut found = 0;
        let mut len = 0;
        for _ in 0..500 {
            let a = seg_lanes[rng.below(seg_lanes.len() as u64) as usize];
            let b = seg_lanes[rng.below(seg_lanes.len() as u64) as usize];
            if let Some(r) = isopolis_network::route_with(&g, a, b, |l| isopolis_traffic::allowed(l, VehicleKind::Car)) {
                found += 1;
                len += r.len();
            }
        }
        let exp = isopolis_network::ROUTE_EXPANSIONS.with(|e| e.get());
        println!("expanded {} lanes/route", exp / 500);
        println!(
            "routing: {:.3} ms/route ({found}/500 found, {} lanes avg)",
            tr.elapsed().as_secs_f64() * 1e3 / 500.0,
            len / found.max(1)
        );
    }
    let mut t = Traffic::new();
    let dt = 0.1;
    let (mut spawn_ms, mut step_ms, mut spawn_n) = (0.0, 0.0, 0u32);
    let window = 100;
    for step in 0..(seconds as f32 / dt) as u32 {
        let ts = Instant::now();
        let want = (target.saturating_sub(t.len())).min(400);
        for _ in 0..want {
            let a = seg_lanes[rng.below(seg_lanes.len() as u64) as usize];
            let b = seg_lanes[rng.below(seg_lanes.len() as u64) as usize];
            let s = g.lane(a).length() * rng.f32();
            t.try_spawn(&g, a, s, b, VehicleKind::Car, 0, rng.range_f32(0.8, 1.05));
            spawn_n += 1;
        }
        spawn_ms += ts.elapsed().as_secs_f64() * 1e3;
        let tt = Instant::now();
        t.step(&g, dt);
        step_ms += tt.elapsed().as_secs_f64() * 1e3;
        if (step + 1) % window == 0 {
            let p = t.profile();
            println!(
                "t={:5.0}s vehicles {:6}  step {:6.1} ms [{}]  spawn {:6.1} ms/tick ({:.2} ms/trip)  arrived {} stuck {} changes {}",
                t.time,
                t.len(),
                step_ms / window as f64,
                p.iter().map(|(n, ms)| format!("{n} {:.1}", ms / window as f64)).collect::<Vec<_>>().join(", "),
                spawn_ms / window as f64,
                spawn_ms / spawn_n.max(1) as f64,
                t.stats.arrived,
                t.stats.removed_stuck,
                t.stats.lane_changes
            );
            t.reset_profile();
            diagnose(&g, &t);
            (spawn_ms, step_ms, spawn_n) = (0.0, 0.0, 0);
        }
    }
}

/// Why are long-waiting vehicles waiting?
fn diagnose(g: &LaneGraph, t: &Traffic) {
    use isopolis_network::{LaneKind, Light};
    let mut occ: Vec<Vec<usize>> = vec![vec![]; g.lanes.len()];
    for (i, v) in t.vehicles.iter().enumerate() {
        occ[v.lane() as usize].push(i);
    }
    let mut by_control: std::collections::BTreeMap<String, u32> = Default::default();
    let (mut behind, mut on_conn, mut red, mut full_exit, mut conflict, mut lane_change, mut other) = (0, 0, 0, 0, 0, 0, 0);
    for v in t.vehicles.iter().filter(|v| v.waited > 30.0) {
        let lane = g.lane(v.lane());
        let at_end = lane.length() - v.s < 3.0;
        let next = v.route.get(v.idx + 1).copied();
        if lane.is_connector() {
            on_conn += 1;
        } else if !at_end {
            behind += 1;
        } else if let Some(n) = next {
            let nl = g.lane(n);
            if lane.is_sibling(n) {
                lane_change += 1;
            } else if let LaneKind::Connector { junction, to, .. } = nl.kind {
                let j = &g.junctions[junction as usize];
                let leg = j.conn_leg[j.local(n).unwrap()];
                let tail =
                    occ[to as usize].iter().map(|&i| t.vehicles[i].s - t.vehicles[i].length()).fold(f32::INFINITY, f32::min);
                if t.light(g, junction, leg) == Some(Light::Red) {
                    red += 1;
                } else if tail < 8.0 {
                    full_exit += 1;
                } else if v.reserved.is_none() {
                    conflict += 1;
                    let key = format!("{:?}/{:?}", j.control, j.legs[leg as usize].control);
                    *by_control.entry(key).or_insert(0) += 1;
                } else {
                    other += 1;
                }
            } else {
                other += 1;
            }
        }
    }
    // The longest-waiting head of a queue, in detail.
    if let Some(v) = t
        .vehicles
        .iter()
        .filter(|v| {
            let l = g.lane(v.lane());
            !l.is_connector() && l.length() - v.s < 3.0 && v.reserved.is_none() && v.idx + 1 < v.route.len()
        })
        .max_by(|a, b| a.waited.total_cmp(&b.waited))
    {
        let n = v.route[v.idx + 1];
        if let LaneKind::Connector { junction, turn, .. } = g.lane(n).kind {
            let j = &g.junctions[junction as usize];
            let local = j.local(n).unwrap();
            let leg = j.conn_leg[local];
            let holders: Vec<String> = t
                .vehicles
                .iter()
                .filter(|o| o.reserved.is_some_and(|r| j.conflicts[local].iter().any(|&k| j.connectors[k as usize] == r)))
                .map(|o| {
                    let r = o.reserved.unwrap();
                    format!(
                        "#{} on {} lane={} s={:.1}/{:.1} v={:.1} waited={:.0} leg={}",
                        o.id,
                        if o.lane() == r { "conn" } else { "approach" },
                        o.lane(),
                        o.s,
                        g.lane(o.lane()).length(),
                        o.v,
                        o.waited,
                        j.conn_leg[j.local(r).unwrap()]
                    )
                })
                .collect();
            let near: Vec<String> = t
                .vehicles
                .iter()
                .filter(|o| o.idx + 1 < o.route.len() && o.id != v.id)
                .filter_map(|o| {
                    let c = o.route[o.idx + 1];
                    let k = j.local(c)?;
                    if !j.conflicts[local].contains(&(k as u16)) {
                        return None;
                    }
                    let dist = g.lane(o.lane()).length() - o.s;
                    (dist < 60.0).then(|| {
                        format!(
                            "#{} leg {} {:?} dist {dist:.1} v {:.1} waited {:.0} reserved {:?}",
                            o.id,
                            j.conn_leg[k],
                            j.legs[j.conn_leg[k] as usize].control,
                            o.v,
                            o.waited,
                            o.reserved.is_some()
                        )
                    })
                })
                .collect();
            println!("  conflicting approaches: {near:?}");
            println!(
                "  longest: #{} waited {:.0}s at {:?} junction, leg {leg} {:?}, turn {turn}, stopped {}; conflicting reservations: {holders:?}",
                v.id, v.waited, j.control, j.legs[leg as usize].control, v.stopped
            );
        }
    }
    println!(
        "  waiting >30s: behind a car {behind}, on a connector {on_conn}, red {red}, exit full {full_exit}, \
         conflict/priority {conflict}, lane change {lane_change}, other {other}\n    head-of-queue waits by junction/leg control: {by_control:?}"
    );
}
