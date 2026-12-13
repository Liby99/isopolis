//! Rebuilds the lane graph of a large grid in a loop (for profiling).
use glam::Vec2;
use isopolis_network::{HalfPos, LaneGraph, NetworkGeometry, Piece, RoadCatalog, RoadNetwork, Shape, build_props};
fn main() {
    let cat = RoadCatalog::builtin();
    let (street, avenue) = (cat.preset_id("street").unwrap(), cat.preset_id("boulevard").unwrap());
    let mut net = RoadNetwork::new();
    let lines = 40;
    let span = 12 * (lines - 1) + 2;
    for i in 0..lines {
        let wide = i % 4 == 0;
        let c = 12 * i + if wide { 2 } else { 1 };
        let (lo, hi) = if wide { (2, span + 2) } else { (1, span + 1) };
        let p =
            |a: (i32, i32), b: (i32, i32)| Piece { a: HalfPos::new(a.0, a.1), b: HalfPos::new(b.0, b.1), shape: Shape::Straight };
        let preset = if wide { avenue } else { street };
        net.add_pieces(&[p((lo, c), (hi, c))], preset, |_: Vec2| 0.0).unwrap();
        net.add_pieces(&[p((c, lo), (c, hi))], preset, |_: Vec2| 0.0).unwrap();
    }
    for _ in 0..60 {
        let geom = NetworkGeometry::build(&net, &cat);
        let g = LaneGraph::build(&net, &cat, &geom);
        let p = build_props(&net, &cat, &geom);
        std::hint::black_box((g, p));
    }
}
