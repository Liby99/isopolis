//! Road catalog: bases (geometry) and presets (zone contents), plus the
//! cross-section resolver. See `docs/09-road-system.md`.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock};

/// Usable diagonal road width (m): a width-`n` road's diagonal staircase is
/// `n + 1` cells wide and fully contains `n × 16/√2` m (11.3 m / 22.6 m).
pub fn diagonal_budget(width: u8) -> f32 {
    width as f32 * isopolis_geom::CELL / std::f32::consts::SQRT_2
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Surface {
    Asphalt,
    Dirt,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum CenterLine {
    None,
    Dashed,
    DoubleSolid,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LaneDir {
    /// Travels from segment end `a` to `b`.
    Forward,
    /// Travels from `b` to `a`.
    Backward,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ZoneRole {
    Edge,
    Median,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Slot {
    Lane { dir: LaneDir, width: f32 },
    Zone { role: ZoneRole, width: f32 },
}

impl Slot {
    fn width(&self) -> f32 {
        match *self {
            Slot::Lane { width, .. } | Slot::Zone { width, .. } => width,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum StripKind {
    Sidewalk,
    Planting,
    Trees,
    BikeLane,
    Parking,
    Shoulder,
    Verge,
    RaisedMedian,
    GardenMedian,
    TramTracks,
    Bricks,
}

impl StripKind {
    /// Raised above the carriageway behind a curb.
    pub fn raised(self) -> bool {
        matches!(
            self,
            StripKind::Sidewalk
                | StripKind::Planting
                | StripKind::Trees
                | StripKind::RaisedMedian
                | StripKind::GardenMedian
                | StripKind::Bricks
        )
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Strip {
    pub kind: StripKind,
    /// Fixed width; `None` = share the remaining width.
    #[serde(default)]
    pub width: Option<f32>,
    /// Minimum width for fill strips.
    #[serde(default)]
    pub min_width: f32,
    /// May be dropped when the zone is too narrow.
    #[serde(default)]
    pub optional: bool,
    /// Narrower or different content to use when this strip doesn't fit
    /// (tried before dropping an optional strip).
    #[serde(default)]
    pub fallback: Option<Box<Strip>>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RoadBase {
    pub id: String,
    pub name: String,
    /// Footprint width in cells (1 or 2).
    pub width: u8,
    pub surface: Surface,
    pub speed_kmh: f32,
    pub max_grade: f32,
    pub curb_radius: f32,
    /// Smallest allowed curve size class.
    pub min_curve: u8,
    pub cost_per_m: i64,
    pub center_line: CenterLine,
    pub straight: Vec<Slot>,
    pub diagonal: Vec<Slot>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RoadPreset {
    pub id: String,
    pub name: String,
    pub base: String,
    /// One strip list per Zone slot, in slot order.
    pub zones: Vec<Vec<Strip>>,
}

/// A named zone fill the player can choose for a zone of a given role.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ZoneFill {
    pub id: String,
    pub name: String,
    pub role: ZoneRole,
    pub strips: Vec<Strip>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct CatalogFile {
    bases: Vec<RoadBase>,
    presets: Vec<RoadPreset>,
    #[serde(default)]
    fills: Vec<ZoneFill>,
    #[serde(default)]
    props: Vec<PropDef>,
    #[serde(default)]
    prop_rules: Vec<PropRule>,
}

/// How a prop is drawn (the prototype maps these to simple meshes).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum PropModel {
    StreetLamp,
    /// Double-armed lamp for medians.
    MedianLamp,
    Tree,
    Shrub,
    Bollard,
    Bench,
    StopSign,
    YieldSign,
    /// Signal pole; mast arm when `arm` is set on the instance.
    Signal,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PropDef {
    pub id: String,
    pub name: String,
    pub model: PropModel,
    /// Seasonal or cosmetic variant names (instances pick one).
    #[serde(default)]
    pub variants: Vec<String>,
    /// Players may place it by hand.
    #[serde(default)]
    pub placeable: bool,
}

/// Where a strip-placed prop sits across its strip.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Across {
    /// Near the carriageway side of the strip.
    Inner,
    Center,
    /// Near the far side of the strip.
    Outer,
}

/// Procedural placement rule.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum PropRule {
    /// Every `spacing` m along strips of `strip`, starting `start` m into the segment.
    Along { prop: String, strip: StripKind, spacing: f32, start: f32, across: Across, margin: f32 },
    /// At both curbs of every crosswalk.
    CrosswalkEnds { prop: String },
}

pub type PresetId = u16;

/// Curve size classes: radius in cells.
pub const CURVE_RADII_CELLS: [f32; 5] = [3.0, 4.0, 6.0, 8.0, 12.0];

#[derive(Debug)]
pub struct RoadCatalog {
    pub bases: Vec<RoadBase>,
    pub presets: Vec<RoadPreset>,
    pub fills: Vec<ZoneFill>,
    pub props: Vec<PropDef>,
    pub prop_rules: Vec<PropRule>,
    preset_base: Vec<usize>,
}

#[derive(Debug, thiserror::Error)]
pub enum CatalogError {
    #[error("parse error: {0}")]
    Parse(String),
    #[error("{0}")]
    Invalid(String),
}

impl RoadCatalog {
    pub fn from_ron(s: &str) -> Result<Self, CatalogError> {
        let file: CatalogFile = ron::from_str(s).map_err(|e| CatalogError::Parse(e.to_string()))?;
        let mut preset_base = vec![];
        for b in &file.bases {
            let bad = |m: String| Err(CatalogError::Invalid(format!("base {}: {m}", b.id)));
            if !(1..=2).contains(&b.width) {
                return bad("width must be 1 or 2".into());
            }
            if b.straight.len() != b.diagonal.len()
                || b.straight.iter().zip(&b.diagonal).any(|(s, d)| std::mem::discriminant(s) != std::mem::discriminant(d))
            {
                return bad("straight and diagonal sections must have the same slot structure".into());
            }
            let sw: f32 = b.straight.iter().map(Slot::width).sum();
            let dw: f32 = b.diagonal.iter().map(Slot::width).sum();
            if sw > b.width as f32 * isopolis_geom::CELL + 1e-3 {
                return bad(format!("straight section {sw} m is wider than {} cells", b.width));
            }
            if dw > diagonal_budget(b.width) + 0.05 {
                return bad(format!("diagonal section {dw} m exceeds {:.1} m", diagonal_budget(b.width)));
            }
            if !b.straight.iter().any(|s| matches!(s, Slot::Lane { .. })) {
                return bad("needs at least one lane".into());
            }
        }
        for p in &file.presets {
            let Some(bi) = file.bases.iter().position(|b| b.id == p.base) else {
                return Err(CatalogError::Invalid(format!("preset {}: unknown base {}", p.id, p.base)));
            };
            let zones = file.bases[bi].straight.iter().filter(|s| matches!(s, Slot::Zone { .. })).count();
            if zones != p.zones.len() {
                return Err(CatalogError::Invalid(format!("preset {}: {} zone fills for {} zones", p.id, p.zones.len(), zones)));
            }
            preset_base.push(bi);
        }
        for r in &file.prop_rules {
            let (PropRule::Along { prop, .. } | PropRule::CrosswalkEnds { prop }) = r;
            if !file.props.iter().any(|p| &p.id == prop) {
                return Err(CatalogError::Invalid(format!("prop rule uses unknown prop {prop}")));
            }
        }
        Ok(Self {
            bases: file.bases,
            presets: file.presets,
            fills: file.fills,
            props: file.props,
            prop_rules: file.prop_rules,
            preset_base,
        })
    }

    /// The built-in base-game catalog.
    pub fn builtin() -> Arc<RoadCatalog> {
        static CAT: OnceLock<Arc<RoadCatalog>> = OnceLock::new();
        CAT.get_or_init(|| {
            Arc::new(
                RoadCatalog::from_ron(include_str!("../../../assets/roads/base_game.ron")).expect("valid base-game road catalog"),
            )
        })
        .clone()
    }

    pub fn preset_id(&self, id: &str) -> Option<PresetId> {
        self.presets.iter().position(|p| p.id == id).map(|i| i as PresetId)
    }

    pub fn preset(&self, id: PresetId) -> &RoadPreset {
        &self.presets[id as usize]
    }

    pub fn base_of(&self, id: PresetId) -> &RoadBase {
        &self.bases[self.preset_base[id as usize]]
    }

    pub fn fill(&self, id: &str) -> Option<&ZoneFill> {
        self.fills.iter().find(|f| f.id == id)
    }

    pub fn prop_id(&self, id: &str) -> Option<usize> {
        self.props.iter().position(|p| p.id == id)
    }

    /// Zone slots of a base: (slot index, role, straight width).
    pub fn zones_of(&self, preset: PresetId) -> Vec<(usize, ZoneRole, f32)> {
        self.base_of(preset)
            .straight
            .iter()
            .enumerate()
            .filter_map(|(i, s)| match *s {
                Slot::Zone { role, width } => Some((i, role, width)),
                Slot::Lane { .. } => None,
            })
            .collect()
    }

    /// Whether `fill` can go in zone `zone` (index among the base's zones) of `preset`:
    /// same role, and its required strips fit the straight width.
    pub fn fill_fits(&self, preset: PresetId, zone: usize, fill: &ZoneFill) -> bool {
        let Some(&(_, role, width)) = self.zones_of(preset).get(zone) else { return false };
        role == fill.role && min_fill_width(&fill.strips) <= width + 1e-3
    }

    /// Lanes of a preset's base in one direction.
    pub fn lane_count(&self, preset: PresetId, dir: LaneDir) -> usize {
        self.base_of(preset).straight.iter().filter(|s| matches!(s, Slot::Lane { dir: d, .. } if *d == dir)).count()
    }

    /// Resolve the cross-section of a preset. `f` blends straight (0) to diagonal (1)
    /// slot widths; `content_f` chooses which optional strips survive (use the
    /// largest `f` along a segment so its strip structure stays constant).
    pub fn section(&self, preset: PresetId, f: f32, content_f: f32) -> Section {
        self.section_with(preset, f, content_f, &BTreeMap::new())
    }

    /// Like [`section`](Self::section), with per-zone fill overrides (zone index → fill id).
    /// Unknown or ill-fitting overrides fall back to the preset's own fill.
    pub fn section_with(&self, preset: PresetId, f: f32, content_f: f32, overrides: &BTreeMap<u8, String>) -> Section {
        let base = self.base_of(preset);
        let fills: Vec<&Vec<Strip>> = self
            .preset(preset)
            .zones
            .iter()
            .enumerate()
            .map(|(z, own)| {
                overrides
                    .get(&(z as u8))
                    .and_then(|id| self.fill(id))
                    .filter(|fl| self.fill_fits(preset, z, fl))
                    .map(|fl| &fl.strips)
                    .unwrap_or(own)
            })
            .collect();
        let width_at = |i: usize, f: f32| {
            let (a, b) = (base.straight[i].width(), base.diagonal[i].width());
            a + (b - a) * f
        };
        let total: f32 = (0..base.straight.len()).map(|i| width_at(i, f)).sum();
        let first_lane = base.straight.iter().position(|s| matches!(s, Slot::Lane { .. })).unwrap_or(0);
        let mut strips = vec![];
        let mut x = total * 0.5; // left edge offset (positive = left)
        let mut zone_i = 0;
        for (i, slot) in base.straight.iter().enumerate() {
            let w = width_at(i, f);
            match *slot {
                Slot::Lane { dir, .. } => {
                    strips.push(SectionStrip { kind: SectionKind::Lane(dir), left: x, right: x - w });
                }
                Slot::Zone { role, .. } => {
                    let fill = fills[zone_i];
                    zone_i += 1;
                    let narrow_w = width_at(i, content_f);
                    let parts = resolve_fill(fill, narrow_w, w);
                    // Edge zones list strips inner → outer; on the left side that is right → left.
                    let left_edge = role == ZoneRole::Edge && i < first_lane;
                    let ordered: Vec<(StripKind, f32)> = if left_edge { parts.into_iter().rev().collect() } else { parts };
                    let mut zx = x;
                    for (kind, sw) in ordered {
                        strips.push(SectionStrip { kind: SectionKind::Fill(kind, role), left: zx, right: zx - sw });
                        zx -= sw;
                    }
                }
            }
            x -= w;
        }
        Section { strips, total }
    }
}

/// Narrowest a fill can get: its required strips after every fallback.
fn min_fill_width(fill: &[Strip]) -> f32 {
    fill.iter()
        .filter(|s| !s.optional)
        .map(|s| {
            let mut x = s;
            let mut w = x.width.unwrap_or(x.min_width);
            while let Some(f) = &x.fallback {
                x = f;
                w = w.min(x.width.unwrap_or(x.min_width));
            }
            w
        })
        .sum()
}

/// Decide which strips survive at `narrow_w` and lay them out at width `w`.
/// Too-wide strips are swapped for their fallbacks (last first), then
/// optional strips are dropped (last first).
fn resolve_fill(fill: &[Strip], narrow_w: f32, w: f32) -> Vec<(StripKind, f32)> {
    let need = |s: &[Strip]| s.iter().map(|x| x.width.unwrap_or(x.min_width)).sum::<f32>();
    let mut kept: Vec<Strip> = fill.to_vec();
    while need(&kept) > narrow_w + 1e-3 {
        if let Some(i) = kept.iter().rposition(|s| s.fallback.is_some()) {
            let fb = *kept[i].fallback.take().expect("fallback");
            kept[i] = fb;
            continue;
        }
        match kept.iter().rposition(|s| s.optional) {
            Some(i) => {
                kept.remove(i);
            }
            None => break,
        }
    }
    if w <= 1e-3 || kept.is_empty() {
        return vec![];
    }
    let fixed: f32 = kept.iter().filter_map(|s| s.width).sum();
    let fills = kept.iter().filter(|s| s.width.is_none()).count();
    let rest = (w - fixed).max(0.0);
    let scale = if fixed > w { w / fixed } else { 1.0 };
    kept.iter()
        .map(|s| {
            let sw = match s.width {
                Some(x) => x * scale,
                None => rest / fills as f32,
            };
            (s.kind, sw)
        })
        .collect()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SectionKind {
    Lane(LaneDir),
    Fill(StripKind, ZoneRole),
}

/// One strip of a resolved cross-section. Offsets are lateral distances from
/// the centerline; positive = left of the travel direction `a → b`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionStrip {
    pub kind: SectionKind,
    pub left: f32,
    pub right: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Section {
    pub strips: Vec<SectionStrip>,
    pub total: f32,
}

impl Section {
    /// Outer extents: (left, right) as positive distances from the centerline.
    pub fn extents(&self) -> (f32, f32) {
        (self.total * 0.5, self.total * 0.5)
    }

    /// Carriageway (outermost lane edges), as positive distances.
    pub fn carriageway(&self) -> (f32, f32) {
        let lanes = self.strips.iter().filter(|s| matches!(s.kind, SectionKind::Lane(_)));
        let left = lanes.clone().map(|s| s.left).fold(f32::MIN, f32::max);
        let right = lanes.map(|s| s.right).fold(f32::MAX, f32::min);
        (left, -right)
    }

    /// Lanes of one direction, ordered from the curb (index 0 = rightmost for
    /// that direction), as (left, right) offsets.
    pub fn lanes(&self, dir: LaneDir) -> Vec<(f32, f32)> {
        let mut v: Vec<(f32, f32)> =
            self.strips.iter().filter(|s| s.kind == SectionKind::Lane(dir)).map(|s| (s.left, s.right)).collect();
        match dir {
            LaneDir::Forward => v.sort_by(|a, b| a.1.total_cmp(&b.1)),
            LaneDir::Backward => v.sort_by(|a, b| b.0.total_cmp(&a.0)),
        }
        v
    }

    /// Whether one side's edge zone contains a sidewalk.
    pub fn has_sidewalk(&self, left_side: bool) -> bool {
        let (cl, cr) = self.carriageway();
        self.strips.iter().any(|s| {
            matches!(s.kind, SectionKind::Fill(StripKind::Sidewalk, ZoneRole::Edge))
                && if left_side { s.right >= cl - 1e-3 } else { s.left <= -cr + 1e-3 }
        })
    }

    /// The outermost fill strip on one side, if any.
    pub fn outer_strip(&self, left_side: bool) -> Option<StripKind> {
        let s = if left_side { self.strips.first() } else { self.strips.last() }?;
        match s.kind {
            SectionKind::Fill(k, ZoneRole::Edge) => Some(k),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtin_catalog_is_valid() {
        let c = RoadCatalog::builtin();
        assert!(c.presets.len() >= 10);
        for i in 0..c.presets.len() as PresetId {
            for f in [0.0, 0.5, 1.0] {
                let s = c.section(i, f, 1.0);
                let sum: f32 = s.strips.iter().map(|x| x.left - x.right).sum();
                assert!((sum - s.total).abs() < 0.01, "{}: strips {sum} vs total {}", c.preset(i).id, s.total);
            }
        }
    }

    #[test]
    fn diagonal_drops_optional_parking() {
        let c = RoadCatalog::builtin();
        let p = c.preset_id("parking_avenue").unwrap();
        let has_parking = |s: &Section| s.strips.iter().any(|x| matches!(x.kind, SectionKind::Fill(StripKind::Parking, _)));
        assert!(has_parking(&c.section(p, 0.0, 0.0)));
        assert!(!has_parking(&c.section(p, 1.0, 1.0)));
    }

    #[test]
    fn fallbacks_and_fill_overrides() {
        let c = RoadCatalog::builtin();
        let kinds = |s: &Section| -> Vec<StripKind> {
            s.strips.iter().filter_map(|x| if let SectionKind::Fill(k, _) = x.kind { Some(k) } else { None }).collect()
        };
        // Garden medians become narrow planters on diagonals.
        let g = c.preset_id("garden_boulevard").unwrap();
        assert!(kinds(&c.section(g, 0.0, 0.0)).contains(&StripKind::GardenMedian));
        assert!(kinds(&c.section(g, 1.0, 1.0)).contains(&StripKind::Planting));
        // Street trees become a planting strip.
        let t = c.preset_id("street_trees").unwrap();
        assert!(kinds(&c.section(t, 1.0, 1.0)).contains(&StripKind::Planting));
        // Override the left edge of a street with parking + sidewalk.
        let st = c.preset_id("street").unwrap();
        let mut o = BTreeMap::new();
        o.insert(0u8, "parking_sidewalk".to_string());
        let sec = c.section_with(st, 0.0, 0.0, &o);
        assert_eq!(kinds(&sec)[..2], [StripKind::Sidewalk, StripKind::Parking]);
        // A median fill can't go in an edge zone; ignored.
        o.insert(1u8, "garden_median".to_string());
        assert!(!c.fill_fits(st, 1, c.fill("garden_median").unwrap()));
        assert_eq!(kinds(&c.section_with(st, 0.0, 0.0, &o)).last(), Some(&StripKind::Sidewalk));
    }

    #[test]
    fn lane_ordering() {
        let c = RoadCatalog::builtin();
        let s = c.section(c.preset_id("avenue_6").unwrap(), 0.0, 0.0);
        let fwd = s.lanes(LaneDir::Forward);
        assert_eq!(fwd.len(), 3);
        assert!(fwd[0].1 < fwd[1].1, "index 0 is the rightmost forward lane");
        let back = s.lanes(LaneDir::Backward);
        assert!(back[0].0 > back[1].0, "index 0 is the leftmost (curb) backward lane");
        assert!(s.has_sidewalk(true) && s.has_sidewalk(false));
    }
}
