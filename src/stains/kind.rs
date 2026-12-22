//! What a stain is made of: one row per substance, which every stroke of
//! that substance shares and the shader reads by index.

use nalgebra::Vector3;

/// A substance that stains. Adding one is a variant here and a row in
/// [`StainKind::look`]; the shader needs nothing new unless the look asks
/// for a feature no row has yet.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StainKind {
    Cherry,
    Blackberry,
    Peach,
    Banana,
    Wine,
    Pomegranate,
    Apple,
}

impl StainKind {
    /// Every kind, in the order the GPU table holds them.
    pub const ALL: [StainKind; 7] = [
        StainKind::Cherry,
        StainKind::Blackberry,
        StainKind::Peach,
        StainKind::Banana,
        StainKind::Wine,
        StainKind::Pomegranate,
        StainKind::Apple,
    ];

    /// Its row in the GPU table.
    pub fn index(self) -> u32 {
        self as u32
    }

    /// How a stain of this substance looks.
    pub fn look(self) -> StainLook {
        match self {
            StainKind::Cherry => StainLook::CHERRY,
            StainKind::Blackberry => StainLook::BLACKBERRY,
            StainKind::Peach => StainLook::PEACH,
            StainKind::Banana => StainLook::BANANA,
            StainKind::Wine => StainLook::WINE,
            StainKind::Pomegranate => StainLook::POMEGRANATE,
            StainKind::Apple => StainLook::APPLE,
        }
    }
}

/// How a substance stains the ground, read by `shader/stain.glsl`.
///
/// A stain is two things laid over the ground: a **dye** the ground drinks,
/// which multiplies its colour, and a thin dark **film** of the substance
/// itself on top, thickest where it pools in the middle and translucent at
/// its edge. Liquid darkens what it lies on; it never paints over it. As it
/// dries the film thins and a **rim** forms where the pigment was carried
/// to the drying edge. Near a burst lies **pulp**, the fruit's flesh, lumpy
/// and glossy until it dries, with **specks** (seeds) in it.
///
/// Colours are linear.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StainLook {
    /// The film's colour while wet.
    pub film_wet: Vector3<f32>,
    /// How much of the ground a wet film hides, 0..1.
    pub film_wet_opacity: f32,
    /// The film's colour once dry.
    pub film_dry: Vector3<f32>,
    /// How much of the ground a dry film hides, 0..1.
    pub film_dry_opacity: f32,
    /// What the dye multiplies the ground's colour by.
    pub dye: Vector3<f32>,
    /// Width of the dark rim, as a fraction of the stroke's radius.
    pub rim_width: f32,
    /// What the rim multiplies the stain's colour by.
    pub rim: Vector3<f32>,
    /// How far from a burst the pulp reaches, as a fraction of the head's
    /// radius.
    pub pulp_extent: f32,
    /// The pulp's colour.
    pub pulp: Vector3<f32>,
    /// The pulp's roughness.
    pub pulp_roughness: f32,
    /// How ragged the edge is: its radius varies by this fraction either way.
    pub edge_amplitude: f32,
    /// How many wobbles the edge has across a head radius.
    pub edge_frequency: f32,
    /// Chance that a cell around the stain holds a droplet, near the stain.
    pub droplet_density: f32,
    /// How far droplets fly, in head radii past the edge.
    pub droplet_reach: f32,
    /// How far the spines round the edge reach, as a fraction of the radius.
    pub spike_amplitude: f32,
    /// How close the spines are: about three to the unit, so 7 sets some
    /// twenty round a splat.
    pub spike_frequency: f32,
    /// The specks' colour.
    pub speck: Vector3<f32>,
    /// A speck's radius, m.
    pub speck_size: f32,
    /// Chance that a speck cell holds a speck.
    pub speck_density: f32,
    /// Roughness of the wet film: how glossy fresh juice is.
    pub wet_roughness: f32,
    /// How much soft ground drinks the film: 0 leaves it glossy on soil as
    /// on stone, 1 dulls it on the softest ground.
    pub soak: f32,
    /// Seconds for a film to go most of the way from wet to dry.
    pub dry_time: f32,
}

impl StainLook {
    pub const CHERRY: StainLook = StainLook {
        film_wet: Vector3::new(0.16, 0.006, 0.016),
        film_wet_opacity: 0.6,
        film_dry: Vector3::new(0.07, 0.008, 0.015),
        film_dry_opacity: 0.45,
        dye: Vector3::new(0.5, 0.08, 0.12),
        rim_width: 0.06,
        rim: Vector3::new(0.45, 0.22, 0.3),
        pulp_extent: 0.9,
        pulp: Vector3::new(0.15, 0.008, 0.016),
        pulp_roughness: 0.15,
        edge_amplitude: 0.13,
        edge_frequency: 2.2,
        droplet_density: 0.3,
        droplet_reach: 1.8,
        spike_amplitude: 0.6,
        spike_frequency: 7.0,
        speck: Vector3::new(0.55, 0.42, 0.3),
        speck_size: 0.0,
        speck_density: 0.0,
        wet_roughness: 0.12,
        soak: 0.3,
        dry_time: 40.0,
    };

    pub const BLACKBERRY: StainLook = StainLook {
        film_wet: Vector3::new(0.1, 0.008, 0.075),
        film_wet_opacity: 0.65,
        film_dry: Vector3::new(0.06, 0.015, 0.06),
        film_dry_opacity: 0.45,
        dye: Vector3::new(0.4, 0.12, 0.45),
        rim_width: 0.06,
        rim: Vector3::new(0.45, 0.3, 0.45),
        pulp_extent: 0.9,
        pulp: Vector3::new(0.05, 0.008, 0.04),
        pulp_roughness: 0.18,
        edge_amplitude: 0.17,
        edge_frequency: 2.8,
        droplet_density: 0.35,
        droplet_reach: 1.6,
        spike_amplitude: 0.75,
        spike_frequency: 8.0,
        speck: Vector3::new(0.14, 0.07, 0.035),
        speck_size: 0.03,
        speck_density: 0.25,
        wet_roughness: 0.15,
        soak: 0.3,
        dry_time: 40.0,
    };

    pub const PEACH: StainLook = StainLook {
        film_wet: Vector3::new(0.3, 0.14, 0.035),
        film_wet_opacity: 0.2,
        film_dry: Vector3::new(0.6, 0.38, 0.16),
        film_dry_opacity: 0.08,
        dye: Vector3::new(0.8, 0.6, 0.35),
        rim_width: 0.06,
        rim: Vector3::new(0.7, 0.55, 0.45),
        pulp_extent: 0.9,
        pulp: Vector3::new(0.6, 0.3, 0.07),
        pulp_roughness: 0.2,
        edge_amplitude: 0.11,
        edge_frequency: 1.8,
        droplet_density: 0.2,
        droplet_reach: 1.2,
        spike_amplitude: 0.35,
        spike_frequency: 5.0,
        speck: Vector3::new(0.25, 0.08, 0.03),
        speck_size: 0.012,
        speck_density: 0.0,
        wet_roughness: 0.2,
        soak: 0.3,
        dry_time: 40.0,
    };

    /// Banana: little juice, a mush of cream flesh with its tiny dark
    /// seeds, blunt-edged because it squashes rather than splashes, and
    /// browning as it dries.
    pub const BANANA: StainLook = StainLook {
        film_wet: Vector3::new(0.4, 0.32, 0.14),
        film_wet_opacity: 0.35,
        film_dry: Vector3::new(0.22, 0.13, 0.05),
        film_dry_opacity: 0.45,
        dye: Vector3::new(0.85, 0.75, 0.55),
        rim_width: 0.08,
        rim: Vector3::new(0.55, 0.42, 0.3),
        pulp_extent: 0.7,
        pulp: Vector3::new(0.62, 0.5, 0.24),
        pulp_roughness: 0.35,
        edge_amplitude: 0.08,
        edge_frequency: 1.5,
        droplet_density: 0.12,
        droplet_reach: 0.8,
        spike_amplitude: 0.15,
        spike_frequency: 4.0,
        speck: Vector3::new(0.12, 0.07, 0.03),
        speck_size: 0.012,
        speck_density: 0.3,
        wet_roughness: 0.3,
        soak: 0.3,
        dry_time: 60.0,
    };

    /// Wine: thin and dark, with no pulp in it, running to a smooth edge
    /// that dries to a ring.
    pub const WINE: StainLook = StainLook {
        film_wet: Vector3::new(0.09, 0.004, 0.018),
        film_wet_opacity: 0.6,
        film_dry: Vector3::new(0.08, 0.012, 0.03),
        film_dry_opacity: 0.35,
        dye: Vector3::new(0.5, 0.14, 0.24),
        rim_width: 0.07,
        rim: Vector3::new(0.4, 0.2, 0.3),
        pulp_extent: 0.0,
        pulp: Vector3::new(0.09, 0.004, 0.018),
        pulp_roughness: 0.12,
        edge_amplitude: 0.2,
        edge_frequency: 1.6,
        droplet_density: 0.4,
        droplet_reach: 2.0,
        spike_amplitude: 0.4,
        spike_frequency: 5.0,
        speck: Vector3::new(0.09, 0.004, 0.018),
        speck_size: 0.0,
        speck_density: 0.0,
        wet_roughness: 0.08,
        soak: 0.5,
        dry_time: 50.0,
    };

    /// Pomegranate: bright, thin juice that spatters far, with little pulp
    /// and ruby seeds lying in it.
    pub const POMEGRANATE: StainLook = StainLook {
        film_wet: Vector3::new(0.24, 0.006, 0.035),
        film_wet_opacity: 0.5,
        film_dry: Vector3::new(0.12, 0.012, 0.03),
        film_dry_opacity: 0.4,
        dye: Vector3::new(0.6, 0.1, 0.2),
        rim_width: 0.06,
        rim: Vector3::new(0.5, 0.22, 0.3),
        pulp_extent: 0.5,
        pulp: Vector3::new(0.28, 0.01, 0.035),
        pulp_roughness: 0.12,
        edge_amplitude: 0.16,
        edge_frequency: 2.2,
        droplet_density: 0.4,
        droplet_reach: 2.0,
        spike_amplitude: 0.7,
        spike_frequency: 8.0,
        speck: Vector3::new(0.42, 0.01, 0.04),
        speck_size: 0.035,
        speck_density: 0.35,
        wet_roughness: 0.1,
        soak: 0.35,
        dry_time: 45.0,
    };

    /// Apple: hardly any juice, clear, and a scatter of white crumbs that
    /// brown as they dry.
    pub const APPLE: StainLook = StainLook {
        film_wet: Vector3::new(0.42, 0.36, 0.14),
        film_wet_opacity: 0.12,
        film_dry: Vector3::new(0.35, 0.22, 0.08),
        film_dry_opacity: 0.1,
        dye: Vector3::new(0.86, 0.8, 0.62),
        rim_width: 0.06,
        rim: Vector3::new(0.75, 0.62, 0.45),
        pulp_extent: 0.45,
        pulp: Vector3::new(0.78, 0.68, 0.38),
        pulp_roughness: 0.4,
        edge_amplitude: 0.12,
        edge_frequency: 2.0,
        droplet_density: 0.25,
        droplet_reach: 1.4,
        spike_amplitude: 0.3,
        spike_frequency: 6.0,
        speck: Vector3::new(0.1, 0.04, 0.015),
        speck_size: 0.0,
        speck_density: 0.0,
        wet_roughness: 0.2,
        soak: 0.5,
        dry_time: 35.0,
    };
}
