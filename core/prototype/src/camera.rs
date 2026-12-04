//! Isometric orthographic camera: four fixed view angles, pan, zoom.

use bevy::camera::ScalingMode;
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll, MouseScrollUnit};
use bevy::prelude::*;

/// Downward tilt of the camera.
const PITCH_DEG: f32 = 30.0;
/// Distance of the camera from its focus (only matters for clipping).
const DISTANCE: f32 = 3000.0;
const MIN_VIEW: f32 = 60.0;
const MAX_VIEW: f32 = 3200.0;

#[derive(Resource)]
pub struct IsoCamera {
    /// Focus point on the ground (Bevy coordinates).
    pub focus: Vec3,
    /// View angle index 0..4 (yaw = 45° + 90°·k).
    pub angle: i32,
    yaw: f32,
    /// Visible world height in meters.
    pub view_height: f32,
    target_view: f32,
}

impl IsoCamera {
    pub fn set_zoom(&mut self, view_height: f32) {
        self.target_view = view_height.clamp(MIN_VIEW, MAX_VIEW);
    }
}

#[derive(Component)]
pub struct MainCamera;

pub struct CameraPlugin;

impl Plugin for CameraPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, spawn_camera).add_systems(Update, control_camera);
    }
}

fn spawn_camera(mut commands: Commands, sim: Res<crate::Sim>) {
    let w = &sim.world.config;
    let center = Vec3::new(w.width as f32 * 8.0, 6.0, -(w.height as f32) * 8.0);
    commands.insert_resource(IsoCamera {
        focus: center,
        angle: 0,
        yaw: 45f32.to_radians(),
        view_height: 520.0,
        target_view: 520.0,
    });
    commands.spawn((
        MainCamera,
        Camera3d::default(),
        Projection::from(OrthographicProjection {
            scaling_mode: ScalingMode::FixedVertical { viewport_height: 520.0 },
            near: 1.0,
            far: DISTANCE * 2.5,
            ..OrthographicProjection::default_3d()
        }),
        Transform::default(),
        Msaa::Sample4,
    ));
}

fn control_camera(
    time: Res<Time>,
    keys: Res<ButtonInput<KeyCode>>,
    mouse: Res<ButtonInput<MouseButton>>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    mut cam: ResMut<IsoCamera>,
    q: Single<(&mut Transform, &mut Projection), With<MainCamera>>,
    window: Single<&Window>,
) {
    let dt = time.delta_secs();
    let (mut transform, mut projection) = q.into_inner();

    // Rotate between the four view angles.
    if keys.just_pressed(KeyCode::KeyQ) {
        cam.angle -= 1;
    }
    if keys.just_pressed(KeyCode::KeyE) {
        cam.angle += 1;
    }
    let target_yaw = (45.0 + 90.0 * cam.angle as f32).to_radians();
    cam.yaw += (target_yaw - cam.yaw) * (1.0 - (-12.0 * dt).exp());

    // Zoom.
    let lines = match scroll.unit {
        MouseScrollUnit::Line => scroll.delta.y,
        MouseScrollUnit::Pixel => scroll.delta.y / 40.0,
    };
    if lines != 0.0 {
        cam.target_view = (cam.target_view * 0.88f32.powf(lines)).clamp(MIN_VIEW, MAX_VIEW);
    }
    if keys.pressed(KeyCode::Equal) {
        cam.target_view = (cam.target_view * (1.0 - dt * 1.5)).max(MIN_VIEW);
    }
    if keys.pressed(KeyCode::Minus) {
        cam.target_view = (cam.target_view * (1.0 + dt * 1.5)).min(MAX_VIEW);
    }
    cam.view_height += (cam.target_view - cam.view_height) * (1.0 - (-10.0 * dt).exp());

    // Pan relative to the view direction.
    let forward = Vec3::new(-cam.yaw.sin(), 0.0, -cam.yaw.cos());
    let right = Vec3::new(cam.yaw.cos(), 0.0, -cam.yaw.sin());
    let mut pan = Vec3::ZERO;
    if keys.pressed(KeyCode::KeyW) || keys.pressed(KeyCode::ArrowUp) {
        pan += forward;
    }
    if keys.pressed(KeyCode::KeyS) || keys.pressed(KeyCode::ArrowDown) {
        pan -= forward;
    }
    if keys.pressed(KeyCode::KeyD) || keys.pressed(KeyCode::ArrowRight) {
        pan += right;
    }
    if keys.pressed(KeyCode::KeyA) || keys.pressed(KeyCode::ArrowLeft) {
        pan -= right;
    }
    let speed = cam.view_height * 0.9;
    cam.focus += pan.normalize_or_zero() * speed * dt;
    // Drag with right or middle mouse button.
    if mouse.pressed(MouseButton::Right) || mouse.pressed(MouseButton::Middle) {
        let m_per_px = cam.view_height / window.height().max(1.0);
        let d = motion.delta;
        // Ground is foreshortened vertically by sin(pitch).
        cam.focus -= right * d.x * m_per_px;
        cam.focus += forward * d.y * m_per_px / PITCH_DEG.to_radians().sin();
    }

    // Apply.
    let pitch = PITCH_DEG.to_radians();
    let back = Vec3::new(cam.yaw.sin() * pitch.cos(), pitch.sin(), cam.yaw.cos() * pitch.cos());
    *transform = Transform::from_translation(cam.focus + back * DISTANCE).looking_at(cam.focus, Vec3::Y);
    if let Projection::Orthographic(o) = &mut *projection {
        o.scaling_mode = ScalingMode::FixedVertical { viewport_height: cam.view_height };
    }
}
