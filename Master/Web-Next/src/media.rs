//! Latest media frames shared by the simulated and ROS inputs.

use std::sync::{Arc, LazyLock, RwLock};

/// Resolution used before a map arrives, or when a ROS map omits it.
pub(crate) const DEFAULT_GRID_RES_M: f64 = 0.05;

/// Occupancy grid and its zlib+base64 wire representation.
pub(crate) struct GridSnapshot {
    pub seq: u64,
    pub w: usize,
    pub h: usize,
    pub res: f64,
    pub ox: f64,
    pub oy: f64,
    pub data_b64: Arc<str>,
    pub grid_t_unix: f64,
}

#[derive(Clone, Copy)]
pub(crate) struct PoseSnapshot {
    /// Map-frame position (x, y, yaw).
    pub position: (f64, f64, f64),
    pub seq: u64,
    received_at_ms: u64,
}

impl PoseSnapshot {
    pub(crate) fn age_ms(&self, now: u64) -> u64 {
        now.saturating_sub(self.received_at_ms)
    }
}

#[derive(Clone)]
pub(crate) struct MediaSnapshot {
    pub image_b64: Arc<str>,
    pub image_w: u32,
    pub image_h: u32,
    pub image_seq: u64,
    pub image_mime: &'static str,
    pub image_fps: f64,
    pub scan_hz: f64,
    pub scan: Arc<Vec<(f64, f64)>>,
    pub scan_valid: usize,
    pub scan_seq: u64,
    pub grid: Arc<GridSnapshot>,
    pub pose: Option<PoseSnapshot>,
}

pub(crate) struct MediaStore(RwLock<MediaSnapshot>);

impl Default for MediaStore {
    fn default() -> Self {
        Self(RwLock::new(MediaSnapshot {
            image_b64: Arc::from(""),
            image_w: 0,
            image_h: 0,
            image_seq: 0,
            image_mime: "image/png",
            image_fps: 0.0,
            scan_hz: 0.0,
            scan: Arc::new(Vec::new()),
            scan_valid: 0,
            scan_seq: 0,
            grid: Arc::new(GridSnapshot {
                seq: 0,
                w: 0,
                h: 0,
                res: DEFAULT_GRID_RES_M,
                ox: 0.0,
                oy: 0.0,
                data_b64: Arc::from(""),
                grid_t_unix: 0.0,
            }),
            pose: None,
        }))
    }
}

impl MediaStore {
    /// Clone the frame handles under the lock, then let the consumer work independently.
    pub(crate) fn snapshot(&self) -> MediaSnapshot {
        self.0.read().expect("media poisoned").clone()
    }

    pub(crate) fn publish_image(&self, data: &str, w: u32, h: u32, mime: &'static str, fps: f64) {
        let data = Arc::from(data);
        let mut media = self.0.write().expect("media poisoned");
        media.image_b64 = data;
        media.image_w = w;
        media.image_h = h;
        media.image_mime = mime;
        media.image_fps = fps;
        media.image_seq += 1;
    }

    pub(crate) fn publish_scan(&self, points: Vec<(f64, f64)>, valid: usize, hz: f64) {
        let points = Arc::new(points);
        let mut media = self.0.write().expect("media poisoned");
        media.scan = points;
        media.scan_valid = valid;
        media.scan_hz = hz;
        media.scan_seq += 1;
    }

    pub(crate) fn publish_grid(&self, grid: GridSnapshot) {
        let grid = Arc::new(grid);
        self.0.write().expect("media poisoned").grid = grid;
    }

    // Sample the clock under the write lock. ROS can publish concurrently.
    pub(crate) fn publish_pose(&self, pose: (f64, f64, f64), clock: impl FnOnce() -> u64) {
        let mut media = self.0.write().expect("media poisoned");
        media.pose = Some(PoseSnapshot {
            position: pose,
            seq: media.pose.map_or(1, |previous| previous.seq + 1),
            received_at_ms: clock(),
        });
    }
}

pub(crate) fn global() -> &'static MediaStore {
    static MEDIA: LazyLock<MediaStore> = LazyLock::new(MediaStore::default);
    &MEDIA
}

#[cfg(test)]
mod tests {
    use super::MediaStore;

    #[test]
    fn snapshots_keep_complete_frames_as_new_frames_arrive() {
        let store = MediaStore::default();
        let empty = store.snapshot();
        assert_eq!(empty.image_seq, 0);
        assert_eq!(empty.scan_seq, 0);
        assert!(empty.pose.is_none());
        assert_eq!(empty.grid.res, 0.05);

        store.publish_image("first", 384, 216, "image/png", 5.0);
        store.publish_scan(vec![(90.0, 2.0)], 1, 10.0);
        store.publish_pose((1.0, 2.0, 3.0), || 15);
        let first = store.snapshot();

        store.publish_image("second", 640, 480, "image/jpeg", 8.0);
        store.publish_scan(vec![(0.0, 0.0), (180.0, 1.5)], 1, 6.0);
        store.publish_pose((2.0, 3.0, 4.0), || 25);
        let second = store.snapshot();

        assert_eq!(first.image_seq, 1);
        assert_eq!(first.image_b64.as_ref(), "first");
        assert_eq!((first.image_w, first.image_h), (384, 216));
        assert_eq!(first.image_mime, "image/png");
        assert_eq!(first.image_fps, 5.0);
        assert_eq!(first.scan_seq, 1);
        assert_eq!(first.scan.as_slice(), &[(90.0, 2.0)]);
        assert_eq!((first.scan_valid, first.scan_hz), (1, 10.0));
        let first_pose = first.pose.unwrap();
        assert_eq!((first_pose.position, first_pose.seq), ((1.0, 2.0, 3.0), 1));
        assert_eq!(first_pose.age_ms(25), 10);

        assert_eq!(second.image_seq, 2);
        assert_eq!(second.image_b64.as_ref(), "second");
        assert_eq!((second.image_w, second.image_h), (640, 480));
        assert_eq!(second.image_mime, "image/jpeg");
        assert_eq!(second.image_fps, 8.0);
        assert_eq!(second.scan_seq, 2);
        assert_eq!(second.scan.as_slice(), &[(0.0, 0.0), (180.0, 1.5)]);
        assert_eq!((second.scan_valid, second.scan_hz), (1, 6.0));
        let second_pose = second.pose.unwrap();
        assert_eq!(
            (second_pose.position, second_pose.seq),
            ((2.0, 3.0, 4.0), 2)
        );
        assert_eq!(second_pose.age_ms(25), 0);
    }
}
