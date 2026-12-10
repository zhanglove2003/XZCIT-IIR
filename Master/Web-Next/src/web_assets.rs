//! Embedded console resources. Only explicitly registered files are served.

use axum::Router;
use axum::http::{StatusCode, header};
use axum::response::{IntoResponse, Redirect};
use axum::routing::get;

const NO_STORE: &str = "no-store";
const FONT_CACHE: &str = "public, max-age=31536000, immutable";

macro_rules! assets {
    ($kind:literal; $($file:literal),+ $(,)?) => {
        &[$((
            concat!("/", $kind, "/", $file),
            include_bytes!(concat!("../web/", $kind, "/", $file)) as &'static [u8],
        )),+]
    };
}

const STYLES: &[(&str, &[u8])] = assets!("styles";
    "tokens.css",
    "layout.css",
    "micro.css",
    "inspection.css",
    "ota.css",
);

const SCRIPTS: &[(&str, &[u8])] = assets!("js";
    "html.js",
    "ui.js",
    "app.js",
    "store.js",
    "scheduler.js",
    "ws.js",
    "interaction.js",
    "canvas-map.js",
    "canvas-radar.js",
    "spotlight.js",
    "inspection.js",
    "ota.js",
    "app-teleop.js",
    "app-nav-map.js",
    "app-audio.js",
    "app-camera.js",
    "app-status.js",
    "app-logs.js",
    "app-settings.js",
);

const FONTS: &[(&str, &[u8])] = assets!("fonts";
    "HarmonyOSSansSC-Regular.woff2",
    "HarmonyOSSansSC-Medium.woff2",
    "HarmonyOSSansSC-Bold.woff2",
);

pub(crate) fn router() -> Router {
    let mut router = Router::new()
        .route("/", get(index))
        .route("/index.html", get(index))
        .route("/student", get(student_redirect))
        .route("/student/", get(student_redirect))
        .route("/favicon.ico", get(favicon));

    for (assets, content_type, cache) in [
        (STYLES, "text/css; charset=utf-8", NO_STORE),
        (SCRIPTS, "text/javascript; charset=utf-8", NO_STORE),
        (FONTS, "font/woff2", FONT_CACHE),
    ] {
        for &(path, body) in assets {
            router = router.route(
                path,
                get(move || async move { asset_response(body, content_type, cache) }),
            );
        }
    }
    router
}

async fn index() -> impl IntoResponse {
    asset_response(
        include_bytes!("../web/index.html"),
        "text/html; charset=utf-8",
        NO_STORE,
    )
}

async fn student_redirect() -> Redirect {
    Redirect::temporary("/")
}

async fn favicon() -> impl IntoResponse {
    ([(header::CACHE_CONTROL, NO_STORE)], StatusCode::NO_CONTENT)
}

fn asset_response(
    body: &'static [u8],
    content_type: &'static str,
    cache: &'static str,
) -> impl IntoResponse {
    (
        [
            (header::CONTENT_TYPE, content_type),
            (header::CACHE_CONTROL, cache),
        ],
        body,
    )
}
