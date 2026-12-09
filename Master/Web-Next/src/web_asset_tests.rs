use std::path::Path;

use axum::body::{Body, to_bytes};
use axum::http::{Method, Request, StatusCode, header};
use axum::response::Response;
use tower::ServiceExt;

async fn request(router: &axum::Router, method: Method, path: &str) -> Response {
    router
        .clone()
        .oneshot(
            Request::builder()
                .method(method)
                .uri(path)
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap()
}

async fn assert_file(
    router: &axum::Router,
    url: &str,
    file: &str,
    content_type: &str,
    cache: &str,
) -> axum::body::Bytes {
    let response = request(router, Method::GET, url).await;
    assert_eq!(response.status(), StatusCode::OK, "{url}");
    assert_eq!(
        response.headers()[header::CONTENT_TYPE],
        content_type,
        "{url}"
    );
    assert_eq!(response.headers()[header::CACHE_CONTROL], cache, "{url}");
    let body = to_bytes(response.into_body(), usize::MAX).await.unwrap();
    let web = Path::new(env!("CARGO_MANIFEST_DIR")).join("web");
    assert!(
        body == std::fs::read(web.join(file)).unwrap(),
        "{url} body differs from {file}"
    );
    body
}

#[tokio::test]
async fn console_serves_its_linked_assets_with_their_public_headers() {
    let router = crate::console_router();
    let index = assert_file(
        &router,
        "/",
        "index.html",
        "text/html; charset=utf-8",
        "no-store",
    )
    .await;
    assert_file(
        &router,
        "/index.html",
        "index.html",
        "text/html; charset=utf-8",
        "no-store",
    )
    .await;
    let html = std::str::from_utf8(&index).unwrap();
    for (attribute, prefix, content_type, cache) in [
        ("src", "/js/", "text/javascript; charset=utf-8", "no-store"),
        ("href", "/styles/", "text/css; charset=utf-8", "no-store"),
        (
            "href",
            "/fonts/",
            "font/woff2",
            "public, max-age=31536000, immutable",
        ),
    ] {
        let marker = format!(" {attribute}=\"{prefix}");
        let mut references = html.match_indices(&marker).peekable();
        assert!(
            references.peek().is_some(),
            "no {prefix} references in console HTML"
        );
        for (start, _) in references {
            let suffix = &html[start + marker.len() - prefix.len()..];
            let path = suffix.split_once('"').unwrap().0;
            assert_file(&router, path, &path[1..], content_type, cache).await;
        }
    }
}

#[tokio::test]
async fn console_asset_routes_keep_legacy_aliases_and_http_methods() {
    let router = crate::console_router();
    for url in ["/student", "/student/"] {
        let response = request(&router, Method::GET, url).await;
        assert_eq!(response.status(), StatusCode::TEMPORARY_REDIRECT, "{url}");
        assert_eq!(response.headers()[header::LOCATION], "/", "{url}");
    }

    let icon = request(&router, Method::GET, "/favicon.ico").await;
    assert_eq!(icon.status(), StatusCode::NO_CONTENT);
    assert_eq!(icon.headers()[header::CACHE_CONTROL], "no-store");
    assert!(to_bytes(icon.into_body(), 0).await.unwrap().is_empty());

    let head = request(&router, Method::HEAD, "/js/app.js").await;
    assert_eq!(head.status(), StatusCode::OK);
    assert_eq!(
        head.headers()[header::CONTENT_TYPE],
        "text/javascript; charset=utf-8"
    );
    assert!(to_bytes(head.into_body(), 0).await.unwrap().is_empty());
    assert_eq!(
        request(&router, Method::POST, "/js/app.js").await.status(),
        StatusCode::METHOD_NOT_ALLOWED
    );
    assert_eq!(
        request(&router, Method::GET, "/js/no-such-asset.js")
            .await
            .status(),
        StatusCode::NOT_FOUND
    );
}
