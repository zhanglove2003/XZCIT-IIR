# IIR 端口与职责映射

> Caddy 提供 HTTPS（默认 8443）和 HTTP（8080）入口；后端只监听回环地址。
> `IIR_FORCE_HTTPS=1` 时，HTTP 入口跳转到 HTTPS；为 `0` 时，HTTP 入口也提供页面。非 localhost 的 HTTP 页面不能采集电脑麦克风。

| 对外路径 | Caddy 转发目标 | 服务 | 职责 |
| :--- | :--- | :--- | :--- |
| `http://<板卡>:8080` | 由 `IIR_FORCE_HTTPS` 决定 | Caddy | 明文 HTTP 入口，提供页面或跳转到 HTTPS 控制台 |
| `/`、`/ws`、`/ws/video` | `127.0.0.1:8088` | `Master/Web-Next`（Rust Axum） | 统一管理控制台、遥控/遥测/巡逻 WebSocket |
| `/api/ota/*`、`/ws/ota/*` | `127.0.0.1:8090` | `Master/OTA`（OTA Agent） | 离线 OTA REST / WebSocket / 大体积升级包上传 |
| `/api/inspection/*` | `127.0.0.1:8089` | `Master/Gateway`（FastAPI） | 手动/自动抓拍、历史查询、媒体元数据 |
| `/ws/inspection` | `127.0.0.1:8089` | `Master/Gateway` | 缺陷告警 WebSocket |
| `/media/*` | `127.0.0.1:8089` | `Master/Gateway` | 媒体资源代理（抓拍/回放） |
| `/captures/*` | `127.0.0.1:8089` | `Master/Gateway` | 原图/标注图/JSON 归档资源 |
| `/whep/*`、`/whip/*` | `127.0.0.1:8889` | MediaMTX | WebRTC 视频/音频发布与订阅 |
| `127.0.0.1:8090` | 仅本机 | `Master/OTA`（OTA Agent） | OTA 管理 API，仅经 Caddy 访问 |
| `127.0.0.1:8089` | 仅本机 | `Master/Gateway` | 禁止浏览器跨端口直连 |
| `127.0.0.1:8095` | 仅本机 | 音频守护进程（iir_interaction） | 音频/ASR/语音会话控制，仅 Web-Next 代理访问 |
| `127.0.0.1:8088` | 仅本机 | `Master/Web-Next` | 浏览器经 Caddy 访问 |
| `:8554` | 局域网 | MediaMTX | RTSP：相机允许免密读取；其他路径仅本机可访问 |
| `127.0.0.1:8889` | 仅本机 | MediaMTX | WebRTC 经 Caddy 代理 |
