# BLE GATT 配网协议（C-BLE-PROTOCOL@1）

本文档定义 `iir-ble-prov.service` 对外暴露的 GATT 服务与报文，Kotlin App 可直接按此实现。
协议版本：`ble_proto_ver = 1`。所有 JSON 均为紧凑 UTF-8，不带 BOM。

## 1. GATT 服务与特征

| 角色 | UUID | 属性 | 用途 |
| --- | --- | --- | --- |
| Service | `5f0c0001-9d2a-4e6b-8c3f-0a1b2c3d4e5f` | Primary | 配网主服务 |
| `CHAR_STATUS` | `5f0c0002-9d2a-4e6b-8c3f-0a1b2c3d4e5f` | Read | 设备状态摘要 |
| `CHAR_WIFI_SCAN` | `5f0c0003-9d2a-4e6b-8c3f-0a1b2c3d4e5f` | Read / Write | 触发或读取附近 Wi-Fi 扫描 |
| `CHAR_WIFI_CONFIG` | `5f0c0004-9d2a-4e6b-8c3f-0a1b2c3d4e5f` | Write / Write Without Response | 写入 SSID/密码/静态 IP |
| `CHAR_PROV_RESULT` | `5f0c0005-9d2a-4e6b-8c3f-0a1b2c3d4e5f` | Read / Notify | 配网状态机与结果推送 |

广播名：`XZCIT-IIR-<hostname>`，按 UTF-8 安全截断到不超过 24 字节。

## 2. 分片格式

BLE 默认 MTU 为 20 字节，长 JSON 必须分片写入 `CHAR_WIFI_CONFIG`：

| 偏移 | 长度 | 含义 |
| --- | --- | --- |
| 0 | 1 | `0x01` = MORE（后续还有分片）；`0x00` = LAST（末片） |
| 1 | N | JSON UTF-8 字节片段 |

接收端按「MORE 累积、LAST 交付并清空」重组；累积长度超过 `IIR_BLE_MAX_PAYLOAD`（默认 2048 字节）返回 `payload_too_large` 并清空缓冲；末片 JSON 非法返回 `invalid_json`。空分片或非法首字节按 `invalid_json` 处理。

## 3. 报文定义

### 3.1 `CHAR_STATUS`（Read）

```json
{"hostname":"orangepi","wifi_ssid":"IIR-AP","ipv4":"192.168.1.42","web_port":8443,"force_https":true,"battery_v":12.4,"battery_pct":87,"fw_version":"1.2.3","ble_proto_ver":1}
```

`wifi_ssid` / `ipv4` / `battery_v` / `battery_pct` 无法采集时为 `null`。`web_port` 与 `force_https` 来自 `${IIR_PREFS_FILE:-/opt/iir/shared/state/robot_prefs.json}`，缺失时分别为 `8443` 与 `true`。

### 3.2 `CHAR_WIFI_SCAN`（Read 触发扫描 / Write 触发扫描）

```json
{"networks":[{"ssid":"IIR-AP","signal":82,"security":"WPA2","in_use":true}]}
```

按 `signal` 降序，最多返回 15 条。`in_use` 表示当前已连接网络。读取或写入任意字节均触发一次扫描。

### 3.3 `CHAR_WIFI_CONFIG`（Write，分片）

```json
{"token":"<IIR_ADMIN_TOKEN>","ssid":"IIR-AP","password":"********","ip_cidr":"192.168.1.42/24","gateway":"192.168.1.1","dns":"192.168.1.1"}
```

| 字段 | 必填 | 校验 |
| --- | --- | --- |
| `token` | 是 | 常量时间比对于 `IIR_ADMIN_TOKEN`，空/未配置失败关闭 |
| `ssid` | 是 | 非空，UTF-8 ≤ 32 字节 |
| `password` | 是 | 8–63 字符 |
| `ip_cidr` | 否 | IPv4 CIDR，如 `192.168.1.42/24` |
| `gateway` | 否 | 提供 `ip_cidr` 时的 IPv4 网关 |
| `dns` | 否 | 一个或多个 IPv4，逗号分隔 |

失败码：`unauthorized`、`invalid_ssid`、`invalid_password`、`invalid_ip`、`invalid_gateway`、`invalid_dns`、`payload_too_large`、`invalid_json`。未授权写入不执行任何 `nmcli`，也不改变状态机。

### 3.4 `CHAR_PROV_RESULT`（Read / Notify）

```json
{"state":"connecting","ipv4":null,"web_port":8443,"force_https":true,"error":null}
```

| `state` | 含义 |
| --- | --- |
| `idle` | 尚未开始配网 |
| `connecting` | 已接受配置，`nmcli` 连接中 |
| `connected` | 连接成功，`ipv4` 为新车局域网地址 |
| `failed` | 连接失败或超时，`error` 为失败码（不含密码） |

状态迁移：`idle → connecting → connected | failed`。`connecting` 期间重复提交返回 `busy`。错误码：`nmcli_failed`、`busy` 及第 3.3 节校验码。

## 4. 安全约束

- Wi-Fi 密码与管理员令牌不得出现在日志、Notify 与状态摘要中。
- 所有 `nmcli` 调用使用参数数组，禁止 `shell=True`。
- 令牌仅通过 `IIR_ADMIN_TOKEN` 环境变量引用，日志中不打印明文。