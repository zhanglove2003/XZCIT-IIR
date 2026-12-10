# FLEET-OTA-004 `master_bundle` 打包格式一致性核对报告

- **任务**：T4 / Requirement R4
- **范围**：只读核查 + 报告；**不修改任何 OTA 生产代码**
- **核对对象**：`Master/OTA/app/backends.py::HostUpdater` 的解包要求
  vs `.github/workflows/release.yml` + `scripts/build_ota_package.py` 的实际产出
- **日期**：2026-12-02
- **结论**：**不一致，当前发布链路产出的 `master_bundle` 必然无法安装**；修复应落在构建侧，
  不得放宽 `HostUpdater` 的格式校验。

---

## 1. 结论摘要

| 环节 | 现状 | 是否满足 `HostUpdater` 要求 |
| --- | --- | --- |
| CI 传入主机构件 | `--master-bundle Master/Web-Next/target/release/web_next`（裸 ELF 可执行文件） | 否 |
| 打包脚本落盘 | `shutil.copy2` 原样复制为 `master/xzcit_iir_master.tar.gz` | 否（只是改了文件名） |
| 外层 OTA 包加载 | `manifest.json` 校验路径/大小/SHA256，能通过 | 是（但只校验外层完整性） |
| 设备端 `HostUpdater.apply` | 扩展名检查通过、SHA256 通过、`tarfile` 以 `r:gz` 打开失败 | **否，运行时失败** |
| 结论 | 发布包“构建成功、上传成功、预检通过”，但在设备上安装主机时崩溃 | **静默延迟失败** |

一句话：**CI 把一个 ELF 二进制改了后缀名当成 gzip tar 包发出去**；`HostUpdater` 要求的是
真正的 `.tar.gz`，且内层必须含 `deploy/health.sh`。两者从未对齐。

---

## 2. 现状链路逐步核对

### 2.1 `release.yml`：传入裸二进制

`.github/workflows/release.yml` 的 `Build offline OTA package` 步骤（第 35–39 行）：

```yaml
python3 scripts/build_ota_package.py \
  --version "${GITHUB_REF_NAME#v}" \
  --firmware build/stm32-diff-release/xzcit_iir_diff.bin \
  --master-bundle Master/Web-Next/target/release/web_next \
  --output "xzcit-iir-ota-${GITHUB_REF_NAME#v}.tar.gz"
```

`--master-bundle` 指向的是 `cargo build --release` 产出的**单个可执行文件** `web_next`，
不是目录、也不是归档。CI 中没有任何一步把它打平成 tar.gz。

### 2.2 `build_ota_package.py`：原样复制并重命名

`scripts/build_ota_package.py`：

- `_artifact()`（第 32–44 行）对每个输入执行 `shutil.copy2(source, destination)`（第 36 行）；
- `master_bundle` 分支（第 59–60 行）把源文件复制到固定相对路径
  `master/xzcit_iir_master.tar.gz`：
  ```python
  if master_bundle:
      artifacts['master_bundle'] = _artifact(
          staging, master_bundle, 'master/xzcit_iir_master.tar.gz', version)
  ```
- 随后 `manifest.json` 用 **复制后文件** 计算 `sha256` 与 `size_bytes`（`_artifact` 内第 39–42 行）。

因此落盘文件 `master/xzcit_iir_master.tar.gz` 的**内容是 ELF 二进制**，只是文件名以
`.tar.gz` 结尾。manifest 记录的哈希就是这个 ELF 的哈希，所以**哈希校验反而“正确”**，
不会暴露格式问题。

### 2.3 外层 OTA 包加载：只校验完整性，不校验内层格式

`Master/OTA/app/manifest.py`（约第 90–126 行）在加载外层包时检查：

1. `manifest.json` 存在于包根；
2. artifact 路径非绝对、不含 `..`；
3. 文件存在、`size_bytes` 匹配、`sha256` 匹配。

这些检查全部只针对“外层包里的这个文件”，**不会尝试用 tar 打开 `master_bundle`**。
所以上传/预览阶段会显示一切正常。

### 2.4 `HostUpdater.apply`：逐项检查在哪一步失败

`Master/OTA/app/backends.py::HostUpdater.apply`（第 131–191 行）依次执行：

| 检查 | 代码位置 | 对当前产物的结果 |
| --- | --- | --- |
| 必须是文件 | 第 148–149 行 | 通过（是文件） |
| 文件名必须以 `.tar.gz` 结尾 | 第 150–151 行 | **通过**（脚本已重命名） |
| SHA256 与 manifest 一致 | 第 152 行 `_verify_sha256` | **通过**（记录的就是 ELF 哈希） |
| 真正按 gzip tar 解包 | 第 161 行 `safe_extract_tar` | **失败**（`tarfile.open(..., 'r:gz')` 抛 `tarfile.ReadError`） |
| 内层必须含 `deploy/health.sh` | 第 56 行 `_HOST_ENTRY`、第 162–165 行 | 即使能解包也**失败**（裸二进制内没有该条目） |

`safe_extract_tar`（`Master/OTA/app/archive.py` 第 73 行）使用
`tarfile.open(archive, mode='r:gz')`，对 ELF 文件会直接报
`tarfile.ReadError: not a gzip file` / `file could not be opened successfully`。
该异常在 `apply()` 的 `try` 块内被 `remove_path(staging)` 清理后重新抛出，
最终被 `main.py` 的安装任务捕获为 `OTA_BACKEND_FAILED`。

> 注意：文件名重命名恰好**绕过了第一道扩展名校验**，把失败推迟到更深的解包阶段，
> 也让日志更像“包损坏”而非“打包契约错误”。

### 2.5 `main.py` 安装顺序：失败后果被放大

`Master/OTA/app/main.py`（第 212–242 行）中，`scope=all` 的执行顺序是：
**firmware → master → model**。

- 当 `scope=master` 或 `scope=all` 时，`master` 必然在第 240 行 `host_updater.apply`
  处失败；
- 对 `scope=all`，固件已经先被烧录并通过版本校验，随后主机构件失败，
  任务状态变为 `FAILED`，但设备处于 **“固件已升级、主机未升级、模型未更新”** 的部分升级状态；
- 对 `scope=master`，任务直接失败，`current` 软链接没有被切换（staging 已清理），
  主机维持旧版本——这一点尚属安全，但用户可见的 OTA 功能整体不可用。

---

## 3. 不一致点清单

| # | 不一致点 | 生产方现状 | 消费方要求 |
| --- | --- | --- | --- |
| D1 | 文件真实格式 | 裸 ELF（`web_next` 可执行文件） | gzip 压缩的 tar（`r:gz` 可读） |
| D2 | 扩展名语义 | `.tar.gz` 只是重命名，不代表格式 | 扩展名 + 真实 gzip 双重满足才通过 |
| D3 | 内层目录结构 | 无目录结构（单文件） | 至少含 `deploy/health.sh`（`_HOST_ENTRY`） |
| D4 | 完整性校验有效性 | manifest SHA256 对 ELF 自洽 | 校验的是“交付文件”，无法证明是可安装归档 |
| D5 | 发布门禁 | 打包步骤不验证内层可解包/必需条目 | 只有设备端才暴露，发布流水线全绿 |

根因：**打包脚本把 `master_bundle` 当成“任意文件”处理，而 OTA 代理把它当成“主机发布归档”处理。**
两侧对同一字段的语义定义不同。

---

## 4. 影响面

1. **所有带 `master_bundle` 的正式发布包都无法完成主机 OTA**（`scope=master` / `scope=all`）。
2. **`scope=all` 存在部分升级风险**：固件已烧录后才失败，设备状态不一致，需要人工恢复。
3. **发布流水线无感知**：`release.yml` 的打包、上传、Release 附件步骤全部成功，
   问题只在设备侧暴露，排障成本高。
4. **现有测试存在盲区**：`Master/OTA/tests/test_api_install_contract.py`（第 27–45 行）
   与 `test_backends.py`（第 45–73 行）都**手工构造了合法的内层 tar.gz 并写入
   `deploy/health.sh`**，因此 120 项 OTA 测试全部通过，但**从未测试
   `scripts/build_ota_package.py` 的真实产出与 `HostUpdater` 的契约**。
5. **模型/固件路径不受影响**：`ModelUpdater` 接受单 `.rknn` 文件（`backends.py` 第 237 行），
   `firmware` 是裸 `.bin`，均与本次不一致无关。

---

## 5. 修复方案

修复应只改**构建侧**，保持 `HostUpdater` 的严格校验不变——这既是安全边界，
也是 120 项既有测试的契约基线。

### 5.1 推荐方案 A：`build_ota_package.py` 负责生成内层主机归档

在脚本内新增一个“把裸二进制 + 部署脚本打成合规内层 tar.gz”的步骤，
再交给现有 `_artifact` 落盘。这样 `release.yml` 只需多传一个部署目录参数。

建议的 `scripts/build_ota_package.py` 改动（示意，未在本任务中实施）：

```python
def _is_gzip(path: Path) -> bool:
    """Return True when the file starts with the gzip magic bytes.
    判断文件是否以 gzip 魔数开头。"""
    with path.open('rb') as stream:
        return stream.read(2) == b'\x1f\x8b'


def _host_bundle(work: Path, binary: Path, deploy_dir: Path) -> Path:
    """Build the inner host release archive HostUpdater expects.
    构造 HostUpdater 期望的主机内层发布包。

    Layout: deploy/... plus the gateway binary at the path deploy/install.sh
    expects. The required entry deploy/health.sh is validated before returning.
    布局：deploy/... 以及 deploy/install.sh 期望的网关二进制路径；返回前校验
    必需条目 deploy/health.sh。
    """
    health = deploy_dir / 'health.sh'
    if not health.is_file():
        raise FileNotFoundError(f'missing required deploy entry: {health}')
    work.mkdir(parents=True, exist_ok=True)
    bundle = work / 'xzcit_iir_master.tar.gz'
    with tarfile.open(bundle, 'w:gz') as tar:
        tar.add(deploy_dir, arcname='deploy')
        tar.add(binary, arcname='Master/Web-Next/target/release/web_next')
    with tarfile.open(bundle, 'r:gz') as tar:
        if 'deploy/health.sh' not in tar.getnames():
            raise ValueError('inner host bundle missing deploy/health.sh')
    return bundle


def build_package(output: Path, version: str, *, firmware: Path | None = None,
                  master_bundle: Path | None = None,
                  master_deploy_dir: Path | None = None,
                  model: Path | None = None, labels: Path | None = None) -> Path:
    ...
    if master_bundle:
        if master_bundle.name.endswith('.tar.gz') and _is_gzip(master_bundle):
            source = master_bundle
        elif master_deploy_dir is not None:
            source = _host_bundle(Path(temp) / 'host', master_bundle, master_deploy_dir)
        else:
            raise ValueError(
                '--master-bundle must be a gzip tar (with deploy/health.sh); '
                'pass --master-deploy-dir to wrap a raw binary')
        artifacts['master_bundle'] = _artifact(
            staging, source, 'master/xzcit_iir_master.tar.gz', version)
```

关键点：

- 复用 `_artifact` 对新生成的 tar.gz 重新计算 SHA256/大小，manifest 自动正确；
- 裸文件且未提供 `--master-deploy-dir` 时**显式报错**，杜绝再次静默产出坏包；
- 生成后立即自检内层可解包且含 `deploy/health.sh`，把失败前移到 CI；
- `HostUpdater`、`archive.py`、`manifest.py` 均不需要改动。

对应的 `.github/workflows/release.yml` 改动（仅加一行参数）：

```yaml
python3 scripts/build_ota_package.py \
  --version "${GITHUB_REF_NAME#v}" \
  --firmware build/stm32-diff-release/xzcit_iir_diff.bin \
  --master-bundle Master/Web-Next/target/release/web_next \
  --master-deploy-dir deploy \
  --output "xzcit-iir-ota-${GITHUB_REF_NAME#v}.tar.gz"
```

> 内层布局建议至少包含 `deploy/`（含 `health.sh`、`run-*.sh`、`systemd/`）与
> `Master/Web-Next/target/release/web_next`，以匹配 `deploy/install.sh` 与
> `deploy/run-gateway.sh` 对相对路径的假设。若主机发布需要完整仓库树，
> 应在后续任务中明确 `--master-deploy-dir` 之外的打包清单；本报告只要求
> 满足 `HostUpdater` 的硬性契约（`deploy/health.sh`）并保证二进制可被启动脚本找到。

### 5.2 备选方案 B：CI 先预打包再交给脚本

在 workflow 中先用 `tar` 生成内层包，再传 `--master-bundle build/xzcit_iir_master.tar.gz`：

```yaml
- name: Build host bundle
  run: |
    tar -czf build/xzcit_iir_master.tar.gz \
      deploy Master/Web-Next/target/release/web_next
```

随后 `build_ota_package.py` 增加“输入已是 gzip tar 时直接复制”的格式校验即可。
优点是脚本改动更小；缺点是打包逻辑散落在 YAML 里，本地复现和单测更困难。
若采用此方案，仍建议保留 5.1 中的 `_is_gzip` 前置校验，避免再次接受裸文件。

### 5.3 不推荐方案 C：放宽 `HostUpdater`

例如允许裸二进制、或在设备端“补一个 `deploy/health.sh`”。该方案会：

- 破坏 `HostUpdater` 的“文件 → 目录”安装契约与原子回滚语义；
- 打开安全缺口（任意可执行文件不经归档校验即可进入 `releases/<version>`）；
- 迫使修改 `test_backends.py`、`test_api_install_contract.py` 等既有断言，
  与“不破坏 120 项 OTA 测试”的目标直接冲突。

**应在构建侧修正格式，而不是让消费侧接受错误格式。**

### 5.4 可选的纵深防御（独立后续任务）

在 OTA 上传/预览阶段（`manifest.load_package` 之后）增加“`master_bundle` 能否以
`r:gz` 打开且含 `deploy/health.sh`”的快速预检，使坏包在上传时即被拒绝，
而不是等到 `apply`。该改动涉及生产代码与新增用例，**本任务不实施**，
仅作为后续任务建议；主修复仍以构建侧为准。

---

## 6. 回归用例建议（不影响既有测试）

现有 120 项 OTA 测试**无需改动**，新增用例覆盖“构建产物 ↔ 安装器”真实契约：

1. `test_build_ota_package_wraps_raw_master_binary`
   - 临时目录准备裸 `web_next` 字节与 `deploy/health.sh`；
   - 调用 `build_package(..., master_deploy_dir=deploy)`；
   - 断言外层包内 `master/xzcit_iir_master.tar.gz` 以 gzip 魔数开头；
   - 用 `tarfile.open(..., 'r:gz')` 打开，断言包含 `deploy/health.sh`；
   - 断言 manifest 中该 artifact 的 `sha256/size_bytes` 与包内文件一致。
2. `test_build_ota_package_rejects_raw_master_without_deploy_dir`
   - 只传裸二进制、不传 `--master-deploy-dir`，断言抛出 `ValueError`（防回归到静默坏包）。
3. `test_built_package_installs_through_real_host_updater`（端到端）
   - 用 `build_package` 产出的外层包走 `manifest.load_package`，
   - 再对 `HostUpdater(root, restart=lambda: True, health_check=lambda: True)` 调用
     `apply(master_path, version=..., expected_sha256=...)`；
   - 断言 `releases/<version>/deploy/health.sh` 存在、`current` 软链接指向该版本。
4. CI 冒烟（可选）：在 `release.yml` 打包后增加一步，用 `python -c` 打开外层包并
   校验内层 `master_bundle` 的 gzip 魔数与 `deploy/health.sh` 条目，失败即中断发布。

这些用例与既有 `test_backends.py` / `test_api_install_contract.py` 构造合法内层包的
思路一致，但补上了此前缺失的“真实构建脚本产出”这一环，因此不会削弱任何既有断言。

---

## 7. 修复验收清单

- [ ] `release.yml` 传入 `--master-deploy-dir deploy`（或改用方案 B 的预打包步骤）。
- [ ] `build_ota_package.py` 对裸 `--master-bundle` 默认报错，仅在显式提供部署目录时包装。
- [ ] 新生成的 `master/xzcit_iir_master.tar.gz` 可被 `tarfile` 以 `r:gz` 打开。
- [ ] 内层包包含 `deploy/health.sh`，且 `web_next` 位于启动脚本可解析的路径。
- [ ] manifest 的 `master_bundle.sha256/size_bytes` 对应 **tar.gz** 而非原始 ELF。
- [ ] 新增 3 类回归用例通过；既有 120 项 OTA 测试保持通过、断言不变。
- [ ] 设备上 `scope=master` 与 `scope=all` 均能完成安装并正确切换 `current`。

---

## 8. 证据索引（只读核对）

| 证据 | 位置 |
| --- | --- |
| CI 传入裸二进制 | `.github/workflows/release.yml:35-39` |
| 原样复制并重命名为 `.tar.gz` | `scripts/build_ota_package.py:32-44, 59-60` |
| manifest 基于复制后文件计算哈希 | `scripts/build_ota_package.py:39-42` |
| 外层包只校验路径/大小/SHA256 | `Master/OTA/app/manifest.py:90-126` |
| 扩展名 + SHA256 + 解包检查顺序 | `Master/OTA/app/backends.py:145-165` |
| 必需内层条目 `deploy/health.sh` | `Master/OTA/app/backends.py:56, 162-165` |
| `r:gz` 解包实现 | `Master/OTA/app/archive.py:73` |
| `all` 顺序 firmware → master → model | `Master/OTA/app/main.py:212-242` |
| 既有契约测试手工构造合法内层 tar | `Master/OTA/tests/test_api_install_contract.py:27-45` |
| 既有 HostUpdater 测试使用合法 tar | `Master/OTA/tests/test_backends.py:45-73` |

> 说明：任务书口径为 120 项 OTA 测试；本仓库 `Master/OTA/tests` 目录当前可检索到
> 78 处 `def test_`（其余差异可能来自参数化或用例分层）。本报告仅做只读统计，
> 不改变既有测试。

---

## 9. 边界声明

本报告为 T4（R4）交付物。**未修改任何 OTA 生产代码、构建脚本或 CI 配置**；
上述代码片段均为修复建议，供后续实现任务落地。